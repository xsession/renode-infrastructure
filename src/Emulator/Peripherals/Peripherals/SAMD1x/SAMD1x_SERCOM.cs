//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;
using System.Collections.Generic;
using System.Linq;
using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Peripherals.UART;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// <summary>
    /// SERCOM of the SAM D09/D10/D11 (DS40001707 chapters 25-28): one serial engine, the mode chosen by
    /// CTRLA.MODE, so the same model serves every board's use of it.
    /// <list type="bullet">
    /// <item>USART (MODE 0/1): an IUART (connect it to an analyzer or a hub). TXEN/RXEN, a two-character receive
    /// FIFO (BUFOVF on overflow), DRE/TXC/RXC/RXS flags, BAUD for <c>BaudRate</c>; a character takes 10 bit times
    /// to send (DATA and the shift register: DRE frees at once for the second character, TXC at the end).</item>
    /// <item>SPI master (MODE 3): a write to DATA clocks a byte through the device registered at this SERCOM
    /// (<c>@ sercom0 0</c>; with several, the one at <see cref="ChipSelect"/>); its answer goes to the receive FIFO
    /// when RXEN. SPI slave (MODE 2): <see cref="MasterTransfer"/> plays an external master; SSL and TXC frame
    /// it, DATA writes preload the answer.</item>
    /// <item>I2C master (MODE 5): ADDR starts a transfer to the device registered at that address (NACK when
    /// none), DATA writes and reads (smart mode: a DATA read acknowledges and fetches the next byte), CTRLB.CMD
    /// repeated start / read / stop, MB/SB flags, STATUS.RXNACK and BUSSTATE. I2C slave (MODE 4):
    /// <see cref="MasterWrite"/>, <see cref="MasterRead"/>, <see cref="MasterWriteRead"/> play an external
    /// master; AMATCH, DRDY and PREC flags (the next step waits until the firmware has handled the flag).</item>
    /// <item>DMA: the receive and transmit triggers (<c>rxTrigger</c>, <c>txTrigger</c>) follow RXC and DRE (I2C:
    /// SB / MB as master, DRDY as slave). I2C ADDR.LENEN stops a master write after LEN bytes.</item>
    /// <item>Enable-protected bits of CTRLA and CTRLB keep their value while the SERCOM is enabled. A USART line
    /// keeps characters the two-deep FIFO cannot take yet (no overflow from a burst written in one go).</item>
    /// </list>
    /// </summary>
    public class SAMD1x_SERCOM : SAMD1x_Peripheral, IUART, IPeripheralContainer<IPeripheral, NumberRegistrationPoint<int>>, IKnownSize
    {
        public SAMD1x_SERCOM(IMachine machine, SAMD1x_GCLK gclk = null, int coreClock = -1, SAMD1x_DMAC dmac = null,
            int rxTrigger = -1, int txTrigger = -1) : base(machine, 0x40)
        {
            this.gclk = gclk;
            this.coreClock = coreClock;
            this.dmac = dmac;
            this.rxTrigger = rxTrigger;
            this.txTrigger = txTrigger;
            children = new SimpleContainerHelper<IPeripheral>(machine, this);
            IRQ = new GPIO();
            controlA = DefineStore(0x00, 4, 0x7FFF_FFFF, 0, (old, value) =>
            {
                // enable-protected: while enabled only ENABLE and SWRST change
                if((old & 2) != 0 && (value & 2) != 0)
                {
                    controlA.Value = (old & ~3u) | (value & 3);
                    value = controlA.Value;
                }
                if((value & 1) != 0)
                {
                    Reset();
                    return;
                }
                if(((old ^ value) & 2) != 0 && (value & 2) != 0)
                {
                    Enabled();
                }
                Update();
            }, "CTRLA");
            controlB = DefineStore(0x04, 4, 0x0007_FFFF, 0, (old, value) =>
            {
                // enable-protected bits keep their value while enabled (TXEN / RXEN, and the I2C CMD / ACKACT,
                // are not protected)
                if(On)
                {
                    var open = IsUart ? 0x30000u : Mode <= ModeSpiMaster ? 0x20000u : 0x70000u;
                    controlB.Value = (old & ~open) | (value & open);
                    value = controlB.Value;
                }
                ControlB(value);
            }, "CTRLB");
            baud = DefineStore(0x0C, 4, 0xFFFF_FFFF, 0, name: "BAUD");
            interruptEnable = NewStore();
            DefineInterruptRegisters(0x14, 0x16, 0x18, 1, interruptEnable, () => { CompleteOverdue(); return Flags; }, ClearFlags);
            Define(0x1A, 2, () => Status, (value, mask) => WriteStatus(value & mask), "STATUS");
            Define(0x1C, 4, () => 0, (_, __) => { }, "SYNCBUSY");
            address = DefineStore(0x24, 4, 0xFFFF_FFFF, 0, (_, value) => { if(Mode == ModeI2cMaster) { StartTransfer(value); } }, "ADDR");
            Define(0x28, 4, ReadData, (value, mask) => WriteData(value), "DATA");
            DefineStore(0x30, 1, 0x01, name: "DBGCTRL");
            dmac?.RegisterTrigger(rxTrigger, () => On && ((Mode <= ModeSpiMaster && rx.Count > 0)
                || (Mode == ModeI2cMaster && inTransfer && reading && (i2cFlags & 2) != 0)
                || (Mode == ModeI2cSlave && slavePending && !reading && (i2cFlags & 4) != 0)));
            dmac?.RegisterTrigger(txTrigger, () => On && ((Mode <= ModeSpiMaster && TransmitEnabled && dre)
                || (Mode == ModeI2cMaster && inTransfer && !reading && currentDevice != null && (i2cFlags & 1) != 0)
                || (Mode == ModeI2cSlave && slavePending && reading && (i2cFlags & 4) != 0)));
        }

        public override void Reset()
        {
            base.Reset();
            rx.Clear();
            backlog.Clear();
            txPending = 0;
            shiftGeneration++;
            dre = true;
            txc = false;
            rxs = false;
            ssl = false;
            statusFlags = 0;
            i2cFlags = 0;
            inTransfer = false;
            reading = false;
            currentDevice = null;
            writeBuffer.Clear();
            slavePending = false;
            externalOps.Clear();
            slavePreload = 0;
            IRQ.Unset();
        }

        public GPIO IRQ { get; }

        // ---- IUART ----

        [field: Transient]
        public event Action<byte> CharReceived;

        public void WriteChar(byte value)
        {
            if(!IsUart || !On || !controlB.Bit(17))
            {
                this.Log(LogLevel.Debug, "Character 0x{0:X} dropped (receiver off)", value);
                return;
            }
            Receive(value);
        }

        public uint BaudRate
        {
            get
            {
                var reference = gclk?.ChannelFrequency(coreClock) ?? 0;
                if(reference <= 0)
                {
                    return 0;
                }
                // arithmetic, 16x oversampling
                return (uint)(reference / 16.0 * (1 - (baud.Value & 0xFFFF) / 65536.0));
            }
        }

        public Bits StopBits => controlB.Bit(6) ? Bits.Two : Bits.One;

        public Parity ParityBit => controlA.Field(24, 4) == 1 ? (controlB.Bit(13) ? Parity.Odd : Parity.Even) : Parity.None;

        // ---- children (SPI devices by chip select, I2C devices by address) ----

        public void Register(IPeripheral peripheral, NumberRegistrationPoint<int> registrationPoint) => children.Register(peripheral, registrationPoint);

        public void Unregister(IPeripheral peripheral) => children.Unregister(peripheral);

        public IEnumerable<NumberRegistrationPoint<int>> GetRegistrationPoints(IPeripheral peripheral) => children.GetRegistrationPoints(peripheral);

        public IEnumerable<IRegistered<IPeripheral, NumberRegistrationPoint<int>>> Children => children.Children;

        /// <summary>The SPI device a master transfer goes to, when several are registered.</summary>
        public int ChipSelect { get; set; }

        // ---- external masters ----

        /// <summary>An external SPI master clocks <paramref name="hexBytes"/> ("00 01 02") into this slave.</summary>
        public void MasterTransfer(string hexBytes)
        {
            externalOps.Enqueue(new ExternalOp(OpKind.SpiSelect, 0));
            foreach(var b in ParseHex(hexBytes))
            {
                externalOps.Enqueue(new ExternalOp(OpKind.SpiByte, b));
            }
            externalOps.Enqueue(new ExternalOp(OpKind.SpiDeselect, 0));
            masterReceived.Clear();
            AdvanceExternal();
        }

        /// <summary>An external I2C master writes <paramref name="hexBytes"/> to slave <paramref name="address"/>.</summary>
        public void MasterWrite(int address, string hexBytes)
        {
            externalOps.Enqueue(new ExternalOp(OpKind.Start, address << 1));
            foreach(var b in ParseHex(hexBytes))
            {
                externalOps.Enqueue(new ExternalOp(OpKind.Write, b));
            }
            externalOps.Enqueue(new ExternalOp(OpKind.Stop, 0));
            masterReceived.Clear();
            AdvanceExternal();
        }

        /// <summary>An external I2C master reads <paramref name="count"/> bytes from slave <paramref name="address"/>.</summary>
        public void MasterRead(int address, int count)
        {
            externalOps.Enqueue(new ExternalOp(OpKind.Start, (address << 1) | 1));
            for(var i = 0; i < count; i++)
            {
                externalOps.Enqueue(new ExternalOp(OpKind.Read, i == count - 1 ? 1 : 0));
            }
            externalOps.Enqueue(new ExternalOp(OpKind.Stop, 0));
            masterReceived.Clear();
            AdvanceExternal();
        }

        /// <summary>Write, repeated START, read <paramref name="count"/> bytes, STOP.</summary>
        public void MasterWriteRead(int address, string hexBytes, int count)
        {
            externalOps.Enqueue(new ExternalOp(OpKind.Start, address << 1));
            foreach(var b in ParseHex(hexBytes))
            {
                externalOps.Enqueue(new ExternalOp(OpKind.Write, b));
            }
            externalOps.Enqueue(new ExternalOp(OpKind.Start, (address << 1) | 1));
            for(var i = 0; i < count; i++)
            {
                externalOps.Enqueue(new ExternalOp(OpKind.Read, i == count - 1 ? 1 : 0));
            }
            externalOps.Enqueue(new ExternalOp(OpKind.Stop, 0));
            masterReceived.Clear();
            AdvanceExternal();
        }

        /// <summary>What the external master read or got back, in hex.</summary>
        public string MasterReceived => string.Join(" ", masterReceived.Select(b => b.ToString("x2")));

        protected override void UpdateInterrupts()
        {
            IRQ.Set((Flags & interruptEnable.Value) != 0);
        }

        // ---- common ----

        private int Mode => (int)controlA.Field(2, 3);

        private bool On => controlA.Bit(1);

        private bool IsUart => Mode <= 1;

        private bool TransmitEnabled => IsUart ? controlB.Bit(16) : true;

        private bool ReceiveEnabled => controlB.Bit(17);

        private uint Flags
        {
            get
            {
                if(Mode >= ModeI2cSlave)
                {
                    return i2cFlags;
                }
                return (dre && On ? 1u : 0) | (txc ? 2u : 0) | (rx.Count > 0 ? 4u : 0) | (rxs ? 8u : 0)
                    | (Mode == ModeSpiSlave && ssl ? 8u : 0) | ((statusFlags & 0x7) != 0 ? 0x80u : 0);
            }
        }

        private uint Status
        {
            get
            {
                switch(Mode)
                {
                case ModeI2cMaster:
                    return statusFlags | ((inTransfer ? 2u : 1u) << 4);
                case ModeI2cSlave:
                    return statusFlags | (reading ? 1u << 3 : 0);
                default:
                    return statusFlags;
                }
            }
        }

        private void WriteStatus(uint value)
        {
            if(Mode == ModeI2cMaster)
            {
                // BUSERR, ARBLOST, LOWTOUT, MEXTTOUT, SEXTTOUT, LENERR clear by writing one; BUSSTATE can be forced
                statusFlags &= ~(value & 0x0743);
                return;
            }
            statusFlags &= ~(value & 0xFF);
            UpdateInterrupts();
        }

        private void ClearFlags(uint value)
        {
            if(Mode >= ModeI2cSlave)
            {
                i2cFlags &= ~value;
                if(Mode == ModeI2cSlave && slavePending && (i2cFlags & 0x06) == 0)
                {
                    SlaveContinue();
                }
                return;
            }
            if((value & 2) != 0)
            {
                txc = false;
            }
            if((value & 8) != 0)
            {
                rxs = false;
                ssl = false;
            }
        }

        private void Enabled()
        {
            dre = true;
            UpdateDma();
        }

        private void Update()
        {
            UpdateInterrupts();
            UpdateDma();
        }

        private void UpdateDma()
        {
            dmac?.TriggerChanged(rxTrigger);
            dmac?.TriggerChanged(txTrigger);
        }

        private void ControlB(uint value)
        {
            var command = (value >> 16) & 3;
            if(Mode == ModeI2cMaster && command != 0)
            {
                controlB.Value &= ~(3u << 16);
                MasterCommand(command);
            }
            else if(Mode == ModeI2cSlave && command != 0)
            {
                controlB.Value &= ~(3u << 16);
                if(command == 3 || command == 2)
                {
                    i2cFlags &= ~0x06u;
                    if(slavePending)
                    {
                        SlaveContinue();
                    }
                }
            }
            Update();
        }

        private void Receive(byte value)
        {
            if(rx.Count >= 2 && IsUart)
            {
                // the line keeps the characters that are still on their way (a real sender is paced by the baud
                // rate); they move into the FIFO as the firmware reads
                backlog.Enqueue(value);
                return;
            }
            if(rx.Count >= 2)
            {
                statusFlags |= 1u << 2;   // BUFOVF
                this.Log(LogLevel.Debug, "Receive overflow: 0x{0:X} lost", value);
            }
            else
            {
                rx.Enqueue(value);
            }
            rxs = true;
            Update();
        }

        private uint ReadData()
        {
            switch(Mode)
            {
            case ModeI2cMaster:
                return MasterReadData();
            case ModeI2cSlave:
                return SlaveReadData();
            }
            if(rx.Count == 0)
            {
                return 0;
            }
            var value = rx.Dequeue();
            if(backlog.Count > 0)
            {
                rx.Enqueue(backlog.Dequeue());
                rxs = true;
            }
            Update();
            if(Mode == ModeSpiSlave && rx.Count == 0)
            {
                ScheduleExternal();
            }
            return value;
        }

        private void WriteData(uint value)
        {
            switch(Mode)
            {
            case 0:
            case 1:
                if(!On || !TransmitEnabled)
                {
                    return;
                }
                CharReceived?.Invoke((byte)value);
                Transmitted();
                break;
            case ModeSpiMaster:
            {
                if(!On)
                {
                    return;
                }
                var device = SpiDevice;
                byte answer = 0xFF;
                if(device != null)
                {
                    answer = device.Transmit((byte)value);
                }
                if(ReceiveEnabled)
                {
                    Receive(answer);
                }
                dre = true;
                txc = true;
                break;
            }
            case ModeSpiSlave:
                slavePreload = (byte)value;
                dre = false;
                break;
            case ModeI2cMaster:
                MasterWriteData((byte)value);
                return;
            case ModeI2cSlave:
                SlaveWriteData((byte)value);
                return;
            }
            Update();
        }

        /// <summary>A USART character went into DATA: the shift register sends it in 10 bit times (DRE is free again
        /// as soon as the shift register takes it; TXC when the shift register is empty).</summary>
        private void Transmitted()
        {
            var baud = BaudRate;
            if(baud == 0)
            {
                dre = true;
                txc = true;
                return;
            }
            characterTime = TimeInterval.FromMicroseconds(Math.Max(1UL, 10000000UL / baud));
            txPending++;
            txc = false;
            if(txPending == 1)
            {
                StartShift();
            }
            dre = txPending < 2;
        }

        private void StartShift()
        {
            shiftDone = machine.LocalTimeSource.ElapsedVirtualTime + characterTime;
            var generation = ++shiftGeneration;
            machine.ScheduleAction(characterTime, _ =>
            {
                if(generation == shiftGeneration)
                {
                    ShiftDone();
                }
            });
        }

        private void ShiftDone()
        {
            if(txPending == 0)
            {
                return;
            }
            txPending--;
            dre = true;
            if(txPending > 0)
            {
                StartShift();
            }
            else
            {
                txc = true;
            }
            Update();
        }

        /// <summary>A completion the scheduler has not delivered yet, though its time has passed.</summary>
        private void CompleteOverdue()
        {
            if(txPending > 0 && machine.LocalTimeSource.ElapsedVirtualTime >= shiftDone)
            {
                shiftGeneration++;
                ShiftDone();
            }
        }

        private ISPIPeripheral SpiDevice
        {
            get
            {
                var spi = children.ChildCollection.Where(x => x.Value is ISPIPeripheral).ToList();
                if(spi.Count == 0)
                {
                    return null;
                }
                var selected = spi.FirstOrDefault(x => x.Key == ChipSelect);
                return (ISPIPeripheral)(selected.Value ?? spi[0].Value);
            }
        }

        // ---- I2C master ----

        private void StartTransfer(uint value)
        {
            if(inTransfer && !reading && currentDevice != null && writeBuffer.Count > 0)
            {
                // repeated start: what was written goes out first
                currentDevice.Write(writeBuffer.ToArray());
                writeBuffer.Clear();
            }
            var target = (int)((value >> 1) & 0x7F);
            reading = (value & 1) != 0;
            inTransfer = true;
            statusFlags &= ~(1u << 2);
            currentDevice = children.ChildCollection.TryGetValue(target, out var p) ? p as II2CPeripheral : null;
            if(currentDevice == null)
            {
                this.Log(LogLevel.Debug, "No device at 0x{0:X}: NACK", target);
                statusFlags |= 1u << 2;   // RXNACK
                i2cFlags |= reading ? 2u : 1u;
                Update();
                return;
            }
            if(reading)
            {
                FetchByte();
                i2cFlags |= 2;   // SB
            }
            else
            {
                i2cFlags |= 1;   // MB
            }
            Update();
        }

        private void FetchByte()
        {
            var data = currentDevice.Read(1);
            masterData = data.Length > 0 ? data[0] : (byte)0xFF;
        }

        private void MasterWriteData(byte value)
        {
            i2cFlags &= ~1u;
            if(!inTransfer || reading || currentDevice == null)
            {
                i2cFlags |= 1;
                statusFlags |= inTransfer && currentDevice == null ? 1u << 2 : 0;
                Update();
                return;
            }
            writeBuffer.Add(value);
            i2cFlags |= 1;
            // ADDR.LENEN: STOP after LEN bytes
            if((address.Value & (1u << 13)) != 0 && writeBuffer.Count >= (int)((address.Value >> 16) & 0xFF))
            {
                MasterCommand(3);
            }
            Update();
        }

        private uint MasterReadData()
        {
            var value = masterData;
            i2cFlags &= ~2u;
            // smart mode: reading DATA acknowledges (ACKACT 0) and fetches the next byte, or NACKs and stops
            if(controlB.Bit(8) && inTransfer && reading && currentDevice != null)
            {
                if(controlB.Bit(18))
                {
                    // NACK: the firmware still has to issue STOP
                }
                else
                {
                    FetchByte();
                    i2cFlags |= 2;
                }
            }
            Update();
            return value;
        }

        private void MasterCommand(uint command)
        {
            switch(command)
            {
            case 1: // repeated start: ADDR is written again by the firmware; here, re-send the last address
                StartTransfer(address.Value);
                break;
            case 2: // byte read (ACK)
                if(inTransfer && reading && currentDevice != null)
                {
                    FetchByte();
                    i2cFlags |= 2;
                }
                break;
            case 3: // stop
                if(currentDevice != null)
                {
                    if(!reading && writeBuffer.Count > 0)
                    {
                        currentDevice.Write(writeBuffer.ToArray());
                    }
                    currentDevice.FinishTransmission();
                }
                writeBuffer.Clear();
                currentDevice = null;
                inTransfer = false;
                break;
            }
        }

        // ---- I2C slave and SPI slave (external master) ----

        private bool SlaveAddressMatches(int target)
        {
            var own = (int)((address.Value >> 1) & 0x3FF);
            var mask = (int)((address.Value >> 17) & 0x3FF);
            switch(controlB.Field(14, 2))
            {
            case 0: // mask
                return (target & ~mask & 0x7F) == (own & ~mask & 0x7F);
            case 1: // two addresses
                return target == (own & 0x7F) || target == (mask & 0x7F);
            case 2: // range
                return target <= (own & 0x7F) && target >= (mask & 0x7F);
            default:
                return false;
            }
        }

        private void AdvanceExternal()
        {
            while(!slavePending && On && externalOps.Count > 0)
            {
                var op = externalOps.Dequeue();
                if(skipUntilStop && op.Kind != OpKind.Stop)
                {
                    continue;
                }
                switch(op.Kind)
                {
                case OpKind.Start:
                    if(!SlaveAddressMatches(op.Value >> 1))
                    {
                        this.Log(LogLevel.Debug, "External master: address 0x{0:X} not ours", op.Value >> 1);
                        skipUntilStop = true;
                        continue;
                    }
                    if(slaveSelected)
                    {
                        // repeated start: the stop condition flag also marks a repeated start
                        i2cFlags |= 1;
                    }
                    slaveSelected = true;
                    reading = (op.Value & 1) != 0;
                    i2cFlags |= 2;   // AMATCH
                    slavePending = true;
                    break;
                case OpKind.Write:
                    slaveData = (byte)op.Value;
                    i2cFlags |= 4;   // DRDY
                    slavePending = true;
                    break;
                case OpKind.Read:
                    // the firmware supplies the byte through DATA
                    i2cFlags |= 4;
                    slavePending = true;
                    lastRead = op.Value == 1;
                    break;
                case OpKind.Stop:
                    skipUntilStop = false;
                    if(slaveSelected)
                    {
                        slaveSelected = false;
                        i2cFlags |= 1;   // PREC
                    }
                    if(masterReceived.Count > 0)
                    {
                        this.Log(LogLevel.Info, "External master read: {0}", MasterReceived);
                    }
                    break;
                case OpKind.SpiSelect:
                    ssl = true;
                    break;
                case OpKind.SpiByte:
                    masterReceived.Add(slavePreload);
                    slavePreload = 0;
                    dre = true;
                    Receive((byte)op.Value);
                    if(rx.Count > 0)
                    {
                        Update();
                        return;   // continues once the firmware has read DATA
                    }
                    break;
                case OpKind.SpiDeselect:
                    txc = true;
                    this.Log(LogLevel.Info, "External master received: {0}", MasterReceived);
                    break;
                }
            }
            Update();
        }

        private void ScheduleExternal()
        {
            if(externalOps.Count > 0)
            {
                machine.ScheduleAction(TimeInterval.FromMicroseconds(20), _ => AdvanceExternal());
            }
        }

        private uint SlaveReadData()
        {
            var value = slaveData;
            if(controlB.Bit(8) && slavePending)
            {
                // smart mode: reading DATA acknowledges the byte
                i2cFlags &= ~4u;
                SlaveContinue();
            }
            return value;
        }

        private void SlaveWriteData(byte value)
        {
            if(reading && slavePending)
            {
                masterReceived.Add(value);
                if(controlB.Bit(8))
                {
                    i2cFlags &= ~4u;
                    SlaveContinue();
                }
            }
        }

        private void SlaveContinue()
        {
            if(!slavePending)
            {
                return;
            }
            slavePending = false;
            Update();
            machine.ScheduleAction(TimeInterval.FromMicroseconds(20), _ => AdvanceExternal());
        }

        private static IEnumerable<byte> ParseHex(string text)
        {
            foreach(var token in text.Split(new[] { ' ', ',' }, StringSplitOptions.RemoveEmptyEntries))
            {
                yield return Convert.ToByte(token.StartsWith("0x") ? token.Substring(2) : token, 16);
            }
        }

        private int txPending;
        private ulong shiftGeneration;
        private TimeInterval characterTime;
        private TimeInterval shiftDone;
        private bool dre = true;
        private bool txc;
        private bool rxs;
        private bool ssl;
        private uint statusFlags;
        private uint i2cFlags;
        private bool inTransfer;
        private bool reading;
        private byte masterData;
        private II2CPeripheral currentDevice;
        private bool slavePending;
        private bool slaveSelected;
        private bool skipUntilStop;
        private bool lastRead;
        private byte slaveData;
        private byte slavePreload;
        private readonly List<byte> writeBuffer = new List<byte>();
        private readonly List<byte> masterReceived = new List<byte>();
        private readonly Queue<byte> rx = new Queue<byte>();
        private readonly Queue<byte> backlog = new Queue<byte>();
        private readonly Queue<ExternalOp> externalOps = new Queue<ExternalOp>();
        private readonly SimpleContainerHelper<IPeripheral> children;
        private readonly Store controlA;
        private readonly Store controlB;
        private readonly Store baud;
        private readonly Store interruptEnable;
        private readonly Store address;
        private readonly SAMD1x_GCLK gclk;
        private readonly int coreClock;
        private readonly SAMD1x_DMAC dmac;
        private readonly int rxTrigger;
        private readonly int txTrigger;

        private const int ModeSpiSlave = 2;
        private const int ModeSpiMaster = 3;
        private const int ModeI2cSlave = 4;
        private const int ModeI2cMaster = 5;

        private enum OpKind
        {
            Start,
            Write,
            Read,
            Stop,
            SpiSelect,
            SpiByte,
            SpiDeselect,
        }

        private struct ExternalOp
        {
            public ExternalOp(OpKind kind, int value)
            {
                Kind = kind;
                Value = value;
            }

            public OpKind Kind;
            public int Value;
        }
    }
}
