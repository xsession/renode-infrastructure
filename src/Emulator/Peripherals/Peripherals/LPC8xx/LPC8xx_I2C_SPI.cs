//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.I2C
{
    /// <summary>
    /// I2C bus interface of the NXP LPC8xx (UM10601 chapter 15), master function.
    /// <list type="bullet">
    /// <item>MSTDAT holds the address byte and MSTCTL.MSTSTART sends it. The master is then in TX ready,
    /// RX ready (first byte in MSTDAT) or NACK address.</item>
    /// <item>MSTCONTINUE sends the next byte from MSTDAT (TX), or fetches the next byte (RX).</item>
    /// <item>MSTSTART during a transfer is a repeated START, and MSTSTOP ends the transfer.</item>
    /// <item>The bytes written go to the device at the next repeated START or STOP. Each step takes a byte time
    /// (9 bits at the bus clock the system clock, CLKDIV and MSTTIME give) with MSTPENDING low; then the new
    /// state shows and the pending interrupt raises.</item>
    /// <item>INTENSET/INTENCLR/INTSTAT raise <c>IRQ</c>.</item>
    /// <item>Slave function: SLVADR0-3 (SADISABLE), SLVCTL.SLVCONTINUE, SLVDAT and the SLVPENDING/SLVSTATE/SLVIDX/SLVSEL/
    /// SLVDESEL status. An external master on the bus is scripted from the monitor (<see cref="MasterWrite"/>,
    /// <see cref="MasterRead"/>, <see cref="MasterWriteRead"/>). It moves a byte per byte time, waiting for the
    /// firmware's SLVCONTINUE, and keeps what it reads in <see cref="MasterReceived"/>.</item>
    /// <item>Monitor function (CFG.MONEN): every byte on the bus (addresses with MONSTART/MONRESTART, data, the
    /// NACK of the last read byte) lands in MONRXDAT. MONRDY says one is waiting; a byte arriving before the
    /// last one was read sets MONOV. MONACTIVE is set during a transfer, MONIDLE when the bus goes idle (write one
    /// to clear).</item>
    /// </list>
    /// </summary>
    public class LPC8xx_I2C : SimpleContainer<II2CPeripheral>, IDoubleWordPeripheral, IKnownSize,
        IProvidesRegisterCollection<DoubleWordRegisterCollection>
    {
        public LPC8xx_I2C(IMachine machine, Miscellaneous.LPC8xx_SYSCON syscon = null) : base(machine)
        {
            this.syscon = syscon;
            IRQ = new GPIO();
            RegistersCollection = new DoubleWordRegisterCollection(this);
            DefineRegisters();
        }

        public override void Reset()
        {
            RegistersCollection.Reset();
            state = MasterState.Idle;
            current = null;
            writeBuffer.Clear();
            inTransfer = false;
            pending = true;
            token++;
            slavePending = false;
            slaveSelected = false;
            slaveDeselected = false;
            monitorReady = false;
            monitorOverrun = false;
            monitorIdle = false;
            slaveIndex = -1;
            externalOps.Clear();
            externalMonitored = false;
            masterReceived.Clear();
            IRQ.Unset();
        }

        public uint ReadDoubleWord(long offset) => RegistersCollection.Read(offset);

        public void WriteDoubleWord(long offset, uint value) => RegistersCollection.Write(offset, value);

        public long Size => 0x4000;

        public GPIO IRQ { get; }

        public DoubleWordRegisterCollection RegistersCollection { get; }

        /// <summary>An external master writes <paramref name="hexBytes"/> ("01 20 ff") to slave <paramref name="address"/>.</summary>
        public void MasterWrite(int address, string hexBytes)
        {
            externalOps.Enqueue(new ExternalOp(OpKind.Start, (address << 1) | 0));
            foreach(var b in ParseHex(hexBytes))
            {
                externalOps.Enqueue(new ExternalOp(OpKind.Write, b));
            }
            externalOps.Enqueue(new ExternalOp(OpKind.Stop, 0));
            AdvanceExternal();
        }

        /// <summary>An external master reads <paramref name="count"/> bytes from slave <paramref name="address"/>.</summary>
        public void MasterRead(int address, int count)
        {
            externalOps.Enqueue(new ExternalOp(OpKind.Start, (address << 1) | 1));
            for(var i = 0; i < count; i++)
            {
                externalOps.Enqueue(new ExternalOp(OpKind.Read, 0));
            }
            externalOps.Enqueue(new ExternalOp(OpKind.Stop, 0));
            AdvanceExternal();
        }

        /// <summary>Write, repeated START, read <paramref name="count"/> bytes, STOP (a register read).</summary>
        public void MasterWriteRead(int address, string hexBytes, int count)
        {
            externalOps.Enqueue(new ExternalOp(OpKind.Start, (address << 1) | 0));
            foreach(var b in ParseHex(hexBytes))
            {
                externalOps.Enqueue(new ExternalOp(OpKind.Write, b));
            }
            externalOps.Enqueue(new ExternalOp(OpKind.Start, (address << 1) | 1));
            for(var i = 0; i < count; i++)
            {
                externalOps.Enqueue(new ExternalOp(OpKind.Read, 0));
            }
            externalOps.Enqueue(new ExternalOp(OpKind.Stop, 0));
            AdvanceExternal();
        }

        /// <summary>The bytes the external master has read, in hex.</summary>
        public string MasterReceived => string.Join(" ", masterReceived.ConvertAll(b => b.ToString("x2")));

        private static IEnumerable<byte> ParseHex(string text)
        {
            foreach(var token in text.Split(new[] { ' ', ',' }, System.StringSplitOptions.RemoveEmptyEntries))
            {
                yield return System.Convert.ToByte(token.StartsWith("0x") ? token.Substring(2) : token, 16);
            }
        }

        private double ByteTime
        {
            get
            {
                var clock = (double)(syscon?.SystemClock ?? 12000000);
                var divider = (double)(clockDivider.Value + 1);
                return 9 * divider * ((double)(masterTime.Value & 7) + 2 + (double)((masterTime.Value >> 4) & 7) + 2) / clock;
            }
        }

        /// <summary>Presents the external master's next step to the slave, unless the slave still has one pending.</summary>
        private void AdvanceExternal()
        {
            // a monitor-only interface still sees the traffic (and the NACK of an address nobody here answers)
            while(!slavePending && (slaveEnable.Value || monitorEnable.Value) && externalOps.Count > 0)
            {
                var op = externalOps.Peek();
                if(skipUntilStop && op.Kind != OpKind.Stop)
                {
                    externalOps.Dequeue();
                    continue;
                }
                externalOps.Dequeue();
                switch(op.Kind)
                {
                case OpKind.Start:
                    var address = op.Value >> 1;
                    slaveIndex = -1;
                    for(var i = 0; i < 4 && slaveEnable.Value; i++)
                    {
                        var slv = slaveAddress[i].Value;
                        if((slv & 1) == 0 && (int)(slv >> 1) == address)
                        {
                            slaveIndex = i;
                            break;
                        }
                    }
                    if(slaveIndex < 0)
                    {
                        this.Log(LogLevel.Debug, "External master: no slave address 0x{0:X} here", address);
                        Monitor((uint)op.Value, true, false, true);
                        externalMonitored = monitorEnable.Value;
                        skipUntilStop = true;
                        continue;
                    }
                    Monitor((uint)op.Value, !slaveSelected, slaveSelected);
                    slaveSelected = true;
                    slaveState = SlaveState.Address;
                    slavePending = true;
                    break;
                case OpKind.Write:
                    Monitor((uint)op.Value, false, false);
                    slaveData = (uint)op.Value;
                    slaveState = SlaveState.Receive;
                    slavePending = true;
                    break;
                case OpKind.Read:
                    slaveState = SlaveState.Transmit;
                    slavePending = true;
                    break;
                case OpKind.Stop:
                    skipUntilStop = false;
                    if(externalMonitored)
                    {
                        externalMonitored = false;
                        MonitorIdle();
                    }
                    if(slaveSelected)
                    {
                        slaveSelected = false;
                        slaveDeselected = true;
                        MonitorIdle();
                    }
                    if(masterReceived.Count > 0)
                    {
                        this.Log(LogLevel.Info, "External master read: {0}", MasterReceived);
                    }
                    break;
                }
            }
            UpdateInterrupt();
        }

        private void SlaveContinue()
        {
            if(!slavePending)
            {
                return;
            }
            if(slaveState == SlaveState.Transmit)
            {
                masterReceived.Add((byte)slaveData);
                Monitor(slaveData, false, false);
            }
            slavePending = false;
            UpdateInterrupt();
            // the master takes a byte time for its next step
            machine.ScheduleAction(TimeInterval.FromSeconds(ByteTime), _ => AdvanceExternal());
        }

        private bool externalMonitored;

        private void Monitor(uint value, bool start, bool restart, bool nack = false)
        {
            if(!monitorEnable.Value)
            {
                return;
            }
            if(monitorReady)
            {
                monitorOverrun = true;
            }
            monitorData = (value & 0xFF) | (start ? 0x100u : 0) | (restart ? 0x200u : 0) | (nack ? 0x400u : 0);
            monitorReady = true;
            UpdateInterrupt();
        }

        private void MonitorIdle()
        {
            if(monitorEnable.Value)
            {
                monitorIdle = true;
                UpdateInterrupt();
            }
        }

        private bool BusActive => inTransfer || slaveSelected;

        private uint Status => (pending ? 1u : 0) | ((uint)state << 1)
            | (monitorReady ? 1u << 16 : 0) | (monitorOverrun ? 1u << 17 : 0) | (BusActive ? 1u << 18 : 0) | (monitorIdle ? 1u << 19 : 0)
            | (slavePending ? 1u << 8 : 0) | ((uint)slaveState << 9) | (slaveIndex >= 0 ? (uint)slaveIndex << 12 : 0)
            | (slaveSelected ? 1u << 14 : 0) | (slaveDeselected ? 1u << 15 : 0);

        /// <summary>MSTPENDING drops for a byte time; the step's new state shows when it rises again.</summary>
        private void Busy()
        {
            pending = false;
            token++;
            var myToken = token;
            var clock = (double)(syscon?.SystemClock ?? 12000000);
            var divider = (double)(clockDivider.Value + 1);
            var sclLow = (double)(masterTime.Value & 7) + 2;
            var sclHigh = (double)((masterTime.Value >> 4) & 7) + 2;
            var byteTime = 9 * divider * (sclLow + sclHigh) / clock;
            machine.ScheduleAction(TimeInterval.FromSeconds(byteTime), _ =>
            {
                if(myToken != token)
                {
                    return;
                }
                pending = true;
                UpdateInterrupt();
            });
            UpdateInterrupt();
        }

        private void UpdateInterrupt()
        {
            IRQ.Set((Status & (uint)interruptEnable.Value) != 0);
        }

        private void Flush()
        {
            if(current != null && writeBuffer.Count > 0)
            {
                current.Write(writeBuffer.ToArray());
            }
            writeBuffer.Clear();
        }

        private void Start()
        {
            Flush();
            Monitor(data, !inTransfer, inTransfer);
            var address = (int)(data >> 1);
            var read = (data & 1) != 0;
            inTransfer = true;
            if(!TryGetByAddress(address, out current))
            {
                this.Log(LogLevel.Debug, "No device at 0x{0:X}", address);
                current = null;
                state = MasterState.NackAddress;
                return;
            }
            if(read)
            {
                data = current.Read(1)[0];
                state = MasterState.ReceiveReady;
            }
            else
            {
                state = MasterState.TransmitReady;
            }
        }

        private void Continue()
        {
            switch(state)
            {
            case MasterState.TransmitReady:
                writeBuffer.Add((byte)data);
                Monitor(data, false, false);
                break;
            case MasterState.ReceiveReady:
                // the byte just read is acknowledged; the next one comes in
                Monitor(data, false, false);
                data = current?.Read(1)[0] ?? 0xFF;
                break;
            default:
                this.Log(LogLevel.Warning, "MSTCONTINUE in state {0}", state);
                break;
            }
        }

        private void Stop()
        {
            if(state == MasterState.ReceiveReady)
            {
                // the last byte read, not acknowledged
                Monitor(data, false, false, true);
            }
            Flush();
            current?.FinishTransmission();
            current = null;
            inTransfer = false;
            state = MasterState.Idle;
            MonitorIdle();
        }

        private void DefineRegisters()
        {
            RegistersCollection.DefineRegister((long)Registers.Configuration)
                .WithFlag(0, name: "MSTEN")
                .WithFlag(1, out slaveEnable, writeCallback: (_, val) => { if(val) { AdvanceExternal(); } }, name: "SLVEN")
                .WithFlag(2, out monitorEnable, name: "MONEN")
                .WithFlag(3, name: "TIMEOUTEN")
                .WithFlag(4, name: "MONCLKSTR")
                .WithReservedBits(5, 27);
            RegistersCollection.DefineRegister((long)Registers.Status)
                .WithValueField(0, 32, valueProviderCallback: _ => Status, writeCallback: (_, val) =>
                {
                    if((val & (1u << 15)) != 0)
                    {
                        slaveDeselected = false;
                    }
                    if((val & (1u << 17)) != 0)
                    {
                        monitorOverrun = false;
                    }
                    if((val & (1u << 19)) != 0)
                    {
                        monitorIdle = false;
                    }
                    UpdateInterrupt();
                }, name: "STAT");
            RegistersCollection.DefineRegister((long)Registers.InterruptEnableSet)
                .WithValueField(0, 32, out interruptEnable, writeCallback: (previous, val) =>
                {
                    interruptEnable.Value = previous | val;
                    UpdateInterrupt();
                }, name: "INTENSET");
            RegistersCollection.DefineRegister((long)Registers.InterruptEnableClear)
                .WithValueField(0, 32, FieldMode.Write, writeCallback: (_, val) =>
                {
                    interruptEnable.Value &= ~val;
                    UpdateInterrupt();
                }, name: "INTENCLR");
            RegistersCollection.DefineRegister((long)Registers.Timeout, 0xFFFF)
                .WithValueField(0, 32, name: "TIMEOUT");
            RegistersCollection.DefineRegister((long)Registers.ClockDivider)
                .WithValueField(0, 16, out clockDivider, name: "DIVVAL")
                .WithReservedBits(16, 16);
            RegistersCollection.DefineRegister((long)Registers.InterruptStatus)
                .WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => Status & (uint)interruptEnable.Value, name: "INTSTAT");
            RegistersCollection.DefineRegister((long)Registers.MasterControl)
                .WithFlag(0, FieldMode.Write, writeCallback: (_, val) => { if(val) { Continue(); Busy(); } }, name: "MSTCONTINUE")
                .WithFlag(1, FieldMode.Write, writeCallback: (_, val) => { if(val) { Start(); Busy(); } }, name: "MSTSTART")
                .WithFlag(2, FieldMode.Write, writeCallback: (_, val) => { if(val) { Stop(); Busy(); } }, name: "MSTSTOP")
                .WithFlag(3, name: "MSTDMA")
                .WithReservedBits(4, 28)
                .WithWriteCallback((_, __) => UpdateInterrupt());
            RegistersCollection.DefineRegister((long)Registers.MasterTime, 0x77)
                .WithValueField(0, 32, out masterTime, name: "MSTTIME");
            RegistersCollection.DefineRegister((long)Registers.MasterData)
                .WithValueField(0, 8, valueProviderCallback: _ => data, writeCallback: (_, val) => data = (uint)val, name: "DATA")
                .WithReservedBits(8, 24);
            RegistersCollection.DefineRegister((long)Registers.SlaveControl)
                .WithFlag(0, FieldMode.Write, writeCallback: (_, val) => { if(val) { SlaveContinue(); } }, name: "SLVCONTINUE")
                .WithFlag(1, FieldMode.Write, writeCallback: (_, val) => { if(val) { SlaveContinue(); } }, name: "SLVNACK")
                .WithFlag(3, name: "SLVDMA")
                .WithReservedBits(4, 28);
            RegistersCollection.DefineRegister((long)Registers.SlaveData)
                .WithValueField(0, 8, valueProviderCallback: _ => slaveData, writeCallback: (_, val) => slaveData = (uint)val, name: "DATA")
                .WithReservedBits(8, 24);
            for(var i = 0; i < 4; i++)
            {
                RegistersCollection.DefineRegister((long)Registers.SlaveAddress0 + 4 * i, 0x1)
                    .WithValueField(0, 32, out slaveAddress[i], name: "SLVADR" + i);
            }
            RegistersCollection.DefineRegister((long)Registers.SlaveQualifier)
                .WithValueField(0, 32, name: "SLVQUAL0");
            RegistersCollection.DefineRegister((long)Registers.MonitorData)
                .WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ =>
                {
                    monitorReady = false;
                    UpdateInterrupt();
                    return monitorData;
                }, name: "MONRXDAT");
        }

        private bool monitorReady;
        private bool monitorOverrun;
        private bool monitorIdle;
        private uint monitorData;
        private IFlagRegisterField monitorEnable;
        private bool slavePending;
        private bool slaveSelected;
        private bool slaveDeselected;
        private bool skipUntilStop;
        private int slaveIndex = -1;
        private uint slaveData;
        private SlaveState slaveState;
        private IFlagRegisterField slaveEnable;
        private readonly IValueRegisterField[] slaveAddress = new IValueRegisterField[4];
        private readonly Queue<ExternalOp> externalOps = new Queue<ExternalOp>();
        private readonly List<byte> masterReceived = new List<byte>();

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

        private enum OpKind
        {
            Start,
            Write,
            Read,
            Stop,
        }

        private enum SlaveState
        {
            Address = 0,
            Receive = 1,
            Transmit = 2,
        }

        private uint data;
        private bool pending = true;
        private ulong token;
        private bool inTransfer;
        private IValueRegisterField clockDivider;
        private IValueRegisterField masterTime;
        private readonly Miscellaneous.LPC8xx_SYSCON syscon;
        private MasterState state;
        private II2CPeripheral current;
        private readonly List<byte> writeBuffer = new List<byte>();
        private IValueRegisterField interruptEnable;

        private enum MasterState
        {
            Idle = 0,
            ReceiveReady = 1,
            TransmitReady = 2,
            NackAddress = 3,
            NackData = 4,
        }

        private enum Registers
        {
            Configuration = 0x00,
            Status = 0x04,
            InterruptEnableSet = 0x08,
            InterruptEnableClear = 0x0C,
            Timeout = 0x10,
            ClockDivider = 0x14,
            InterruptStatus = 0x18,
            MasterControl = 0x20,
            MasterTime = 0x24,
            MasterData = 0x28,
            SlaveControl = 0x40,
            SlaveData = 0x44,
            SlaveAddress0 = 0x48,
            SlaveQualifier = 0x58,
            MonitorData = 0x80,
        }
    }
}

namespace Antmicro.Renode.Peripherals.SPI
{
    /// <summary>
    /// SPI of the NXP LPC8xx (UM10601 chapter 14), master function.
    /// <list type="bullet">
    /// <item>A TXDAT or TXDATCTL write exchanges one 1- to 16-bit frame (LEN + 1 bits) with the attached device
    /// at once. With CFG.LOOP the frame comes straight back.</item>
    /// <item>The received data lands in RXDAT (with the SSEL states and SOT) unless RXIGNORE.</item>
    /// <item>TXSSEL0_N low asserts the device's select. EOT (or STAT.ENDTRANSFER) deselects it after the frame,
    /// which finishes the device's transmission.</item>
    /// <item>STAT: RXRDY, TXRDY, MSTIDLE, SSA/SSD (write one to clear). INTENSET/INTENCLR/INTSTAT raise
    /// <c>IRQ</c>.</item>
    /// <item>Slave mode (CFG.MASTER = 0): an external master scripted from the monitor (<see cref="MasterTransfer"/>)
    /// clocks one byte per byte time, once the firmware has read the previous one. Each byte goes to RXDAT
    /// (RXRDY, SOT on the first) and takes the byte the firmware left in TXDAT (TXRDY low until then; none
    /// left: TXUR). SSA/SSD frame the transfer. <see cref="MasterReceived"/> keeps what the master got.</item>
    /// </list>
    /// </summary>
    public class LPC8xx_SPI : NullRegistrationPointPeripheralContainer<ISPIPeripheral>, IDoubleWordPeripheral, IKnownSize,
        IProvidesRegisterCollection<DoubleWordRegisterCollection>
    {
        public LPC8xx_SPI(IMachine machine) : base(machine)
        {
            spiMachine = machine;
            IRQ = new GPIO();
            RegistersCollection = new DoubleWordRegisterCollection(this);
            DefineRegisters();
        }

        public override void Reset()
        {
            RegistersCollection.Reset();
            receiveReady = false;
            selected = false;
            startOfTransfer = true;
            selectFlags = 0;
            slaveTransmitValid = false;
            transmitControl = 0;
            externalBytes.Clear();
            masterReceived.Clear();
            IRQ.Unset();
        }

        public uint ReadDoubleWord(long offset) => RegistersCollection.Read(offset);

        public void WriteDoubleWord(long offset, uint value) => RegistersCollection.Write(offset, value);

        public long Size => 0x4000;

        public GPIO IRQ { get; }

        public DoubleWordRegisterCollection RegistersCollection { get; }

        /// <summary>An external master clocks <paramref name="hexBytes"/> into this slave (SSEL asserted around them).</summary>
        public void MasterTransfer(string hexBytes)
        {
            foreach(var token in hexBytes.Split(new[] { ' ', ',' }, System.StringSplitOptions.RemoveEmptyEntries))
            {
                externalBytes.Enqueue(System.Convert.ToByte(token.StartsWith("0x") ? token.Substring(2) : token, 16));
            }
            externalStart = true;
            ScheduleExternal();
        }

        public string MasterReceived => string.Join(" ", masterReceived.ConvertAll(b => b.ToString("x2")));

        private void ScheduleExternal()
        {
            if(externalScheduled)
            {
                return;
            }
            externalScheduled = true;
            // one byte at 1 MHz: 8 us
            spiMachine.ScheduleAction(TimeInterval.FromMicroseconds(8), _ =>
            {
                externalScheduled = false;
                ExternalStep();
            });
        }

        private void ExternalStep()
        {
            if(!enable.Value || master.Value)
            {
                if(externalBytes.Count > 0)
                {
                    ScheduleExternal();
                }
                return;
            }
            if(externalBytes.Count == 0)
            {
                if(selected)
                {
                    selected = false;
                    selectFlags |= 0x20;   // SSD
                    this.Log(LogLevel.Info, "External master received: {0}", MasterReceived);
                    UpdateInterrupt();
                }
                return;
            }
            if(receiveReady)
            {
                // wait until the firmware has taken the previous byte
                ScheduleExternal();
                return;
            }
            if(externalStart)
            {
                selected = true;
                selectFlags |= 0x10;   // SSA
                startOfTransfer = true;
                externalStart = false;
            }
            var incoming = externalBytes.Dequeue();
            if(slaveTransmitValid)
            {
                masterReceived.Add((byte)slaveTransmit);
                slaveTransmitValid = false;
            }
            else
            {
                masterReceived.Add(0);
                selectFlags |= 0x8;   // TXUR
            }
            receiveData = incoming | 0xE0000u | (startOfTransfer ? 1u << 20 : 0);
            startOfTransfer = false;
            receiveReady = true;
            UpdateInterrupt();
            ScheduleExternal();
        }

        private bool TransmitReady => master.Value ? enable.Value : !slaveTransmitValid;

        private uint Status => (receiveReady ? 1u : 0) | (TransmitReady ? 2u : 0) | selectFlags | (selected ? 0 : 0x100u);

        private void UpdateInterrupt()
        {
            IRQ.Set((Status & (uint)interruptEnable.Value) != 0);
        }

        private void WriteTransmit(uint control, uint frame)
        {
            if(!master.Value)
            {
                // slave: the data waits for the master's next byte
                slaveTransmit = frame;
                slaveTransmitValid = true;
                UpdateInterrupt();
                return;
            }
            Transfer(control, frame);
        }

        private void Transfer(uint control, uint frame)
        {
            if(!enable.Value || !master.Value)
            {
                this.Log(LogLevel.Warning, "Frame 0x{0:X} written while not an enabled master", frame);
                return;
            }
            var assert = (control & 0xF) != 0xF;   // any TXSSELn_N low
            if(assert && !selected)
            {
                selected = true;
                selectFlags |= 0x10;   // SSA
                startOfTransfer = true;
            }
            var bits = (int)((control >> 8) & 0xF) + 1;
            uint received;
            if(loopback.Value)
            {
                received = frame;
            }
            else if(RegisteredPeripheral != null)
            {
                // frames of more than 8 bits go out as two bytes, most significant first
                received = 0;
                for(var shift = bits > 8 ? 8 : 0; shift >= 0; shift -= 8)
                {
                    var outgoing = (byte)(frame >> shift);
                    received = (received << 8) | RegisteredPeripheral.Transmit(lsbFirst.Value ? Reverse(outgoing) : outgoing);
                }
            }
            else
            {
                received = 0xFFFF;
            }
            received &= (1u << bits) - 1;
            if((control & 0x40) == 0)   // RXIGNORE
            {
                receiveData = received | ((control & 0xF) << 16) | (startOfTransfer ? 1u << 20 : 0);
                receiveReady = true;
            }
            startOfTransfer = false;
            if((control & 0x10) != 0)   // EOT
            {
                EndTransfer();
            }
            UpdateInterrupt();
        }

        private void EndTransfer()
        {
            if(selected)
            {
                selected = false;
                selectFlags |= 0x20;   // SSD
                RegisteredPeripheral?.FinishTransmission();
            }
        }

        private static byte Reverse(byte value)
        {
            byte result = 0;
            for(var i = 0; i < 8; i++)
            {
                if((value & (1 << i)) != 0)
                {
                    result |= (byte)(0x80 >> i);
                }
            }
            return result;
        }

        private void DefineRegisters()
        {
            RegistersCollection.DefineRegister((long)Registers.Configuration)
                .WithFlag(0, out enable, name: "ENABLE")
                .WithReservedBits(1, 1)
                .WithFlag(2, out master, name: "MASTER")
                .WithFlag(3, out lsbFirst, name: "LSBF")
                .WithFlag(4, name: "CPHA")
                .WithFlag(5, name: "CPOL")
                .WithReservedBits(6, 1)
                .WithFlag(7, out loopback, name: "LOOP")
                .WithValueField(8, 4, name: "SPOL")
                .WithReservedBits(12, 20)
                .WithWriteCallback((_, __) => UpdateInterrupt());
            RegistersCollection.DefineRegister((long)Registers.Delay)
                .WithValueField(0, 32, name: "DLY");
            RegistersCollection.DefineRegister((long)Registers.Status)
                .WithValueField(0, 32, valueProviderCallback: _ => Status, writeCallback: (_, val) =>
                {
                    selectFlags &= ~((uint)val & 0x3C);
                    if((val & 0x80) != 0)
                    {
                        EndTransfer();
                    }
                    UpdateInterrupt();
                }, name: "STAT");
            RegistersCollection.DefineRegister((long)Registers.InterruptEnableSet)
                .WithValueField(0, 32, out interruptEnable, writeCallback: (previous, val) =>
                {
                    interruptEnable.Value = previous | val;
                    UpdateInterrupt();
                }, name: "INTENSET");
            RegistersCollection.DefineRegister((long)Registers.InterruptEnableClear)
                .WithValueField(0, 32, FieldMode.Write, writeCallback: (_, val) =>
                {
                    interruptEnable.Value &= ~val;
                    UpdateInterrupt();
                }, name: "INTENCLR");
            RegistersCollection.DefineRegister((long)Registers.ReceiveData)
                .WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ =>
                {
                    receiveReady = false;
                    UpdateInterrupt();
                    return receiveData;
                }, name: "RXDAT");
            RegistersCollection.DefineRegister((long)Registers.TransmitDataControl)
                .WithValueField(0, 32, writeCallback: (_, val) =>
                {
                    // TXDATCTL: data in 15:0, the control bits (SSEL, EOT, EOF, RXIGNORE, LEN) in 31:16
                    transmitControl = (uint)val >> 16;
                    WriteTransmit(transmitControl, (uint)val & 0xFFFF);
                }, valueProviderCallback: _ => transmitControl << 16, name: "TXDATCTL");
            RegistersCollection.DefineRegister((long)Registers.TransmitData)
                .WithValueField(0, 16, writeCallback: (_, val) => WriteTransmit(transmitControl, (uint)val), valueProviderCallback: _ => 0, name: "DATA")
                .WithReservedBits(16, 16);
            RegistersCollection.DefineRegister((long)Registers.TransmitControl)
                .WithValueField(0, 32, valueProviderCallback: _ => transmitControl << 16, writeCallback: (_, val) => transmitControl = (uint)val >> 16, name: "TXCTL");
            RegistersCollection.DefineRegister((long)Registers.Divider)
                .WithValueField(0, 16, name: "DIVVAL")
                .WithReservedBits(16, 16);
            RegistersCollection.DefineRegister((long)Registers.InterruptStatus)
                .WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => Status & (uint)interruptEnable.Value, name: "INTSTAT");
        }

        private readonly IMachine spiMachine;
        private bool slaveTransmitValid;
        private uint slaveTransmit;
        private bool externalStart;
        private bool externalScheduled;
        private readonly Queue<byte> externalBytes = new Queue<byte>();
        private readonly List<byte> masterReceived = new List<byte>();

        private bool receiveReady;
        private bool selected;
        private bool startOfTransfer = true;
        private uint selectFlags;
        private uint receiveData;
        private uint transmitControl;   // TXCTL resets to 0 (LEN 0: drivers OR their frame length in)

        private IFlagRegisterField enable;
        private IFlagRegisterField master;
        private IFlagRegisterField lsbFirst;
        private IFlagRegisterField loopback;
        private IValueRegisterField interruptEnable;

        private enum Registers
        {
            Configuration = 0x00,
            Delay = 0x04,
            Status = 0x08,
            InterruptEnableSet = 0x0C,
            InterruptEnableClear = 0x10,
            ReceiveData = 0x14,
            TransmitDataControl = 0x18,
            TransmitData = 0x1C,
            TransmitControl = 0x20,
            Divider = 0x24,
            InterruptStatus = 0x28,
        }
    }
}
