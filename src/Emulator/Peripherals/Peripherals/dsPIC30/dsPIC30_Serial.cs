//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>
    /// dsPIC30F SPI: SPIxSTAT, SPIxCON, SPIxBUF (SPI1 at 0x0220, SPI2 at 0x0226).
    ///
    /// Master (MSTEN): a write to SPIxBUF goes to the transmit buffer (SPITBF) and into the shift
    /// register when it is free; the transfer takes 8 or 16 (MODE16) clocks at Fsck = Fcy /
    /// (primary PPRE 64/16/4/1 x secondary SPRE 8..1), then the byte(s) are exchanged with the
    /// attached ISPIPeripheral (MODE16: high byte first), SPIRBF or SPIROV is set and the interrupt
    /// raised. Slave: the module is an ISPIPeripheral itself (<see cref="Transmit"/>), answering with
    /// the word written to SPIxBUF; with SSEN, GPIO input 0 (SSx) must be low. Disabling the module
    /// or SPISIDL in Idle ends transfers. <c>instantTransfer</c> skips the transfer time.
    /// </summary>
    public class dsPIC30_SPI : NullRegistrationPointPeripheralContainer<ISPIPeripheral>, IWordPeripheral, IBytePeripheral, IKnownSize,
        ISPIPeripheral, IGPIOReceiver
    {
        public dsPIC30_SPI(IMachine machine, IdsPIC_System system = null, ulong frequency = 30000000, bool instantTransfer = false,
            int bufferOffset = 4) : base(machine)
        {
            this.bufferOffset = bufferOffset;
            ErrIRQ = new GPIO();
            this.system = system;
            this.frequency = frequency;
            this.instantTransfer = instantTransfer;
            IRQ = new GPIO();
            shifter = new LimitTimer(machine.ClockSource, 1000000000, this, "spi", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            shifter.LimitReached += TransferDone;
            Reset();
        }

        public GPIO IRQ { get; }
        public long Size => bufferOffset + 2;
        /// <summary>SPI error interrupt (overflow; dsPIC33F SPIxE).</summary>
        public GPIO ErrIRQ { get; }

        /// <summary>Master clock in Hz.</summary>
        public double ClockFrequency
        {
            get
            {
                var primary = new[] { 64, 16, 4, 1 }[con & 3];
                var secondary = 8 - ((con >> 2) & 7);
                return (double)Fcy / (primary * secondary);
            }
        }

        public override void Reset()
        {
            stat = con = 0;
            rx = 0;
            rbf = false;
            txPending = false;
            shifting = false;
            shifter.Enabled = false;
            slaveSelect = false;
            slaveBytes = 0;
        }

        public IdsPIC_System Pmd { get; set; }
        public int PmdBit { get; set; } = -1;
        private bool Disabled => Pmd != null && PmdBit >= 0 && Pmd.ModuleDisabled(PmdBit);

        public ushort ReadWord(long offset) => Disabled ? (ushort)0 : Read(offset & ~1L);
        public void WriteWord(long offset, ushort value) { if(!Disabled) { Write(offset & ~1L, value, 0xFFFF); } }
        public byte ReadByte(long offset) => Disabled ? (byte)0 : (byte)(Read(offset & ~1L) >> (int)(8 * (offset & 1)));
        public void WriteByte(long offset, byte value)
        {
            if(Disabled)
            {
                return;
            }
            var shift = (int)(8 * (offset & 1));
            Write(offset & ~1L, (ushort)(value << shift), (ushort)(0xFF << shift));
        }

        // ---- slave side: another SPI master clocks this module ----
        public byte Transmit(byte data)
        {
            if(!Enabled || Master || ((con & 0x80) != 0 && slaveSelect))
            {
                return 0xFF;
            }
            var wide = (con & 0x400) != 0;
            byte reply;
            if(wide)
            {
                reply = slaveBytes == 0 ? (byte)(txWord >> 8) : (byte)txWord;
                slaveRx = (ushort)((slaveRx << 8) | data);
            }
            else
            {
                reply = (byte)txWord;
                slaveRx = data;
            }
            slaveBytes++;
            if(!wide || slaveBytes == 2)
            {
                slaveBytes = 0;
                Received(slaveRx);
                txPending = false;
            }
            return reply;
        }

        public void FinishTransmission()
        {
            slaveBytes = 0;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                slaveSelect = value;    // SSx high = deselected
                if(value)
                {
                    slaveBytes = 0;
                }
            }
        }

        private bool Enabled => (stat & 0x8000) != 0;
        private bool Master => (con & 0x20) != 0;
        private ulong Fcy => system?.CpuFrequency ?? frequency;

        private ushort Read(long offset)
        {
            switch(offset)
            {
            case 0: return (ushort)(stat | (rbf ? 1 : 0) | (txPending ? 2 : 0));
            case 2: return con;
            case 4 when bufferOffset != 4: return con2;
            default:
                if(offset == bufferOffset) { rbf = false; return rx; }
                return 0;
            }
        }

        private void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0:
            {
                var was = stat;
                // SPIROV is cleared by software
                stat = (ushort)(((stat & ~mask) | (value & mask)) & 0xA040);
                if((was & 0x8000) != 0 && !Enabled)
                {
                    shifter.Enabled = false;
                    shifting = txPending = false;
                    RegisteredPeripheral?.FinishTransmission();
                }
                break;
            }
            case 2: con = (ushort)(((con & ~mask) | (value & mask)) & 0x6FFF); break;
            case 4 when bufferOffset != 4: con2 = (ushort)(((con2 & ~mask) | (value & mask)) & 0xE003); break;
            case long o when o == bufferOffset:
                if(!Enabled)
                {
                    break;
                }
                txWord = (ushort)(value & mask);
                txPending = true;
                if(Master && !shifting)
                {
                    StartTransfer();
                }
                break;
            }
        }

        private void StartTransfer()
        {
            if(!txPending)
            {
                return;
            }
            shiftWord = txWord;
            txPending = false;
            shifting = true;
            if(instantTransfer)
            {
                TransferDone();
                return;
            }
            var bits = (con & 0x400) != 0 ? 16 : 8;
            shifter.Enabled = false;
            shifter.Limit = (ulong)Math.Max(1, Math.Round(bits * 1e9 / ClockFrequency));
            shifter.Value = 0;
            shifter.Enabled = true;
        }

        private void TransferDone()
        {
            var device = RegisteredPeripheral;
            ushort received;
            if((con & 0x400) != 0)
            {
                var hi = device?.Transmit((byte)(shiftWord >> 8)) ?? 0xFF;
                var lo = device?.Transmit((byte)shiftWord) ?? 0xFF;
                received = (ushort)(hi << 8 | lo);
            }
            else
            {
                received = device?.Transmit((byte)shiftWord) ?? 0xFF;
            }
            shifting = false;
            Received(received);
            StartTransfer();
        }

        private void Received(ushort value)
        {
            if(rbf)
            {
                stat |= 0x40;     // SPIROV: the new word is lost
                ErrIRQ.Blink();
            }
            else
            {
                rx = value;
                rbf = true;
            }
            IRQ.Blink();
        }

        private ushort stat, con, con2, rx, txWord, shiftWord, slaveRx;
        private readonly int bufferOffset;
        private bool rbf, txPending, shifting, slaveSelect;
        private int slaveBytes;
        private readonly LimitTimer shifter;
        private readonly IdsPIC_System system;
        private readonly ulong frequency;
        private readonly bool instantTransfer;
    }

    /// <summary>
    /// dsPIC30F I2C master at 0x0200: I2CRCV, I2CTRN, I2CBRG, I2CCON, I2CSTAT, I2CADD.
    /// Devices register at their 7-bit address (10-bit addresses are not decoded).
    /// Every bus action takes its time at Fscl = Fcy / (I2CBRG + 1 + Fcy / 1.111 MHz): start, repeated
    /// start, stop and acknowledge one bit time, a byte (with its ACK) nine. SEN/RSEN/PEN/RCEN/ACKEN
    /// stay set and TBF/TRSTAT stay set until the action ends, then MasterIRQ is raised. A missing
    /// device NACKs (ACKSTAT). Written bytes reach the device on the next repeated start or stop.
    /// Starting an action while another runs sets IWCOL. Slave mode is not modelled.
    /// </summary>
    public class dsPIC30_I2C : SimpleContainer<II2CPeripheral>, IWordPeripheral, IBytePeripheral, IKnownSize
    {
        public dsPIC30_I2C(IMachine machine, IdsPIC_System system = null, ulong frequency = 30000000, bool instantBus = false,
            bool family33f = false) : base(machine)
        {
            this.family33f = family33f;
            this.system = system;
            this.frequency = frequency;
            this.instantBus = instantBus;
            MasterIRQ = new GPIO();
            SlaveIRQ = new GPIO();
            bus = new LimitTimer(machine.ClockSource, 1000000000, this, "i2c", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            bus.LimitReached += () => { var a = pendingAction; pendingAction = null; a?.Invoke(); };
            Reset();
        }

        public GPIO MasterIRQ { get; }
        public GPIO SlaveIRQ { get; }
        public long Size => family33f ? 0x0E : 0x0C;

        /// <summary>SCL frequency in Hz.</summary>
        public double ClockFrequency => Fcy / (brg + 1.0 + Fcy / (family33f ? 10000000.0 : 1111111.0));   // dsPIC33F: I2CBRG = Fcy/Fscl - Fcy/10 MHz - 1

        public override void Reset()
        {
            rcv = trn = brg = 0;
            con = 0x1000;
            stat = 0;
            add = 0;
            device = null;
            state = State.Idle;
            pending.Clear();
            bus.Enabled = false;
            pendingAction = null;
        }

        public IdsPIC_System Pmd { get; set; }
        public int PmdBit { get; set; } = -1;
        private bool Disabled => Pmd != null && PmdBit >= 0 && Pmd.ModuleDisabled(PmdBit);

        public ushort ReadWord(long offset) => Disabled ? (ushort)0 : Read(offset & ~1L);
        public void WriteWord(long offset, ushort value) { if(!Disabled) { Write(offset & ~1L, value, 0xFFFF); } }
        public byte ReadByte(long offset) => Disabled ? (byte)0 : (byte)(Read(offset & ~1L) >> (int)(8 * (offset & 1)));
        public void WriteByte(long offset, byte value)
        {
            if(Disabled)
            {
                return;
            }
            var shift = (int)(8 * (offset & 1));
            Write(offset & ~1L, (ushort)(value << shift), (ushort)(0xFF << shift));
        }

        private ulong Fcy => system?.CpuFrequency ?? frequency;
        private bool Busy => pendingAction != null;

        private ushort Read(long offset)
        {
            switch(offset)
            {
            case 0x0: stat &= unchecked((ushort)~0x0002); return rcv;
            case 0x2: return trn;
            case 0x4: return brg;
            case 0x6: return con;
            case 0x8: return stat;
            case 0xA: return add;
            case 0xC: return msk;
            default: return 0;
            }
        }

        private void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0x2:
                if(Busy)
                {
                    stat |= 0x0080;         // IWCOL
                    break;
                }
                trn = (ushort)((value & mask) & 0xFF);
                stat |= 0x4001;             // TRSTAT, TBF
                After(9, () => Transmit((byte)trn));
                break;
            case 0x4: brg = (ushort)(((brg & ~mask) | (value & mask)) & 0x1FF); break;
            case 0x6:
            {
                var old = con;
                con = (ushort)((con & ~mask) | (value & mask));
                var started = (ushort)(con & ~old & 0x001F);
                if((con & 0x8000) == 0)
                {
                    bus.Enabled = false;
                    pendingAction = null;
                    con &= 0xFFE0;
                    break;
                }
                if(started != 0)
                {
                    if(Busy)
                    {
                        stat |= 0x0080;
                        con = (ushort)(con & ~started);
                        break;
                    }
                    Control(started);
                }
                break;
            }
            case 0x8:
                stat &= (ushort)~(~value & mask & 0x04C0);     // IWCOL, I2COV, BCL cleared by software
                break;
            case 0xA: add = (ushort)(((add & ~mask) | (value & mask)) & 0x3FF); break;
            case 0xC: msk = (ushort)(((msk & ~mask) | (value & mask)) & 0x3FF); break;
            }
        }

        private void Control(ushort started)
        {
            if((started & 0x0001) != 0)          // SEN
            {
                After(1, () =>
                {
                    con &= unchecked((ushort)~0x0001);
                    Flush();
                    state = State.Address;
                    stat = (ushort)((stat | 0x0008) & ~0x0010);
                    MasterIRQ.Blink();
                });
            }
            else if((started & 0x0002) != 0)     // RSEN
            {
                After(1, () =>
                {
                    con &= unchecked((ushort)~0x0002);
                    Flush();
                    state = State.Address;
                    stat |= 0x0008;
                    MasterIRQ.Blink();
                });
            }
            else if((started & 0x0004) != 0)     // PEN
            {
                After(1, () =>
                {
                    con &= unchecked((ushort)~0x0004);
                    Flush();
                    device?.FinishTransmission();
                    device = null;
                    state = State.Idle;
                    stat = (ushort)((stat | 0x0010) & ~0x0008);
                    MasterIRQ.Blink();
                });
            }
            else if((started & 0x0008) != 0)     // RCEN
            {
                After(8, () =>
                {
                    con &= unchecked((ushort)~0x0008);
                    if(state == State.Reading && device != null)
                    {
                        var data = device.Read(1);
                        rcv = data.Length > 0 ? data[0] : (ushort)0xFF;
                    }
                    else
                    {
                        rcv = 0xFF;
                    }
                    if((stat & 0x0002) != 0)
                    {
                        stat |= 0x0040;          // I2COV
                    }
                    stat |= 0x0002;              // RBF
                    MasterIRQ.Blink();
                });
            }
            else if((started & 0x0010) != 0)     // ACKEN
            {
                After(1, () =>
                {
                    con &= unchecked((ushort)~0x0010);
                    MasterIRQ.Blink();
                });
            }
        }

        private void After(int bits, Action action)
        {
            pendingAction = action;
            if(instantBus)
            {
                pendingAction = null;
                action();
                return;
            }
            bus.Enabled = false;
            bus.Limit = (ulong)Math.Max(1, Math.Round(bits * 1e9 / ClockFrequency));
            bus.Value = 0;
            bus.Enabled = true;
        }

        private void Transmit(byte data)
        {
            switch(state)
            {
            case State.Address:
                var address = data >> 1;
                device = TryGetByAddress(address, out var d) ? d : null;
                state = device == null ? State.Idle : ((data & 1) != 0 ? State.Reading : State.Writing);
                SetAck(device != null);
                if(device == null)
                {
                    this.Log(LogLevel.Debug, "No I2C device at 0x{0:X2}", address);
                }
                break;
            case State.Writing:
                pending.Add(data);
                SetAck(true);
                break;
            default:
                SetAck(false);
                break;
            }
            stat &= unchecked((ushort)~0x4001);
            MasterIRQ.Blink();
        }

        private void SetAck(bool ack)
        {
            if(ack)
            {
                stat &= unchecked((ushort)~0x8000);
            }
            else
            {
                stat |= 0x8000;
            }
        }

        private void Flush()
        {
            if(pending.Count > 0 && device != null)
            {
                device.Write(pending.ToArray());
            }
            pending.Clear();
        }

        private ushort rcv, trn, brg, con, stat, add, msk;
        private readonly bool family33f;
        private II2CPeripheral device;
        private State state;
        private Action pendingAction;
        private readonly List<byte> pending = new List<byte>();
        private readonly LimitTimer bus;
        private readonly IdsPIC_System system;
        private readonly ulong frequency;
        private readonly bool instantBus;

        private enum State { Idle, Address, Writing, Reading }
    }
}
