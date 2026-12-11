//
// Copyright (c) 2010-2026 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.UART
{
    // MPC5200/MPC5200B Programmable Serial Controller in UART mode (MBAR + 0x2000, 0x2200, ...).
    // Covers what U-Boot's serial_mpc5xxx and Linux's mpc52xx_uart use: mode registers,
    // status/clock select, command, the 8-bit buffer, interrupt status/mask, divider, the
    // output port bits and the FIFO counters. Codec, AC97 and IrDA modes are not modelled; their
    // registers are stored so drivers can read back what they wrote.
    public sealed class MPC5200_PSC : UARTBase, IDoubleWordPeripheral, IWordPeripheral, IBytePeripheral, IKnownSize
    {
        public MPC5200_PSC(IMachine machine, ulong ipbFrequency = 133333333) : base(machine)
        {
            IpbFrequency = ipbFrequency;
            IRQ = new GPIO();
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            mr1 = mr2 = 0;
            modePointerAtMr2 = false;
            clockSelect = 0;
            rxEnabled = txEnabled = false;
            interruptMask = 0;
            ctur = ctlr = 0;
            outputPort = 0;
            storage = new uint[0x100 / 4];
            UpdateInterrupt();
        }

        public uint ReadDoubleWord(long offset)
        {
            return ReadRegister(offset & ~3, 0xFFFFFFFF);
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            WriteRegister(offset & ~3, value, 0xFFFFFFFF);
        }

        public ushort ReadWord(long offset)
        {
            var shift = (2 - (int)(offset & 2)) * 8;
            return (ushort)(ReadRegister(offset & ~3, 0xFFFFu << shift) >> shift);
        }

        public void WriteWord(long offset, ushort value)
        {
            var shift = (2 - (int)(offset & 2)) * 8;
            WriteRegister(offset & ~3, (uint)value << shift, 0xFFFFu << shift);
        }

        public byte ReadByte(long offset)
        {
            var shift = (3 - (int)(offset & 3)) * 8;
            return (byte)(ReadRegister(offset & ~3, 0xFFu << shift) >> shift);
        }

        public void WriteByte(long offset, byte value)
        {
            var shift = (3 - (int)(offset & 3)) * 8;
            WriteRegister(offset & ~3, (uint)value << shift, 0xFFu << shift);
        }

        public long Size => 0x100;

        public GPIO IRQ { get; }

        // IPB bus clock that feeds the baud-rate divider
        public ulong IpbFrequency { get; set; }

        public override Bits StopBits => (mr2 & 0x0F) >= 0x0F ? Bits.Two : Bits.One;

        public override Parity ParityBit
        {
            get
            {
                switch((mr1 >> 2) & 7)
                {
                case 0: return Parity.Even;
                case 1: return Parity.Odd;
                case 2: return Parity.Forced0;
                case 3: return Parity.Forced1;
                default: return Parity.None;
                }
            }
        }

        public override uint BaudRate
        {
            get
            {
                var divisor = (ctur << 8) | ctlr;
                if(divisor == 0)
                {
                    return 0;
                }
                // MPC5200B: clock select 0xFF00 selects the /4 prescaler, otherwise /32
                var prescaler = (clockSelect & 0xFF00) == 0xFF00 ? 4u : 32u;
                return (uint)(IpbFrequency / (prescaler * divisor));
            }
        }

        protected override void CharWritten()
        {
            UpdateInterrupt();
        }

        protected override void QueueEmptied()
        {
            UpdateInterrupt();
        }

        private uint ReadRegister(long offset, uint mask)
        {
            switch((Registers)offset)
            {
            case Registers.Mode:
            {
                var value = modePointerAtMr2 ? mr2 : mr1;
                if((mask & 0xFF000000) != 0)
                {
                    modePointerAtMr2 = true;
                }
                return value << 24;
            }
            case Registers.StatusClockSelect:
                return (uint)Status() << 16;
            case Registers.Command:
                return 0;
            case Registers.Buffer:
                return ReadBuffer(mask);
            case Registers.InputPortChangeAuxControl:
                return 0;
            case Registers.InterruptStatusMask:
                return (uint)InterruptStatus() << 16;
            case Registers.CounterTimerUpper:
                return ctur << 24;
            case Registers.CounterTimerLower:
                return ctlr << 24;
            case Registers.InputPort:
                // CTS asserted (active low inputs read as 0), DCD inactive
                return 0;
            case Registers.RxFifoNumber:
                return (uint)Count << 16;
            case Registers.TxFifoNumber:
                return 0;
            case Registers.RxFifoStatus:
                return (Count == 0 ? 0x0001u : 0u) << 16;
            case Registers.TxFifoStatus:
                return 0x0001u << 16;
            default:
                return storage[offset / 4];
            }
        }

        private void WriteRegister(long offset, uint value, uint mask)
        {
            switch((Registers)offset)
            {
            case Registers.Mode:
                if((mask & 0xFF000000) != 0)
                {
                    if(modePointerAtMr2)
                    {
                        mr2 = value >> 24;
                    }
                    else
                    {
                        mr1 = value >> 24;
                        modePointerAtMr2 = true;
                    }
                }
                break;
            case Registers.StatusClockSelect:
                if((mask & 0xFFFF0000) != 0)
                {
                    clockSelect = value >> 16;
                }
                break;
            case Registers.Command:
                if((mask & 0xFF000000) != 0)
                {
                    Command(value >> 24);
                }
                break;
            case Registers.Buffer:
                WriteBuffer(value, mask);
                break;
            case Registers.InterruptStatusMask:
                if((mask & 0xFFFF0000) != 0)
                {
                    interruptMask = (ushort)(value >> 16);
                    UpdateInterrupt();
                }
                break;
            case Registers.CounterTimerUpper:
                ctur = (value >> 24) & 0xFF;
                break;
            case Registers.CounterTimerLower:
                ctlr = (value >> 24) & 0xFF;
                break;
            case Registers.OutputPortSet:
                outputPort |= value >> 24;
                break;
            case Registers.OutputPortReset:
                outputPort &= ~(value >> 24);
                break;
            default:
                storage[offset / 4] = (storage[offset / 4] & ~mask) | (value & mask);
                break;
            }
        }

        private uint ReadBuffer(uint mask)
        {
            // each byte lane read takes one character from the receiver
            var result = 0u;
            for(var shift = 24; shift >= 0; shift -= 8)
            {
                if((mask & (0xFFu << shift)) != 0 && TryGetCharacter(out var character))
                {
                    result |= (uint)character << shift;
                }
            }
            UpdateInterrupt();
            return result;
        }

        private void WriteBuffer(uint value, uint mask)
        {
            for(var shift = 24; shift >= 0; shift -= 8)
            {
                if((mask & (0xFFu << shift)) != 0)
                {
                    if(!txEnabled)
                    {
                        this.Log(LogLevel.Debug, "Character written while the transmitter is disabled");
                    }
                    TransmitCharacter((byte)(value >> shift));
                }
            }
            UpdateInterrupt();
        }

        private void Command(uint command)
        {
            switch(command & 0x3)
            {
            case 1: rxEnabled = true; break;
            case 2: rxEnabled = false; break;
            }
            switch((command >> 2) & 0x3)
            {
            case 1: txEnabled = true; break;
            case 2: txEnabled = false; break;
            }
            switch((command >> 4) & 0x7)
            {
            case 1: // reset mode register pointer
                modePointerAtMr2 = false;
                break;
            case 2: // reset receiver
                rxEnabled = false;
                ClearBuffer();
                break;
            case 3: // reset transmitter
                txEnabled = false;
                break;
            }
            UpdateInterrupt();
        }

        private ushort Status()
        {
            var status = 0;
            if(Count > 0)
            {
                status |= 0x0100; // RxRDY
            }
            // the emulated transmitter is always ready and empty
            status |= 0x0400 | 0x0800; // TxRDY, TxEMP
            return (ushort)status;
        }

        private ushort InterruptStatus()
        {
            var status = 0;
            status |= 0x0100; // TxRDY
            status |= 0x0800; // TxEMP
            if(Count > 0 && rxEnabled)
            {
                status |= 0x0200; // RxRDY
            }
            return (ushort)status;
        }

        private void UpdateInterrupt()
        {
            IRQ.Set((InterruptStatus() & interruptMask) != 0);
        }

        private uint mr1, mr2;
        private bool modePointerAtMr2;
        private uint clockSelect;
        private bool rxEnabled, txEnabled;
        private ushort interruptMask;
        private uint ctur, ctlr;
        private uint outputPort;
        private uint[] storage = new uint[0x100 / 4];

        private enum Registers
        {
            Mode = 0x00,
            StatusClockSelect = 0x04,
            Command = 0x08,
            Buffer = 0x0C,
            InputPortChangeAuxControl = 0x10,
            InterruptStatusMask = 0x14,
            CounterTimerUpper = 0x18,
            CounterTimerLower = 0x1C,
            InputPort = 0x34,
            OutputPortSet = 0x38,
            OutputPortReset = 0x3C,
            RxFifoNumber = 0x58,
            TxFifoNumber = 0x5C,
            RxFifoStatus = 0x64,
            TxFifoStatus = 0x84,
        }
    }
}
