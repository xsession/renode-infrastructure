//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.UART
{
    // WCH CH58x (CH582/CH583) and CH57x UART0-3 (0x40003000 + 0x400 n), byte registers from CH583SFR.h: 0x0 MCR (INT_OE b3:
    // the interrupt reaches the PFIC only with it), 0x1 IER (RECV_RDY b0, THR_EMPTY b1, LINE_STAT b2, TXD_EN b6 - the TXD
    // pin works only with it, RESET b7 auto-clear), 0x2 FCR (FIFO_EN b0, RX/TX FIFO clear b1/b2, trigger b7:6 = 1/2/4/7
    // bytes), 0x3 LCR, 0x4 IIR (b3:0: 0x1 none, 0x6 line status, 0x4 receive data, 0xC receive timeout, 0x2 THR empty;
    // FIFO_ID b7:6), 0x5 LSR (DATA_RDY b0, OVER_ERR b1, TX_FIFO_EMP b5, TX_ALL_EMP b6), 0x6 MSR, 0x8 RBR/THR, 0xA RFC,
    // 0xB TFC, 0xC/0xD DL, 0xE DIV (pre-divider), 0xF ADR. Baud = Fsys * 2 / DIV / 16 / DL (CH58x_uart.c UART1_BaudRateCfg).
    // A byte written to THR goes out at once (TFC reads 0, both empty bits set). Received bytes: an 8-byte FIFO (more are
    // kept and reported as overrun-free here); "receive data" is raised when RFC reaches the trigger level, "receive timeout"
    // as soon as fewer bytes wait (the 4-character idle time is not modelled). THR empty is raised when IER.THR_EMPTY is set
    // or after a byte went out and cleared by reading IIR or writing THR, as on a 16550.
    // Not modelled: modem lines (UART0 only), RS485, errors, the general purpose LCR bit's DLAB-less divisor access.
    public class CH58x_UART : UARTBase, IBytePeripheral, IWordPeripheral, IDoubleWordPeripheral, IKnownSize
    {
        public CH58x_UART(IMachine machine, ulong frequency = 6400000) : base(machine)
        {
            this.frequency = frequency;
            IRQ = new GPIO();
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            mcr = ier = fcr = msr = adr = 0;
            lcr = 0;
            dl = 0;
            div = 0;
            threPending = false;
            IRQ.Unset();
        }

        public long Size => 0x400;
        public GPIO IRQ { get; }

        public override Bits StopBits => (lcr & 0x04) != 0 ? Bits.Two : Bits.One;
        public override Parity ParityBit => (lcr & 0x08) == 0 ? Parity.None : new[] { Parity.Odd, Parity.Even, Parity.Forced1, Parity.Forced0 }[(lcr >> 4) & 3];
        public override uint BaudRate => dl == 0 || div == 0 ? 0 : (uint)(frequency * 2 / ((ulong)(div & 0x7F) == 0 ? 128UL : (ulong)(div & 0x7F)) / 16 / dl);

        public byte ReadByte(long offset)
        {
            switch(offset)
            {
            case 0x0: return mcr;
            case 0x1: return ier;
            case 0x2: return fcr;
            case 0x3: return lcr;
            case 0x4:
                var id = Identification();
                if(id == 0x2)
                {
                    threPending = false;
                    Update();
                }
                return (byte)(id | ((fcr & 1) != 0 ? 0xC0 : 0));
            case 0x5: return (byte)((Count > 0 ? 0x01 : 0) | 0x60);
            case 0x6: return msr;
            case 0x8:
                if(!TryGetCharacter(out var c))
                {
                    c = 0;
                }
                Update();
                return c;
            case 0xA: return (byte)(Count > 8 ? 8 : Count);
            case 0xB: return 0;
            case 0xC: return (byte)dl;
            case 0xD: return (byte)(dl >> 8);
            case 0xE: return div;
            case 0xF: return adr;
            default:
                this.Log(LogLevel.Warning, "Read from unhandled offset 0x{0:X}", offset);
                return 0;
            }
        }

        public void WriteByte(long offset, byte value)
        {
            switch(offset)
            {
            case 0x0: mcr = value; break;
            case 0x1:
                if((value & 0x80) != 0)
                {
                    Reset();
                    return;
                }
                if((value & 0x02) != 0 && (ier & 0x02) == 0)
                {
                    threPending = true;
                }
                ier = value;
                break;
            case 0x2:
                if((value & 0x02) != 0)
                {
                    ClearBuffer();
                }
                fcr = (byte)(value & 0xC1);
                break;
            case 0x3: lcr = value; break;
            case 0x6: msr = value; break;
            case 0x8:
                if((ier & 0x40) != 0)
                {
                    TransmitCharacter(value);
                }
                else
                {
                    this.Log(LogLevel.Warning, "Byte 0x{0:X} written while IER.TXD_EN is 0: not sent", value);
                }
                threPending = (ier & 0x02) != 0;
                break;
            case 0xC: dl = (ushort)((dl & 0xFF00) | value); break;
            case 0xD: dl = (ushort)((dl & 0x00FF) | (value << 8)); break;
            case 0xE: div = (byte)(value & 0x7F); break;
            case 0xF: adr = value; break;
            case 0x4: case 0x5: case 0xA: case 0xB: return;
            default:
                this.Log(LogLevel.Warning, "Write 0x{0:X} to unhandled offset 0x{1:X}", value, offset);
                return;
            }
            Update();
        }

        public ushort ReadWord(long offset) => (ushort)(ReadByte(offset) | (ReadByte(offset + 1) << 8));
        public void WriteWord(long offset, ushort value) { WriteByte(offset, (byte)value); WriteByte(offset + 1, (byte)(value >> 8)); }
        public uint ReadDoubleWord(long offset) => (uint)(ReadWord(offset) | (ReadWord(offset + 2) << 16));
        public void WriteDoubleWord(long offset, uint value) { WriteWord(offset, (ushort)value); WriteWord(offset + 2, (ushort)(value >> 16)); }

        protected override void CharWritten() => Update();
        protected override void QueueEmptied() => Update();

        private int Trigger => new[] { 1, 2, 4, 7 }[(fcr >> 6) & 3];

        private byte Identification()
        {
            if((ier & 0x01) != 0 && Count > 0)
            {
                return (byte)((fcr & 1) == 0 || Count >= Trigger ? 0x4 : 0xC);
            }
            if((ier & 0x02) != 0 && threPending)
            {
                return 0x2;
            }
            return 0x1;
        }

        private void Update()
        {
            IRQ.Set((mcr & 0x08) != 0 && Identification() != 0x1);
        }

        private readonly ulong frequency;
        private byte mcr, ier, fcr, lcr, msr, div, adr;
        private ushort dl;
        private bool threPending;
    }
}
