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
    // HDSC/XHSC HC32F460 USART1-4 (0x4001D000, 0x4001D400, 0x40021000, 0x40021400), register map from hc32f460.h
    // (M4_USART_TypeDef and its bit-field structs): 0x00 SR (PE b0, FE b1, ORE b3, RXNE b5, TC b6, TXE b7, RTOF b8, MPB b16;
    // read only), 0x04 DR (TDR b8:0 written to send, MPID b9, RDR b24:16 read), 0x08 BRR (DIV_FRACTION b6:0, DIV_INTEGER
    // b15:8), 0x0C CR1 (RTOE b0, RTOIE b1, RE b2, TE b3, SLME b4, RIE b5, TCIE b6, TXEIE b7, PS b9, PCE b10, M b12, OVER8 b15,
    // write-1-to-clear CPE b16, CFE b17, CORE b19, CRTOF b20, MS b24, ML b28, FBME b29, NFE b30, SBS b31), 0x10 CR2, 0x14 CR3,
    // 0x18 PR (PSC b1:0). The four interrupt requests are separate outputs, as the INTC sources INT_USARTn_EI/RI/TI/TCI
    // (RTO is not modelled): RI = RXNE & RIE, EI = ORE & RIE, TI = TXE & TXEIE & TE, TCI = TC & TCIE & TE.
    // A byte written to DR while TE is set goes out at once, so TXE and TC read 1. Received bytes are queued while RE is set;
    // RXNE follows the queue, reading DR takes the byte. Not modelled: the receive timeout (Timer0 based), multiprocessor
    // mode, smart card and clock-synchronous modes, parity/framing errors, DMA, the exact baud rate formula.
    public class HC32F460_USART : UARTBase, IDoubleWordPeripheral, IWordPeripheral, IBytePeripheral, IKnownSize
    {
        public HC32F460_USART(IMachine machine, ulong frequency = 8000000) : base(machine)
        {
            this.frequency = frequency;
            ErrorIRQ = new GPIO();
            RxIRQ = new GPIO();
            TxIRQ = new GPIO();
            TxCompleteIRQ = new GPIO();
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            brr = 0xFFFF;
            cr1 = cr2 = cr3 = pr = 0;
            overrun = false;
            Update();
        }

        public long Size => 0x400;

        public GPIO ErrorIRQ { get; }
        public GPIO RxIRQ { get; }
        public GPIO TxIRQ { get; }
        public GPIO TxCompleteIRQ { get; }

        public override Bits StopBits => (cr2 & (1u << 13)) != 0 ? Bits.Two : Bits.One;
        public override Parity ParityBit => (cr1 & (1u << 10)) == 0 ? Parity.None : ((cr1 & (1u << 9)) != 0 ? Parity.Odd : Parity.Even);

        public override uint BaudRate
        {
            get
            {
                var over = (cr1 & (1u << 15)) != 0 ? 8u : 16u;
                var div = ((brr >> 8) & 0xFF) + 1;
                return (uint)(frequency / (1u << (int)(2 * (pr & 3))) / (over * div));
            }
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x00:
                return (overrun ? 1u << 3 : 0) | (Count > 0 ? 1u << 5 : 0) | (1u << 6) | (1u << 7);
            case 0x04:
                if(!TryGetCharacter(out var c))
                {
                    c = 0;
                }
                Update();
                return (uint)c << 16;
            case 0x08: return brr;
            case 0x0C: return cr1;
            case 0x10: return cr2;
            case 0x14: return cr3;
            case 0x18: return pr;
            default:
                this.Log(LogLevel.Warning, "Read from unhandled offset 0x{0:X}", offset);
                return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00: return;
            case 0x04:
                if((cr1 & (1u << 3)) != 0)
                {
                    TransmitCharacter((byte)value);
                }
                else
                {
                    this.Log(LogLevel.Warning, "Byte 0x{0:X} written while TE is 0: dropped", value & 0xFF);
                }
                break;
            case 0x08: brr = value & 0xFF7F; break;
            case 0x0C:
                if((value & (1u << 19)) != 0)
                {
                    overrun = false;
                }
                cr1 = value & ~0x001B0000u;
                if((cr1 & (1u << 2)) == 0)
                {
                    ClearBuffer();
                }
                break;
            case 0x10: cr2 = value; break;
            case 0x14: cr3 = value; break;
            case 0x18: pr = value & 3; break;
            default:
                this.Log(LogLevel.Warning, "Write 0x{0:X} to unhandled offset 0x{1:X}", value, offset);
                return;
            }
            Update();
        }

        // The DDL writes TDR as a bit field (a 16-bit store) and reads RDR from bits 24:16 (byte or half-word loads).
        public ushort ReadWord(long offset) => (ushort)(ReadDoubleWord(offset & ~3L) >> (int)(8 * (offset & 3)));
        public void WriteWord(long offset, ushort value) => WriteNarrow(offset, value, 0xFFFF);
        public byte ReadByte(long offset) => (byte)(ReadDoubleWord(offset & ~3L) >> (int)(8 * (offset & 3)));
        public void WriteByte(long offset, byte value) => WriteNarrow(offset, value, 0xFF);

        public override void WriteChar(byte value)
        {
            if((cr1 & (1u << 2)) == 0)
            {
                this.Log(LogLevel.Warning, "Byte 0x{0:X} received while RE is 0: dropped", value);
                return;
            }
            base.WriteChar(value);
        }

        protected override void CharWritten()
        {
            Update();
        }

        protected override void QueueEmptied()
        {
            Update();
        }

        private void WriteNarrow(long offset, uint value, uint mask)
        {
            var aligned = offset & ~3L;
            var shift = (int)(8 * (offset & 3));
            if(aligned == 0x04)
            {
                if(shift == 0)
                {
                    WriteDoubleWord(0x04, value);       // TDR in the low half-word
                }
                return;
            }
            var old = ReadDoubleWord(aligned) & ~0x001B0000u;
            WriteDoubleWord(aligned, (old & ~(mask << shift)) | (value << shift));
        }

        private void Update()
        {
            var te = (cr1 & (1u << 3)) != 0;
            RxIRQ.Set(Count > 0 && (cr1 & (1u << 5)) != 0);
            ErrorIRQ.Set(overrun && (cr1 & (1u << 5)) != 0);
            TxIRQ.Set(te && (cr1 & (1u << 7)) != 0);
            TxCompleteIRQ.Set(te && (cr1 & (1u << 6)) != 0);
        }

        private readonly ulong frequency;
        private uint brr, cr1, cr2, cr3, pr;
        private bool overrun;
    }
}
