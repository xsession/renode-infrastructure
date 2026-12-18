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
    // WinnerMicro W600/W601 UART0/UART1 (W601 register manual ch. 16.4, TLS_UART_REGS_T of wm_uart.h, wm_regs.h):
    //   0x00 LINE_CTRL (reset 0x0B: WL b1:0, STOP2 b2, PARITY_EN b3, ODD b4, BREAK b5, TX_EN b6, RX_EN b7)
    //   0x04 AUTO_FLOW_CTRL (0x14), 0x08 DMA_CTRL (0x24), 0x0C FIFO_CTRL (0x14: TX level b3:2, RX level b5:4 = 1/4/8/16 bytes,
    //   TX/RX FIFO reset b0/b1), 0x10 BAUD_RATE_CTRL (0x00030081: ubdiv b15:0 = apb/(16*baud)-1, frac b19:16),
    //   0x14 INT_MASK (0x1FF, 1 = masked), 0x18 INT_SRC (write 1 to clear: TX empty b0, TX level b1, RX level b2,
    //   RX timeout b3, CTS change b4, break b5, frame b6, parity b7, overrun b8), 0x1C FIFO_STATUS (TX count b5:0,
    //   RX count b11:6, CTS b12; reset 0x1000), 0x20-0x2C TX window (bytes), 0x30-0x3C RX window (bytes).
    // TX: a byte written to the window while TX_EN is set goes out at once; the TX FIFO always reads empty and every byte
    // sent raises "TX empty" and "TX level" (the ISR of wm_uart.c refills on them). RX: characters are taken only while
    // RX_EN is set (32-byte FIFO); "RX level" is raised when the count reaches the FIFO_CTRL level, and "RX timeout" (when
    // DMA_CTRL b2 enables it) as soon as data waits below that level - the N-character idle time is not modelled.
    // Not modelled: flow control and CTS, break/frame/parity/overrun errors, DMA requests, 7816 mode (UART2).
    public class W600_UART : UARTBase, IDoubleWordPeripheral, IBytePeripheral, IKnownSize
    {
        public W600_UART(IMachine machine, ulong apbFrequency = 40000000) : base(machine)
        {
            this.apbFrequency = apbFrequency;
            IRQ = new GPIO();
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            lineCtrl = 0x0B;
            flowCtrl = 0x14;
            dmaCtrl = 0x24;
            fifoCtrl = 0x14;
            baud = 0x00030081;
            intMask = 0x1FF;
            intSrc = 0;
            IRQ.Unset();
        }

        public long Size => 0x40;

        public GPIO IRQ { get; }

        public override Bits StopBits => (lineCtrl & 0x4) != 0 ? Bits.Two : Bits.One;

        public override Parity ParityBit => (lineCtrl & 0x8) == 0 ? Parity.None : ((lineCtrl & 0x10) != 0 ? Parity.Odd : Parity.Even);

        public override uint BaudRate
        {
            get
            {
                var div = (baud & 0xFFFF) + 1 + ((baud >> 16) & 0xF) / 16.0;
                return (uint)(apbFrequency / (16 * div));
            }
        }

        public byte ReadByte(long offset)
        {
            if(offset >= 0x30 && offset < 0x40)
            {
                return ReadRx();
            }
            return (byte)(ReadDoubleWord(offset & ~3L) >> (int)(8 * (offset & 3)));
        }

        public void WriteByte(long offset, byte value)
        {
            if(offset >= 0x20 && offset < 0x30)
            {
                Transmit(value);
                return;
            }
            this.Log(LogLevel.Warning, "Byte write 0x{0:X} to 0x{1:X} ignored", value, offset);
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x00: return lineCtrl;
            case 0x04: return flowCtrl;
            case 0x08: return dmaCtrl;
            case 0x0C: return fifoCtrl;
            case 0x10: return baud;
            case 0x14: return intMask;
            case 0x18: return intSrc;
            case 0x1C: return (uint)(System.Math.Min(Count, RxFifoSize) << 6) | CtsBit;
            case 0x30: case 0x34: case 0x38: case 0x3C: return ReadRx();
            case 0x20: case 0x24: case 0x28: case 0x2C: return 0;
            default:
                this.Log(LogLevel.Warning, "Read from unhandled offset 0x{0:X}", offset);
                return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00:
                lineCtrl = value & 0xFF;
                if((lineCtrl & RxEnable) != 0)
                {
                    UpdateRx(Count);
                }
                break;
            case 0x04: flowCtrl = value & 0x1F; break;
            case 0x08: dmaCtrl = value & 0xFF; break;
            case 0x0C:
                fifoCtrl = value & 0x3C;
                if((value & 0x2) != 0)
                {
                    ClearBuffer();
                }
                break;
            case 0x10: baud = value & 0xFFFFF; break;
            case 0x14: intMask = value & 0x1FF; break;
            case 0x18: intSrc &= ~(value & 0x1FF); break;
            case 0x1C: break;
            case 0x20: case 0x24: case 0x28: case 0x2C: Transmit((byte)value); return;
            default:
                this.Log(LogLevel.Warning, "Write 0x{0:X} to unhandled offset 0x{1:X}", value, offset);
                return;
            }
            UpdateIRQ();
        }

        protected override void CharWritten()
        {
            if((lineCtrl & RxEnable) == 0)
            {
                // receiver off: the character is lost
                TryGetCharacter(out var _);
                return;
            }
            UpdateRx(Count - 1);
        }

        protected override void QueueEmptied()
        {
        }

        private void Transmit(byte value)
        {
            if((lineCtrl & TxEnable) == 0)
            {
                this.Log(LogLevel.Warning, "TX disabled (LINE_CTRL b6): 0x{0:X2} dropped", value);
                return;
            }
            TransmitCharacter(value);
            intSrc |= 0x3; // TX empty, TX level
            UpdateIRQ();
        }

        private byte ReadRx()
        {
            if(!TryGetCharacter(out var c))
            {
                return 0;
            }
            UpdateRx(Count + 1);
            return c;
        }

        private void UpdateRx(int before)
        {
            var count = Count;
            var level = RxLevel();
            if(count >= level && before < level)
            {
                intSrc |= 1u << 2;
            }
            if(count > 0 && count < level && (dmaCtrl & 0x4) != 0)
            {
                intSrc |= 1u << 3;
            }
            UpdateIRQ();
        }

        private int RxLevel()
        {
            switch((fifoCtrl >> 4) & 3)
            {
            case 0: return 1;
            case 1: return 4;
            case 2: return 8;
            default: return 16;
            }
        }

        private void UpdateIRQ()
        {
            IRQ.Set((intSrc & ~intMask & 0x1FF) != 0);
        }

        private uint lineCtrl, flowCtrl, dmaCtrl, fifoCtrl, baud, intMask, intSrc;
        private readonly ulong apbFrequency;

        private const uint TxEnable = 0x40;
        private const uint RxEnable = 0x80;
        private const uint CtsBit = 1u << 12;
        private const int RxFifoSize = 32;
    }
}
