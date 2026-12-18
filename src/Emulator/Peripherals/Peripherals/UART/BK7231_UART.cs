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
    // Beken BK7231 / BK7231N UART1 (0x00802100) / UART2 (0x00802200), from the BK7231N SDK beken378/driver/uart/uart.h and
    // uart_bk.c:
    //   0x00 CONFIG: TX enable b0, RX enable b1, IrDA b2, data length b4:3 (5-8 bits), parity enable b5, odd b6, 2 stop bits
    //   b7, clock divider b20:8 (UART clock / baud - 1; the SDK clock is 26 MHz, 24 MHz on some builds);
    //   0x04 FIFO_CONFIG: TX threshold b7:0, RX threshold b15:8, RX stop detect time b17:16;
    //   0x08 FIFO_STATUS: TX count b7:0, RX count b15:8, TX_FULL b16, TX_EMPTY b17, RX_FULL b18, RX_EMPTY b19, WR_READY b20,
    //   RD_READY b21; 0x0C FIFO_PORT: write TX data b7:0, read RX data in b15:8;
    //   0x10 INTR_ENABLE and 0x14 INTR_STATUS: TX_FIFO_NEED_WRITE b0, RX_FIFO_NEED_READ b1, RX overflow b2, parity error b3,
    //   stop error b4, TX_STOP_END b5, RX_STOP_END b6, RXD wake-up b7 (the ISR writes the read status back to clear it);
    //   0x18 FLOW_CONFIG, 0x1C WAKE_CONFIG: storage.
    // TX sends at once (count 0, TX_EMPTY and WR_READY set, NEED_WRITE level-high). NEED_READ is high while the RX count is at or
    // above the RX threshold; RX_STOP_END is latched when a byte arrives (the idle time before it is not modelled) and cleared by
    // writing 1; TX_STOP_END is latched after each sent byte. IRQ = INTR_STATUS & INTR_ENABLE.
    // Not modelled: baud rate, data format, IrDA, flow control, wake-up, error flags, FIFO depth (the RX queue is unbounded).
    public class BK7231_UART : UARTBase, IDoubleWordPeripheral, IKnownSize
    {
        public BK7231_UART(IMachine machine) : base(machine)
        {
            IRQ = new GPIO();
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            config = fifoConfig = enable = latched = flow = wake = 0;
            Update();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x00: return config;
            case 0x04: return fifoConfig;
            case 0x08:
                var n = (uint)System.Math.Min(Count, 0xFF);
                return (n << 8) | (1u << 17) | (n == 0 ? 1u << 19 : 0) | (1u << 20) | (n > 0 ? 1u << 21 : 0);
            case 0x0C:
                if(!TryGetCharacter(out var c))
                {
                    this.Log(LogLevel.Warning, "Read from an empty RX FIFO");
                }
                Update();
                return (uint)c << 8;
            case 0x10: return enable;
            case 0x14: return Status();
            case 0x18: return flow;
            case 0x1C: return wake;
            }
            this.Log(LogLevel.Warning, "Read from unhandled offset 0x{0:X}", offset);
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00: config = value & 0x1FFFFF; break;
            case 0x04: fifoConfig = value & 0x3FFFF; break;
            case 0x0C:
                TransmitCharacter((byte)value);
                latched |= TxStopEnd;
                break;
            case 0x10: enable = value & 0xFF; break;
            case 0x14: latched &= ~value; break;
            case 0x18: flow = value; break;
            case 0x1C: wake = value; break;
            default:
                this.Log(LogLevel.Warning, "Write 0x{0:X} to unhandled offset 0x{1:X}", value, offset);
                return;
            }
            Update();
        }

        public long Size => 0x100;
        public GPIO IRQ { get; }

        public override Bits StopBits => (config & (1u << 7)) != 0 ? Bits.Two : Bits.One;
        public override Parity ParityBit => (config & (1u << 5)) == 0 ? Parity.None : (config & (1u << 6)) != 0 ? Parity.Odd : Parity.Even;
        public override uint BaudRate => 0;

        protected override void CharWritten()
        {
            latched |= RxStopEnd;
            Update();
        }

        protected override void QueueEmptied()
        {
            Update();
        }

        private uint Status()
        {
            var rxThreshold = (fifoConfig >> 8) & 0xFF;
            return latched | 1u | (Count > 0 && Count >= rxThreshold ? 2u : 0);
        }

        private void Update()
        {
            IRQ.Set((Status() & enable) != 0);
        }

        private uint config, fifoConfig, enable, latched, flow, wake;

        private const uint TxStopEnd = 1u << 5, RxStopEnd = 1u << 6;
    }
}
