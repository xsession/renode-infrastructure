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
    // Bouffalo Lab BL602 UART0 (0x4000A000) / UART1 (0x4000A100), from uart_reg.h and bl602_uart.c of bl_iot_sdk:
    //   0x00 UTX_CONFIG (b0 TX enable, b2 FRM_EN, b4 parity enable, b5 odd, b10:8 data bits - 1, b12:11 stop bits),
    //   0x04 URX_CONFIG (b0 RX enable), 0x08 BIT_PRD (TX b15:0, RX b31:16 = uart clock / baud - 1), 0x0C DATA_CONFIG,
    //   0x20 INT_STS (UTX_END b0, URX_END b1, UTX_FIFO b2, URX_FIFO b3, URX_RTO b4, PCE b5, UTX_FER b6, URX_FER b7),
    //   0x24 INT_MASK (1 = masked; reset 0xFF), 0x28 INT_CLEAR (write 1: b0, b1, b4, b5), 0x2C INT_EN (reset 0xFF),
    //   0x30 STATUS (b0 TX busy, b1 RX busy), 0x80 FIFO_CONFIG_0 (b2 TX FIFO clear, b3 RX FIFO clear),
    //   0x84 FIFO_CONFIG_1 (TX free count b5:0, RX count b13:8, TX threshold b20:16, RX threshold b28:24),
    //   0x88 FIFO_WDATA, 0x8C FIFO_RDATA. FIFOs are 32 bytes; UART_SendData writes while the TX count is non-zero.
    // TX sends at once (the TX FIFO always shows 32 free). UTX_FIFO is raised while free > TX threshold, URX_FIFO while
    // RX count > RX threshold, URX_RTO as soon as data waits (the idle time is not modelled). The interrupt line is the OR of
    // status bits that are enabled in INT_EN and not masked in INT_MASK.
    // Not modelled: TX/RX "end" length counting (UTX_END/URX_END), IR mode, auto baud, flow control, DMA.
    public class BL602_UART : UARTBase, IDoubleWordPeripheral, IBytePeripheral, IKnownSize
    {
        public BL602_UART(IMachine machine, ulong clockFrequency = 40000000) : base(machine)
        {
            this.clockFrequency = clockFrequency;
            IRQ = new GPIO();
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            utxConfig = 0;
            urxConfig = 0;
            bitPrd = 0x00FF00FF;
            dataConfig = 0;
            intMask = 0xFF;
            intEn = 0xFF;
            latched = 0;
            fifoConfig0 = 0;
            fifoConfig1Thresholds = 0;
            IRQ.Unset();
        }

        public long Size => 0x100;

        public GPIO IRQ { get; }

        public override Bits StopBits => ((utxConfig >> 11) & 3) >= 2 ? Bits.Two : Bits.One;

        public override Parity ParityBit => (utxConfig & 0x10) == 0 ? Parity.None : ((utxConfig & 0x20) != 0 ? Parity.Odd : Parity.Even);

        public override uint BaudRate => (uint)(clockFrequency / ((bitPrd & 0xFFFF) + 1));

        public byte ReadByte(long offset)
        {
            if(offset == 0x8C)
            {
                return ReadRx();
            }
            return (byte)(ReadDoubleWord(offset & ~3L) >> (int)(8 * (offset & 3)));
        }

        public void WriteByte(long offset, byte value)
        {
            if(offset == 0x88)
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
            case 0x00: return utxConfig;
            case 0x04: return urxConfig;
            case 0x08: return bitPrd;
            case 0x0C: return dataConfig;
            case 0x20: return Status();
            case 0x24: return intMask;
            case 0x28: return 0;
            case 0x2C: return intEn;
            case 0x30: return 0;
            case 0x80: return fifoConfig0;
            case 0x84: return TxFifoSize | ((uint)System.Math.Min(Count, RxFifoSize) << 8) | fifoConfig1Thresholds;
            case 0x88: return 0;
            case 0x8C: return ReadRx();
            default:
                this.Log(LogLevel.Warning, "Read from unhandled offset 0x{0:X}", offset);
                return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00: utxConfig = value; break;
            case 0x04: urxConfig = value; break;
            case 0x08: bitPrd = value; break;
            case 0x0C: dataConfig = value; break;
            case 0x24: intMask = value & 0xFF; break;
            case 0x28: latched &= ~(value & 0x33); break;
            case 0x2C: intEn = value & 0xFF; break;
            case 0x80:
                fifoConfig0 = value & 0x3;
                if((value & 0x8) != 0)
                {
                    ClearBuffer();
                }
                break;
            case 0x84: fifoConfig1Thresholds = value & 0x1F1F0000; break;
            case 0x88: Transmit((byte)value); return;
            default:
                this.Log(LogLevel.Warning, "Write 0x{0:X} to unhandled offset 0x{1:X}", value, offset);
                return;
            }
            UpdateIRQ();
        }

        protected override void CharWritten()
        {
            if((urxConfig & 1) == 0)
            {
                TryGetCharacter(out var _);
                return;
            }
            latched |= 1u << 4; // URX_RTO
            UpdateIRQ();
        }

        protected override void QueueEmptied()
        {
        }

        private void Transmit(byte value)
        {
            if((utxConfig & 1) == 0)
            {
                this.Log(LogLevel.Warning, "TX disabled (UTX_CONFIG b0): 0x{0:X2} dropped", value);
                return;
            }
            TransmitCharacter(value);
            UpdateIRQ();
        }

        private byte ReadRx()
        {
            if(!TryGetCharacter(out var c))
            {
                return 0;
            }
            UpdateIRQ();
            return c;
        }

        private uint Status()
        {
            var s = latched;
            if(TxFifoSize > ((fifoConfig1Thresholds >> 16) & 0x1F))
            {
                s |= 1u << 2;
            }
            if(Count > ((fifoConfig1Thresholds >> 24) & 0x1F))
            {
                s |= 1u << 3;
            }
            return s;
        }

        private void UpdateIRQ()
        {
            IRQ.Set((Status() & intEn & ~intMask & 0xFF) != 0);
        }

        private uint utxConfig, urxConfig, bitPrd, dataConfig, intMask, intEn, latched, fifoConfig0, fifoConfig1Thresholds;
        private readonly ulong clockFrequency;

        private const uint TxFifoSize = 32;
        private const int RxFifoSize = 32;
    }
}
