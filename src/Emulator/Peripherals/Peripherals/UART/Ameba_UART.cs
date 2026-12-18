//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.UART
{
    // Realtek Ameba UART ("RUART": AmebaZ RTL8710B/RTL8711B UART0/1/LOG_UART, AmebaD RTL8720D/RTL8721D UART0-3), register
    // block UART_TypeDef from hal_platform.h of the AmebaZ (component/soc/realtek/8711b/fwlib/include) and AmebaD
    // (component/soc/realtek/amebad/fwlib/include) SDKs, bits from rtl8711b_uart.h / rtl8721d_uart.h:
    //   0x00 DLL, 0x04 DLH_INTCR (IER: ERBI b0 RX data, ETBEI b1 TX empty, ELSI b2 line status, EDSSI b3, EDMI b4, ETOI b5
    //   RX time-out), 0x08 INTID (IIR: b0 INT_PEND, ID in b3:1: 1 TX FIFO empty, 2 RX data available, 3 line status,
    //   6 time-out), 0x0C LCR (DLAB b7), 0x10 MCR, 0x14 LSR (DR b0, OE b1, PE b2, FE b3, BI b4, THRE b5, TEMT b6, RXFIFO_ERR b7),
    //   0x18 MDSR, 0x1C SPR, 0x20 STSR, 0x24 RB_THR, 0x28 MISCR, 0x2C-0x50 IrDA/monitor/low-power RX registers, 0x54 FCR
    //   (b1 clear RX FIFO, b2 clear TX FIFO, b3 DMA, RX trigger level b7:6 = 1, 4, 8, 14 bytes).
    // The names and the interrupt ID codes are those of a 16550 with 32-bit registers but RB_THR at 0x24 and FCR at 0x54; the
    // SDK's character functions are in the mask ROM, so the 16550 meaning is assumed: INT_PEND = 0 while an interrupt is
    // pending, ID by priority line status > RX data (count >= trigger) > time-out (data below the trigger) > TX empty.
    // TX sends at once (THRE and TEMT always set). Registers other than RB_THR/INTID/LSR/FCR keep the written value.
    // Not modelled: baud rate (xfactor in STSR), DMA, IrDA, low-power RX path, line errors, modem lines.
    public class Ameba_UART : UARTBase, IDoubleWordPeripheral, IKnownSize
    {
        public Ameba_UART(IMachine machine) : base(machine)
        {
            IRQ = new GPIO();
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            regs.Clear();
            ier = 0;
            fcr = 0;
            Update();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x04: return ier;
            case 0x08: return Iir();
            case 0x14: return (Count > 0 ? 1u : 0) | (1u << 5) | (1u << 6);
            case 0x24:
                if(!TryGetCharacter(out var c))
                {
                    this.Log(LogLevel.Warning, "Read from an empty RX FIFO");
                }
                Update();
                return c;
            case 0x54: return fcr & 0xC9;
            }
            return regs.TryGetValue(offset, out var v) ? v : 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x04: ier = value & 0x3F; break;
            case 0x24: TransmitCharacter((byte)value); break;
            case 0x54:
                fcr = value;
                if((value & 2) != 0)
                {
                    ClearBuffer();
                }
                break;
            case 0x08: case 0x14: break;
            default: regs[offset] = value; break;
            }
            Update();
        }

        public long Size => 0x400;
        public GPIO IRQ { get; }

        public override Bits StopBits => Bits.One;
        public override Parity ParityBit => Parity.None;
        public override uint BaudRate => 115200;

        protected override void CharWritten()
        {
            Update();
        }

        protected override void QueueEmptied()
        {
            Update();
        }

        private uint Trigger => new uint[] { 1, 4, 8, 14 }[(fcr >> 6) & 3];

        private uint Iir()
        {
            if((ier & 1) != 0 && Count >= Trigger)
            {
                return 2u << 1;
            }
            if((ier & (1 << 5)) != 0 && Count > 0)
            {
                return 6u << 1;
            }
            if((ier & 2) != 0)
            {
                return 1u << 1;
            }
            return 1;
        }

        private void Update()
        {
            IRQ.Set((Iir() & 1) == 0);
        }

        private readonly Dictionary<long, uint> regs = new Dictionary<long, uint>();
        private uint ier, fcr;
    }
}
