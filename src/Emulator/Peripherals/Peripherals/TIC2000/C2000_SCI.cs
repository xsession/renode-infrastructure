//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Peripherals.UART;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.TIC2000
{
    /// <summary>
    /// SCI (UART), 0x10 words: SCICCR, SCICTL1/2, baud (BRR = HBAUD:LBAUD, rate LSPCLK / ((BRR + 1) x 8),
    /// or LSPCLK / 16 for BRR = 0), SCIRXST, SCIRXEMU, SCIRXBUF, SCITXBUF, FIFOs of <c>fifoDepth</c> (4 or 16) levels (SCIFFTX/RX/CT),
    /// SCIPRI.
    ///
    /// Characters take (start + SCICHAR + 1 + parity + stop) bit times: TXBUF moves to the shift
    /// register (TXRDY), TXEMPTY when both are empty; in loopback (SCICCR.LOOPBKENA) the
    /// transmitted character is received, otherwise it goes to <see cref="CharReceived"/>.
    /// Received characters set RXRDY (OE when one was still unread) or enter the RX FIFO
    /// (RXFFOVF when full). SWRESET (SCICTL1.5) = 0 holds the SCI reset.
    /// Interrupts: RXINT for RXRDY with RXBKINTENA, or RXFFST &gt;= RXFFIL with RXFFIENA;
    /// TXINT for TXRDY with TXINTENA, or TXFFST &lt;= TXFFIL with TXFFIENA. Each pulses once
    /// when its condition becomes true (FIFO flags RXFFINT/TXFFINT clear by writing the
    /// *INTCLR bits). <see cref="InjectError"/> raises framing/parity/break errors.
    /// </summary>
    public class C2000_SCI : C2000_Peripheral, IUART
    {
        public C2000_SCI(IMachine machine, int fifoDepth = 4) : base(machine, 0x10)
        {
            this.fifoDepth = fifoDepth;
            RXINT = new GPIO();
            TXINT = new GPIO();
            shifter = new LimitTimer(machine.ClockSource, 1000000000, this, "tx", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            shifter.LimitReached += TxDone;
            Reset();
        }

        public GPIO RXINT { get; }
        public GPIO TXINT { get; }

        [field: Transient]
        public event Action<byte> CharReceived;

        public uint BaudRate
        {
            get
            {
                var brr = (uint)((hbaud << 8) | lbaud);
                return (uint)(brr == 0 ? LspClk / 16 : LspClk / ((brr + 1UL) * 8));
            }
        }

        public Bits StopBits => Bit(ccr, 7) ? Bits.Two : Bits.One;
        public Parity ParityBit => !Bit(ccr, 5) ? Parity.None : Bit(ccr, 6) ? Parity.Even : Parity.Odd;

        public override void Reset()
        {
            ccr = 0;
            ctl1 = 0;
            hbaud = lbaud = 0;
            ctl2 = 0;
            rxst = 0;
            rxbuf = 0;
            fftx = 0xA000;
            ffrx = 0x201F;
            ffct = 0;
            pri = 0;
            txbuf = null;
            txfifo.Clear();
            rxfifo.Clear();
            shifting = false;
            shifter.Enabled = false;
            rxIntOn = txIntOn = false;
            Evaluate();
        }

        public void WriteChar(byte value)
        {
            if(Bit(ccr, 4))
            {
                return;     // loopback: the RX pin is disconnected
            }
            Receive(value);
        }

        /// <summary>Error on the next received character: "framing", "parity" or "break".</summary>
        public void InjectError(string kind)
        {
            switch(kind)
            {
            case "framing": rxst |= 0x10 | 0x80; break;
            case "parity": rxst |= 0x04 | 0x80; break;
            case "break": rxst |= 0x20 | 0x80; break;
            }
            if(Bit(ctl1, 6))
            {
                RXINT.Blink();
            }
        }

        protected override ushort Read(int word)
        {
            switch(word)
            {
            case 0x0: return ccr;
            case 0x1: return ctl1;
            case 0x2: return hbaud;
            case 0x3: return lbaud;
            case 0x4: return (ushort)(ctl2 | (TxReady ? 0x80 : 0) | (TxEmpty ? 0x40 : 0));
            case 0x5: return rxst;
            case 0x6: return Peek();
            case 0x7: return ReadRx();
            case 0x9: return txLast;
            case 0xA: return (ushort)((fftx & 0xE0BF) | (Math.Min(fifoDepth, txfifo.Count) << 8));
            case 0xB: return (ushort)((ffrx & 0xE0BF) | (Math.Min(fifoDepth, rxfifo.Count) << 8));
            case 0xC: return ffct;
            case 0xF: return pri;
            default: return 0;
            }
        }

        protected override void Write(int word, ushort value)
        {
            switch(word)
            {
            case 0x0: ccr = (ushort)(value & 0xFF); break;
            case 0x1:
                ctl1 = (ushort)(value & 0x6F);
                if(!Bit(ctl1, 5))
                {
                    // SWRESET low: flags back to reset, transmitter idle
                    rxst = 0;
                    txbuf = null;
                    shifting = false;
                    shifter.Enabled = false;
                }
                break;
            case 0x2: hbaud = (ushort)(value & 0xFF); break;
            case 0x3: lbaud = (ushort)(value & 0xFF); break;
            case 0x4: ctl2 = (ushort)(value & 0x03); break;
            case 0x9: WriteTx((byte)value); break;
            case 0xA:
                if(Bit(value, 6))
                {
                    fftx &= 0xFF7F;     // TXFFINTCLR
                    txIntOn = false;    // the flag sets again (a new interrupt) while TXFFST <= TXFFIL
                }
                if(!Bit(value, 13))
                {
                    txfifo.Clear();     // TXFIFOXRESET low resets the FIFO pointer
                }
                fftx = (ushort)((fftx & 0x0080) | (value & 0xE03F));
                Evaluate();
                break;
            case 0xB:
                if(Bit(value, 6))
                {
                    ffrx &= 0xFF7F;     // RXFFINTCLR
                    rxIntOn = false;    // sets again while RXFFST >= RXFFIL
                }
                if(Bit(value, 14))
                {
                    ffrx &= 0x7FFF;     // RXFFOVRCLR
                }
                if(!Bit(value, 13))
                {
                    rxfifo.Clear();
                }
                ffrx = (ushort)((ffrx & 0x8080) | (value & 0x203F));
                Evaluate();
                break;
            case 0xC:
                if(Bit(value, 14))
                {
                    ffct &= 0x7FFF;     // ABDCLR
                }
                ffct = (ushort)((ffct & 0x8000) | (value & 0x20FF));
                break;
            case 0xF: pri = (ushort)(value & 0x18); break;
            }
            Evaluate();
        }

        private bool FifoMode => Bit(fftx, 14) && Bit(fftx, 15);
        private bool Running => Bit(ctl1, 5);
        private bool TxReady => FifoMode ? txfifo.Count < fifoDepth : txbuf == null;
        private bool TxEmpty => txbuf == null && !shifting && txfifo.Count == 0;

        private void WriteTx(byte value)
        {
            txLast = value;
            if(!Running || !Bit(ctl1, 1))
            {
                return;
            }
            if(FifoMode)
            {
                if(txfifo.Count < fifoDepth)
                {
                    txfifo.Enqueue(value);
                }
            }
            else
            {
                txbuf = value;
            }
            StartShift();
            Evaluate();
        }

        private void StartShift()
        {
            if(shifting)
            {
                return;
            }
            byte c;
            if(FifoMode && txfifo.Count > 0)
            {
                c = txfifo.Dequeue();
            }
            else if(!FifoMode && txbuf.HasValue)
            {
                c = txbuf.Value;
                txbuf = null;
            }
            else
            {
                return;
            }
            shiftChar = c;
            shifting = true;
            var bits = 1 + (ccr & 7) + 1 + (Bit(ccr, 5) ? 1 : 0) + (Bit(ccr, 7) ? 2 : 1);
            shifter.Limit = (ulong)Math.Max(1, Math.Round(bits * 1e9 / Math.Max(1, BaudRate)));
            shifter.Value = 0;
            shifter.Enabled = true;
        }

        private void TxDone()
        {
            shifting = false;
            var c = (byte)(shiftChar & ((1 << ((ccr & 7) + 1)) - 1));
            if(Bit(ccr, 4))
            {
                Receive(c);
            }
            else
            {
                CharReceived?.Invoke(c);
            }
            StartShift();
            Evaluate();
        }

        private void Receive(byte c)
        {
            if(!Running || !Bit(ctl1, 0))
            {
                return;
            }
            if(FifoMode)
            {
                if(rxfifo.Count >= fifoDepth)
                {
                    ffrx |= 0x8000;     // RXFFOVF
                }
                else
                {
                    rxfifo.Enqueue((ushort)(c | (rxst & 0x14) << 10));
                }
            }
            else
            {
                if(Bit(rxst, 6))
                {
                    rxst |= 0x08 | 0x80;    // OE, RXERROR
                    if(Bit(ctl1, 6))
                    {
                        RXINT.Blink();
                    }
                }
                rxbuf = c;
                rxst |= 0x40;           // RXRDY
            }
            Evaluate();
        }

        private ushort Peek()
        {
            if(FifoMode)
            {
                return rxfifo.Count > 0 ? rxfifo.Peek() : (ushort)0;
            }
            return rxbuf;
        }

        private ushort ReadRx()
        {
            ushort v;
            if(FifoMode)
            {
                v = rxfifo.Count > 0 ? rxfifo.Dequeue() : (ushort)0;
            }
            else
            {
                v = rxbuf;
                rxst &= 0xFF85 & ~0x40;     // RXRDY, BRKDT, FE, OE, PE and RXERROR clear on read
                rxst &= 0x0002;
            }
            Evaluate();
            return v;
        }

        private void Evaluate()
        {
            bool rx, tx;
            if(FifoMode)
            {
                var rxLevel = rxfifo.Count >= (ffrx & 0x1F) && rxfifo.Count > 0;
                if(rxLevel)
                {
                    ffrx |= 0x0080;
                }
                var txLevel = txfifo.Count <= (fftx & 0x1F);
                if(txLevel)
                {
                    fftx |= 0x0080;
                }
                rx = Bit(ffrx, 7) && Bit(ffrx, 5);
                tx = Bit(fftx, 7) && Bit(fftx, 5);
            }
            else
            {
                rx = Bit(rxst, 6) && Bit(ctl2, 1);
                tx = TxReady && Bit(ctl2, 0) && Running && Bit(ctl1, 1);
            }
            if(rx && !rxIntOn)
            {
                RXINT.Blink();
            }
            if(tx && !txIntOn)
            {
                TXINT.Blink();
            }
            rxIntOn = rx;
            txIntOn = tx;
        }

        private ushort ccr, ctl1, hbaud, lbaud, ctl2, rxst, rxbuf, fftx, ffrx, ffct, pri, txLast;
        private byte? txbuf;
        private byte shiftChar;
        private bool shifting, rxIntOn, txIntOn;
        private readonly Queue<byte> txfifo = new Queue<byte>();
        private readonly Queue<ushort> rxfifo = new Queue<ushort>();
        private readonly LimitTimer shifter;
        private readonly int fifoDepth;
    }
}
