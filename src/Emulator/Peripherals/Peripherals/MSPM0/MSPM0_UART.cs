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

namespace Antmicro.Renode.Peripherals.MSPM0
{
    /// <summary>
    /// UART (SLAU846 chapter 25): CLKSEL (BUSCLK, MFCLK, LFCLK) / CLKDIV.RATIO, baud = UARTclk /
    /// (oversampling 16/8/3 by CTL0.HSE x (IBRD + FBRD/64)), LCRH word length 5-8, parity, two stop
    /// bits, BRK. 4-entry FIFOs (CTL0.FEN, otherwise 1-byte holding registers); a character takes
    /// start + data + parity + stop bit times. CTL0: ENABLE, TXE, RXE, LBE (loopback: transmitted
    /// characters are received, RX input ignored), MSBFIRST. STAT: BUSY, RXFE, RXFF, TXFE, TXFF.
    /// RXDATA carries FRMERR/PARERR/BRKERR/OVRERR/NERR per character (<see cref="InjectError"/>).
    /// CPU_INT (bit = IIDX - 1): RTOUT 0, FRMERR 1, PARERR 2, BRKERR 3, OVRERR 4, RXINT 10,
    /// TXINT 11, EOT 12, DMA_DONE_RX 15, DMA_DONE_TX 16. RXINT when the RX FIFO reaches the
    /// IFLS.RXIFLSEL level, TXINT when the TX FIFO falls through the TXIFLSEL level (or the holding
    /// register empties), EOT when the last character left with an empty FIFO, RTOUT after
    /// RXTOSEL bit times without a new character while data waits. DMA_TRIG_RX (0x1050, output
    /// EVENT1) and DMA_TRIG_TX (0x1080, EVENT2) follow RXINT/RTOUT and TXINT as levels (a DMA
    /// keeps being triggered while the condition holds). The LIN counter, IrDA, Manchester,
    /// RS-485/DALI/smart-card modes, address match, CTS/RTS and the glitch filters are stored
    /// only. Pins: characters use the IUART interface (terminals, hubs), not the TX/RX pins.
    /// Received characters come in at most one per character time (<see cref="PaceReceive"/>): a hub or
    /// terminal that hands over several at once (bytes sent within one synchronisation quantum) does not
    /// overrun a FIFO that real line timing would not overrun.
    /// </summary>
    public class MSPM0_UART : MSPM0_Peripheral, IUART
    {
        public MSPM0_UART(IMachine machine, int powerDomain = 0) : base(machine, 0x2000, powerDomain)
        {
            shifter = new LimitTimer(machine.ClockSource, 1000000000, this, "tx", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            shifter.LimitReached += ShiftDone;
            timeout = new LimitTimer(machine.ClockSource, 1000000000, this, "rtout", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            receiver = new LimitTimer(machine.ClockSource, 1000000000, this, "rx", limit: 1000000000, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            receiver.LimitReached += ReceiveNextOnLine;
            timeout.LimitReached += () =>
            {
                if(rxFifo.Count > 0)
                {
                    SetRaw(0, 1u << 0);
                    SetRaw(1, 1u << 0);
                }
            };
            Reset();
        }

        [field: Transient]
        public event Action<byte> CharReceived;

        public uint BaudRate
        {
            get
            {
                var div = ibrd + fbrd / 64.0;
                if(ibrd == 0)
                {
                    return 0;
                }
                return (uint)Math.Round(UartClock / (Oversampling * div));
            }
        }

        public Bits StopBits => Bit(lcrh, 3) ? Bits.Two : Bits.One;
        public Parity ParityBit => !Bit(lcrh, 1) ? Parity.None : Bit(lcrh, 6) ? (Bit(lcrh, 2) ? Parity.Forced0 : Parity.Forced1) : Bit(lcrh, 2) ? Parity.Even : Parity.Odd;

        /// <summary>Deliver received characters one character time apart (default); false: as they come.</summary>
        public bool PaceReceive { get; set; } = true;

        public void WriteChar(byte value)
        {
            if(Bit(ctl0, 2))
            {
                return;     // loopback: RX pin ignored
            }
            var errors = pendingErrors;
            pendingErrors = 0;
            if(!PaceReceive)
            {
                Receive(value, errors);
                return;
            }
            if(receiving)
            {
                line.Enqueue(Tuple.Create(value, errors));     // still on the wire behind the previous one
                return;
            }
            Receive(value, errors);                         // the sender already spent its character time
            StartLineCharacter();
        }

        private void StartLineCharacter()
        {
            receiving = true;
            receiver.Value = 0;
            receiver.Limit = (ulong)CharBits * BitTimeNs;
            receiver.Enabled = true;
        }

        private void ReceiveNextOnLine()
        {
            receiving = false;
            if(line.Count == 0)
            {
                return;
            }
            var next = line.Dequeue();
            Receive(next.Item1, next.Item2);
            StartLineCharacter();
        }

        /// <summary>Error flags for the next received character: "framing", "parity", "break", "noise".</summary>
        public void InjectError(string kind)
        {
            switch(kind)
            {
            case "framing": pendingErrors |= 0x100; break;
            case "parity": pendingErrors |= 0x200; break;
            case "break": pendingErrors |= 0x400; break;
            case "noise": pendingErrors |= 0x1000; break;
            }
        }

        public override void RetriggerDma()
        {
            Evaluate();
        }

        public override void OnDmaDone(bool rx)
        {
            SetRaw(0, rx ? 1u << 15 : 1u << 16);
        }

        protected override MSPM0_EventKind[] GroupKinds => new[] { MSPM0_EventKind.Dma, MSPM0_EventKind.Dma, MSPM0_EventKind.None };

        protected override void ResetRegisters()
        {
            clksel = 0;
            clkdiv = 0;
            clkdiv2 = 0;
            ctl0 = 0x38;            // TRM reset: TXE, RXE, TXD_OUT_EN
            lcrh = 0;
            ifls = 0x22;            // 1/2 levels
            ibrd = fbrd = 0;
            gfctl = 0;
            lincnt = linctl = linc0 = linc1 = irctl = addr = 0;
            amask = 0xFF;
            txFifo.Clear();
            rxFifo.Clear();
            shifting = false;
            shifter.Enabled = false;
            timeout.Enabled = false;
            receiver.Enabled = false;
            receiving = false;
            line.Clear();
            pendingErrors = 0;
            txAbove = false;
        }

        protected override uint ReadRegister(long offset)
        {
            switch(offset)
            {
            case 0x1000: return clkdiv;
            case 0x1008: return clksel;
            case 0x1100: return ctl0;
            case 0x1104: return lcrh;
            case 0x1108: return Status;
            case 0x110C: return ifls;
            case 0x1110: return ibrd;
            case 0x1114: return fbrd;
            case 0x1118: return gfctl;
            case 0x1124: return ReadRx();
            case 0x1130: return lincnt;
            case 0x1134: return linctl;
            case 0x1138: return linc0;
            case 0x113C: return linc1;
            case 0x1140: return irctl;
            case 0x1148: return amask;
            case 0x114C: return addr;
            case 0x1160: return clkdiv2;
            default: return 0;
            }
        }

        protected override void WriteRegister(long offset, uint value)
        {
            switch(offset)
            {
            case 0x1000: clkdiv = value & 7; break;
            case 0x1008: clksel = value & 0xE; break;
            case 0x10E4: break;     // INTCTL.INTEVAL: re-evaluation is continuous here
            case 0x1100:
                ctl0 = value & 0x000FF7FD;
                if(!Bit(ctl0, 17))
                {
                    // FIFOs off: keep at most the holding register
                    while(txFifo.Count > 1)
                    {
                        txFifo.Dequeue();
                    }
                }
                StartShift();
                Evaluate();
                break;
            case 0x1104: lcrh = value & 0x03FF00FF; break;
            case 0x110C: ifls = value & 0xF77; Evaluate(); break;
            case 0x1110: ibrd = value & 0xFFFF; break;
            case 0x1114: fbrd = value & 0x3F; break;
            case 0x1118: gfctl = value & 0xF3F; break;
            case 0x1120: WriteTx((byte)value); break;
            case 0x1130: lincnt = value & 0xFFFF; break;
            case 0x1134: linctl = value; break;
            case 0x1138: linc0 = value & 0xFFFF; break;
            case 0x113C: linc1 = value & 0xFFFF; break;
            case 0x1140: irctl = value; break;
            case 0x1148: amask = value & 0xFF; break;
            case 0x114C: addr = value & 0xFF; break;
            case 0x1160: clkdiv2 = value & 0xF; break;
            }
        }

        private bool Enabled => Bit(ctl0, 0);
        private bool FifoMode => Bit(ctl0, 17);
        private int Depth => FifoMode ? 4 : 1;
        private int Oversampling => ((ctl0 >> 15) & 3) == 1 ? 8 : ((ctl0 >> 15) & 3) == 2 ? 3 : 16;

        private double UartClock
        {
            get
            {
                double clk;
                if(Bit(clksel, 1))
                {
                    clk = Clocks?.LFCLK ?? 32768;
                }
                else if(Bit(clksel, 2))
                {
                    clk = Clocks?.MFCLK ?? 4000000;
                }
                else
                {
                    clk = BusClock;
                }
                return clk / ((clkdiv & 7) + 1);
            }
        }

        private uint Status
        {
            get
            {
                var s = 0u;
                if(shifting || txFifo.Count > 0)
                {
                    s |= 1;                 // BUSY
                }
                if(rxFifo.Count == 0)
                {
                    s |= 4;                 // RXFE
                }
                if(rxFifo.Count >= Depth)
                {
                    s |= 8;                 // RXFF
                }
                if(txFifo.Count == 0)
                {
                    s |= 0x40;              // TXFE
                }
                if(txFifo.Count >= Depth)
                {
                    s |= 0x80;              // TXFF
                }
                return s;
            }
        }

        private int CharBits => 1 + 5 + (int)((lcrh >> 4) & 3) + (Bit(lcrh, 1) ? 1 : 0) + (Bit(lcrh, 3) ? 2 : 1);

        private ulong BitTimeNs => BaudRate == 0 ? 1000000UL : (ulong)Math.Max(1, Math.Round(1e9 / BaudRate));

        private void WriteTx(byte value)
        {
            if(txFifo.Count >= Depth)
            {
                return;     // lost (no TX overrun flag)
            }
            txFifo.Enqueue(value);
            ClearRaw(0, 1u << 12);      // EOT
            if(!FifoMode)
            {
                ClearRaw(0, 1u << 11);  // TXINT cleared by the write
            }
            StartShift();
            Evaluate();
        }

        private void StartShift()
        {
            if(shifting || txFifo.Count == 0 || !Enabled || !Bit(ctl0, 4))
            {
                return;
            }
            shiftChar = txFifo.Dequeue();
            shifting = true;
            shifter.Limit = (ulong)CharBits * BitTimeNs;
            shifter.Value = 0;
            shifter.Enabled = true;
            TxLevelChanged();
        }

        private void ShiftDone()
        {
            shifting = false;
            var mask = (byte)((1 << (5 + (int)((lcrh >> 4) & 3))) - 1);
            var c = (byte)(shiftChar & mask);
            if(Bit(ctl0, 2))
            {
                Receive(c, 0);
            }
            else
            {
                CharReceived?.Invoke(c);
            }
            if(txFifo.Count == 0)
            {
                SetRaw(0, 1u << 12);    // EOT
            }
            StartShift();
            Evaluate();
        }

        private void Receive(byte c, uint errors)
        {
            if(!Enabled || !Bit(ctl0, 3))
            {
                return;
            }
            if(rxFifo.Count >= Depth)
            {
                // the oldest is overwritten with the new data
                rxFifo.Dequeue();
                errors |= 0x800;
                SetRaw(0, 1u << 4);
            }
            if((errors & 0x100) != 0)
            {
                SetRaw(0, 1u << 1);
            }
            if((errors & 0x200) != 0)
            {
                SetRaw(0, 1u << 2);
            }
            if((errors & 0x400) != 0)
            {
                SetRaw(0, 1u << 3);
            }
            if((errors & 0x1000) != 0)
            {
                SetRaw(0, 1u << 17);
            }
            rxFifo.Enqueue((uint)c | errors);
            var level = RxLevel;
            if(rxFifo.Count == level || (!FifoMode))
            {
                SetRaw(0, 1u << 10);    // RXINT reaching the level
            }
            RestartTimeout();
            Evaluate();
        }

        private uint ReadRx()
        {
            if(rxFifo.Count == 0)
            {
                return 0;
            }
            var v = rxFifo.Dequeue();
            if(!FifoMode || rxFifo.Count < RxLevel)
            {
                ClearRaw(0, 1u << 10);
            }
            if(rxFifo.Count == 0)
            {
                ClearRaw(0, 1u << 0);
                timeout.Enabled = false;
            }
            else
            {
                RestartTimeout();
            }
            Evaluate();
            return v;
        }

        private int RxLevel
        {
            get
            {
                switch((ifls >> 4) & 7)
                {
                case 2: return 2;
                case 3: return 3;
                case 4: case 5: return 4;
                default: return 1;      // 1/4, >= 1 entry
                }
            }
        }

        private int TxLevel
        {
            get
            {
                switch(ifls & 7)
                {
                case 1: return 1;       // 3/4 empty
                case 2: return 2;       // 1/2
                case 3: return 3;       // 1/4
                case 5: return 0;       // empty
                default: return 3;      // >= 1 free
                }
            }
        }

        private void TxLevelChanged()
        {
            if(!FifoMode)
            {
                if(txFifo.Count == 0)
                {
                    SetRaw(0, 1u << 11);
                }
                return;
            }
            var above = txFifo.Count > TxLevel;
            if(txAbove && !above)
            {
                SetRaw(0, 1u << 11);    // fell through the level
            }
            txAbove = above;
        }

        private void RestartTimeout()
        {
            var sel = (ifls >> 8) & 0xF;
            if(sel == 0)
            {
                timeout.Enabled = false;
                return;
            }
            timeout.Limit = sel * BitTimeNs;
            timeout.Value = 0;
            timeout.Enabled = true;
        }

        /// <summary>DMA triggers follow the RX/TX conditions as levels.</summary>
        private void Evaluate()
        {
            if(FifoMode ? txFifo.Count > TxLevel : txFifo.Count > 0)
            {
                txAbove = true;
            }
            if(Enabled && Bit(ctl0, 4) && (FifoMode ? txFifo.Count <= TxLevel : txFifo.Count == 0) && (Mask(2) & (1u << 11)) != 0)
            {
                SetRaw(2, 1u << 11);
            }
            if(rxFifo.Count > 0 && (rxFifo.Count >= RxLevel || !FifoMode) && (Mask(1) & (1u << 10)) != 0)
            {
                SetRaw(1, 1u << 10);
            }
        }

        private uint clksel, clkdiv, clkdiv2, ctl0, lcrh, ifls, ibrd, fbrd, gfctl, lincnt, linctl, linc0, linc1, irctl, amask, addr;
        private uint pendingErrors;
        private bool shifting, txAbove;
        private byte shiftChar;
        private readonly Queue<byte> txFifo = new Queue<byte>();
        private readonly Queue<uint> rxFifo = new Queue<uint>();
        private readonly LimitTimer shifter, timeout, receiver;
        private readonly Queue<Tuple<byte, uint>> line = new Queue<Tuple<byte, uint>>();
        private bool receiving;
    }
}
