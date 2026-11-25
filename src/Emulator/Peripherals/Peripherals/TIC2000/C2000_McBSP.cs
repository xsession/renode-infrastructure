//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.TIC2000
{
    /// <summary>
    /// McBSP (0x5000, 0x24 words): DRR2/1, DXR2/1, SPCR2/1, RCR2/1, XCR2/1, SRGR2/1, MCR2/1, the
    /// channel enable registers, PCR and MFFINT.
    ///
    /// Words of 8, 12, 16, 20, 24 or 32 bits (phase 1 word length) are shifted at the sample rate
    /// generator clock CLKG = LSPCLK / (CLKGDV + 1); a word takes (bits + data delay) CLKG periods,
    /// or FPER + 1 when the frame-sync generator runs (FSGM = 1). Writing DXR1 (after DXR2 for
    /// words over 16 bits) clears XRDY; the word moves to the shift register when it is free
    /// (XRDY again). With DLB (digital loopback) the word is received, otherwise it goes to
    /// <see cref="WordTransmitted"/>; <see cref="ReceiveWord"/> feeds the receiver. Received
    /// words set RRDY (one more is held in RBR, a third sets RFULL and is lost); reading DRR1
    /// clears RRDY. RJUST selects zero fill, sign extension or left justification.
    /// XRDY and RRDY rising edges pulse MXEVT/MREVT (DMA) and, with MFFINT.XINT/RINT, MXINT/MRINT.
    /// Not modelled: multichannel selection, companding, two-phase frames, external clocks and
    /// frame syncs (the generator timing is used in every mode).
    /// </summary>
    public class C2000_McBSP : C2000_Peripheral
    {
        public C2000_McBSP(IMachine machine) : base(machine, 0x24)
        {
            MRINT = new GPIO();
            MXINT = new GPIO();
            MREVT = new GPIO();
            MXEVT = new GPIO();
            shifter = new LimitTimer(machine.ClockSource, 1000000000, this, "xsr", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            shifter.LimitReached += ShiftDone;
            Reset();
        }

        public GPIO MRINT { get; }
        public GPIO MXINT { get; }
        public GPIO MREVT { get; }
        public GPIO MXEVT { get; }

        [field: Transient]
        public event Action<uint> WordTransmitted;

        public int WordBits => Length((xcr1 >> 5) & 7);

        public override void Reset()
        {
            spcr1 = spcr2 = 0;
            rcr1 = rcr2 = xcr1 = xcr2 = 0;
            srgr1 = 1;
            srgr2 = 0x2000;
            mcr1 = mcr2 = pcr = 0;
            Array.Clear(cer, 0, cer.Length);
            mffint = 0;
            drr = 0;
            dxr2 = 0;
            dxrFull = false;
            xsrBusy = false;
            rbr = null;
            rrdy = rfull = false;
            shifter.Enabled = false;
        }

        /// <summary>A word arriving on DR (ignored in loopback or while the receiver is reset).</summary>
        public void ReceiveWord(uint value)
        {
            if(Bit(spcr1, 15))
            {
                return;
            }
            Receive(value);
        }

        protected override ushort Read(int word)
        {
            switch(word)
            {
            case 0x00: return (ushort)(drr >> 16);
            case 0x01:
                var v = (ushort)drr;
                if(rrdy)
                {
                    rrdy = false;
                    if(rbr.HasValue)
                    {
                        var held = rbr.Value;
                        rbr = null;
                        rfull = false;
                        Deliver(held);
                    }
                }
                return v;
            case 0x02: return dxr2;
            case 0x03: return dxr1;
            case 0x04: return (ushort)(spcr2 | (XReady ? 2 : 0) | (XEmpty ? 0 : 4));
            case 0x05: return (ushort)(spcr1 | (rrdy ? 2 : 0) | (rfull ? 4 : 0));
            case 0x06: return rcr2;
            case 0x07: return rcr1;
            case 0x08: return xcr2;
            case 0x09: return xcr1;
            case 0x0A: return srgr2;
            case 0x0B: return srgr1;
            case 0x0C: return mcr2;
            case 0x0D: return mcr1;
            case 0x12: return pcr;
            case 0x23: return mffint;
            default:
                if(word >= 0x0E && word <= 0x1E)
                {
                    return cer[word - 0x0E];
                }
                return 0;
            }
        }

        protected override void Write(int word, ushort value)
        {
            switch(word)
            {
            case 0x02: dxr2 = value; break;
            case 0x03:
                dxr1 = value;
                if(Bit(spcr2, 0))
                {
                    dxrFull = true;
                    Load();
                }
                break;
            case 0x04:
            {
                var wasX = Bit(spcr2, 0);
                spcr2 = (ushort)(value & 0x03F9);
                if(!Bit(spcr2, 0))
                {
                    dxrFull = false;
                    xsrBusy = false;
                    shifter.Enabled = false;
                }
                else if(!wasX && XReady)
                {
                    TxReadyEdge();      // leaving reset: XRDY rises
                }
                break;
            }
            case 0x05:
                spcr1 = (ushort)(value & 0xF8F9);
                if(!Bit(spcr1, 0))
                {
                    rrdy = rfull = false;
                    rbr = null;
                }
                break;
            case 0x06: rcr2 = value; break;
            case 0x07: rcr1 = (ushort)(value & 0x7FE0); break;
            case 0x08: xcr2 = value; break;
            case 0x09: xcr1 = (ushort)(value & 0x7FE0); break;
            case 0x0A: srgr2 = (ushort)(value & 0xBFFF); break;
            case 0x0B: srgr1 = value; break;
            case 0x0C: mcr2 = (ushort)(value & 0x03FF); break;
            case 0x0D: mcr1 = (ushort)(value & 0x03FD); break;
            case 0x12: pcr = (ushort)(value & 0x0F8F); break;
            case 0x23: mffint = (ushort)(value & 5); break;
            default:
                if(word >= 0x0E && word <= 0x1E)
                {
                    cer[word - 0x0E] = value;
                }
                break;
            }
        }

        private bool XReady => Bit(spcr2, 0) && !dxrFull;
        private bool XEmpty => !dxrFull && !xsrBusy;

        private static int Length(int code)
        {
            switch(code)
            {
            case 0: return 8;
            case 1: return 12;
            case 2: return 16;
            case 3: return 20;
            case 4: return 24;
            default: return 32;
            }
        }

        private void Load()
        {
            if(xsrBusy || !dxrFull)
            {
                return;
            }
            var bits = WordBits;
            var w = ((uint)dxr2 << 16) | dxr1;
            xsr = bits >= 32 ? w : w & ((1u << bits) - 1);
            dxrFull = false;
            xsrBusy = true;
            var clkg = Math.Max(1.0, LspClk / ((srgr1 & 0xFF) + 1.0));
            var cycles = bits + (xcr2 & 3);
            if(Bit(srgr2, 12))
            {
                cycles = Math.Max(cycles, (srgr2 & 0xFFF) + 1);
            }
            shifter.Limit = (ulong)Math.Max(1, Math.Round(cycles * 1e9 / clkg));
            shifter.Value = 0;
            shifter.Enabled = true;
            TxReadyEdge();
        }

        private void ShiftDone()
        {
            xsrBusy = false;
            var w = xsr;
            if(Bit(spcr1, 15))
            {
                Receive(w);
            }
            else
            {
                WordTransmitted?.Invoke(w);
            }
            Load();
        }

        // A DMA channel driven by MXEVT/MREVT writes DXR / reads DRR inside the pulse, which can
        // raise the next event while the GPIO is still high: such edges are queued and pulsed
        // after the current one.
        private void TxReadyEdge()
        {
            if(inTxEdge)
            {
                txEdgePending = true;
                return;
            }
            inTxEdge = true;
            try
            {
                do
                {
                    txEdgePending = false;
                    MXEVT.Blink();
                    if(Bit(mffint, 0))
                    {
                        MXINT.Blink();
                    }
                }
                while(txEdgePending);
            }
            finally
            {
                inTxEdge = false;
            }
        }

        private void RxReadyEdge()
        {
            if(inRxEdge)
            {
                rxEdgePending = true;
                return;
            }
            inRxEdge = true;
            try
            {
                do
                {
                    rxEdgePending = false;
                    MREVT.Blink();
                    if(Bit(mffint, 2))
                    {
                        MRINT.Blink();
                    }
                }
                while(rxEdgePending);
            }
            finally
            {
                inRxEdge = false;
            }
        }

        private void Receive(uint w)
        {
            if(!Bit(spcr1, 0))
            {
                return;
            }
            var bits = Length((rcr1 >> 5) & 7);
            w = bits >= 32 ? w : w & ((1u << bits) - 1);
            if(!rrdy)
            {
                Deliver(w);
            }
            else if(!rbr.HasValue)
            {
                rbr = w;
            }
            else
            {
                rfull = true;
            }
        }

        private void Deliver(uint w)
        {
            var bits = Length((rcr1 >> 5) & 7);
            switch((spcr1 >> 13) & 3)
            {
            case 1:
                drr = bits >= 32 ? w : (uint)(((int)(w << (32 - bits))) >> (32 - bits));
                break;
            case 2:
                drr = bits >= 32 ? w : w << (32 - bits);
                break;
            default:
                drr = w;
                break;
            }
            rrdy = true;
            RxReadyEdge();
        }

        private ushort spcr1, spcr2, rcr1, rcr2, xcr1, xcr2, srgr1, srgr2, mcr1, mcr2, pcr, mffint, dxr1, dxr2;
        private readonly ushort[] cer = new ushort[0x11];
        private uint drr, xsr;
        private uint? rbr;
        private bool dxrFull, xsrBusy, rrdy, rfull, inTxEdge, txEdgePending, inRxEdge, rxEdgePending;
        private readonly LimitTimer shifter;
    }
}
