//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Linq;
using System.Collections.Generic;
using System.Collections.ObjectModel;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.TIC2000
{
    /// <summary>
    /// Enhanced PWM (type 1, with HRPWM registers), 0x40 words.
    ///
    /// Time base: TBCLK = SYSCLKOUT / (HSPCLKDIV x CLKDIV), running while the system's
    /// PCLKCR0.TBCLKSYNC is set; CTRMODE up (period TBPRD + 1), down, up-down (2 TBPRD) or frozen.
    /// The counter is evaluated at events only: the next of CTR = 0, PRD, CMPA, CMPB is scheduled
    /// (TBCTR reads interpolate). TBPRD and CMPA/CMPB use shadow registers (PRDLD, SHDWxMODE,
    /// LOADxMODE). Sync: input 0 (SYNCI, from the previous ePWM or EPWMSYNCI) loads TBPHS when
    /// PHSEN (PHSDIR for up-down), SWFSYNC forces it; SYNCO per SYNCOSEL (pass-through, CTR = 0,
    /// CTR = CMPB).
    ///
    /// Action qualifier (AQCTLA/B: ZRO, PRD, CAU, CAD, CBU, CBD; none/clear/set/toggle) with the
    /// TRM priorities for simultaneous events, one-time (AQSFRC) and continuous (AQCSFRC) software
    /// forcing. Dead band (DBCTL OUT_MODE, POLSEL, IN_MODE; DBRED/DBFED in TBCLK, HALFCYCLE)
    /// delays the edges. Trip zone: inputs 1-6 (TZ1-TZ6, active low) and the digital-compare events
    /// (DCTRIPSEL/TZDCSEL from TZ1-3 and COMP1-3 OUT, inputs 8-10) cause one-shot (latched until
    /// TZCLR) or cycle-by-cycle (cleared at CTR = 0) trips forcing A/B per TZCTL; TZINT.
    /// Event trigger: ETSEL/ETPS prescale INT (every 1-3 events, a new one only after ETFLG.INT is
    /// cleared) and SOCA/SOCB (pulses to the ADC). Outputs: A, B (pins), INT, TZINT, SOCA, SOCB,
    /// SYNCO. Chopper (PCCTL) and HRPWM fine edges change <see cref="DutyCycleA"/>/<see cref="DutyCycleB"/>
    /// accounting only (no chopped pin edges). <see cref="SimulateEdges"/> = false keeps only the
    /// events that are needed (interrupts, SOC, sync), for speed; <c>minEdgePeriod</c> > 0 does that
    /// automatically for periods shorter than that many TBCLKs (MHz PWM, where per-edge events would stall).
    /// <c>size</c> 0x80 (F28M35x) adds the 0x40-0x7F registers: the mirrors TBPHSM, TBPRDM2, CMPAM2, CMPBM, ETCLRM,
    /// TZCLRM, AQCTLAM/BM, AQSFRCM, AQCSFRCM act on their base registers; the rest is stored.
    /// <c>tripInputSelect</c> (F28M35x): DCTRIPSEL code n selects TRIPIN(n + 1), TRIPIN1-3 being TZ1-3 and TRIPIN4-12
    /// the GPIO inputs 20-28 (GPTRIP4-12SEL pin levels) instead of the F2806x TZ1-3/COMP1-3 coding.
    /// MEP calibration (used by TI's SFO V7 library, undocumented registers): HRPWR (word 0x21) bit 2 starts a
    /// calibration count over HRCAL (word 0x22) cycles into words 0x24/0x25, done at once (bit 4, busy, reads 0).
    /// SFO V7 runs it at HRCAL = 80 and 200 and computes 240 / (65535 (1/c200 - 1/c80)); the count is
    /// 65535 x <c>mepStepsPerCycle</c> / (2 HRCAL), so SFO() finds <c>mepStepsPerCycle</c> (44: 150 ps steps at
    /// 150 MHz) as MEP_ScaleFactor.
    /// </summary>
    public class C2000_EPWM : C2000_Peripheral, IGPIOReceiver
    {
        public C2000_EPWM(IMachine machine, int mepStepsPerCycle = 44, int minEdgePeriod = 0, int size = 0x40,
            bool tripInputSelect = false) : base(machine, size)
        {
            this.tripInputSelect = tripInputSelect;
            MinEdgePeriod = minEdgePeriod;
            this.mepStepsPerCycle = mepStepsPerCycle;
            A = new GPIO();
            B = new GPIO();
            INT = new GPIO();
            TZINT = new GPIO();
            SOCA = new GPIO();
            SOCB = new GPIO();
            SYNCO = new GPIO();
            timer = new LimitTimer(machine.ClockSource, 1, this, "tb", limit: 0x100000000UL, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            timer.LimitReached += OnTimer;
            Reset();
        }

        public GPIO A { get; }
        public GPIO B { get; }
        public GPIO INT { get; }
        public GPIO TZINT { get; }
        public GPIO SOCA { get; }
        public GPIO SOCB { get; }
        public GPIO SYNCO { get; }

        public bool SimulateEdges { get; set; } = true;

        /// <summary>Pin edges are not simulated for periods shorter than this many TBCLKs (0: always simulated).</summary>
        public int MinEdgePeriod { get; set; }

        /// <summary>PWM frequency (Hz) from the time base.</summary>
        public double Frequency
        {
            get
            {
                var mode = tbctl & 3;
                if(mode == 3 || prd == 0)
                {
                    return 0;
                }
                return TbClk / (mode == 2 ? 2.0 * prd : prd + 1.0);
            }
        }

        /// <summary>Fraction of the last full period output A was high (measured).</summary>
        public double DutyCycleA => duty[0];
        public double DutyCycleB => duty[1];

        public override void Reset()
        {
            tbctl = 0x0083;     // CTRMODE stop/freeze, HSPCLKDIV /2 (reset value 0x0083)
            tbsts = 0;
            tbphs = 0;
            ctr = 0;
            prd = prdShadow = 0;
            prdhr = 0;
            cmpctl = 0;
            cmpa = cmpaShadow = 0;
            cmpahr = 0;
            cmpb = cmpbShadow = 0;
            aqctl[0] = aqctl[1] = 0;
            aqsfrc = aqcsfrc = 0;
            dbctl = 0;
            dbred = dbfed = 0;
            tzsel = tzdcsel = tzctl = tzeint = tzflg = 0;
            etsel = etps = etflg = 0;
            pcctl = 0;
            hrcnfg = hrpwr = hrpctl = 0;
            hrcal = 0;
            hrcalCount = 0;
            hrmstep = 60;
            dctripsel = dcactl = dcbctl = dcfctl = dccapctl = dcfoffset = dcfwindow = 0;
            dccap = 0;
            dir = 1;
            aq[0] = aq[1] = false;
            outLevel[0] = outLevel[1] = false;
            Array.Clear(tzIn, 0, tzIn.Length);
            for(var i = 0; i < tzIn.Length; i++)
            {
                tzIn[i] = true;     // trip inputs are active low
            }
            Array.Clear(cmpIn, 0, cmpIn.Length);
            intCount = socaCount = sobCount = 0;
            highTime[0] = highTime[1] = 0;
            lastEdge[0] = lastEdge[1] = 0;
            duty[0] = duty[1] = 0;
            periodStart = 0;
            timer.Enabled = false;
            A.Unset();
            B.Unset();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                if(value)
                {
                    Sync();
                }
                return;
            }
            if(number >= 1 && number <= 6)
            {
                tzIn[number - 1] = value;
                if(!value)
                {
                    TripInput(number - 1);
                }
                DigitalCompare();
                return;
            }
            if(number >= 20 && number <= 28)
            {
                tripIn[number - 16] = value;       // TRIPIN4-12 (F28M35x GPTRIPnSEL pins)
                DigitalCompare();
                return;
            }
            if(number >= 8 && number <= 10)
            {
                cmpIn[number - 8] = value;
                DigitalCompare();
            }
        }

        protected override void OnSystemConnected()
        {
            System.ClockChanged += Reschedule;
            System.TimeBaseSyncChanged += Reschedule;
        }

        protected override ushort Read(int word)
        {
            if(word >= 0x40)
            {
                var m = Mirror(word);
                return m >= 0 ? Read(m) : extra[word - 0x40];
            }
            switch(word)
            {
            case 0x00: return tbctl;
            case 0x01: return (ushort)(tbsts | (dir > 0 ? 1 : 0));
            case 0x02: return tbphsHr;
            case 0x03: return tbphs;
            case 0x04: return CurrentCounter();
            case 0x05: return Bit(tbctl, 3) ? prd : prdShadow;
            case 0x06: return prdhr;
            case 0x07: return (ushort)(cmpctl | (shadowAFull ? 0x100 : 0) | (shadowBFull ? 0x200 : 0));
            case 0x08: return cmpahr;
            case 0x09: return Bit(cmpctl, 4) ? cmpa : cmpaShadow;
            case 0x0A: return Bit(cmpctl, 6) ? cmpb : cmpbShadow;
            case 0x0B: return aqctl[0];
            case 0x0C: return aqctl[1];
            case 0x0D: return aqsfrc;
            case 0x0E: return aqcsfrc;
            case 0x0F: return dbctl;
            case 0x10: return dbred;
            case 0x11: return dbfed;
            case 0x12: return tzsel;
            case 0x13: return tzdcsel;
            case 0x14: return tzctl;
            case 0x15: return tzeint;
            case 0x16: return tzflg;
            case 0x19: return etsel;
            case 0x1A: return (ushort)(etps | (intCount << 2) | (socaCount << 10) | (sobCount << 14));
            case 0x1B: return etflg;
            case 0x1E: return pcctl;
            case 0x20: return hrcnfg;
            case 0x21: return hrpwr;
            case 0x22: return hrcal;
            case 0x24: return (ushort)hrcalCount;
            case 0x25: return (ushort)(hrcalCount >> 16);
            case 0x26: return hrmstep;
            case 0x28: return hrpctl;
            case 0x2A: return prdhr;
            case 0x2B: return prd;
            case 0x2C: return cmpahr;
            case 0x2D: return cmpa;
            case 0x30: return dctripsel;
            case 0x31: return dcactl;
            case 0x32: return dcbctl;
            case 0x33: return dcfctl;
            case 0x34: return dccapctl;
            case 0x35: return dcfoffset;
            case 0x37: return dcfwindow;
            case 0x39: return dccap;
            default: return 0;
            }
        }

        protected override void Write(int word, ushort value)
        {
            if(word >= 0x40)
            {
                var m = Mirror(word);
                if(m >= 0)
                {
                    Write(m, value);
                }
                else if(Eallow || word < 0x48 || word > 0x4F)
                {
                    extra[word - 0x40] = value;     // TBCTL2, CMPCTL2, CMPC/D, DCxyTRIPSEL, ETxxPS...: stored only
                }
                return;
            }
            var eallowOnly = word >= 0x12 && word <= 0x18 && word != 0x17 && word != 0x18 || (word >= 0x30 && word <= 0x38)
                             || word == 0x20 || word == 0x21 || word == 0x28;
            if(eallowOnly && !Eallow)
            {
                return;
            }
            switch(word)
            {
            case 0x00:
                Settle();
                tbctl = (ushort)(value & 0xFFBF);
                if(Bit(value, 6))
                {
                    Sync(true);     // SWFSYNC
                }
                Reschedule();
                break;
            case 0x02: tbphsHr = value; break;
            case 0x03: tbphs = value; break;
            case 0x04: Settle(); ctr = value; Reschedule(); break;
            case 0x05:
            case 0x2B:
                Settle();
                if(Bit(tbctl, 3) || word == 0x2B)
                {
                    prd = prdShadow = value;     // immediate load (PRDLD = 1)
                }
                else
                {
                    prdShadow = value;
                    prdPending = true;
                    if(prd == 0)
                    {
                        prd = value;            // counter stopped at 0 loads at the next zero: load now
                        prdPending = false;
                    }
                }
                Reschedule();
                break;
            case 0x06: case 0x2A: prdhr = value; break;
            case 0x07: cmpctl = (ushort)(value & 0x005F); break;
            case 0x08: case 0x2C: cmpahr = value; break;
            case 0x09:
            case 0x2D:
                Settle();
                if(Bit(cmpctl, 4))
                {
                    cmpa = value;
                }
                else
                {
                    cmpaShadow = value;
                    shadowAFull = true;
                }
                Reschedule();
                break;
            case 0x0A:
                Settle();
                if(Bit(cmpctl, 6))
                {
                    cmpb = value;
                }
                else
                {
                    cmpbShadow = value;
                    shadowBFull = true;
                }
                Reschedule();
                break;
            case 0x0B: aqctl[0] = (ushort)(value & 0x0FFF); break;
            case 0x0C: aqctl[1] = (ushort)(value & 0x0FFF); break;
            case 0x0D:
                aqsfrc = (ushort)(value & 0x00DB);
                if(Bit(value, 2))
                {
                    Apply(0, value & 3);        // OTSFA one-time force
                }
                if(Bit(value, 5))
                {
                    Apply(1, (value >> 3) & 3); // OTSFB
                }
                UpdateOutputs();
                break;
            case 0x0E: aqcsfrc = (ushort)(value & 0x0F); UpdateOutputs(); break;
            case 0x0F: dbctl = (ushort)(value & 0x803F); UpdateOutputs(); break;
            case 0x10: dbred = (ushort)(value & 0x3FF); break;
            case 0x11: dbfed = (ushort)(value & 0x3FF); break;
            case 0x12: tzsel = value; break;
            case 0x13: tzdcsel = (ushort)(value & 0x0FFF); break;
            case 0x14: tzctl = (ushort)(value & 0x0FFF); UpdateOutputs(); break;
            case 0x15: tzeint = (ushort)(value & 0x7E); break;
            case 0x17:
                // TZCLR: INT (0), CBC (1), OST (2), DC events (3-6)
                tzflg &= (ushort)~(value & 0x7F);
                if(Bit(value, 0))
                {
                    tzIntPending = false;
                    if((tzflg & tzeint & 0x7E) != 0)
                    {
                        RaiseTz();
                    }
                }
                UpdateOutputs();
                break;
            case 0x18:
                // TZFRC
                if(Bit(value, 1))
                {
                    Trip(false, 1);
                }
                if(Bit(value, 2))
                {
                    Trip(true, 2);
                }
                for(var k = 3; k <= 6; k++)
                {
                    if(Bit(value, k))
                    {
                        tzflg |= (ushort)(1 << k);
                    }
                }
                break;
            case 0x19: etsel = (ushort)(value & 0xFF0F); Reschedule(); break;
            case 0x1A: etps = (ushort)(value & 0x3303); break;
            case 0x1C:
                etflg &= (ushort)~(value & 0xD);
                if(Bit(value, 0))
                {
                    intCount = 0;
                }
                break;
            case 0x1D:
                if(Bit(value, 0))
                {
                    EtInt(true);
                }
                if(Bit(value, 2))
                {
                    etflg |= 4;
                    SOCA.Blink();
                }
                if(Bit(value, 3))
                {
                    etflg |= 8;
                    SOCB.Blink();
                }
                break;
            case 0x1E: pcctl = (ushort)(value & 0x07FF); break;
            case 0x20: hrcnfg = value; break;
            case 0x21:
                // MEP calibration as the SFO V7 library uses it (undocumented): bit 2 starts a count over HRCAL
                // (word 0x22) cycles into words 0x24/0x25, inversely proportional to HRCAL (see the class
                // summary); bit 4 is busy, and the count completes at once, so it reads 0
                if(Bit(value, 2) && !Bit(hrpwr, 2))
                {
                    hrcalCount = hrcal == 0 ? 0xFFFFu
                        : (uint)Math.Min(0xFFFF, Math.Round(65535.0 * mepStepsPerCycle / (2.0 * hrcal)));
                }
                hrpwr = (ushort)(value & ~0x10);
                break;
            case 0x22: hrcal = value; break;
            case 0x24: hrcalCount = (hrcalCount & 0xFFFF0000) | value; break;
            case 0x25: hrcalCount = (hrcalCount & 0xFFFF) | ((uint)value << 16); break;
            case 0x28: hrpctl = value; break;
            case 0x30: dctripsel = value; DigitalCompare(); break;
            case 0x31: dcactl = (ushort)(value & 0x030F); break;
            case 0x32: dcbctl = (ushort)(value & 0x030F); break;
            case 0x33: dcfctl = value; break;
            case 0x34: dccapctl = value; break;
            case 0x35: dcfoffset = value; break;
            case 0x37: dcfwindow = value; break;
            }
        }

        // ---------------------------------------------------------------- time base

        private double TbClk
        {
            get
            {
                var hsp = (tbctl >> 7) & 7;
                var hspDiv = hsp == 0 ? 1 : 2 * hsp;
                var clkDiv = 1 << ((tbctl >> 10) & 7);
                return (double)SysClk / (hspDiv * clkDiv);
            }
        }

        private bool Running => (tbctl & 3) != 3 && (System == null || System.TimeBaseSync) && Clocked;

        /// <summary>Bring ctr/dir up to now (from the scheduled timer's progress).</summary>
        private void Settle()
        {
            if(!timer.Enabled)
            {
                return;
            }
            SyncTime(machine);
            var elapsed = (long)timer.Value;
            timer.Enabled = false;
            if(elapsed > 0)
            {
                Move(elapsed);
            }
        }

        private ushort CurrentCounter()
        {
            if(!timer.Enabled)
            {
                return ctr;
            }
            SyncTime(machine);
            var saveCtr = ctr;
            var saveDir = dir;
            Move((long)timer.Value);
            var v = ctr;
            ctr = saveCtr;
            dir = saveDir;
            return v;
        }

        /// <summary>Advance the counter by n ticks (no event processing).</summary>
        private void Move(long n)
        {
            var mode = tbctl & 3;
            long p = prd;
            if(mode == 0)
            {
                ctr = (ushort)((ctr + n) % (p + 1));
                dir = 1;
            }
            else if(mode == 1)
            {
                var pos = (p - ctr + n) % (p + 1);
                ctr = (ushort)(p - pos);
                dir = -1;
            }
            else if(mode == 2)
            {
                if(p == 0)
                {
                    ctr = 0;
                    return;
                }
                var pos = (dir > 0 ? ctr : 2 * p - ctr) + n;
                pos %= 2 * p;
                if(pos < p)
                {
                    ctr = (ushort)pos;
                    dir = 1;
                }
                else
                {
                    ctr = (ushort)(2 * p - pos);
                    dir = -1;
                }
            }
        }

        /// <summary>Ticks to the next event target from the current state (at least 1).</summary>
        private long NextDistance()
        {
            var mode = tbctl & 3;
            long p = prd;
            long c = ctr;
            var targets = new[] { 0L, p, cmpa, cmpb };
            long best = long.MaxValue;
            foreach(var t in targets)
            {
                if(t > p)
                {
                    continue;
                }
                long d;
                if(mode == 0)
                {
                    d = t > c ? t - c : (p + 1 - c) + t;
                }
                else if(mode == 1)
                {
                    d = t < c ? c - t : c + 1 + (p - t);
                }
                else
                {
                    if(p == 0)
                    {
                        return long.MaxValue;
                    }
                    var pos = dir > 0 ? c : 2 * p - c;
                    var best2 = long.MaxValue;
                    foreach(var pt in new[] { t, 2 * p - t })
                    {
                        var dd = ((pt % (2 * p)) - pos + 2 * p) % (2 * p);
                        if(dd == 0)
                        {
                            dd = 2 * p;
                        }
                        best2 = Math.Min(best2, dd);
                    }
                    d = best2;
                }
                if(d <= 0)
                {
                    d += mode == 2 ? 2 * p : p + 1;
                }
                best = Math.Min(best, d);
            }
            return Math.Max(1, best);
        }

        // pin edges are simulated unless switched off or the period is below minEdgePeriod TBCLKs
        private bool EdgesOn => SimulateEdges && (MinEdgePeriod <= 0 || prd + 1 >= MinEdgePeriod);

        private bool NeedsEvents =>
            EdgesOn || Bit(etsel, 3) || Bit(etsel, 11) || Bit(etsel, 15) || ((tbctl >> 4) & 3) == 1 || ((tbctl >> 4) & 3) == 2;

        private void Reschedule()
        {
            Settle();
            timer.Enabled = false;
            if(!Running || !NeedsEvents)
            {
                return;
            }
            var d = NextDistance();
            if(d == long.MaxValue)
            {
                return;
            }
            timer.Frequency = (ulong)Math.Max(1, Math.Round(TbClk));
            timer.Limit = (ulong)d;
            timer.Value = 0;
            timer.Enabled = true;
        }

        private void OnTimer()
        {
            var d = (long)timer.Limit;
            timer.Enabled = false;
            var prevDir = dir;
            var prevCtr = ctr;
            Move(d);
            ProcessEvents(prevCtr, prevDir);
            Reschedule();
        }

        private void ProcessEvents(ushort prevCtr, int prevDir)
        {
            var mode = tbctl & 3;
            var zero = ctr == 0;
            var atPrd = ctr == prd;
            if(mode == 2 && atPrd)
            {
                dir = -1;
            }
            if(mode == 2 && zero)
            {
                dir = 1;
            }
            // shadow loads
            if(zero && prdPending)
            {
                prd = prdShadow;
                prdPending = false;
            }
            var loadA = (cmpctl & 3);
            var loadB = (cmpctl >> 2) & 3;
            if(shadowAFull && !Bit(cmpctl, 4) && ((zero && (loadA == 0 || loadA == 2)) || (atPrd && (loadA == 1 || loadA == 2))))
            {
                cmpa = cmpaShadow;
                shadowAFull = false;
            }
            if(shadowBFull && !Bit(cmpctl, 6) && ((zero && (loadB == 0 || loadB == 2)) || (atPrd && (loadB == 1 || loadB == 2))))
            {
                cmpb = cmpbShadow;
                shadowBFull = false;
            }
            if(zero)
            {
                // cycle-by-cycle trips end at CTR = 0 when the input is gone
                if(Bit(tzflg, 1) && CbcInputsInactive())
                {
                    tzflg &= 0xFFFD;
                    UpdateOutputs();
                }
                MeasurePeriod();
            }
            var counting = mode == 2 ? (zero ? 1 : atPrd ? -1 : dir) : (mode == 1 ? -1 : 1);
            var upCmpA = ctr == cmpa && counting > 0 && cmpa <= prd;
            var downCmpA = ctr == cmpa && counting < 0 && cmpa <= prd;
            var upCmpB = ctr == cmpb && counting > 0 && cmpb <= prd;
            var downCmpB = ctr == cmpb && counting < 0 && cmpb <= prd;
            if(mode == 2)
            {
                // at the turn points the compare counts in the direction before the turn
                if(atPrd && ctr == cmpa) { upCmpA = true; downCmpA = false; }
                if(atPrd && ctr == cmpb) { upCmpB = true; downCmpB = false; }
                if(zero && ctr == cmpa) { downCmpA = true; upCmpA = false; }
                if(zero && ctr == cmpb) { downCmpB = true; upCmpB = false; }
            }
            for(var ch = 0; ch < 2; ch++)
            {
                var q = aqctl[ch];
                // lowest priority first: later actions override
                // TRM action-qualifier priorities, applied lowest first so higher ones win
                int[] order;
                if(mode == 2)
                {
                    order = counting > 0 ? new[] { 6, 10, 0, 4, 8 }     // CAD, CBD, ZRO, CAU, CBU
                                         : new[] { 4, 8, 2, 6, 10 };    // CAU, CBU, PRD, CAD, CBD
                }
                else if(mode == 1)
                {
                    order = new[] { 2, 6, 10, 0 };                       // PRD, CAD, CBD, ZRO
                }
                else
                {
                    order = new[] { 0, 4, 8, 2 };                        // ZRO, CAU, CBU, PRD
                }
                foreach(var shift in order)
                {
                    bool ev;
                    switch(shift)
                    {
                    case 0: ev = zero; break;
                    case 2: ev = atPrd; break;
                    case 4: ev = upCmpA; break;
                    case 6: ev = downCmpA; break;
                    case 8: ev = upCmpB; break;
                    case 10: ev = downCmpB; break;
                    default: ev = false; break;
                    }
                    if(ev)
                    {
                        Apply(ch, (q >> shift) & 3);
                    }
                }
            }
            UpdateOutputs();
            // sync out
            var syncSel = (tbctl >> 4) & 3;
            if((syncSel == 1 && zero) || (syncSel == 2 && ctr == cmpb))
            {
                SYNCO.Blink();
            }
            // event trigger
            EventTrigger(zero, atPrd, upCmpA, downCmpA, upCmpB, downCmpB);
        }

        private void EventTrigger(bool zero, bool atPrd, bool ua, bool da, bool ub, bool db)
        {
            bool Match(int sel)
            {
                switch(sel)
                {
                case 1: return zero;
                case 2: return atPrd;
                case 3: return zero || atPrd;
                case 4: return ua;
                case 5: return da;
                case 6: return ub;
                case 7: return db;
                default: return false;
                }
            }
            if(Bit(etsel, 3) && Match(etsel & 7))
            {
                EtInt(false);
            }
            if(Bit(etsel, 11) && Match((etsel >> 8) & 7))
            {
                var period = (etps >> 8) & 3;
                if(period != 0 && ++socaCount >= period)
                {
                    socaCount = 0;
                    etflg |= 4;
                    SOCA.Blink();
                }
            }
            if(Bit(etsel, 15) && Match((etsel >> 12) & 7))
            {
                var period = (etps >> 12) & 3;
                if(period != 0 && ++sobCount >= period)
                {
                    sobCount = 0;
                    etflg |= 8;
                    SOCB.Blink();
                }
            }
        }

        private void EtInt(bool force)
        {
            if(Bit(etflg, 0))
            {
                return;     // a new interrupt only after ETFLG.INT is cleared
            }
            var period = etps & 3;
            if(!force)
            {
                if(period == 0)
                {
                    return;
                }
                if(++intCount < period)
                {
                    return;
                }
            }
            intCount = 0;
            etflg |= 1;
            INT.Blink();
        }

        private void Sync(bool software = false)
        {
            Settle();
            if(Bit(tbctl, 2))
            {
                ctr = tbphs;
                if((tbctl & 3) == 2)
                {
                    dir = Bit(tbctl, 13) ? 1 : -1;
                }
                tbsts |= 2;     // SYNCI
            }
            if(((tbctl >> 4) & 3) == 0)
            {
                SYNCO.Blink();
            }
            Reschedule();
        }

        // ---------------------------------------------------------------- outputs

        private void Apply(int ch, int action)
        {
            switch(action)
            {
            case 1: aq[ch] = false; break;
            case 2: aq[ch] = true; break;
            case 3: aq[ch] = !aq[ch]; break;
            }
        }

        private void UpdateOutputs()
        {
            // continuous software force
            var a = aq[0];
            var b = aq[1];
            var csfa = aqcsfrc & 3;
            var csfb = (aqcsfrc >> 2) & 3;
            if(csfa == 1) { a = false; } else if(csfa == 2) { a = true; }
            if(csfb == 1) { b = false; } else if(csfb == 2) { b = true; }
            // dead band: the output levels are computed from the source signals; edges are delayed
            var inMode = (dbctl >> 4) & 3;
            var srcRed = (inMode & 1) != 0 ? b : a;
            var srcFed = (inMode & 2) != 0 ? b : a;
            var outMode = dbctl & 3;
            var pol = (dbctl >> 2) & 3;
            bool outA = a, outB = b;
            int delayA = 0, delayB = 0;
            if((outMode & 2) != 0)
            {
                outA = srcRed ^ ((pol & 1) != 0);
                delayA = srcRed ? dbred : 0;
            }
            if((outMode & 1) != 0)
            {
                outB = srcFed ^ ((pol & 2) != 0);
                delayB = !srcFed ? dbfed : 0;
            }
            // trip zone overrides
            if(Bit(tzflg, 1) || Bit(tzflg, 2))
            {
                outA = TripLevel((tzctl & 3), outA);
                outB = TripLevel(((tzctl >> 2) & 3), outB);
                delayA = delayB = 0;
            }
            Drive(0, outA, delayA);
            Drive(1, outB, delayB);
        }

        private static bool TripLevel(int action, bool level)
        {
            switch(action)
            {
            case 1: return true;
            case 2: return false;
            case 0: return false;   // high impedance: shown low
            default: return level;
            }
        }

        private void Drive(int ch, bool level, int delayTicks)
        {
            if(outLevel[ch] == level)
            {
                return;
            }
            outLevel[ch] = level;
            var pin = ch == 0 ? A : B;
            var now = machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds;
            Accumulate(ch, now);
            if(delayTicks > 0 && EdgesOn)
            {
                var seconds = delayTicks / Math.Max(1.0, TbClk) * (Bit(dbctl, 15) ? 0.5 : 1.0);
                machine.ScheduleAction(TimeInterval.FromSeconds(seconds), _ => { if(outLevel[ch] == level) { pin.Set(level); } });
            }
            else if(EdgesOn)
            {
                pin.Set(level);
            }
        }

        private void Accumulate(int ch, double now)
        {
            if(!outLevel[ch])
            {
                // it was high until now
                highTime[ch] += now - lastEdge[ch];
            }
            lastEdge[ch] = now;
        }

        private void MeasurePeriod()
        {
            var now = machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds;
            var length = now - periodStart;
            if(length > 0)
            {
                for(var ch = 0; ch < 2; ch++)
                {
                    if(outLevel[ch])
                    {
                        highTime[ch] += now - lastEdge[ch];
                    }
                    lastEdge[ch] = now;
                    duty[ch] = Math.Max(0, Math.Min(1, highTime[ch] / length));
                    highTime[ch] = 0;
                }
            }
            periodStart = now;
        }

        // ---------------------------------------------------------------- trip zones

        private void TripInput(int tz)
        {
            if(Bit(tzsel, 8 + tz))
            {
                Trip(true, 2);
            }
            if(Bit(tzsel, tz))
            {
                Trip(false, 1);
            }
        }

        private bool CbcInputsInactive()
        {
            for(var i = 0; i < 6; i++)
            {
                if(Bit(tzsel, i) && !tzIn[i])
                {
                    return false;
                }
            }
            return true;
        }

        private void Trip(bool oneShot, int flagBit)
        {
            tzflg |= (ushort)(1 << flagBit);
            UpdateOutputs();
            if(Bit(tzeint, flagBit))
            {
                RaiseTz();
            }
        }

        private void RaiseTz()
        {
            if(tzIntPending)
            {
                return;
            }
            tzIntPending = true;
            tzflg |= 1;
            TZINT.Blink();
        }

        // F28M35x (0x80-word block, offsets from F28M35x_Epwm.h): mirror registers at 0x60-0x76 act on the base ones
        private static int Mirror(int word)
        {
            switch(word)
            {
            case 0x60: return 0x02;     // TBPHSM: TBPHSHR, TBPHS
            case 0x61: return 0x03;
            case 0x62: return 0x06;     // TBPRDM2: TBPRDHR, TBPRD
            case 0x63: return 0x05;
            case 0x64: return 0x08;     // CMPAM2: CMPAHR, CMPA
            case 0x65: return 0x09;
            case 0x67: return 0x0A;     // CMPBM: CMPBHR (0x66, stored), CMPB
            case 0x70: return 0x1C;     // ETCLRM
            case 0x71: return 0x17;     // TZCLRM
            case 0x73: return 0x0B;     // AQCTLAM
            case 0x74: return 0x0C;     // AQCTLBM
            case 0x75: return 0x0D;     // AQSFRCM
            case 0x76: return 0x0E;     // AQCSFRCM
            default: return -1;
            }
        }

        private readonly ushort[] extra = new ushort[0x40];
        private readonly bool[] tripIn = Enumerable.Repeat(true, 16).ToArray();
        private readonly bool tripInputSelect;

        private bool DcInput(int sel)
        {
            // 0-2 TZ1-3: the TZn pin level (TI's conditions read "DCAH low" for a pulled-low TZ1, e.g. the
            // epwm_dcevent_trip examples); 8-10 COMP1-3 OUT
            if(tripInputSelect)
            {
                // F28M35x DCTRIPSEL: code n = TRIPIN(n + 1); TRIPIN1-3 = TZ1-3, TRIPIN4-12 = GPTRIP4-12SEL pins
                var n = sel + 1;
                return n <= 3 ? tzIn[n - 1] : n <= 12 && tripIn[n];
            }
            if(sel <= 2)
            {
                return tzIn[sel];
            }
            if(sel >= 8 && sel <= 10)
            {
                return cmpIn[sel - 8];
            }
            return false;
        }

        private void DigitalCompare()
        {
            var ah = DcInput(dctripsel & 0xF);
            var al = DcInput((dctripsel >> 4) & 0xF);
            var bh = DcInput((dctripsel >> 8) & 0xF);
            var bl = DcInput((dctripsel >> 12) & 0xF);
            bool Cond(int c, bool h, bool l)
            {
                switch(c)
                {
                case 1: return !h;
                case 2: return h;
                case 3: return !l;
                case 4: return l;
                case 5: return l && !h;
                default: return false;
                }
            }
            var aevt1 = Cond(tzdcsel & 7, ah, al);
            var aevt2 = Cond((tzdcsel >> 3) & 7, ah, al);
            var bevt1 = Cond((tzdcsel >> 6) & 7, bh, bl);
            var bevt2 = Cond((tzdcsel >> 9) & 7, bh, bl);
            void Event(bool active, int flag, int tzselBit, bool oneShot, ushort dcctl, bool evt1)
            {
                if(!active)
                {
                    return;
                }
                tzflg |= (ushort)(1 << flag);
                if(Bit(tzsel, tzselBit))
                {
                    Trip(oneShot, oneShot ? 2 : 1);
                }
                if(Bit(tzeint, flag))
                {
                    RaiseTz();
                }
                if(evt1 && Bit(dcctl, 2))
                {
                    if((etsel & 0x0F00) == 0x0800 || ((etsel >> 8) & 7) == 0)
                    {
                        SOCA.Blink();
                    }
                }
                if(evt1 && Bit(dcctl, 3))
                {
                    Sync();
                }
            }
            Event(aevt1, 3, 14, true, dcactl, true);
            Event(aevt2, 4, 6, false, dcactl, false);
            Event(bevt1, 5, 15, true, dcbctl, true);
            Event(bevt2, 6, 7, false, dcbctl, false);
        }

        private ushort tbctl, tbsts, tbphs, tbphsHr, ctr, prd, prdShadow, prdhr, cmpctl, cmpa, cmpaShadow, cmpahr, cmpb, cmpbShadow;
        private ushort aqsfrc, aqcsfrc, dbctl, dbred, dbfed, tzsel, tzdcsel, tzctl, tzeint, tzflg, etsel, etps, etflg, pcctl;
        private ushort hrcal;
        private uint hrcalCount;
        private readonly int mepStepsPerCycle;
        private ushort hrcnfg, hrpwr, hrmstep, hrpctl, dctripsel, dcactl, dcbctl, dcfctl, dccapctl, dcfoffset, dcfwindow, dccap;
        private readonly ushort[] aqctl = new ushort[2];
        private bool prdPending, shadowAFull, shadowBFull, tzIntPending;
        private int dir;
        private int intCount, socaCount, sobCount;
        private readonly bool[] aq = new bool[2], outLevel = new bool[2];
        private readonly bool[] tzIn = new bool[6], cmpIn = new bool[3];
        private readonly double[] highTime = new double[2], lastEdge = new double[2], duty = new double[2];
        private double periodStart;
        private readonly LimitTimer timer;
    }
}
