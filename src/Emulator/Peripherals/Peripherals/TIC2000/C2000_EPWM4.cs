//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.TIC2000
{
    /// <summary>
    /// ePWM type 4 (F28004x, F2837xD; 0x100 words): time base (up, down, up-down; phase and sync), compare A-D,
    /// action qualifier with the T1/T2 events, dead band, chopper, trip zone, digital compare with blanking window
    /// and counter capture, event trigger with 4-bit prescalers, shadow registers with the per-register load modes,
    /// global load (GLDCTL, one-shot, prescale) and XLINK.
    ///
    /// The counter is not clocked: one timer runs to the next compare, zero or period point, so a period costs a
    /// few events. Outputs A and B are pin levels, INT, TZINT, SOCA, SOCB and SYNCO pulse. Input 0 is the sync input.
    /// Trip inputs 1-15 come from the <see cref="C2000_F28004x_XBAR"/>; TRIPIN1-3 are also TZ1-3, which are active low.
    ///
    /// Digital compare events act while their condition holds (no latching besides TZFLG), filtered by the blanking window
    /// when DCACTL/DCBCTL select the filtered signal. Not modelled: high-resolution edge positions (the HR
    /// registers are stored; see <see cref="C2000_EPWM"/> for the calibration of TI's SFO library), valley switching and the edge
    /// filter, DBCTL.DEDB_MODE, the simultaneous-sync options of TBCTL2 and the register locks.
    /// </summary>
    public class C2000_EPWM4 : C2000_Peripheral, IGPIOReceiver
    {
        public C2000_EPWM4(IMachine machine, C2000_F28004x_XBAR xbar, int index, int mepStepsPerCycle = 66) : base(machine, 0x100)
        {
            this.xbar = xbar;
            this.index = index - 1;
            this.mepStepsPerCycle = mepStepsPerCycle;
            A = new GPIO();
            B = new GPIO();
            INT = new GPIO();
            TZINT = new GPIO();
            SOCA = new GPIO();
            SOCB = new GPIO();
            SYNCO = new GPIO();
            SYNCPER = new GPIO();
            timer = new LimitTimer(machine.ClockSource, 1, this, "tb", limit: 0x100000000UL, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            timer.LimitReached += OnTimer;
            xbar.TripChanged += OnTrip;
            xbar.LinkedWrite += OnLinkedWrite;
            Reset();
        }

        public GPIO A { get; }
        public GPIO B { get; }
        public GPIO INT { get; }
        public GPIO TZINT { get; }
        public GPIO SOCA { get; }
        public GPIO SOCB { get; }
        public GPIO SYNCO { get; }
        /// <summary>EPWMSYNCPER (HRPCTL.PWMSYNCSEL/PWMSYNCSELX) for the comparators and DACs.</summary>
        public GPIO SYNCPER { get; }

        /// <summary>
        /// Signals for the configurable logic blocks: number (0-15 the global multiplexer order: A, A_OE, B, B_OE, CTR = 0, CTR = PRD,
        /// CTRDIR, TBCLK, CTR = CMPA-CMPD, A_AQ, B_AQ, A_DB, B_DB; 16 + s the local multiplexer signal s: 1-4 DCxEVTy, 5-8 DCxH/L,
        /// 9 OST, 10 CBC), level, and the width in seconds of a strobe (0: a level). TBCLK is not reported.
        /// </summary>
        public event Action<int, bool, double> ClbSignal;

        /// <summary>CLB outputs that replace signals: bit 0 A, 2 B (pins), 4 and 5 the action qualifier outputs, 6 and 7 the dead band outputs.</summary>
        public void Override(int enable, int levels)
        {
            if(enable == overrideEnable && (((uint)levels ^ overrideLevels) & overrideEnable) == 0)
            {
                return;
            }
            overrideEnable = (uint)enable;
            overrideLevels = (uint)levels;
            UpdateOutputs();
            for(var ch = 0; ch < 2; ch++)
            {
                (ch == 0 ? A : B).Set(Final(ch, pinLevel[ch]));
            }
        }

        /// <summary>Off: no pin edges (interrupts, triggers and sync still work).</summary>
        public bool SimulateEdges { get; set; } = true;

        /// <summary>PWM frequency (Hz) from the time base.</summary>
        public double Frequency
        {
            get
            {
                var mode = r[TBCTL] & 3;
                return mode == 3 || prd == 0 ? 0 : TbClk / (mode == 2 ? 2.0 * prd : prd + 1.0);
            }
        }

        /// <summary>Fraction of the last full period output A was high (measured, before the chopper).</summary>
        public double DutyCycleA => duty[0];
        public double DutyCycleB => duty[1];

        public override void Reset()
        {
            timer.Enabled = false;
            Array.Clear(r, 0, r.Length);
            r[TBCTL] = 0x0083;
            r[XLINK] = (ushort)(index * 0x1111);
            r[XLINK + 1] = (ushort)(index | (index << 12));
            hrcalCount = 0;
            ctr = prd = 0;
            Array.Clear(cmp, 0, 4);
            Array.Clear(cmpFull, 0, 4);
            Array.Clear(aqctl, 0, 4);
            csf = dbctl = dbred = dbfed = 0;
            prdFull = aqFullA = aqFullB = csfFull = redFull = fedFull = false;
            dir = 1;
            tzIntPending = oneShotLoad = false;
            Array.Clear(aq, 0, 2);
            Array.Clear(outLevel, 0, 2);
            Array.Clear(dcActive, 0, 4);
            blank = false;
            Array.Clear(counts, 0, 3);
            globalCount = 0;
            Array.Clear(highTime, 0, 2);
            Array.Clear(lastEdge, 0, 2);
            Array.Clear(duty, 0, 2);
            periodStart = 0;
            chopSequence[0]++;
            chopSequence[1]++;
            Array.Clear(pinLevel, 0, 2);
            overrideEnable = overrideLevels = 0;
            A.Unset();
            B.Unset();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0 && value)
            {
                Sync();
            }
        }

        protected override void OnSystemConnected()
        {
            System.ClockChanged += Reschedule;
            System.TimeBaseSyncChanged += Reschedule;
        }

        protected override ushort Read(int word)
        {
            switch(word)
            {
            case TBCTR: return CurrentCounter();
            case TBSTS:
                CurrentCounter();
                return (ushort)(r[TBSTS] | (currentDir > 0 ? 1 : 0));
            case CMPCTL: return (ushort)(r[CMPCTL] | (cmpFull[0] ? 0x100 : 0) | (cmpFull[1] ? 0x200 : 0));
            case ETPS: return (ushort)(r[ETPS] | ((counts[0] & 3) << 2) | ((counts[1] & 3) << 10) | ((counts[2] & 3) << 14));
            case ETINTPS: return (ushort)(r[ETINTPS] | (counts[0] << 4));
            case ETSOCPS: return (ushort)(r[ETSOCPS] | (counts[1] << 4) | (counts[2] << 12));
            case GLDCTL: return (ushort)(r[GLDCTL] | (globalCount << 10));
            case 0x24: return (ushort)hrcalCount;
            case 0x25: return (ushort)(hrcalCount >> 16);
            case AQSFRC: return (ushort)(r[AQSFRC] & 0xDB);
            case TZCLR: case TZFRC: case 0x98: case 0x99: case ETCLR: case ETFRC: case GLDCTL2:
                return 0;
            default: return r[word];
            }
        }

        protected override void Write(int word, ushort value)
        {
            if((word >= TZSEL && word < 0xA0 && word != TZCLR) || (word >= 0xC0 && word < 0xD6) || word == 0x20 || word == 0x21 || word == 0x2D
                || word == XLINK || word == XLINK + 1 || word == GLDCTL || word == GLDCFG)
            {
                if(!Eallow)
                {
                    return;
                }
            }
            switch(word)
            {
            case TBPHS: case TBPRD: case CMPA: case CMPA + 1: case CMPA + 2: case CMPA + 3: case CMPC: case CMPD: case GLDCTL2:
                xbar.RaiseLinkedWrite(index, word, value);
                break;
            }
            Store(word, value);
        }

        private void OnLinkedWrite(int source, int word, ushort value)
        {
            if(source == index)
            {
                return;
            }
            int shift;
            switch(word)
            {
            case TBPRD: shift = 0; break;
            case CMPA: case CMPA + 1: shift = 4; break;
            case CMPA + 2: case CMPA + 3: shift = 8; break;
            case CMPC: shift = 12; break;
            case CMPD: shift = 16; break;
            case GLDCTL2: shift = 28; break;
            default: return;
            }
            var link = r[XLINK] | ((uint)r[XLINK + 1] << 16);
            if(((link >> shift) & 0xF) == source)
            {
                Store(word, value);
            }
        }

        private void Store(int word, ushort value)
        {
            switch(word)
            {
            case TBCTL:
                Settle();
                r[TBCTL] = (ushort)(value & 0xFFBF);
                if(Bit(value, 6))
                {
                    Sync();         // SWFSYNC
                }
                Reschedule();
                break;
            case TBCTR: Settle(); ctr = value; Reschedule(); break;
            case TBSTS: r[TBSTS] &= (ushort)~(value & 6); break;
            case TBPRD:
                Settle();
                r[TBPRD] = value;
                if(Bit(r[TBCTL], 3) && !Global(0))
                {
                    prd = value;
                    prdFull = false;
                }
                else
                {
                    prdFull = true;
                    if((r[TBCTL] & 3) == 3 || prd == 0)
                    {
                        prd = value;        // not counting: the next zero would load it at once
                        prdFull = Global(0);
                    }
                }
                Reschedule();
                break;
            case CMPA + 1: WriteCompare(0, word, value); break;
            case CMPA + 3: WriteCompare(1, word, value); break;
            case CMPC: WriteCompare(2, word, value); break;
            case CMPD: WriteCompare(3, word, value); break;
            case CMPCTL: r[word] = (ushort)(value & 0x3C5F); break;
            case CMPCTL2: r[word] = (ushort)(value & 0x3C5F); break;
            case AQCTLA: case AQCTLA + 1: case AQCTLB: case AQCTLB + 1:
            {
                r[word] = value;
                var b = word >= AQCTLB;
                if(Bit(r[AQCTL], b ? 6 : 4) || Global(b ? 9 : 8))
                {
                    if(b) { aqFullB = true; } else { aqFullA = true; }
                }
                else
                {
                    aqctl[(b ? 2 : 0) + (word & 1)] = value;
                }
                break;
            }
            case AQSFRC:
                r[word] = (ushort)(value & 0xDB);
                if(Bit(value, 2))
                {
                    Apply(0, value & 3);
                }
                if(Bit(value, 5))
                {
                    Apply(1, (value >> 3) & 3);
                }
                UpdateOutputs();
                break;
            case AQCSFRC:
                r[word] = (ushort)(value & 0xF);
                if(((r[AQSFRC] >> 6) & 3) == 3 && !Global(10))
                {
                    csf = r[word];
                    UpdateOutputs();
                }
                else
                {
                    csfFull = true;
                    LoadIfStopped();
                }
                break;
            case DBCTL:
                r[word] = value;
                dbctl = value;
                UpdateOutputs();
                break;
            case DBRED:
                r[word] = (ushort)(value & 0x3FFF);
                if(Bit(r[DBCTL], 10) || Global(5)) { redFull = true; } else { dbred = r[word]; }
                break;
            case DBFED:
                r[word] = (ushort)(value & 0x3FFF);
                if(Bit(r[DBCTL], 11) || Global(6)) { fedFull = true; } else { dbfed = r[word]; }
                break;
            case GLDCTL2:
                if(Bit(value, 0))
                {
                    oneShotLoad = true;
                }
                if(Bit(value, 1))
                {
                    GlobalLoad(true);       // GFRCLD
                }
                break;
            case GLDCTL: r[word] = (ushort)(value & 0x03FF); globalCount = 0; break;
            case 0x21:
                // MEP calibration of TI's SFO library (undocumented bits), see C2000_EPWM
                if(Bit(value, 2) && !Bit(r[word], 2))
                {
                    hrcalCount = r[0x22] == 0 ? 0xFFFFu : (uint)Math.Min(0xFFFF, Math.Round(65535.0 * mepStepsPerCycle / (2.0 * r[0x22])));
                }
                r[word] = (ushort)(value & ~0x10);
                break;
            case 0x24: hrcalCount = (hrcalCount & 0xFFFF0000) | value; break;
            case 0x25: hrcalCount = (hrcalCount & 0xFFFF) | ((uint)value << 16); break;
            case TZFLG: case 0x94: case 0x95: break;
            case TZCLR: ClearTrips(value); break;
            case 0x98: r[0x94] &= (ushort)~value; break;
            case 0x99: r[0x95] &= (ushort)~value; break;
            case TZFRC:
                if(Bit(value, 1)) { Trip(false); }
                if(Bit(value, 2)) { Trip(true); }
                for(var k = 3; k <= 6; k++)
                {
                    if(Bit(value, k))
                    {
                        r[TZFLG] |= (ushort)(1 << k);
                        if(Bit(r[TZEINT], k)) { RaiseTz(); }
                    }
                }
                break;
            case TZCTL: case TZCTL + 1: case TZCTL + 2: case TZCTL + 3: r[word] = value; UpdateOutputs(); break;
            case ETFLG: break;
            case ETCLR:
                r[ETFLG] &= (ushort)~(value & 0xD);
                break;
            case ETFRC:
                if(Bit(value, 0)) { r[ETFLG] |= 1; INT.Blink(); }
                if(Bit(value, 2)) { r[ETFLG] |= 4; SOCA.Blink(); }
                if(Bit(value, 3)) { r[ETFLG] |= 8; SOCB.Blink(); }
                break;
            case ETPS: r[word] = (ushort)(value & 0x3333); Reschedule(); break;
            case ETINTPS: r[word] = (ushort)(value & 0x0F); break;
            case ETSOCPS: r[word] = (ushort)(value & 0x0F0F); break;
            case 0xB2:
                for(var k = 0; k < 3; k++)
                {
                    if(Bit(value, 10 + k))
                    {
                        counts[k] = (r[0xB4] >> (4 * k)) & 0xF;
                    }
                }
                r[word] = (ushort)(value & 0xE000);
                break;
            case ETSEL: r[word] = value; Reschedule(); break;
            case DCCAPCTL:
                if(Bit(value, 14))
                {
                    r[word] &= 0xDFFF;      // CAPCLR
                }
                r[word] = (ushort)((r[word] & 0x2000) | (value & 0x8003));
                break;
            case 0xCA: case 0xCC: case 0xCF: break;
            case DCTRIPSEL: case 0xD2: case 0xD3: case 0xD4: case 0xD5: case DCACTL: case DCACTL + 1: case TZDCSEL: case DCFCTL:
                r[word] = value;
                DigitalCompare();
                break;
            default: r[word] = value; break;
            }
        }

        // ---------------------------------------------------------------- shadow loads

        private bool Global(int bit) => Bit(r[GLDCTL], 0) && Bit(r[GLDCFG], bit);

        private void WriteCompare(int n, int word, ushort value)
        {
            Settle();
            r[word] = value;
            var immediate = Bit(r[n < 2 ? CMPCTL : CMPCTL2], (n & 1) == 0 ? 4 : 6);
            if(immediate && !Global(n + 1))
            {
                cmp[n] = value;
            }
            else
            {
                cmpFull[n] = true;
                LoadIfStopped();
            }
            Reschedule();
        }

        /// <summary>While the counter stands at zero the "load at CTR = 0" strobe is active.</summary>
        private void LoadIfStopped()
        {
            if((r[TBCTL] & 3) == 3 && ctr == 0)
            {
                Load(true, false, false);
            }
        }

        private static bool Strobe(int mode, bool zero, bool atPrd) => (zero && (mode == 0 || mode == 2)) || (atPrd && (mode == 1 || mode == 2));

        private void Load(bool zero, bool atPrd, bool sync)
        {
            bool Due(int mode, int syncMode) => (syncMode < 2 && Strobe(mode, zero, atPrd)) || (syncMode != 0 && sync);
            if(prdFull && !Global(0) && Due(0, (r[TBCTL2] >> 14) & 3))
            {
                LoadRegister(0);
            }
            for(var n = 0; n < 4; n++)
            {
                var ctl = r[n < 2 ? CMPCTL : CMPCTL2];
                var second = n & 1;
                if(cmpFull[n] && !Global(n + 1) && Due((ctl >> (2 * second)) & 3, (ctl >> (10 + 2 * second)) & 3))
                {
                    LoadRegister(n + 1);
                }
            }
            if(redFull && !Global(5) && Strobe((r[DBCTL] >> 6) & 3, zero, atPrd))
            {
                LoadRegister(5);
            }
            if(fedFull && !Global(6) && Strobe((r[DBCTL] >> 8) & 3, zero, atPrd))
            {
                LoadRegister(6);
            }
            if(aqFullA && !Global(8) && Due(r[AQCTL] & 3, (r[AQCTL] >> 8) & 3))
            {
                LoadRegister(8);
            }
            if(aqFullB && !Global(9) && Due((r[AQCTL] >> 2) & 3, (r[AQCTL] >> 10) & 3))
            {
                LoadRegister(9);
            }
            if(csfFull && !Global(10) && Strobe((r[AQSFRC] >> 6) & 3, zero, atPrd))
            {
                LoadRegister(10);
            }
            if(!Bit(r[GLDCTL], 0))
            {
                return;
            }
            var mode2 = (r[GLDCTL] >> 1) & 0xF;
            var due = mode2 <= 2 ? Strobe(mode2, zero, atPrd)
                : mode2 == 3 ? sync : mode2 == 4 ? sync || zero : mode2 == 5 ? sync || atPrd : mode2 == 6 && (sync || zero || atPrd);
            if(!due)
            {
                return;
            }
            var period = (r[GLDCTL] >> 7) & 7;
            if(period == 0)
            {
                return;             // GLDPRD = 0 switches the counter (and the strobe) off
            }
            if(++globalCount >= period)
            {
                globalCount = 0;
                GlobalLoad(false);
            }
        }

        private void GlobalLoad(bool forced)
        {
            if(Bit(r[GLDCTL], 5) && !forced)
            {
                if(!oneShotLoad)
                {
                    return;
                }
                oneShotLoad = false;
            }
            for(var bit = 0; bit <= 10; bit++)
            {
                if(Global(bit))
                {
                    LoadRegister(bit);
                }
            }
        }

        /// <summary>Copy one shadow register (numbered like GLDCFG) to its active one.</summary>
        private void LoadRegister(int bit)
        {
            switch(bit)
            {
            case 0: if(prdFull) { prd = r[TBPRD]; prdFull = false; } break;
            case 1: cmp[0] = r[CMPA + 1]; cmpFull[0] = false; break;
            case 2: cmp[1] = r[CMPA + 3]; cmpFull[1] = false; break;
            case 3: cmp[2] = r[CMPC]; cmpFull[2] = false; break;
            case 4: cmp[3] = r[CMPD]; cmpFull[3] = false; break;
            case 5: dbred = r[DBRED]; redFull = false; break;
            case 6: dbfed = r[DBFED]; fedFull = false; break;
            case 7: dbctl = r[DBCTL]; break;
            case 8: aqctl[0] = r[AQCTLA]; aqctl[1] = r[AQCTLA + 1]; aqFullA = false; break;
            case 9: aqctl[2] = r[AQCTLB]; aqctl[3] = r[AQCTLB + 1]; aqFullB = false; break;
            case 10: csf = r[AQCSFRC]; csfFull = false; break;
            }
        }

        // ---------------------------------------------------------------- time base

        private double TbClk
        {
            get
            {
                var hsp = (r[TBCTL] >> 7) & 7;
                return (double)SysClk / ((hsp == 0 ? 1 : 2 * hsp) << ((r[TBCTL] >> 10) & 7));
            }
        }

        private bool Running => (r[TBCTL] & 3) != 3 && (System == null || System.TimeBaseSync) && Clocked;

        /// <summary>Bring the counter up to now.</summary>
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
            currentDir = dir;
            if(!timer.Enabled)
            {
                return ctr;
            }
            SyncTime(machine);
            var saved = ctr;
            var savedDir = dir;
            Move((long)timer.Value);
            var v = ctr;
            currentDir = dir;
            ctr = saved;
            dir = savedDir;
            return v;
        }

        private void Move(long n)
        {
            long p = prd;
            switch(r[TBCTL] & 3)
            {
            case 0:
                if(ctr > p)
                {
                    // above the period (shortened while running): counts on to the 16-bit end
                    var to = 0x10000 - ctr;
                    if(n < to)
                    {
                        ctr = (ushort)(ctr + n);
                        return;
                    }
                    n -= to;
                    ctr = 0;
                }
                ctr = (ushort)((ctr + n) % (p + 1));
                dir = 1;
                break;
            case 1:
                ctr = (ushort)(p - (Math.Max(0, p - ctr) + n) % (p + 1));
                dir = -1;
                break;
            case 2:
                if(p == 0)
                {
                    ctr = 0;
                    return;
                }
                var pos = ((dir > 0 ? Math.Min(ctr, p) : 2 * p - Math.Min(ctr, p)) + n) % (2 * p);
                dir = pos < p ? 1 : -1;
                ctr = (ushort)(pos < p ? pos : 2 * p - pos);
                break;
            }
        }

        private long NextDistance()
        {
            var mode = r[TBCTL] & 3;
            long p = prd, c = ctr, best = long.MaxValue;
            if(mode == 2 && p == 0)
            {
                return long.MaxValue;
            }
            for(var k = -2; k < 4; k++)
            {
                long t = k == -2 ? 0 : k == -1 ? p : cmp[k], d;
                if(t > p)
                {
                    continue;
                }
                if(mode == 0)
                {
                    d = c > p ? 0x10000 - c + t : t > c ? t - c : p + 1 - c + t;
                }
                else if(mode == 1)
                {
                    d = t < c ? c - t : c + 1 + (p - t);
                }
                else
                {
                    var pos = dir > 0 ? Math.Min(c, p) : 2 * p - Math.Min(c, p);
                    var up = (t - pos + 2 * p) % (2 * p);
                    var down = (4 * p - t - pos) % (2 * p);
                    d = Math.Min(up == 0 ? 2 * p : up, down == 0 ? 2 * p : down);
                }
                best = Math.Min(best, Math.Max(1, d));
            }
            return best;
        }

        private void Reschedule()
        {
            Settle();
            timer.Enabled = false;
            if(!Running)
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
            Move(d);
            ProcessEvents();
            Reschedule();
        }

        private void ProcessEvents()
        {
            var mode = r[TBCTL] & 3;
            var zero = ctr == 0;
            var atPrd = ctr == prd;
            var counting = mode == 1 ? -1 : mode == 0 ? 1 : zero ? -1 : atPrd ? 1 : dir;    // at a turn: the direction before it
            if(mode == 2)
            {
                dir = zero ? 1 : atPrd ? -1 : dir;
            }
            var up = new bool[4];
            var down = new bool[4];
            for(var n = 0; n < 4; n++)
            {
                var hit = ctr == cmp[n] && cmp[n] <= prd;
                up[n] = hit && counting > 0;
                down[n] = hit && counting < 0;
            }
            if(ClbSignal != null)
            {
                if(zero) { TellStrobe(4); }
                if(atPrd) { TellStrobe(5); }
                Tell(6, dir > 0);
                for(var n = 0; n < 4; n++)
                {
                    if(up[n] || down[n]) { TellStrobe(8 + n); }
                }
            }
            if(zero)
            {
                MeasurePeriod();
            }
            var pulse = (r[TZCLR] >> 14) & 3;
            if(Bit(r[TZFLG], 1) && CbcInactive() && Strobe(pulse, zero, atPrd))
            {
                r[TZFLG] &= 0xFFFD;
                r[0x94] = 0;
            }
            if(Bit(r[DCFCTL], 2) && Strobe(((r[DCFCTL] >> 4) & 3) == 0 ? 1 : ((r[DCFCTL] >> 4) & 3) == 1 ? 0 : 2, zero, atPrd))
            {
                StartBlanking();
            }
            for(var ch = 0; ch < 2; ch++)
            {
                var q = aqctl[2 * ch];
                // TRM action-qualifier priorities, lowest first so the higher ones win
                var order = mode == 1 ? DownOrder : mode == 0 ? UpOrder : dir > 0 ? UpDownRising : UpDownFalling;
                foreach(var shift in order)
                {
                    var ev = shift == 0 ? zero : shift == 2 ? atPrd : shift == 4 ? up[0] : shift == 6 ? down[0] : shift == 8 ? up[1] : down[1];
                    if(ev)
                    {
                        Apply(ch, (q >> shift) & 3);
                    }
                }
            }
            Load(zero, atPrd, false);
            UpdateOutputs();
            var select = (r[TBCTL] >> 4) & 3;
            var extended = (r[TBCTL2] >> 12) & 3;
            if((select == 1 && zero) || (select == 2 && (up[1] || down[1]))
                || (select == 3 && ((extended == 1 && (up[2] || down[2])) || (extended == 2 && (up[3] || down[3])))))
            {
                SYNCO.Blink();
            }
            var per = (r[0x2D] >> 4) & 7;
            if(per < 4 ? (Bit(r[0x2D], 1) ? zero : atPrd) : per == 4 ? up[2] : per == 5 ? down[2] : per == 6 ? up[3] : down[3])
            {
                SYNCPER.Blink();
            }
            for(var k = 0; k < 3; k++)
            {
                if(EventSelected(k, zero, atPrd, up, down))
                {
                    CountEvent(k);
                }
            }
        }

        /// <summary>Event trigger source of INT (0), SOCA (1) and SOCB (2).</summary>
        private bool EventSelected(int k, bool zero, bool atPrd, bool[] up, bool[] down)
        {
            var shift = k == 0 ? 0 : 4 + 4 * k;
            if(!Bit(r[ETSEL], shift + 3))
            {
                return false;
            }
            var cd = Bit(r[ETSEL], k == 0 ? 6 : 3 + k) ? 2 : 0;
            switch((r[ETSEL] >> shift) & 7)
            {
            case 1: return zero;
            case 2: return atPrd;
            case 3: return zero || atPrd;
            case 4: return up[cd];
            case 5: return down[cd];
            case 6: return up[cd + 1];
            case 7: return down[cd + 1];
            default: return false;
            }
        }

        private void CountEvent(int k)
        {
            var wide = Bit(r[ETPS], k == 0 ? 4 : 5);
            var period = k == 0 ? (wide ? r[ETINTPS] & 0xF : r[ETPS] & 3)
                : wide ? (r[ETSOCPS] >> (8 * (k - 1))) & 0xF : (r[ETPS] >> (4 + 4 * k)) & 3;
            if(period == 0)
            {
                return;
            }
            if(k == 0 && Bit(r[ETFLG], 0))
            {
                // the counter stops at the period while the flag is set
                counts[0] = Math.Min(counts[0] + 1, period);
                return;
            }
            if(++counts[k] < period)
            {
                return;
            }
            counts[k] = 0;
            r[ETFLG] |= (ushort)(k == 0 ? 1 : k == 1 ? 4 : 8);
            (k == 0 ? INT : k == 1 ? SOCA : SOCB).Blink();
        }

        private void Sync()
        {
            Settle();
            if(Bit(r[TBCTL], 2))
            {
                ctr = r[TBPHS];
                if((r[TBCTL] & 3) == 2)
                {
                    dir = Bit(r[TBCTL], 13) ? 1 : -1;
                }
                r[TBSTS] |= 2;
            }
            Load(false, false, true);
            QualifierEvent(7);
            if(((r[TBCTL] >> 4) & 3) == 0)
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

        /// <summary>T1/T2 source (0-3 DCAEVT1, DCAEVT2, DCBEVT1, DCBEVT2; 4-6 TZ1-3; 7 sync in).</summary>
        private void QualifierEvent(int source)
        {
            CurrentCounter();
            var changed = false;
            for(var t = 0; t < 2; t++)
            {
                if(((r[AQTSRCSEL] >> (4 * t)) & 0xF) != source)
                {
                    continue;
                }
                for(var ch = 0; ch < 2; ch++)
                {
                    var action = (aqctl[2 * ch + 1] >> (4 * t + (currentDir > 0 ? 0 : 2))) & 3;
                    Apply(ch, action);
                    changed |= action != 0;
                }
            }
            if(changed)
            {
                UpdateOutputs();
            }
        }

        private void UpdateOutputs()
        {
            Tell(25, Bit(r[TZFLG], 2));
            Tell(26, Bit(r[TZFLG], 1));
            var a = (csf & 3) == 1 ? false : (csf & 3) == 2 || aq[0];
            var b = (csf >> 2) == 1 ? false : (csf >> 2) == 2 || aq[1];
            Tell(12, a);
            Tell(13, b);
            if(Bit(overrideEnable, 4)) { a = Bit(overrideLevels, 4); }
            if(Bit(overrideEnable, 5)) { b = Bit(overrideLevels, 5); }
            // dead band: levels from the sources, edges delayed
            var red = Bit(dbctl, 4) ? b : a;
            var fed = Bit(dbctl, 5) ? b : a;
            bool[] level = { a, b };
            int[] delay = { 0, 0 };
            if(Bit(dbctl, 1))
            {
                level[0] = red ^ Bit(dbctl, 2);
                delay[0] = red ? dbred : 0;
            }
            if(Bit(dbctl, 0))
            {
                level[1] = fed ^ Bit(dbctl, 3);
                delay[1] = !fed ? dbfed : 0;
            }
            var swap = (dbctl >> 12) & 3;       // OUTSWAP: bit 13 A takes path B, bit 12 B takes path A
            var s0 = (swap & 2) != 0 ? 1 : 0;
            var s1 = (swap & 1) != 0 ? 0 : 1;
            for(var ch = 0; ch < 2; ch++)
            {
                var source = ch == 0 ? s0 : s1;
                var value = level[source];
                if(Bit(overrideEnable, 6 + ch))
                {
                    value = Bit(overrideLevels, 6 + ch);
                    delay[source] = 0;
                }
                var ticks = delay[source];
                var action = 3;
                if((r[TZFLG] & 6) != 0)
                {
                    action = TripAction(ch, r[TZCTL] >> (2 * ch), ch == 0 ? 0 : 6);
                }
                if(action == 3)
                {
                    action = DcAction(ch);
                }
                if(action != 3)
                {
                    value = action == 1;        // high impedance is shown low
                    ticks = 0;
                }
                Drive(ch, value, ticks);
            }
        }

        private int TripAction(int ch, int simple, int shift)
        {
            if(!Bit(r[TZCTL + 1], 15))
            {
                return simple & 3;
            }
            // TZCTL2 (ETZE): 3-bit actions, separate for counting up and down; bit 2 toggles
            CurrentCounter();
            var action = (r[TZCTL + 1] >> (shift + (currentDir > 0 ? 0 : 3))) & 7;
            return action == 3 ? (outLevel[ch] ? 2 : 1) : action > 3 ? 3 : action;
        }

        private int DcAction(int ch)
        {
            for(var e = 0; e < 2; e++)
            {
                if(!dcActive[2 * ch + e])
                {
                    continue;
                }
                if(Bit(r[TZCTL + 1], 15))
                {
                    CurrentCounter();
                    var x = (r[TZCTL + 2 + ch] >> (6 * e + (currentDir > 0 ? 0 : 3))) & 7;
                    return x == 3 ? (outLevel[ch] ? 2 : 1) : x > 3 ? 3 : x;
                }
                return (r[TZCTL] >> (4 + 4 * ch + 2 * e)) & 3;
            }
            return 3;
        }

        private void Drive(int ch, bool level, int ticks)
        {
            if(outLevel[ch] == level)
            {
                return;
            }
            outLevel[ch] = level;
            var now = machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds;
            var seconds = ticks / Math.Max(1.0, TbClk) * (Bit(dbctl, 15) ? 0.5 : 1.0);
            var edge = now + seconds;
            if(!level)
            {
                highTime[ch] += Math.Max(0, edge - lastEdge[ch]);
            }
            lastEdge[ch] = edge;
            if(!SimulateEdges)
            {
                return;
            }
            var sequence = ++edgeSequence[ch];
            if(ticks > 0)
            {
                machine.ScheduleAction(TimeInterval.FromSeconds(seconds), _ =>
                {
                    if(edgeSequence[ch] == sequence)
                    {
                        SetPin(ch, level);
                    }
                });
            }
            else
            {
                SetPin(ch, level);
            }
        }

        private bool Final(int ch, bool level) => Bit(overrideEnable, 2 * ch) ? Bit(overrideLevels, 2 * ch) : level;

        private void Tell(int signal, bool level)
        {
            if(ClbSignal != null && told[signal] != level)
            {
                told[signal] = level;
                ClbSignal(signal, level, 0);
            }
        }

        private void TellStrobe(int signal)
        {
            ClbSignal?.Invoke(signal, true, 1.0 / Math.Max(1.0, TbClk));
        }

        private void SetPin(int ch, bool level)
        {
            var pin = ch == 0 ? A : B;
            var chop = ++chopSequence[ch];
            pinLevel[ch] = level;
            Tell(14 + ch, level);
            Tell(2 * ch, level);
            pin.Set(Final(ch, level));
            if(level && Bit(r[PCCTL], 0))
            {
                // chopper: a first pulse of OSHTWTH + 1 steps, then CHPFREQ / CHPDUTY (SYSCLK / 8)
                var step = 8.0 / Math.Max(1, SysClk);
                Chop(pin, ch, chop, false, (((r[PCCTL] >> 1) & 0xF) + 1) * step);
            }
        }

        private void Chop(GPIO pin, int ch, int sequence, bool level, double after)
        {
            machine.ScheduleAction(TimeInterval.FromSeconds(after), _ =>
            {
                if(chopSequence[ch] != sequence || !outLevel[ch])
                {
                    return;
                }
                pinLevel[ch] = level;
                Tell(2 * ch, level);
                pin.Set(Final(ch, level));
                var period = (((r[PCCTL] >> 5) & 7) + 1) * 8.0 / Math.Max(1, SysClk);
                var high = period * (Math.Min(6, (r[PCCTL] >> 8) & 7) + 1) / 8;
                Chop(pin, ch, sequence, !level, level ? high : period - high);
            });
        }

        private void MeasurePeriod()
        {
            var now = machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds;
            var length = now - periodStart;
            if(length > 0)
            {
                for(var ch = 0; ch < 2; ch++)
                {
                    if(outLevel[ch] && now > lastEdge[ch])
                    {
                        highTime[ch] += now - lastEdge[ch];
                        lastEdge[ch] = now;
                    }
                    duty[ch] = Math.Max(0, Math.Min(1, highTime[ch] / length));
                    highTime[ch] = 0;
                }
            }
            periodStart = now;
        }

        // ---------------------------------------------------------------- trip zones and digital compare

        private void OnTrip(int n, bool value)
        {
            if(!Clocked)
            {
                return;
            }
            if(n <= 3 && !value)
            {
                if(Bit(r[TZSEL], 7 + n))
                {
                    r[0x95] |= (ushort)(1 << (n - 1));
                    Trip(true);
                }
                if(Bit(r[TZSEL], n - 1))
                {
                    r[0x94] |= (ushort)(1 << (n - 1));
                    Trip(false);
                }
                QualifierEvent(3 + n);
            }
            DigitalCompare();
        }

        private bool CbcInactive()
        {
            for(var n = 1; n <= 3; n++)
            {
                if(Bit(r[TZSEL], n - 1) && !xbar.Trip(n))
                {
                    return false;
                }
            }
            return !(Bit(r[TZSEL], 6) && dcActive[1]) && !(Bit(r[TZSEL], 7) && dcActive[3]);
        }

        private void Trip(bool oneShot)
        {
            var bit = oneShot ? 2 : 1;
            var first = !Bit(r[TZFLG], bit);
            r[TZFLG] |= (ushort)(1 << bit);
            UpdateOutputs();
            if(first && Bit(r[TZEINT], bit))
            {
                RaiseTz();
            }
        }

        private void ClearTrips(ushort value)
        {
            r[TZCLR] = (ushort)(value & 0xC000);
            r[TZFLG] &= (ushort)~(value & 0x7F);
            // conditions that still hold set their flags again
            if(Bit(value, 1) && !CbcInactive())
            {
                r[TZFLG] |= 2;
            }
            if(Bit(value, 0))
            {
                tzIntPending = false;
                if((r[TZFLG] & r[TZEINT] & 0x7E) != 0)
                {
                    RaiseTz();
                }
            }
            UpdateOutputs();
        }

        private void RaiseTz()
        {
            if(!tzIntPending)
            {
                tzIntPending = true;
                r[TZFLG] |= 1;
                TZINT.Blink();
            }
        }

        private bool DcInput(int which)
        {
            var select = (r[DCTRIPSEL] >> (4 * which)) & 0xF;
            if(select < 15)
            {
                return xbar.Trip(select + 1);
            }
            for(var n = 1; n < 16; n++)
            {
                if(Bit(r[0xD2 + which], n - 1) && xbar.Trip(n))
                {
                    return true;
                }
            }
            return false;
        }

        private void DigitalCompare()
        {
            var raw = new bool[4];
            for(var e = 0; e < 4 && ClbSignal != null; e++)
            {
                Tell(21 + e, DcInput(e));
            }
            for(var e = 0; e < 4; e++)
            {
                bool h = DcInput(e < 2 ? 0 : 2), l = DcInput(e < 2 ? 1 : 3);
                switch((r[TZDCSEL] >> (3 * e)) & 7)
                {
                case 1: raw[e] = !h; break;
                case 2: raw[e] = h; break;
                case 3: raw[e] = !l; break;
                case 4: raw[e] = l; break;
                case 5: raw[e] = l && !h; break;
                }
            }
            var source = raw[r[DCFCTL] & 3];
            var blanked = Bit(r[DCFCTL], 2) && (blank ^ Bit(r[DCFCTL], 3));
            var filtered = source && !blanked;
            if(filtered && !lastFiltered && Bit(r[DCCAPCTL], 0) && !Bit(r[DCCAPCTL], 13))
            {
                r[0xCF] = CurrentCounter();
                r[DCCAPCTL] |= 0x2000;
            }
            lastFiltered = filtered;
            var changed = false;
            for(var e = 0; e < 4; e++)
            {
                var ctl = r[DCACTL + e / 2];
                var active = Bit(ctl, 8 * (e & 1)) ? filtered : raw[e];
                if(active == dcActive[e])
                {
                    continue;
                }
                dcActive[e] = active;
                Tell(17 + e, active);
                changed = true;
                if(!active)
                {
                    continue;
                }
                r[TZFLG] |= (ushort)(1 << (3 + e));
                if(Bit(r[TZEINT], 3 + e))
                {
                    RaiseTz();
                }
                if((e & 1) == 0)
                {
                    if(Bit(r[TZSEL], 14 + e / 2))
                    {
                        r[0x95] |= (ushort)(0x40 << (e / 2));
                        Trip(true);
                    }
                    if(Bit(ctl, 2) && Bit(r[ETSEL], e == 0 ? 11 : 15) && ((r[ETSEL] >> (e == 0 ? 8 : 12)) & 7) == 0)
                    {
                        CountEvent(e == 0 ? 1 : 2);
                    }
                    if(Bit(ctl, 3))
                    {
                        Sync();
                    }
                }
                else if(Bit(r[TZSEL], 6 + e / 2))
                {
                    r[0x94] |= (ushort)(0x40 << (e / 2));
                    Trip(false);
                }
                QualifierEvent(e);
            }
            if(changed)
            {
                UpdateOutputs();
            }
        }

        private void StartBlanking()
        {
            var sequence = ++blankSequence;
            var offset = r[0xC9] / Math.Max(1.0, TbClk);
            var window = (r[0xCB] & 0xFFFF) / Math.Max(1.0, TbClk);
            void Set(bool on)
            {
                if(sequence == blankSequence)
                {
                    blank = on;
                    DigitalCompare();
                }
            }
            if(offset <= 0)
            {
                Set(window > 0);
            }
            else
            {
                machine.ScheduleAction(TimeInterval.FromSeconds(offset), _ => Set(true));
            }
            machine.ScheduleAction(TimeInterval.FromSeconds(Math.Max(1e-9, offset + window)), _ => Set(false));
        }

        private static readonly int[] UpOrder = { 0, 4, 8, 2 };                 // ZRO, CAU, CBU, PRD
        private static readonly int[] DownOrder = { 2, 6, 10, 0 };              // PRD, CAD, CBD, ZRO
        private static readonly int[] UpDownRising = { 6, 10, 0, 4, 8 };        // CAD, CBD, ZRO, CAU, CBU
        private static readonly int[] UpDownFalling = { 4, 8, 2, 6, 10 };       // CAU, CBU, PRD, CAD, CBD

        private readonly ushort[] r = new ushort[0x100];
        private readonly ushort[] cmp = new ushort[4];
        private readonly bool[] cmpFull = new bool[4];
        private readonly ushort[] aqctl = new ushort[4];        // A, A2, B, B2 (active)
        private ushort ctr, prd, csf, dbctl, dbred, dbfed;
        private uint overrideEnable, overrideLevels;
        private readonly bool[] pinLevel = new bool[2], told = new bool[32];
        private bool prdFull, aqFullA, aqFullB, csfFull, redFull, fedFull, oneShotLoad, tzIntPending, blank, lastFiltered;
        private int dir, currentDir, globalCount, blankSequence;
        private uint hrcalCount;
        private readonly int[] counts = new int[3];
        private readonly bool[] aq = new bool[2], outLevel = new bool[2], dcActive = new bool[4];
        private readonly double[] highTime = new double[2], lastEdge = new double[2], duty = new double[2];
        private readonly int[] edgeSequence = new int[2], chopSequence = new int[2];
        private double periodStart;
        private readonly int index, mepStepsPerCycle;
        private readonly C2000_F28004x_XBAR xbar;
        private readonly LimitTimer timer;

        private const int TBCTL = 0x00, TBCTL2 = 0x01, TBCTR = 0x04, TBSTS = 0x05, CMPCTL = 0x08, CMPCTL2 = 0x09, DBCTL = 0x0C;
        private const int AQCTL = 0x10, AQTSRCSEL = 0x11, PCCTL = 0x14, GLDCTL = 0x34, GLDCFG = 0x35, XLINK = 0x38;
        private const int AQCTLA = 0x40, AQCTLB = 0x42, AQSFRC = 0x47, AQCSFRC = 0x49, DBRED = 0x51, DBFED = 0x53;
        private const int TBPHS = 0x61, TBPRD = 0x63, CMPA = 0x6A, CMPC = 0x6F, CMPD = 0x71, GLDCTL2 = 0x74;
        private const int TZSEL = 0x80, TZDCSEL = 0x82, TZCTL = 0x84, TZEINT = 0x8D, TZFLG = 0x93, TZCLR = 0x97, TZFRC = 0x9B;
        private const int ETSEL = 0xA4, ETPS = 0xA6, ETFLG = 0xA8, ETCLR = 0xAA, ETFRC = 0xAC, ETINTPS = 0xAE, ETSOCPS = 0xB0;
        private const int DCTRIPSEL = 0xC0, DCACTL = 0xC3, DCFCTL = 0xC7, DCCAPCTL = 0xC8;
    }
}
