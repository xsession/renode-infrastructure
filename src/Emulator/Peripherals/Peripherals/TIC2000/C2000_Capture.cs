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
    /// Enhanced capture (eCAP), 0x20 words: TSCTR (32-bit, SYSCLKOUT, runs with ECCTL2.TSCTRSTOP),
    /// CTRPHS, CAP1-4, ECCTL1/2, ECEINT, ECFLG, ECCLR, ECFRC.
    ///
    /// Capture mode: input 0 edges (polarity CAPnPOL per event, event prescaler PRESCALE: every
    /// 2 x PRESCALE edges) load TSCTR into CAPn (CAPLDEN) for the modulo-4 event counter, set CEVTn,
    /// reset the counter with CTRRSTn (delta mode: the reset replaces that cycle's increment, so a capture
    /// after it reads the edge distance - 1, which TI's ecap_capture_pwm check relies on); continuous wraps after STOP_WRAP, one-shot stops
    /// until REARM. APWM mode (CAP_APWM): CAP1 period, CAP2 compare (shadows CAP3/CAP4 load at
    /// CTR = PRD), output APWM (pin) high from 0 to CMP (APWMPOL inverts); CTR = PRD and CTR = CMP
    /// events. Sync: input 1 (SYNCI) loads CTRPHS with SYNCI_EN; SWSYNC; SYNCO per SYNCO_SEL.
    /// Interrupt: INT when an enabled flag is set (a new one after ECFLG.INT is cleared).
    ///
    /// With <c>xbar</c> (F28004x, type 1) the input is the crossbar source ECCTL0.INPUTSEL selects instead of input 0,
    /// ECCTL2 has CTRFILTRESET, DMAEVTSEL (output DMA) and MODCNTRSTS; with <c>highResolution</c> (eCAP6, eCAP7) the block has the HRCAP registers
    /// at 0x20-0x3F: HRCTL.HRE makes the captures times in 1/128 of 10 ns units (exact, so the calibration measures a factor of 1), the calibration
    /// takes HRCALPRD SYSCLK cycles and raises HRINT.
    /// </summary>
    public class C2000_ECAP : C2000_Peripheral, IGPIOReceiver
    {
        public C2000_ECAP(IMachine machine, C2000_F28004x_XBAR xbar = null, bool highResolution = false) : base(machine, highResolution ? 0x40 : 0x20)
        {
            this.xbar = xbar;
            this.highResolution = highResolution;
            DMA = new GPIO();
            HRINT = new GPIO();
            if(xbar != null)
            {
                xbar.CaptureSourceChanged += (code, value) =>
                {
                    if(code == ctl0 && Clocked)
                    {
                        OnGPIO(0, value);
                    }
                };
            }
            INT = new GPIO();
            APWM = new GPIO();
            APWMEN = new GPIO();
            SYNCO = new GPIO();
            counter = new LimitTimer(machine.ClockSource, 1, this, "tsctr", limit: 0x100000000UL, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            counter.LimitReached += OnLimit;
            Reset();
        }

        public GPIO INT { get; }
        public GPIO APWM { get; }
        /// <summary>Set in APWM mode: the eCAP pin is an output (a bidirectional pin mux drives it).</summary>
        public GPIO APWMEN { get; }

        public GPIO SYNCO { get; }
        /// <summary>DMA request of capture event DMAEVTSEL (type 1).</summary>
        public GPIO DMA { get; }
        /// <summary>HRCAP calibration interrupt.</summary>
        public GPIO HRINT { get; }

        public override void Reset()
        {
            Array.Clear(cap, 0, 4);
            ctrphs = 0;
            ctl1 = 0;
            ctl2 = 0x0006;
            ctl0 = 0x7F;
            Array.Clear(hr, 0, hr.Length);
            deltaReset = false;
            eint = flg = 0;
            mod4 = 0;
            prescaleCount = 0;
            armed = true;
            baseCtr = 0;
            lastInput = false;
            intPending = false;
            counter.Enabled = false;
            APWM.Unset();
            APWMEN.Unset();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 1)
            {
                if(value && Bit(ctl2, 5))
                {
                    Load(ctrphs);
                }
                return;
            }
            if(number != 0 || value == lastInput)
            {
                return;
            }
            lastInput = value;
            if(Bit(ctl2, 9) || !Bit(ctl2, 4) || !armed)
            {
                return;
            }
            var ps = (ctl1 >> 9) & 0x1F;
            if(ps != 0)
            {
                // prescaled events: every 2 x PRESCALE edges of the polarity of the next event (rising)
                if(!value)
                {
                    return;
                }
                if(++prescaleCount < 2 * ps)
                {
                    return;
                }
                prescaleCount = 0;
            }
            else
            {
                var falling = Bit(ctl1, 2 * mod4);
                if(value == falling)
                {
                    return;
                }
            }
            var ts = Tsctr;
            if(highResolution && Bit(hr[0], 0))
            {
                // 1/128 of the 10 ns SYSCLK period since the last reset of the counter
                ts = (uint)(long)Math.Round((machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds - hrStart) * 1e8 * 128);
            }
            else if(deltaReset && ts > 0)
            {
                ts--;           // the counter reset of the previous event took that cycle's increment
            }
            if(Bit(ctl1, 8))
            {
                cap[mod4] = ts;
            }
            SetFlag(1 + mod4);
            if(xbar != null && ((ctl2 >> 12) & 3) == mod4)
            {
                DMA.Blink();
            }
            if(Bit(ctl1, 2 * mod4 + 1))
            {
                Load(0);    // delta mode
                deltaReset = true;
            }
            var wrap = (ctl2 >> 1) & 3;
            if(mod4 == wrap)
            {
                mod4 = 0;
                if(Bit(ctl2, 0))
                {
                    armed = false;      // one-shot: stop until REARM
                }
            }
            else
            {
                mod4++;
            }
        }

        protected override ushort Read(int word)
        {
            switch(word)
            {
            case 0x00: return (ushort)Tsctr;
            case 0x01: return (ushort)(Tsctr >> 16);
            case 0x02: return (ushort)ctrphs;
            case 0x03: return (ushort)(ctrphs >> 16);
            case 0x04: case 0x06: case 0x08: case 0x0A: return (ushort)cap[(word - 4) / 2];
            case 0x05: case 0x07: case 0x09: case 0x0B: return (ushort)(cap[(word - 5) / 2] >> 16);
            case 0x12: return xbar == null ? (ushort)0 : ctl0;
            case 0x14: return ctl1;
            case 0x15: return xbar == null ? ctl2 : (ushort)(ctl2 | (mod4 << 14));
            case 0x16: return eint;
            case 0x17: return flg;
            default: return word >= 0x20 ? ReadHr(word - 0x20) : (ushort)0;
            }
        }

        protected override void Write(int word, ushort value)
        {
            switch(word)
            {
            case 0x00: Load((Tsctr & 0xFFFF0000) | value); break;
            case 0x01: Load((Tsctr & 0xFFFF) | ((uint)value << 16)); break;
            case 0x02: ctrphs = (ctrphs & 0xFFFF0000) | value; break;
            case 0x03: ctrphs = (ctrphs & 0xFFFF) | ((uint)value << 16); break;
            case 0x04: case 0x05: case 0x06: case 0x07: case 0x08: case 0x09: case 0x0A: case 0x0B:
            {
                var n = (word - 4) / 2;
                cap[n] = (word & 1) == 0 ? (cap[n] & 0xFFFF0000) | value : (cap[n] & 0xFFFF) | ((uint)value << 16);
                if(Bit(ctl2, 9))
                {
                    Schedule();
                }
                break;
            }
            case 0x12:
                if(xbar != null)
                {
                    ctl0 = (ushort)(value & 0x7F);
                    lastInput = xbar.CaptureSource(ctl0);
                }
                break;
            case 0x14: ctl1 = value; break;
            case 0x15:
                if(Bit(value, 3))
                {
                    mod4 = 0;
                    armed = true;       // REARM
                }
                if(Bit(value, 8))
                {
                    Load(ctrphs);       // SWSYNC
                    if(((value >> 6) & 3) == 0)
                    {
                        SYNCO.Blink();
                    }
                }
                var wasRunning = Bit(ctl2, 4);
                var keep = Tsctr;
                ctl2 = (ushort)(value & (xbar == null ? 0x06F7 : 0x36F7));
                if(xbar != null && Bit(value, 11))
                {
                    mod4 = 0;           // CTRFILTRESET: event counter, filter and flags
                    flg = 0;
                    intPending = false;
                }
                APWMEN.Set(Bit(ctl2, 9));
                if(wasRunning != Bit(ctl2, 4))
                {
                    Load(keep);
                }
                Schedule();
                break;
            case 0x16: eint = (ushort)(value & 0xFE); break;
            case 0x18:
                flg &= (ushort)~value;
                if(Bit(value, 0))
                {
                    intPending = false;
                    if((flg & eint & 0xFE) != 0)
                    {
                        RaiseInt();
                    }
                }
                break;
            case 0x19:
                for(var b = 1; b < 8; b++)
                {
                    if(Bit(value, b))
                    {
                        SetFlag(b);
                    }
                }
                break;
            default:
                if(word >= 0x20)
                {
                    WriteHr(word - 0x20, value);
                }
                break;
            }
        }

        private ushort ReadHr(int word) => word == 8 || word == 10 ? (ushort)0 : hr[word];

        private void WriteHr(int word, ushort value)
        {
            if(!Eallow)
            {
                return;
            }
            switch(word)
            {
            case 0x00:
                hr[0] = (ushort)((value & 0x2F) | (hr[0] & 0x10));
                if(Bit(value, 3) || (Bit(value, 5) && !Bit(hr[0], 4)))
                {
                    Calibrate();
                }
                break;
            case 0x06: case 0x0E: case 0x0F: case 0x10: case 0x11: case 0x12: case 0x13: case 0x14: case 0x15:
                break;
            case 0x08: hr[6] &= (ushort)~value; break;
            case 0x0A: hr[6] |= (ushort)(value & 6); RaiseHr(); break;
            default: hr[word] = value; break;
            }
        }

        private void Calibrate()
        {
            hr[0] = (ushort)((hr[0] & ~8) | 0x10);          // CALIBSTS: running
            var period = hr[0x0C] | ((uint)hr[0x0D] << 16);
            var sequence = ++calibration;
            machine.ScheduleAction(TimeInterval.FromSeconds(Math.Max(1.0, period) / Math.Max(1, SysClk)), _ =>
            {
                if(sequence != calibration || !Bit(hr[0], 4))
                {
                    return;
                }
                hr[0] &= 0xFFEF;
                // both clocks counted the same number of 1/128 SYSCLK parts
                foreach(var at in new[] { 0x0E, 0x10, 0x12, 0x14 })
                {
                    hr[at] = (ushort)period;
                    hr[at + 1] = (ushort)(period >> 16);
                }
                hr[6] |= 2;
                RaiseHr();
                if(Bit(hr[0], 5))
                {
                    Calibrate();
                }
            });
        }

        private void RaiseHr()
        {
            if((hr[6] & hr[4] & 6) != 0 && !Bit(hr[6], 0))
            {
                hr[6] |= 1;
                HRINT.Blink();
            }
        }

        protected override void OnSystemConnected()
        {
            System.ClockChanged += () => Load(Tsctr);
        }

        private uint Tsctr
        {
            get
            {
                if(!counter.Enabled)
                {
                    return baseCtr;
                }
                SyncTime(machine);
                return (uint)(baseCtr + counter.Value);
            }
        }

        private void Load(uint value)
        {
            deltaReset = false;
            hrStart = machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds - value / 1e8 / 128;
            counter.Enabled = false;
            baseCtr = value;
            counter.Value = 0;
            Schedule();
        }

        private void Schedule()
        {
            var now = Tsctr;
            baseCtr = now;
            counter.Enabled = false;
            counter.Value = 0;
            if(!Bit(ctl2, 4))
            {
                return;
            }
            counter.Frequency = Math.Max(1, SysClk);
            ulong next;
            if(Bit(ctl2, 9))
            {
                // APWM: events at CMP and PRD
                var prd = cap[0];
                var cmp = cap[1];
                var a = cmp > now ? cmp - now : ulong.MaxValue;
                var p = prd >= now ? prd - now + 1 : 1;
                next = Math.Min(a, p);
                UpdateApwm(now);
            }
            else
            {
                next = 0x100000000UL - now;     // overflow
            }
            counter.Limit = Math.Max(1, next);
            counter.Enabled = true;
        }

        private void OnLimit()
        {
            var now = (uint)(baseCtr + counter.Limit);
            if(Bit(ctl2, 9))
            {
                var prd = cap[0];
                if(now > prd)
                {
                    // CTR = PRD: reload from the shadows, restart from 0
                    SetFlag(6);
                    cap[0] = cap[2] != 0 ? cap[2] : cap[0];
                    cap[1] = cap[3] != 0 || cap[2] != 0 ? cap[3] : cap[1];
                    if(((ctl2 >> 6) & 3) == 1)
                    {
                        SYNCO.Blink();
                    }
                    baseCtr = 0;
                    counter.Enabled = false;
                    counter.Value = 0;
                    Schedule();
                    return;
                }
                if(now == cap[1])
                {
                    SetFlag(7);
                }
                baseCtr = now;
                counter.Enabled = false;
                counter.Value = 0;
                Schedule();
                return;
            }
            SetFlag(5);         // overflow
            baseCtr = 0;
            counter.Enabled = false;
            counter.Value = 0;
            Schedule();
        }

        private void UpdateApwm(uint now)
        {
            var high = now < cap[1];
            if(Bit(ctl2, 10))
            {
                high = !high;
            }
            if(APWM.IsSet != high)
            {
                APWM.Set(high);
            }
        }

        private void SetFlag(int bit)
        {
            flg |= (ushort)(1 << bit);
            if(Bit(eint, bit))
            {
                RaiseInt();
            }
        }

        private void RaiseInt()
        {
            if(intPending)
            {
                return;
            }
            intPending = true;
            flg |= 1;
            INT.Blink();
        }

        private readonly uint[] cap = new uint[4];
        private uint ctrphs, baseCtr;
        private ushort ctl1, ctl2, eint, flg;
        private int mod4, prescaleCount;
        private bool armed, lastInput, intPending;
        private bool deltaReset;
        private ushort ctl0;
        private double hrStart;
        private int calibration;
        private readonly ushort[] hr = new ushort[0x20];
        private readonly bool highResolution;
        private readonly C2000_F28004x_XBAR xbar;
        private readonly LimitTimer counter;
    }

    /// <summary>
    /// Enhanced QEP, 0x22 words. Inputs: 0 QEPA, 1 QEPB, 2 QEPI (index), 3 QEPS (strobe).
    ///
    /// QDECCTL.QSRC: quadrature (x4, XCR has no effect; SWAP, polarities
    /// QAP/QBP/QIP/QSP), direction-count (QEPA clock, QEPB direction), up or down count.
    /// QPOSCNT counts between 0 and QPOSMAX (PCRM: reset on index, on max, on first index, on
    /// unit time-out); QPOSINIT loads on index/strobe per IEI/SEI or SWI; QPOSILAT/QPOSSLAT latch
    /// on index/strobe (IEL/SEL). Position compare (QPOSCMP, shadow PCSHDW/PCLOAD) sets PCM.
    /// Unit timer (QUTMR/QUPRD, SYSCLKOUT) latches QPOSLAT, QCTMRLAT and QCPRDLAT (UTO, QCLM).
    /// Capture unit (QCAPCTL: CCPS SYSCLKOUT/2^n, UPPS 2^n counts) measures the time between
    /// unit position events in QCPRD (COEF overflow). Watchdog (QWDTMR/QWDPRD, SYSCLKOUT/64)
    /// times out (WTO) without pulses. Flags in QFLG with QEINT, QCLR, QFRC; output INT.
    /// <see cref="Move"/> advances the position by quadrature counts without pin events.
    /// </summary>
    public class C2000_EQEP : C2000_Peripheral, IGPIOReceiver
    {
        public C2000_EQEP(IMachine machine) : base(machine, 0x22)
        {
            INT = new GPIO();
            unit = new LimitTimer(machine.ClockSource, 1, this, "utmr", limit: 0x100000000UL, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            unit.LimitReached += UnitTimeout;
            watchdog = new LimitTimer(machine.ClockSource, 1, this, "wd", limit: 0x10000, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            watchdog.LimitReached += () => SetFlag(4);
            capTimer = new LimitTimer(machine.ClockSource, 1, this, "cap", limit: 0x10000, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            capTimer.LimitReached += () => { qepsts |= 0x0008; capOverflow = true; };    // COEF
            Reset();
        }

        public GPIO INT { get; }

        /// <summary>Position counter.</summary>
        public uint Position => poscnt;

        public override void Reset()
        {
            poscnt = posinit = 0;
            posmax = 0;
            poscmp = poscmpShadow = 0;
            posilat = posslat = poslat = 0;
            uprd = 0;
            wdprd = 0;
            decctl = 0;
            qepctl = 0;
            capctl = 0;
            posctl = 0;
            eint = flg = 0;
            qepsts = 0;
            cprd = ctmrlat = cprdlat = 0;
            qa = qb = qi = qs = false;
            upCount = 0;
            firstIndex = false;
            capOverflow = false;
            intPending = false;
            unit.Enabled = false;
            watchdog.Enabled = false;
            capTimer.Enabled = false;
        }

        public void OnGPIO(int number, bool value)
        {
            switch(number)
            {
            case 0: Edge(true, value); break;
            case 1: Edge(false, value); break;
            case 2:
            {
                var v = value ^ Bit(decctl, 6);
                var rising = v && !qi;
                qi = v;
                if(rising || (!v && ((qepctl >> 4) & 3) == 2))
                {
                    Index();
                }
                break;
            }
            case 3:
            {
                var v = value ^ Bit(decctl, 5);
                if(v != qs)
                {
                    qs = v;
                    Strobe(v);
                }
                break;
            }
            }
        }

        /// <summary>Advance the position by <paramref name="counts"/> quadrature counts (sign = direction).</summary>
        public void Move(int counts)
        {
            var steps = Math.Abs(counts);
            for(var i = 0; i < steps; i++)
            {
                Count(counts > 0 ? 1 : -1);
            }
        }

        /// <summary>Index pulse.</summary>
        public void Index()
        {
            if(!Bit(qepctl, 3))
            {
                return;
            }
            var iel = (qepctl >> 4) & 3;
            if(iel != 0)
            {
                posilat = poscnt;
            }
            var iei = (qepctl >> 8) & 3;
            if(iei == 2 || iei == 3)
            {
                poscnt = posinit;
            }
            var pcrm = (qepctl >> 12) & 3;
            if(pcrm == 0 || (pcrm == 2 && !firstIndex))
            {
                poscnt = 0;
            }
            if(!firstIndex)
            {
                firstIndex = true;
                qepsts |= 0x0002;       // FIMF
                if(Bit(qepsts, 5))
                {
                    qepsts |= 0x0040;   // FDF
                }
            }
            SetFlag(10);                // IEL
        }

        protected override ushort Read(int word)
        {
            switch(word)
            {
            case 0x00: return (ushort)poscnt;
            case 0x01: return (ushort)(poscnt >> 16);
            case 0x02: return (ushort)posinit;
            case 0x03: return (ushort)(posinit >> 16);
            case 0x04: return (ushort)posmax;
            case 0x05: return (ushort)(posmax >> 16);
            case 0x06: return (ushort)poscmp;
            case 0x07: return (ushort)(poscmp >> 16);
            case 0x08: return (ushort)posilat;
            case 0x09: return (ushort)(posilat >> 16);
            case 0x0A: return (ushort)posslat;
            case 0x0B: return (ushort)(posslat >> 16);
            case 0x0C: return (ushort)poslat;
            case 0x0D: return (ushort)(poslat >> 16);
            case 0x0E: SyncTime(machine); return (ushort)unit.Value;
            case 0x0F: SyncTime(machine); return (ushort)(unit.Value >> 16);
            case 0x10: return (ushort)uprd;
            case 0x11: return (ushort)(uprd >> 16);
            case 0x12: SyncTime(machine); return (ushort)watchdog.Value;
            case 0x13: return wdprd;
            case 0x14: return decctl;
            case 0x15: return qepctl;
            case 0x16: return capctl;
            case 0x17: return posctl;
            case 0x18: return eint;
            case 0x19: return flg;
            case 0x1C: return qepsts;
            case 0x1D: SyncTime(machine); return (ushort)capTimer.Value;
            case 0x1E: return cprd;
            case 0x1F: return ctmrlat;
            case 0x20: return cprdlat;
            default: return 0;
            }
        }

        protected override void Write(int word, ushort value)
        {
            switch(word)
            {
            case 0x00: poscnt = (poscnt & 0xFFFF0000) | value; break;
            case 0x01: poscnt = (poscnt & 0xFFFF) | ((uint)value << 16); break;
            case 0x02: posinit = (posinit & 0xFFFF0000) | value; break;
            case 0x03: posinit = (posinit & 0xFFFF) | ((uint)value << 16); break;
            case 0x04: posmax = (posmax & 0xFFFF0000) | value; break;
            case 0x05: posmax = (posmax & 0xFFFF) | ((uint)value << 16); break;
            case 0x06: case 0x07:
            {
                var v = word == 6 ? (CmpTarget & 0xFFFF0000) | value : (CmpTarget & 0xFFFF) | ((uint)value << 16);
                if(Bit(posctl, 15))
                {
                    poscmpShadow = v;
                }
                else
                {
                    poscmp = v;
                }
                break;
            }
            case 0x0E: unit.Value = Math.Min(unit.Limit, (unit.Value & 0xFFFF0000) | value); break;
            case 0x0F: unit.Value = Math.Min(unit.Limit, (unit.Value & 0xFFFF) | ((ulong)value << 16)); break;
            case 0x10: uprd = (uprd & 0xFFFF0000) | value; ApplyTimers(); break;
            case 0x11: uprd = (uprd & 0xFFFF) | ((uint)value << 16); ApplyTimers(); break;
            case 0x12: watchdog.Value = Math.Min(watchdog.Limit - 1, value); break;
            case 0x13: wdprd = value; ApplyTimers(); break;
            case 0x14: decctl = (ushort)(value & 0xFFE0); break;
            case 0x15:
                qepctl = value;
                if(Bit(value, 7))
                {
                    poscnt = posinit;       // SWI
                    qepctl &= 0xFF7F;
                }
                if(!Bit(value, 3))
                {
                    poscnt = 0;
                    firstIndex = false;
                }
                ApplyTimers();
                break;
            case 0x16: capctl = (ushort)(value & 0x807F); break;
            case 0x17: posctl = value; break;
            case 0x18: eint = (ushort)(value & 0x0FFE); break;
            case 0x1A:
                flg &= (ushort)~value;
                if(Bit(value, 0))
                {
                    intPending = false;
                    if((flg & eint & 0xFFE) != 0)
                    {
                        RaiseInt();
                    }
                }
                break;
            case 0x1B:
                for(var b = 1; b < 12; b++)
                {
                    if(Bit(value, b))
                    {
                        SetFlag(b);
                    }
                }
                break;
            case 0x1C: qepsts &= (ushort)~(value & 0x008D); break;   // UPEVNT, COEF, CDEF, PCEF write 1 to clear
            }
        }

        protected override void OnSystemConnected()
        {
            System.ClockChanged += ApplyTimers;
        }

        private uint CmpTarget => Bit(posctl, 15) ? poscmpShadow : poscmp;

        private void ApplyTimers()
        {
            unit.Enabled = false;
            unit.Frequency = Math.Max(1, SysClk);
            unit.Limit = Math.Max(1, (ulong)uprd);
            unit.Enabled = Bit(qepctl, 1) && uprd != 0;
            watchdog.Enabled = false;
            watchdog.Frequency = Math.Max(1, SysClk / 64);
            watchdog.Limit = Math.Max(1UL, wdprd);
            watchdog.Enabled = Bit(qepctl, 0) && wdprd != 0;
        }

        private void Edge(bool isA, bool level)
        {
            var src = (decctl >> 14) & 3;
            if(Bit(decctl, 10))
            {
                isA = !isA;     // SWAP
            }
            var inv = isA ? Bit(decctl, 8) : Bit(decctl, 7);
            level ^= inv;
            var oldA = qa;
            var oldB = qb;
            if(isA)
            {
                if(level == qa)
                {
                    return;
                }
                qa = level;
            }
            else
            {
                if(level == qb)
                {
                    return;
                }
                qb = level;
            }
            switch(src)
            {
            case 0:
            {
                // always all four edges: XCR divides only the clock of the other modes (TI's eqep_ex5 counts x4 with XCR = 1)
                // direction from the quadrature state change
                var dir = isA ? (qa != qb ? 1 : -1) : (qa == qb ? 1 : -1);
                Count(dir);
                break;
            }
            // direction-count, up and down count: QCLK is QEPA; XCR = 0 counts both of its edges (2x), XCR = 1
            // the rising edge only (1x)
            case 1:
                if(isA && (level || !Bit(decctl, 11)))
                {
                    Count(qb ? 1 : -1);     // direction-count: QEPA clock, QEPB direction
                }
                break;
            case 2:
                if(isA && (level || !Bit(decctl, 11)))
                {
                    Count(1);
                }
                break;
            case 3:
                if(isA && (level || !Bit(decctl, 11)))
                {
                    Count(-1);
                }
                break;
            }
            _ = oldA;
            _ = oldB;
        }

        private void Count(int dir)
        {
            if(!Bit(qepctl, 3))
            {
                return;
            }
            var oldDir = Bit(qepsts, 5);
            if((dir > 0) != oldDir && dir != 0)
            {
                SetFlag(3);         // QDC
                qepsts |= 0x0004;   // CDEF
            }
            qepsts = (ushort)(dir > 0 ? qepsts | 0x0020 : qepsts & ~0x0020);
            if(dir > 0)
            {
                if(poscnt >= posmax)
                {
                    poscnt = 0;
                    SetFlag(6);     // PCO
                }
                else
                {
                    poscnt++;
                }
            }
            else
            {
                if(poscnt == 0)
                {
                    poscnt = posmax;
                    SetFlag(5);     // PCU
                }
                else
                {
                    poscnt--;
                }
            }
            if(Bit(posctl, 12) && poscnt == poscmp)
            {
                SetFlag(8);         // PCM
                if(Bit(posctl, 15) && Bit(posctl, 14))
                {
                    poscmp = poscmpShadow;
                }
            }
            if(Bit(posctl, 15) && !Bit(posctl, 14) && poscnt == 0)
            {
                poscmp = poscmpShadow;
            }
            watchdog.Value = 0;
            // capture unit: unit position event every 2^UPPS counts
            if(Bit(capctl, 15))
            {
                var upps = 1 << (capctl & 0xF);
                if(++upCount >= upps)
                {
                    upCount = 0;
                    SyncTime(machine);
                    cprd = capOverflow ? (ushort)0xFFFF : (ushort)capTimer.Value;
                    capOverflow = false;
                    qepsts |= 0x0080;       // UPEVNT
                    capTimer.Enabled = false;
                    capTimer.Frequency = Math.Max(1, SysClk >> ((capctl >> 4) & 7));
                    capTimer.Limit = 0x10000;
                    capTimer.Value = 0;
                    capTimer.Enabled = true;
                }
            }
        }

        private void Strobe(bool level)
        {
            var sel = (qepctl >> 6) & 1;
            if(!Bit(qepctl, 3))
            {
                return;
            }
            if(level || sel == 1)
            {
                posslat = poscnt;
                SetFlag(9);
                var sei = (qepctl >> 10) & 3;
                if(sei == 2 || (sei == 3 && (level == Bit(qepsts, 5))))
                {
                    poscnt = posinit;
                }
            }
        }

        private void UnitTimeout()
        {
            poslat = poscnt;
            SyncTime(machine);
            ctmrlat = (ushort)capTimer.Value;
            cprdlat = cprd;
            if(((qepctl >> 12) & 3) == 3)
            {
                poscnt = 0;
            }
            SetFlag(11);
        }

        private void SetFlag(int bit)
        {
            flg |= (ushort)(1 << bit);
            if(Bit(eint, bit))
            {
                RaiseInt();
            }
        }

        private void RaiseInt()
        {
            if(intPending)
            {
                return;
            }
            intPending = true;
            flg |= 1;
            INT.Blink();
        }

        private uint poscnt, posinit, posmax, poscmp, poscmpShadow, posilat, posslat, poslat, uprd;
        private ushort wdprd, decctl, qepctl, capctl, posctl, eint, flg, qepsts, cprd, ctmrlat, cprdlat;
        private bool qa, qb, qi, qs, firstIndex, capOverflow, intPending;
        private int upCount;
        private readonly LimitTimer unit, watchdog, capTimer;
    }

    /// <summary>
    /// High-resolution capture (HRCAP), 0x20 words: HCCTL (SOFTRESET 10, HCCAPCLKSEL 9: PLL2 /
    /// SYSCLKOUT, RISEINTE 1, FALLINTE 2, OVFINTE 3), HCIFR/HCICLR/HCIFRC (INT 0, RISE 1, FALL 2,
    /// COUNTEROVF 3, RISEOVF 4), HCCOUNTER, HCCAPCNTRISE0/1, HCCAPCNTFALL0/1.
    /// On a falling edge of input 0 the high pulse width (in HCCAPCLK cycles, <c>captureClock</c>
    /// Hz) goes to HCCAPCNTRISE0 (previous to RISE1, RISEOVF if unread), on a rising edge the low
    /// width to HCCAPCNTFALL0. The sub-cycle (MEP) resolution is not modelled.
    /// </summary>
    public class C2000_HRCAP : C2000_Peripheral, IGPIOReceiver
    {
        public C2000_HRCAP(IMachine machine, ulong captureClock = 120000000) : base(machine, 0x20)
        {
            this.captureClock = captureClock;
            INT = new GPIO();
            Reset();
        }

        public GPIO INT { get; }

        public override void Reset()
        {
            ctl = 0;
            ifr = 0;
            rise0 = rise1 = fall0 = fall1 = 0;
            lastEdge = machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds;
            level = false;
            riseRead = true;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0 || value == level || Bit(ctl, 10))
            {
                return;
            }
            level = value;
            var now = machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds;
            var clk = Bit(ctl, 9) ? (double)SysClk : captureClock;
            var cycles = (ulong)Math.Round((now - lastEdge) * clk);
            lastEdge = now;
            if(cycles > 0xFFFF)
            {
                ifr |= 0x08;
                if(Bit(ctl, 3))
                {
                    Raise();
                }
                cycles = 0xFFFF;
            }
            if(!value)
            {
                if(!riseRead)
                {
                    ifr |= 0x10;    // RISEOVF
                }
                rise1 = rise0;
                rise0 = (ushort)cycles;
                riseRead = false;
                ifr |= 0x02;
                if(Bit(ctl, 1))
                {
                    Raise();
                }
            }
            else
            {
                fall1 = fall0;
                fall0 = (ushort)cycles;
                ifr |= 0x04;
                if(Bit(ctl, 2))
                {
                    Raise();
                }
            }
        }

        protected override ushort Read(int word)
        {
            switch(word)
            {
            case 0x00: return ctl;
            case 0x01: return ifr;
            case 0x04:
            {
                var clk = Bit(ctl, 9) ? (double)SysClk : captureClock;
                return (ushort)Math.Min(0xFFFF, (machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds - lastEdge) * clk);
            }
            case 0x10: riseRead = true; return rise0;
            case 0x12: return fall0;
            case 0x18: return rise1;
            case 0x1A: return fall1;
            default: return 0;
            }
        }

        protected override void Write(int word, ushort value)
        {
            switch(word)
            {
            case 0x00:
                if(!Eallow)
                {
                    return;
                }
                ctl = (ushort)(value & 0x060F);
                if(Bit(value, 10))
                {
                    lastEdge = machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds;
                }
                break;
            case 0x02: ifr &= (ushort)~(value & 0x1F); break;
            case 0x03: ifr |= (ushort)(value & 0x1E); if((value & 0x1E) != 0) { Raise(); } break;
            }
        }

        private void Raise()
        {
            if(Bit(ifr, 0))
            {
                return;
            }
            ifr |= 1;
            INT.Blink();
        }

        private ushort ctl, ifr, rise0, rise1, fall0, fall1;
        private double lastEdge;
        private bool level, riseRead;
        private readonly ulong captureClock;
    }
}
