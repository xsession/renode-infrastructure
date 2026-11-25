//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.MSPM0
{
    /// <summary>
    /// TIMA/TIMG timer (SLAU846 chapter 36). Instance features: <c>channels</c> (2 or 4 CCP),
    /// <c>counterBits</c> (16, TIMG12: 32), <c>prescaler</c>, <c>shadowLoad</c>, <c>shadowCompare</c>,
    /// <c>advanced</c> (TIMA: repeat counter, CC4/CC5, phase load, dead band, fault handler,
    /// complementary outputs), <c>qei</c> (TIMG8), <c>crossTriggerSources</c> (TSEL.ETSEL 0.. as
    /// instance names, datasheet tables 8-17/8-18).
    ///
    /// Counter: TIMCLK = CLKSEL (BUSCLK, MFCLK, LFCLK, 2x BUSCLK) / (CLKDIV.RATIO+1) / (CPS.PCNT+1),
    /// gated by CCLKCTL.CLKEN. CTRCTL.CM down (LOAD..0, period LOAD+1), up/down (period 2 LOAD),
    /// up (0..LOAD); CVAE start value (LOAD, unchanged, 0); REPEAT periodic or one-shot (EN clears at
    /// the end). Zero (Z) and load (L) events, compare events CCUn/CCDn when the counter reaches
    /// CC_n counting up/down (compare mode, COC = 0; CC4/CC5 on TIMA), secondary CC2U/CC2D by
    /// CC2SELU/CC2SELD. Events are computed in advance (no per-tick work); CTR reads are exact.
    /// Counter control: CZC/CLC/CAC select the channel whose ZCOND/LCOND/ACOND input conditions
    /// zero, load or advance the counter (ACOND 0: every TIMCLK; edges: edge counting).
    /// Capture (COC = 1): CCOND edges of the selected input (IFCTL.ISEL: own CCP, pair CCP, CCP0,
    /// cross trigger, FSUB0/1, COMP0-2 outputs; INV) latch CTR into CC_n with CCD/CCU events.
    /// Shadow: GCTL.SHDWLDEN loads LOAD at zero events; CCCTL.CCUPD/CCACTUPD update CC/CCACT on zero,
    /// compare down/up, zero-or-load, zero with RC = 0 (immediate otherwise).
    /// Output generator per channel: CCACT actions on Z, L, CCD, CCU, CC2D, CC2U (set, clear,
    /// toggle), software force (SWFRCACT, _CMPL), OCTL.CCPO source (generator, dead band, counter
    /// direction; pulse sources read low), CCPIV while disabled, CCPOINV, ODIS, CCPD direction. TIMA
    /// dead band (DBCTL rise/fall delays, mode 1) drives CCPn and CCPn_CMPL. Pins through the IOMUX
    /// ("TIMA0_CCP0", "TIMA0_CCP0_CMPL").
    /// TIMA: repeat counter (RC/RCLD, REPC event, SLZERCNEZ/SCERCNEZ suppression), phase load
    /// (PL, PLEN on cross trigger), fault inputs (FCTL: TIMA_FAULT0-2 pins and COMP0-2 via
    /// <see cref="OnSignalInput"/>; FL latch modes; FENACT/FEXACT output actions; FB counter stop;
    /// F interrupt). QEI (TIMG8, CZC/CLC/CAC = 4/5): CCP0/CCP1 quadrature x4 counting with QDIR,
    /// DC event on direction change, IDX zeroes in 3-input mode, QEIERR on invalid transitions.
    /// Cross trigger: CTTRIG.TRIG or CTTRIGCTL.EVTCTEN events (FSUB0/1, Z, L, CCDn, CCUn) emit
    /// TRIG0; timers with TSEL.TE whose ETSEL names this instance (or FSUB0/1 = 16/17) start.
    /// Events: CPU_INT, GEN_EVENT0 (FPUB_0), GEN_EVENT1 (FPUB_1) with bits Z 0, L 1, CCD0-3 4-7,
    /// CCU0-3 8-11, CCD4/5 12/13, CCU4/5 14/15, F 24, TOV 25, REPC 26, DC 27, QEIERR 28.
    /// Not modelled: input glitch filters (IFCTL.FE), debug halt behaviour, Hall mode XOR
    /// sampling details, TOV (trigger overflow).
    /// </summary>
    public class MSPM0_Timer : MSPM0_Peripheral
    {
        public MSPM0_Timer(IMachine machine, int powerDomain = 1, int channels = 2, int counterBits = 16, bool prescaler = true,
            bool shadowLoad = false, bool shadowCompare = false, bool advanced = false, bool qei = false, string crossTriggerSources = "")
            : base(machine, 0x2000, powerDomain)
        {
            this.channels = channels;
            mask = counterBits >= 32 ? 0xFFFFFFFFUL : (1UL << counterBits) - 1;
            this.prescaler = prescaler;
            this.shadowLoad = shadowLoad || advanced;
            this.shadowCompare = shadowCompare || advanced;
            this.advanced = advanced;
            this.qei = qei;
            sources = crossTriggerSources.Split(new[] { ',' }, StringSplitOptions.RemoveEmptyEntries);
            ticker = new LimitTimer(machine.ClockSource, 1000000, this, "ctr", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            ticker.LimitReached += OnTick;
            Context.CrossTrigger += OnCrossTrigger;
            Context.SignalInput += (signal, level) =>
            {
                if(this.advanced && signal.StartsWith("TIMA_FAULT", StringComparison.Ordinal))
                {
                    SetSystemInput("FAULT" + signal.Substring(10), level);
                }
            };
            Reset();
        }

        public override void OnSubscribedEvent(int port)
        {
            // FSUB as capture/counter input (ISEL 5/6), cross trigger source, ETSEL 16/17
            for(var n = 0; n < channels; n++)
            {
                var isel = ifctl[n] & 0xF;
                if(isel == 5 + port)
                {
                    InputEdge(n, true);
                    InputEdge(n, false);
                }
            }
            if(Bit(cttrigctl, 1) && ((cttrigctl >> 16) & 0xF) == port)
            {
                EmitCrossTrigger();
            }
            if(Bit(tsel, 9) && (tsel & 0x1F) == 16 + port)
            {
                TriggerStart();
            }
        }

        public override void OnSignalInput(string function, bool level)
        {
            if(function.StartsWith("CCP", StringComparison.Ordinal) && function.Length == 4)
            {
                var n = function[3] - '0';
                if(n >= 0 && n < 4)
                {
                    SetPinInput(n, level);
                }
            }
            else if(function == "IDX")
            {
                if(level && qei && QeiMode == 5)
                {
                    Sync();
                    ctr = 0;
                    Reschedule();
                }
            }
        }

        /// <summary>Comparator output or fault pin for the fault handler / capture inputs ("COMP0".."COMP2", "FAULT0".."FAULT2").</summary>
        public void SetSystemInput(string source, bool level)
        {
            systemInputs[source] = level;
            for(var n = 0; n < channels; n++)
            {
                var isel = ifctl[n] & 0xF;
                if(isel >= 7 && isel <= 9 && source == "COMP" + (isel - 7))
                {
                    ApplyInput(n, level);
                }
            }
            if(advanced)
            {
                EvaluateFault();
            }
        }

        public uint Counter
        {
            get
            {
                Sync();
                return (uint)ctr;
            }
        }

        protected override MSPM0_EventKind[] GroupKinds => new[] { MSPM0_EventKind.Generic, MSPM0_EventKind.Generic, MSPM0_EventKind.None };
        protected override int[] GroupPublisher => new[] { 0, 1, 1 };

        protected override void ResetRegisters()
        {
            ticker.Enabled = false;
            running = false;
            ctr = 0;
            up = false;
            ctrctl = 0xFF80;    // CZC, CAC, CLC: no channel (TRM reset)
            load = loadShadow = 0;
            Array.Clear(cc, 0, 6);
            Array.Clear(ccShadow, 0, 6);
            Array.Clear(ccctl, 0, 6);
            Array.Clear(octl, 0, 4);
            Array.Clear(ccact, 0, 4);
            Array.Clear(ccactShadow, 0, 4);
            Array.Clear(ifctl, 0, 4);
            Array.Clear(gen, 0, 4);
            Array.Clear(pinIn, 0, 4);
            Array.Clear(input, 0, 4);
            pl = dbctl = tsel = rc = rcld = fctl = fifctl = 0;
            ccpd = odis = cclkctl = cps = cttrigctl = fsctl = gctl = 0;
            clksel = clkdiv = 0;
            faultActive = false;
            qdir = 0;
            lastQei = 0;
            UpdateOutputs();
        }

        protected override uint ReadRegister(long offset)
        {
            if(offset >= 0x1810 && offset < 0x1828)
            {
                return (uint)cc[(offset - 0x1810) / 4];
            }
            if(offset >= 0x1830 && offset < 0x1848)
            {
                return ccctl[(offset - 0x1830) / 4];
            }
            if(offset >= 0x1850 && offset < 0x1860)
            {
                return octl[(offset - 0x1850) / 4];
            }
            if(offset >= 0x1870 && offset < 0x1880)
            {
                return ccact[(offset - 0x1870) / 4];
            }
            if(offset >= 0x1880 && offset < 0x1890)
            {
                return ifctl[(offset - 0x1880) / 4];
            }
            switch(offset)
            {
            case 0x1000: return clkdiv;
            case 0x1008: return clksel;
            case 0x1100: return ccpd;
            case 0x1104: return odis;
            case 0x1108: return cclkctl;
            case 0x110C: return cps;
            case 0x1110: return 0;
            case 0x1114: return cttrigctl;
            case 0x1120: return fsctl;
            case 0x1124: return gctl;
            case 0x1800: return Counter;
            case 0x1804: return ctrctl | (running ? 1u : 0u);
            case 0x1808: return (uint)load;
            case 0x18A0: return pl;
            case 0x18A4: return dbctl;
            case 0x18B0: return tsel;
            case 0x18B4: return rc;
            case 0x18B8: return rcld;
            case 0x18BC: return qdir;
            case 0x18D0: return fctl;
            case 0x18D4: return fifctl;
            default: return 0;
            }
        }

        protected override void WriteRegister(long offset, uint value)
        {
            if(offset >= 0x1810 && offset < 0x1828)
            {
                var n = (int)((offset - 0x1810) / 4);
                WriteCompare(n, value & mask);
                return;
            }
            if(offset >= 0x1830 && offset < 0x1848)
            {
                Sync();
                ccctl[(offset - 0x1830) / 4] = value;
                Reschedule();
                return;
            }
            if(offset >= 0x1850 && offset < 0x1860)
            {
                octl[(offset - 0x1850) / 4] = value & 0x3F;
                UpdateOutputs();
                return;
            }
            if(offset >= 0x1870 && offset < 0x1880)
            {
                var n = (int)((offset - 0x1870) / 4);
                var upd = (ccctl[n] >> 26) & 7;
                if(shadowCompare && upd != 0 && running)
                {
                    ccactShadow[n] = value;
                    ccactPending[n] = true;
                }
                else
                {
                    ccact[n] = value;
                }
                ApplySoftwareForce();
                return;
            }
            if(offset >= 0x1880 && offset < 0x1890)
            {
                ifctl[(offset - 0x1880) / 4] = value & 0x1B8F;
                return;
            }
            Sync();
            switch(offset)
            {
            case 0x1000: clkdiv = value & 7; break;
            case 0x1008: clksel = value & 0x1E; break;
            case 0x1100: ccpd = value & 0xF; UpdateOutputs(); break;
            case 0x1104: odis = value & 0xF; UpdateOutputs(); break;
            case 0x1108: cclkctl = value & 1; break;
            case 0x110C: cps = prescaler ? value & 0xFF : 0; break;
            case 0x1114: cttrigctl = value & 0x000F0003; break;
            case 0x111C:
                if(Bit(value, 0))
                {
                    EmitCrossTrigger();
                }
                break;
            case 0x1120: fsctl = value & 0x7F; break;
            case 0x1124: gctl = value & 1; break;
            case 0x1800: ctr = value & mask; break;
            case 0x1804: WriteCtrctl(value); break;
            case 0x1808:
                if(shadowLoad && Bit(gctl, 0) && running)
                {
                    loadShadow = value & mask;
                    loadPending = true;
                }
                else
                {
                    load = value & mask;
                }
                break;
            case 0x18A0: pl = value & (uint)mask; break;
            case 0x18A4: dbctl = value & 0x0FFF1FFF; break;
            case 0x18B0: tsel = value & 0x21F; break;
            case 0x18B4: rc = value & 0xFF; break;
            case 0x18B8: rcld = value & 0xFF; break;
            case 0x18D0: fctl = value & 0x3F9D; EvaluateFault(); break;
            case 0x18D4: fifctl = value & 0x1B; break;
            }
            Reschedule();
        }

        // ------------------------------------------------------------------ counter

        private int Mode => (int)((ctrctl >> 4) & 3);       // 0 down, 1 up/down, 2 up
        private bool Repeat => ((ctrctl >> 1) & 7) != 0;
        private int QeiMode => (int)((ctrctl >> 13) & 7);    // CZC 4/5
        private int AdvanceChannel => (int)((ctrctl >> 10) & 7);
        private bool InternalAdvance => AdvanceChannel >= channels || AdvanceChannel >= 4 || ((ccctl[AdvanceChannel] >> 4) & 7) == 0;

        private double TimClk
        {
            get
            {
                if(!Bit(cclkctl, 0))
                {
                    return 0;
                }
                double src;
                if(Bit(clksel, 1))
                {
                    src = Clocks?.LFCLK ?? 32768;
                }
                else if(Bit(clksel, 2))
                {
                    src = Clocks?.MFCLK ?? 4000000;
                }
                else if(Bit(clksel, 4))
                {
                    src = 2.0 * BusClock;
                }
                else if(Bit(clksel, 3))
                {
                    src = BusClock;
                }
                else
                {
                    return 0;
                }
                return src / ((clkdiv & 7) + 1) / ((cps & 0xFF) + 1);
            }
        }

        private void WriteCtrctl(uint value)
        {
            var wasRunning = running;
            ctrctl = value & 0x3F8FFFFE;
            var en = Bit(value, 0);
            if(en && !wasRunning)
            {
                Start();
            }
            else if(!en && wasRunning)
            {
                running = false;
                ticker.Enabled = false;
                UpdateOutputs();
            }
        }

        private void Start()
        {
            switch((ctrctl >> 28) & 3)
            {
            case 0: ctr = load; break;
            case 2: ctr = 0; break;
            }
            if(Mode == 2)
            {
                up = true;
            }
            else if(Mode == 0)
            {
                up = false;
            }
            else
            {
                up = ctr < load && ((ctrctl >> 28) & 3) != 0;   // from LOAD counting down, otherwise up
            }
            if(advanced && Bit(ctrctl, 24) && pl != 0)
            {
                ctr = pl;
            }
            rc = rcld;
            running = true;
            for(var n = 0; n < Math.Min(channels, 4); n++)
            {
                gen[n] = Bit(octl[n], 5);   // CCPIV
            }
            UpdateOutputs();
            Reschedule();
        }

        /// <summary>Bring ctr to the current time (between scheduled events the counter moves linearly).</summary>
        private void Sync()
        {
            if(!running || !ticker.Enabled)
            {
                return;
            }
            SyncTime();
            var elapsed = ticker.Value;
            if(elapsed == 0)
            {
                return;
            }
            ctr = up ? (ctr + elapsed) & mask : (ctr - elapsed) & mask;
            ticker.Limit = Math.Max(1, ticker.Limit - elapsed);
            ticker.Value = 0;
        }

        private void SyncTime()
        {
            if(machine.SystemBus.TryGetCurrentCPU(out var c) && c is Antmicro.Renode.Peripherals.CPU.BaseCPU b && b.OnPossessedThread)
            {
                b.SyncTime();
            }
        }

        private void Reschedule()
        {
            ticker.Enabled = false;
            if(!running || !InternalAdvance || IsQei)
            {
                return;
            }
            var clk = TimClk;
            if(clk <= 0)
            {
                return;
            }
            var d = DistanceToNext();
            if(d == 0)
            {
                return;
            }
            ticker.Frequency = (ulong)Math.Max(1, Math.Round(clk));
            ticker.Value = 0;
            ticker.Limit = d;
            ticker.Enabled = true;
        }

        private bool IsQei => qei && (QeiMode == 4 || QeiMode == 5);

        /// <summary>Ticks to the next value where something happens, from (ctr, up).</summary>
        private ulong DistanceToNext()
        {
            if(Mode == 2 || (Mode == 1 && up))
            {
                if(ctr >= load)
                {
                    return 1;   // wrap (up) or turn (up/down handled at arrival)
                }
                var best = load - ctr;
                foreach(var v in CompareValues())
                {
                    if(v > ctr && v - ctr < best)
                    {
                        best = v - ctr;
                    }
                }
                return best;
            }
            if(ctr == 0)
            {
                return 1;
            }
            var bestDown = ctr;
            foreach(var v in CompareValues())
            {
                if(v < ctr && ctr - v < bestDown)
                {
                    bestDown = ctr - v;
                }
            }
            return bestDown;
        }

        private IEnumerable<ulong> CompareValues()
        {
            for(var n = 0; n < (advanced ? 6 : channels); n++)
            {
                if(n < 4 && Bit(ccctl[n], 17))
                {
                    continue;       // capture channel
                }
                yield return cc[n];
            }
        }

        private void OnTick()
        {
            var d = ticker.Limit;
            ticker.Enabled = false;
            if(!running)
            {
                return;
            }
            Step(d);
            Reschedule();
        }

        /// <summary>Advance by d ticks (d reaches exactly the next event value) and handle arrival.</summary>
        private void Step(ulong d)
        {
            if(Mode == 2)
            {
                if(ctr >= load)
                {
                    ctr = 0;
                    Arrive(true, true);
                    return;
                }
                ctr += d;
                Arrive(true, false);
                return;
            }
            if(Mode == 0)
            {
                if(ctr == 0)
                {
                    ctr = load;
                    Arrive(false, true);
                    return;
                }
                ctr -= d;
                Arrive(false, false);
                return;
            }
            // up/down
            if(up)
            {
                if(ctr >= load)
                {
                    ctr = load - 1;
                    up = false;
                    Arrive(false, false);
                    return;
                }
                ctr += d;
                Arrive(true, false);
            }
            else
            {
                if(ctr == 0)
                {
                    ctr = 1;
                    up = true;
                    Arrive(true, false);
                    return;
                }
                ctr -= d;
                Arrive(false, false);
            }
        }

        /// <summary>Events at the counter's new value.</summary>
        private void Arrive(bool countingUp, bool wrapped)
        {
            uint events = 0;
            bool zero, atLoad;
            if(Mode == 0)
            {
                zero = ctr == 0 && !wrapped;
                atLoad = wrapped;
            }
            else if(Mode == 2)
            {
                zero = wrapped;
                atLoad = ctr == load && !wrapped;
            }
            else
            {
                zero = ctr == 0;
                atLoad = ctr == load;
            }
            var repeatZero = true;
            if(zero || atLoad)
            {
                // repeat counter (TIMA): counts loads/zeroes depending on the mode
                if(advanced && ((Mode == 2 && atLoad) || (Mode != 2 && zero)))
                {
                    if(rc == 0)
                    {
                        rc = rcld;
                        events |= 1u << 26;     // REPC
                    }
                    else
                    {
                        rc--;
                        repeatZero = false;
                    }
                }
            }
            var suppress = advanced && Bit(ctrctl, 23) && !repeatZero;
            if(zero)
            {
                if(!suppress)
                {
                    events |= 1u << 0;
                }
                Action(a => a & 3, 0);
                ShadowUpdates(1, repeatZero);
                if(shadowLoad && Bit(gctl, 0) && loadPending)
                {
                    load = loadShadow;
                    loadPending = false;
                }
            }
            if(atLoad)
            {
                if(!suppress)
                {
                    events |= 1u << 1;
                }
                Action(a => (a >> 3) & 3, 1);
                if(Mode == 1)
                {
                    ShadowUpdates(4, repeatZero);
                }
            }
            if(zero && Mode == 1)
            {
                ShadowUpdates(4, repeatZero);
            }
            for(var n = 0; n < (advanced ? 6 : channels); n++)
            {
                if(n < 4 && Bit(ccctl[n], 17))
                {
                    continue;
                }
                if(cc[n] != ctr)
                {
                    continue;
                }
                var suppressCompare = advanced && Bit(ccctl[n], 25) && !repeatZero;
                var bit = countingUp ? (n < 4 ? 8 + n : 14 + (n - 4)) : (n < 4 ? 4 + n : 12 + (n - 4));
                if(!suppressCompare)
                {
                    events |= 1u << bit;
                }
                if(n < 4)
                {
                    Action(a => countingUp ? (a >> 9) & 3 : (a >> 6) & 3, n, true);
                }
                ShadowCompareAt(n, countingUp ? 3u : 2u);
                SecondaryCompare(n, countingUp);
            }
            Raise(events);
            if(!Repeat && ((Mode == 2 && atLoad) || (Mode != 2 && zero)))
            {
                running = false;
                ticker.Enabled = false;
            }
            UpdateOutputs();
        }

        private void Raise(uint events)
        {
            if(events == 0)
            {
                return;
            }
            SetRaw(0, events);
            SetRaw(1, events);
            SetRaw(2, events);
            if(Bit(cttrigctl, 1))
            {
                var sel = (cttrigctl >> 16) & 0xF;
                int bit;
                switch(sel)
                {
                case 2: bit = 0; break;
                case 3: bit = 1; break;
                default: bit = sel >= 4 && sel <= 7 ? (int)(4 + sel - 4) : sel >= 8 && sel <= 11 ? (int)(8 + sel - 8) : -1; break;
                }
                if(bit >= 0 && Bit(events, bit))
                {
                    EmitCrossTrigger();
                }
            }
        }

        // ------------------------------------------------------------------ compare / shadow

        private void WriteCompare(int n, ulong value)
        {
            if(n < 4 && Bit(ccctl[n], 17))
            {
                cc[n] = value;      // capture register written by software
                return;
            }
            var upd = (ccctl[n] >> 18) & 7;
            if(shadowCompare && upd != 0 && running)
            {
                ccShadow[n] = value;
                ccPending[n] = true;
                return;
            }
            Sync();
            cc[n] = value;
            Reschedule();
        }

        private void ShadowUpdates(uint condition, bool repeatZero)
        {
            for(var n = 0; n < 6; n++)
            {
                var upd = (ccctl[n] >> 18) & 7;
                var hit = upd == condition || (condition == 1 && upd == 5 && repeatZero) || (condition == 1 && upd == 4);
                if(ccPending[n] && hit)
                {
                    cc[n] = ccShadow[n];
                    ccPending[n] = false;
                }
                if(n < 4)
                {
                    var aupd = (ccctl[n] >> 26) & 7;
                    var ahit = aupd == condition || (condition == 1 && aupd == 5 && repeatZero) || (condition == 1 && aupd == 4);
                    if(ccactPending[n] && ahit)
                    {
                        ccact[n] = ccactShadow[n];
                        ccactPending[n] = false;
                    }
                }
            }
        }

        private void ShadowCompareAt(int n, uint condition)
        {
            var upd = (ccctl[n] >> 18) & 7;
            if(ccPending[n] && upd == condition)
            {
                cc[n] = ccShadow[n];
                ccPending[n] = false;
            }
        }

        private void SecondaryCompare(int source, bool countingUp)
        {
            // CC2SELU/CC2SELD of each channel choose the source of its secondary events
            for(var n = 0; n < Math.Min(channels, 4); n++)
            {
                var sel = countingUp ? (ccctl[n] >> 22) & 7 : (ccctl[n] >> 29) & 7;
                if(sel == source)
                {
                    Action(a => countingUp ? (a >> 15) & 3 : (a >> 12) & 3, n, true);
                }
            }
        }

        // ------------------------------------------------------------------ output generator

        private void Action(Func<uint, uint> field, int which, bool single = false)
        {
            if(single)
            {
                Apply(which, field(ccact[which]));
                return;
            }
            for(var n = 0; n < Math.Min(channels, 4); n++)
            {
                Apply(n, field(ccact[n]));
            }
        }

        private void Apply(int n, uint action)
        {
            switch(action)
            {
            case 1: gen[n] = true; break;
            case 2: gen[n] = false; break;
            case 3: gen[n] = !gen[n]; break;
            }
        }

        private void ApplySoftwareForce()
        {
            UpdateOutputs();
        }

        private bool OutputLevel(int n, bool complement)
        {
            bool v;
            var src = octl[n] & 0xF;
            switch(src)
            {
            case 0:
            case 12:
                v = complement ? !gen[n] : gen[n];
                break;
            case 13:
                v = up;
                break;
            case 8:
                v = input[0];
                break;
            case 9:
                v = input[1];
                break;
            default:
                v = false;  // 1-cycle pulse sources
                break;
            }
            if(!running)
            {
                v = complement ? !Bit(octl[n], 5) : Bit(octl[n], 5);
            }
            var force = (ccact[n] >> (complement ? 30 : 28)) & 3;
            if(force == 1)
            {
                v = true;
            }
            else if(force == 2)
            {
                v = false;
            }
            if(advanced && faultActive)
            {
                var fen = (ccact[n] >> 22) & 7;
                switch(fen)
                {
                case 1: v = true; break;
                case 2: v = false; break;
                case 3: v = !v; break;
                case 4: v = false; break;   // high-Z modelled as low
                }
            }
            if(Bit(odis, n))
            {
                v = false;
            }
            return v ^ Bit(octl[n], 4);
        }

        private void UpdateOutputs()
        {
            for(var n = 0; n < Math.Min(channels, 4); n++)
            {
                if(!Bit(ccpd, n))
                {
                    continue;   // input
                }
                var main = OutputLevel(n, false);
                if(advanced && (octl[n] & 0xF) == 12 && running)
                {
                    DeadBand(n, main);
                    continue;
                }
                Drive(n, false, main);
                if(advanced)
                {
                    Drive(n, true, OutputLevel(n, true));
                }
            }
        }

        private void Drive(int n, bool complement, bool level)
        {
            var key = n * 2 + (complement ? 1 : 0);
            if(driven.TryGetValue(key, out var old) && old == level)
            {
                return;
            }
            driven[key] = level;
            DriveSignal(complement ? "CCP" + n + "_CMPL" : "CCP" + n, level);
        }

        private void DeadBand(int n, bool level)
        {
            // rising edges of either output are delayed: CCPn by RISEDELAY, CCPn_CMPL by FALLDELAY
            var clk = Math.Max(1.0, TimClk);
            if(level)
            {
                Drive(n, true, false);
                Delay((dbctl & 0xFFF) / clk, () => Drive(n, false, gen[n]));
            }
            else
            {
                Drive(n, false, false);
                Delay(((dbctl >> 16) & 0xFFF) / clk, () => Drive(n, true, !gen[n]));
            }
        }

        private void Delay(double seconds, Action a)
        {
            if(seconds <= 0)
            {
                a();
                return;
            }
            machine.ScheduleAction(TimeInterval.FromSeconds(seconds), _ => a());
        }

        // ------------------------------------------------------------------ inputs

        private void SetPinInput(int n, bool level)
        {
            pinIn[n] = level;
            if(IsQei && n < 2)
            {
                Quadrature();
                return;
            }
            for(var k = 0; k < channels; k++)
            {
                var isel = ifctl[k] & 0xF;
                if((isel == 0 && k == n) || (isel == 1 && (k ^ 1) == n) || (isel == 2 && n == 0))
                {
                    ApplyInput(k, level);
                }
                else if(isel == 4)
                {
                    ApplyInput(k, pinIn[0] ^ pinIn[1] ^ pinIn[2]);
                }
            }
        }

        private void ApplyInput(int n, bool raw)
        {
            var level = raw ^ Bit(ifctl[n], 7);
            if(input[n] == level)
            {
                return;
            }
            input[n] = level;
            InputEdge(n, level);
        }

        private static bool CondMatch(uint cond, bool rising)
        {
            return cond == 3 || (cond == 1 && rising) || (cond == 2 && !rising);
        }

        private void InputEdge(int n, bool rising)
        {
            var c = ccctl[n];
            Sync();
            if(running)
            {
                // counter control from this channel
                if(((ctrctl >> 13) & 7) == n && CondMatch((c >> 12) & 7, rising))
                {
                    ctr = 0;
                    Arrive(up, Mode == 2);
                }
                if(((ctrctl >> 7) & 7) == n && CondMatch((c >> 8) & 7, rising))
                {
                    ctr = load;
                    Arrive(up, Mode == 0);
                }
                var acond = (c >> 4) & 7;
                if(AdvanceChannel == n && acond != 0 && (CondMatch(acond, rising) || (acond == 5 && rising)))
                {
                    // edge counting: one advance
                    Step(1);
                }
            }
            if(Bit(c, 17) && CondMatch(c & 7, rising))
            {
                cc[n] = ctr;
                Raise(1u << (up ? 8 + n : 4 + n));
                Action(a => (a >> 6) & 3, n, true);
            }
            Reschedule();
        }

        private void Quadrature()
        {
            var state = (pinIn[0] ? 2 : 0) | (pinIn[1] ? 1 : 0);
            // Gray sequence 00 -> 10 -> 11 -> 01 -> 00 is forward (A leads B)
            int[] order = { 0, 2, 3, 1 };
            var from = Array.IndexOf(order, lastQei);
            var to = Array.IndexOf(order, state);
            lastQei = state;
            var diff = (to - from + 4) % 4;
            if(diff == 0)
            {
                return;
            }
            if(diff == 2)
            {
                Raise(1u << 28);    // QEIERR: both inputs changed
                return;
            }
            var forward = diff == 1;
            var newDir = forward ? 1u : 0u;
            if(newDir != qdir)
            {
                qdir = newDir;
                Raise(1u << 27);    // DC
            }
            if(!running)
            {
                return;
            }
            up = forward;
            if(forward)
            {
                ctr = ctr >= load ? 0 : ctr + 1;
                Arrive(true, ctr == 0);
            }
            else
            {
                ctr = ctr == 0 ? load : ctr - 1;
                Arrive(false, ctr == load);
            }
        }

        // ------------------------------------------------------------------ cross trigger, fault

        private void EmitCrossTrigger()
        {
            if(!Bit(cttrigctl, 0) && !Bit(cttrigctl, 1))
            {
                return;
            }
            Context.RaiseCrossTrigger(Name);
            for(var n = 0; n < channels; n++)
            {
                if((ifctl[n] & 0xF) == 3)
                {
                    InputEdge(n, true);
                }
            }
        }

        private void OnCrossTrigger(string source)
        {
            if(!Bit(tsel, 9))
            {
                return;
            }
            var sel = (int)(tsel & 0x1F);
            if(sel < sources.Length && sources[sel] == source)
            {
                TriggerStart();
            }
        }

        private void TriggerStart()
        {
            if(advanced && Bit(ctrctl, 24))
            {
                Sync();
                ctr = pl;
            }
            if(!running)
            {
                Start();
            }
            else
            {
                for(var n = 0; n < 6; n++)
                {
                    if(ccPending[n] && ((ccctl[n] >> 18) & 7) == 6)
                    {
                        cc[n] = ccShadow[n];
                        ccPending[n] = false;
                    }
                }
                Reschedule();
            }
        }

        private void EvaluateFault()
        {
            if(!advanced || !Bit(fctl, 0))
            {
                SetFault(false);
                return;
            }
            var any = false;
            string[] names = { "COMP0", "COMP1", "COMP2", "FAULT0", "FAULT1", "FAULT2" };
            for(var k = 0; k < 6; k++)
            {
                if(Bit(fctl, 8 + k) && systemInputs.TryGetValue(names[k], out var v))
                {
                    any |= Bit(fctl, 2) ? !v : v;       // FI: fault input polarity (1 = active low)
                }
            }
            if(any)
            {
                SetFault(true);
            }
            else if(((fctl >> 3) & 3) == 0)
            {
                SetFault(false);                         // not latched
            }
        }

        private void SetFault(bool on)
        {
            if(on == faultActive)
            {
                return;
            }
            faultActive = on;
            if(on)
            {
                Raise(1u << 24);
                if(Bit(ctrctl, 18))
                {
                    Sync();
                    ticker.Enabled = false;     // FB: counter stops while faulted
                }
            }
            else
            {
                Reschedule();
            }
            UpdateOutputs();
        }

        private readonly int channels;
        private readonly ulong mask;
        private readonly bool prescaler, shadowLoad, shadowCompare, advanced, qei;
        private readonly string[] sources;
        private readonly LimitTimer ticker;
        private bool running, up, loadPending, faultActive;
        private ulong ctr, load, loadShadow;
        private uint ctrctl, ccpd, odis, cclkctl, cps, cttrigctl, fsctl, gctl, clksel, clkdiv;
        private uint pl, dbctl, tsel, rc, rcld, fctl, fifctl, qdir;
        private int lastQei;
        private readonly ulong[] cc = new ulong[6], ccShadow = new ulong[6];
        private readonly bool[] ccPending = new bool[6], ccactPending = new bool[4];
        private readonly uint[] ccctl = new uint[6], octl = new uint[4], ccact = new uint[4], ccactShadow = new uint[4], ifctl = new uint[4];
        private readonly bool[] gen = new bool[4], pinIn = new bool[4], input = new bool[4];
        private readonly Dictionary<int, bool> driven = new Dictionary<int, bool>();
        private readonly Dictionary<string, bool> systemInputs = new Dictionary<string, bool>();
    }
}
