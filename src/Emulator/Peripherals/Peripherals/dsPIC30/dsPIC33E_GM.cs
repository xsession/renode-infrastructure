//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Sensor;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>
    /// dsPIC33EP GM/MC high-speed PWM at 0x0C00 (DS70000689 section 16): PTCON, PTCON2, PTPER, SEVTCMP, MDC,
    /// STCON, STCON2, STPER, SSEVTCMP, CHOP, PWMKEY, then per generator (0x20 bytes from 0x20) PWMCONx, IOCONx,
    /// FCLCONx, PDCx, PHASEx, DTRx, ALTDTRx, SDCx, SPHASEx, TRIGx, TRGCONx, STRIGx, PWMCAPx, LEBCONx, LEBDLYx,
    /// AUXCONx.
    ///
    /// Clock: Fosc (2 Fcy) / 2^PCLKDIV (STCON2 for generators with MTBS). Period: PTPER (STPER) + 1 ticks, or
    /// PHASEx + 1 with ITB; in master mode PHASEx shifts the generator's counter. Duty PDCx (MDC with MDCS):
    /// edge-aligned the active time is [0, duty), center-aligned (CAM) the period doubles and the active time
    /// is 2 x duty centred in it. Output modes (PMOD): complementary (PWMxL the inverse, rising edges
    /// delayed by DTRx / ALTDTRx unless DTC = 10), redundant, push-pull (alternate periods), true independent
    /// (PWMxL from SDCx). Then SWAP, override (OVRENH/L, OVRDAT), current limit (CLMOD, CLSRC, CLDAT,
    /// cycle by cycle), fault (FLTMOD 00 latched until the source is inactive and FCLCONx is written, 01
    /// cycle by cycle; FLTSRC, FLTPOL, FLTDAT) and polarity (POLH/POLL). PENH/PENL give the pins to the
    /// PWM (<c>pins</c>, "B14,B15,..." = PWM1H, PWM1L, PWM2H, ... on <c>portA</c>-<c>portC</c>).
    /// Fault/current-limit sources: inputs 1-8 = FLT1-FLT8 (high = active with FLTPOL 0), input 32 = FLT32
    /// (the Class B pin, asserted when low, released at reset), comparators 1-5 (<c>comparators</c>).
    /// With PWMLOCK (FOSCSEL bit 6, from <c>system</c>) IOCONx/FCLCONx writes need the PWMKEY 0xABCD,
    /// 0x4321 unlock just before.
    /// Events: TRIGx compare (TRGDIV postscaler, TRGSTRT delay) triggers ADC1 (SSRCG 1, generators 1-3)
    /// and the PWMx interrupt (TRGIEN, TRGSTAT); faults set FLTSTAT (FLTIEN), current limits CLSTAT
    /// (CLIEN). SEVTCMP on the primary master time base (SEVTPS postscaler) triggers ADC1 (SSRC 011) and
    /// the special event interrupt (SEIEN, SESTAT); SSEVTCMP the secondary one (SSRC 101).
    /// Outputs: 0-11 pin levels (PWM1H, PWM1L, ...), 12-17 PWM1-PWM6 interrupts, 18 special event, 19
    /// secondary special event, 20 special event trigger pulse (PTG input).
    /// Not modelled: chop, leading-edge blanking, PWMCAP, dead-time compensation, external sync, the
    /// secondary (STRIG) triggers and immediate-update timing (all register updates take effect at once).
    /// </summary>
    public class dsPIC33E_HSPWM : dsPIC30_Sfr, IGPIOReceiver, INumberedGPIOOutput
    {
        public dsPIC33E_HSPWM(IMachine machine, dsPIC33F_SystemControl system = null, int generators = 6,
            dsPIC33F_ADC1 adc = null, dsPIC33E_Comparator comparators = null, string pins = "",
            dsPIC30_GPIOPort portA = null, dsPIC30_GPIOPort portB = null, dsPIC30_GPIOPort portC = null,
            ulong frequency = 60000000) : base(machine, 0x20 + 0x20 * generators)
        {
            this.system = system;
            this.adc = adc;
            this.frequency = frequency;
            count = generators;
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 21; i++)
            {
                c[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            gens = new Gen[count];
            for(var g = 0; g < count; g++)
            {
                var n = g;
                gens[g] = new Gen();
                gens[g].Timer = new LimitTimer(machine.ClockSource, 1000000, this, "pwm" + (g + 1), limit: 1,
                    direction: Direction.Ascending, workMode: WorkMode.Periodic, eventEnabled: true);
                gens[g].Timer.LimitReached += () => OnGenEvent(n);
            }
            master = new LimitTimer(machine.ClockSource, 1000000, this, "ptmr", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            master.LimitReached += () => OnMasterEvent(0);
            secondary = new LimitTimer(machine.ClockSource, 1000000, this, "stmr", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            secondary.LimitReached += () => OnMasterEvent(1);
            var ports = new Dictionary<char, dsPIC30_GPIOPort> { { 'A', portA }, { 'B', portB }, { 'C', portC } };
            pinPort = new dsPIC30_GPIOPort[2 * count];
            pinNumber = new int[2 * count];
            var list = (pins ?? "").Split(new[] { ',' }, StringSplitOptions.RemoveEmptyEntries);
            for(var i = 0; i < 2 * count && i < list.Length; i++)
            {
                var t = list[i].Trim();
                if(t.Length >= 2 && ports.TryGetValue(char.ToUpper(t[0]), out var port))
                {
                    pinPort[i] = port;
                    pinNumber[i] = int.Parse(t.Substring(1));
                }
            }
            if(comparators != null)
            {
                comparators.OutputChanged += (n, v) => { cmpLevel[n] = v; Reevaluate(); };
            }
            if(system != null)
            {
                system.ClockChanged += _ => Restart();
            }
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        /// <summary>Generator <paramref name="g"/> (1-based) PWM frequency in Hz (0 while off).</summary>
        public double Frequency(int g) => On && g >= 1 && g <= count ? Clock(gens[g - 1]) / Period(gens[g - 1]) : 0;

        /// <summary>Generator <paramref name="g"/> (1-based) duty cycle of PWMxH before dead time (0..1).</summary>
        public double DutyCycle(int g)
        {
            if(g < 1 || g > count)
            {
                return 0;
            }
            var x = gens[g - 1];
            var p = Period(x);
            var d = Math.Min(Duty(x), Cam(x) ? p / 2 : p);
            return p == 0 ? 0 : (Cam(x) ? 2.0 * d : d) / p;
        }

        /// <summary>PWMxH/PWMxL level counts since the module was enabled: rising edges of output n (0 = PWM1H).</summary>
        public ulong RisingEdges(int output) => output >= 0 && output < 2 * count ? gens[output / 2].Rises[output % 2] : 0;

        public override void Reset()
        {
            ptcon = ptcon2 = stcon = stcon2 = sevtcmp = ssevtcmp = mdc = chop = 0;
            ptper = stper = 0x00F8;
            unlockStage = 0;
            unlocked = false;
            sevCount = ssevCount = 0;
            foreach(var g in gens)
            {
                g.Pwmcon = 0;
                g.Iocon = 0xC000;
                g.Fclcon = 0x00F8;        // FLTSRC = FLT32, latched mode (DS70000689 16.1.1)
                g.Pdc = 0xFFF8;
                g.Phase = g.Dtr = g.Altdtr = g.Sdc = g.Sphase = g.Trig = g.Trgcon = g.Strig = 0;
                g.Lebcon = g.Lebdly = g.Auxcon = 0;
                g.FaultLatched = g.ClActive = false;
                g.Timer.Enabled = false;
                g.Rises[0] = g.Rises[1] = 0;
            }
            Array.Clear(faultLevel, 0, faultLevel.Length);
            faultLevel[32] = true;       // FLT32 pulled high (not asserted)
            master.Enabled = secondary.Enabled = false;
            for(var i = 0; i < 2 * count; i++)
            {
                pinPort[i]?.ReleasePeripheral(pinNumber[i]);
                Connections[i].Unset();
            }
        }

        public void OnGPIO(int number, bool value)
        {
            if(number >= 0 && number < faultLevel.Length)
            {
                faultLevel[number] = value;
                Reevaluate();
            }
        }

        protected override ushort Read(long offset)
        {
            switch(offset)
            {
            case 0x00: return ptcon;
            case 0x02: return ptcon2;
            case 0x04: return ptper;
            case 0x06: return sevtcmp;
            case 0x0A: return mdc;
            case 0x0E: return stcon;
            case 0x10: return stcon2;
            case 0x12: return stper;
            case 0x14: return ssevtcmp;
            case 0x1A: return chop;
            case 0x1E: return 0;
            }
            var gi = (int)(offset - 0x20) / 0x20;
            if(gi < 0 || gi >= count)
            {
                return 0;
            }
            var g = gens[gi];
            switch((offset - 0x20) % 0x20)
            {
            case 0x00: return g.Pwmcon;
            case 0x02: return g.Iocon;
            case 0x04: return g.Fclcon;
            case 0x06: return g.Pdc;
            case 0x08: return g.Phase;
            case 0x0A: return g.Dtr;
            case 0x0C: return g.Altdtr;
            case 0x0E: return g.Sdc;
            case 0x10: return g.Sphase;
            case 0x12: return g.Trig;
            case 0x14: return g.Trgcon;
            case 0x16: return g.Strig;
            case 0x18: return (ushort)Counter(g);
            case 0x1A: return g.Lebcon;
            case 0x1C: return g.Lebdly;
            default: return g.Auxcon;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            var wasUnlocked = unlocked;
            unlocked = false;
            switch(offset)
            {
            case 0x00:
            {
                var wasOn = On;
                var v = Merge(ptcon, value, mask);
                var sestat = Bit(ptcon, 12) && Bit(v, 12);                  // SESTAT: writing 0 clears it
                ptcon = (ushort)((v & 0xAFFF) | (sestat ? 0x1000 : 0));
                if(On != wasOn)
                {
                    Restart();
                }
                return;
            }
            case 0x02: ptcon2 = (ushort)(Merge(ptcon2, value, mask) & 7); Restart(); return;
            case 0x04: ptper = Merge(ptper, value, mask); Restart(); return;
            case 0x06: sevtcmp = Merge(sevtcmp, value, mask); return;
            case 0x0A: mdc = Merge(mdc, value, mask); Reevaluate(); return;
            case 0x0E: stcon = (ushort)(Merge(stcon, value, mask) & 0x1FFF); return;
            case 0x10: stcon2 = (ushort)(Merge(stcon2, value, mask) & 7); Restart(); return;
            case 0x12: stper = Merge(stper, value, mask); Restart(); return;
            case 0x14: ssevtcmp = Merge(ssevtcmp, value, mask); return;
            case 0x1A: chop = (ushort)(Merge(chop, value, mask) & 0x83FF); return;
            case 0x1E:
            {
                var key = Merge(0, value, mask);
                if(key == 0xABCD)
                {
                    unlockStage = 1;
                }
                else if(key == 0x4321 && unlockStage == 1)
                {
                    unlockStage = 0;
                    unlocked = true;
                }
                else
                {
                    unlockStage = 0;
                }
                return;
            }
            }
            unlockStage = 0;
            var gi = (int)(offset - 0x20) / 0x20;
            if(gi < 0 || gi >= count)
            {
                return;
            }
            var g = gens[gi];
            switch((offset - 0x20) % 0x20)
            {
            case 0x00:
                g.Pwmcon = (ushort)((Merge(g.Pwmcon, value, mask) & 0x1FEF) | (g.Pwmcon & 0xE000));
                if(!Bit(g.Pwmcon, 12)) { g.Pwmcon &= 0x7FFF; }
                if(!Bit(g.Pwmcon, 11)) { g.Pwmcon &= 0xBFFF; }
                if(!Bit(g.Pwmcon, 10)) { g.Pwmcon &= 0xDFFF; }
                Restart();
                return;
            case 0x02:
                if(Locked && !wasUnlocked)
                {
                    this.Log(LogLevel.Warning, "IOCON{0} write ignored: PWMLOCK set and no PWMKEY unlock", gi + 1);
                    return;
                }
                g.Iocon = Merge(g.Iocon, value, mask);
                break;
            case 0x04:
                if(Locked && !wasUnlocked)
                {
                    this.Log(LogLevel.Warning, "FCLCON{0} write ignored: PWMLOCK set and no PWMKEY unlock", gi + 1);
                    return;
                }
                g.Fclcon = Merge(g.Fclcon, value, mask);
                g.FaultLatched = g.FaultLatched && SourceActive((g.Fclcon >> 3) & 0x1F, Bit(g.Fclcon, 2));
                break;
            case 0x06: g.Pdc = Merge(g.Pdc, value, mask); break;
            case 0x08: g.Phase = Merge(g.Phase, value, mask); Restart(); return;
            case 0x0A: g.Dtr = (ushort)(Merge(g.Dtr, value, mask) & 0x3FFF); break;
            case 0x0C: g.Altdtr = (ushort)(Merge(g.Altdtr, value, mask) & 0x3FFF); break;
            case 0x0E: g.Sdc = Merge(g.Sdc, value, mask); break;
            case 0x10: g.Sphase = Merge(g.Sphase, value, mask); break;
            case 0x12: g.Trig = Merge(g.Trig, value, mask); break;
            case 0x14: g.Trgcon = (ushort)(Merge(g.Trgcon, value, mask) & 0xF03F); g.TrigCount = 0; g.StartWait = g.Trgcon & 0x3F; break;
            case 0x16: g.Strig = Merge(g.Strig, value, mask); break;
            case 0x1A: g.Lebcon = Merge(g.Lebcon, value, mask); break;
            case 0x1C: g.Lebdly = (ushort)(Merge(g.Lebdly, value, mask) & 0x0FFF); break;
            case 0x1E: g.Auxcon = Merge(g.Auxcon, value, mask); break;
            }
            Reevaluate();
        }

        private bool On => Bit(ptcon, 15);
        private bool Locked => system != null && Bit(system.ConfigurationWord(3), 6);
        private double Fcy => system?.CpuFrequency ?? frequency;

        private double Clock(Gen g) => 2 * Fcy / (1 << ((Bit(g.Pwmcon, 3) ? stcon2 : ptcon2) & 7));

        private ulong BasePeriod(Gen g)
        {
            if(Bit(g.Pwmcon, 9))
            {
                return (ulong)g.Phase + 1;
            }
            return (ulong)(Bit(g.Pwmcon, 3) ? stper : ptper) + 1;
        }

        private static bool Cam(Gen g) => Bit(g.Pwmcon, 2);
        private ulong Period(Gen g) => Cam(g) ? 2 * BasePeriod(g) : BasePeriod(g);
        private ulong Duty(Gen g) => Bit(g.Pwmcon, 8) ? mdc : g.Pdc;

        private ulong Counter(Gen g) => g.Timer.Enabled ? (g.SegStart + g.Timer.Value) % Math.Max(1UL, Period(g)) : 0;

        private void Restart()
        {
            master.Enabled = secondary.Enabled = false;
            foreach(var g in gens)
            {
                g.Timer.Enabled = false;
            }
            if(!On)
            {
                for(var i = 0; i < 2 * count; i++)
                {
                    Drive(i, false, false);
                }
                return;
            }
            for(var i = 0; i < count; i++)
            {
                var g = gens[i];
                g.Cycle = 0;
                g.TrigCount = 0;
                g.StartWait = g.Trgcon & 0x3F;
                // master mode: PHASEx shifts the generator's counter
                var start = Bit(g.Pwmcon, 9) ? 0UL : (ulong)g.Phase % Math.Max(1UL, Period(g));
                Schedule(i, start);
            }
            ScheduleMaster(0, 0);
            ScheduleMaster(1, 0);
        }

        private void ScheduleMaster(int which, ulong from)
        {
            var t = which == 0 ? master : secondary;
            var p = (ulong)(which == 0 ? ptper : stper) + 1;
            var cmp = (ulong)(which == 0 ? sevtcmp : ssevtcmp);
            var next = cmp > from && cmp < p ? cmp : p;
            if(which == 0)
            {
                masterPos = from;
                masterNext = next;
            }
            else
            {
                secondaryPos = from;
                secondaryNext = next;
            }
            t.Frequency = Math.Max(1UL, (ulong)Math.Round(2 * Fcy / (1 << ((which == 0 ? ptcon2 : stcon2) & 7))));
            t.Limit = Math.Max(1UL, next - from);
            t.Value = 0;
            t.Enabled = true;
        }

        private void OnMasterEvent(int which)
        {
            var at = which == 0 ? masterNext : secondaryNext;
            var p = (ulong)(which == 0 ? ptper : stper) + 1;
            var cmp = (ulong)(which == 0 ? sevtcmp : ssevtcmp);
            if(at == cmp || (cmp == 0 && at >= p))
            {
                SpecialEvent(which);
            }
            ScheduleMaster(which, at >= p ? 0 : at);
        }

        private void SpecialEvent(int which)
        {
            if(which == 0)
            {
                if(++sevCount <= (ulong)(ptcon & 0xF))
                {
                    return;
                }
                sevCount = 0;
                adc?.SourceTrigger(0, 3);
                Connections[20].Blink();
                if(Bit(ptcon, 11))
                {
                    ptcon |= 0x1000;
                    Connections[18].Blink();
                }
            }
            else
            {
                if(++ssevCount <= (ulong)(stcon & 0xF))
                {
                    return;
                }
                ssevCount = 0;
                adc?.SourceTrigger(0, 5);
                if(Bit(stcon, 11))
                {
                    stcon |= 0x1000;
                    Connections[19].Blink();
                }
            }
        }

        // schedule generator i's next event after counter value `from`
        private void Schedule(int i, ulong from)
        {
            var g = gens[i];
            g.Timer.Enabled = false;
            g.SegStart = from;
            var p = Period(g);
            if(!On || p == 0)
            {
                return;
            }
            var next = p;
            foreach(var x in Boundaries(g))
            {
                if(x > from && x < next)
                {
                    next = x;
                }
            }
            if(g.Trig > from && g.Trig < next)
            {
                next = g.Trig;
            }
            g.Next = next;
            UpdateOutputs(i, from);
            g.Timer.Frequency = Math.Max(1UL, (ulong)Math.Round(Clock(g)));
            g.Timer.Limit = Math.Max(1UL, next - from);
            g.Timer.Value = 0;
            g.Timer.Enabled = true;
        }

        private IEnumerable<ulong> Boundaries(Gen g)
        {
            var p = Period(g);
            var d = Duty(g);
            var dt = DeadTimes(g, out var alt);
            if(Cam(g))
            {
                var c = p / 2;
                var lo = d >= c ? 0 : c - d;
                var hi = Math.Min(p, c + d);
                yield return lo;
                yield return lo + dt;
                yield return hi;
                yield return hi + alt;
                var sd = (ulong)g.Sdc;
                yield return sd >= c ? 0 : c - sd;
                yield return Math.Min(p, c + sd);
            }
            else
            {
                yield return d;
                yield return dt;
                yield return d + alt;
                yield return g.Sdc;
            }
        }

        private ulong DeadTimes(Gen g, out ulong alt)
        {
            if(((g.Pwmcon >> 6) & 3) == 2)
            {
                alt = 0;
                return 0;
            }
            alt = g.Altdtr;
            return g.Dtr;
        }

        private void OnGenEvent(int i)
        {
            var g = gens[i];
            var at = g.Next;
            var p = Period(g);
            if(at >= p)
            {
                // period boundary: cycle-by-cycle faults and current limits clear here
                g.Cycle++;
                if(g.StartWait > 0)
                {
                    g.StartWait--;
                }
                g.ClActive = Bit(g.Fclcon, 8) && SourceActive((g.Fclcon >> 10) & 0x1F, Bit(g.Fclcon, 9));
                if((g.Fclcon & 3) == 1 && !SourceActive((g.Fclcon >> 3) & 0x1F, Bit(g.Fclcon, 2)))
                {
                    g.FaultLatched = false;
                }
                if(g.Trig == 0)
                {
                    Trigger(i);
                }
                Schedule(i, 0);
                return;
            }
            if(at == g.Trig && (!Cam(g) || at < p / 2))
            {
                Trigger(i);
            }
            Schedule(i, at);
        }

        private void Trigger(int i)
        {
            var g = gens[i];
            if(g.StartWait > 0)
            {
                return;                                     // TRGSTRT: PWM cycles to wait for the first trigger
            }
            if(g.TrigCount++ < (g.Trgcon >> 12))
            {
                return;
            }
            g.TrigCount = 0;
            if(i < 3)
            {
                adc?.SourceTrigger(1, i);
            }
            if(Bit(g.Pwmcon, 10))
            {
                g.Pwmcon |= 0x2000;
                Connections[12 + i].Blink();
            }
        }

        private void Reevaluate()
        {
            for(var i = 0; i < count; i++)
            {
                var g = gens[i];
                // faults latch and set FLTSTAT; current limits act immediately
                var fsrc = (g.Fclcon >> 3) & 0x1F;
                var fmod = g.Fclcon & 3;
                var fault = fmod != 3 && fmod != 2 && SourceActive(fsrc, Bit(g.Fclcon, 2));
                if(fault && !g.FaultLatched)
                {
                    g.FaultLatched = true;
                    if(Bit(g.Pwmcon, 12))
                    {
                        g.Pwmcon |= 0x8000;
                        Connections[12 + i].Blink();
                    }
                }
                var cl = Bit(g.Fclcon, 8) && SourceActive((g.Fclcon >> 10) & 0x1F, Bit(g.Fclcon, 9));
                if(cl && !g.ClActive)
                {
                    g.ClActive = true;
                    if(Bit(g.Pwmcon, 11))
                    {
                        g.Pwmcon |= 0x4000;
                        Connections[12 + i].Blink();
                    }
                }
                UpdateOutputs(i, Counter(g));
            }
        }

        private bool SourceActive(int src, bool activeLow)
        {
            bool level;
            if(src >= 0 && src <= 7)
            {
                level = faultLevel[src + 1];
            }
            else if(src >= 8 && src <= 12)
            {
                level = cmpLevel[src - 8];
            }
            else if(src == 31)
            {
                return !faultLevel[32];          // FLT32: asserted when the pin is low
            }
            else
            {
                return false;
            }
            return level ^ activeLow;
        }

        private void UpdateOutputs(int i, ulong pos)
        {
            var g = gens[i];
            bool h, l;
            if(!On)
            {
                h = l = false;
            }
            else
            {
                Raw(g, pos, out h, out l);
                if(Bit(g.Iocon, 1))
                {
                    var t = h; h = l; l = t;
                }
                if(Bit(g.Iocon, 9)) { h = Bit(g.Iocon, 7); }
                if(Bit(g.Iocon, 8)) { l = Bit(g.Iocon, 6); }
                if(g.ClActive && Bit(g.Fclcon, 8))
                {
                    h = Bit(g.Iocon, 3);
                    l = Bit(g.Iocon, 2);
                }
                if(g.FaultLatched)
                {
                    h = Bit(g.Iocon, 5);
                    l = Bit(g.Iocon, 4);
                }
            }
            h ^= Bit(g.Iocon, 13);
            l ^= Bit(g.Iocon, 12);
            Drive(2 * i, Bit(g.Iocon, 15), h);
            Drive(2 * i + 1, Bit(g.Iocon, 14), l);
        }

        private void Raw(Gen g, ulong pos, out bool h, out bool l)
        {
            var p = Period(g);
            var d = Duty(g);
            var dt = DeadTimes(g, out var alt);
            ulong lo, hi;
            if(Cam(g))
            {
                var c = p / 2;
                lo = d >= c ? 0 : c - d;
                hi = Math.Min(p, c + d);
            }
            else
            {
                lo = 0;
                hi = Math.Min(p, d);
            }
            var active = pos >= lo && pos < hi;
            switch((g.Iocon >> 10) & 3)
            {
            case 0:                 // complementary with dead time
                h = active && pos >= lo + dt;
                l = hi <= lo || !(pos >= lo && pos < hi + alt);
                if(hi >= p && lo == 0)
                {
                    l = false;
                }
                break;
            case 1:                 // redundant
                h = l = active;
                break;
            case 2:                 // push-pull
                h = active && (g.Cycle & 1) == 0;
                l = active && (g.Cycle & 1) == 1;
                break;
            default:                // true independent
                h = active;
                if(Cam(g))
                {
                    var c = p / 2;
                    var sd = (ulong)g.Sdc;
                    l = pos >= (sd >= c ? 0 : c - sd) && pos < Math.Min(p, c + sd);
                }
                else
                {
                    l = pos < Math.Min(p, (ulong)g.Sdc);
                }
                break;
            }
        }

        private void Drive(int output, bool owned, bool level)
        {
            var g = gens[output / 2];
            if(Connections[output].IsSet != level)
            {
                if(level)
                {
                    g.Rises[output % 2]++;
                }
                Connections[output].Set(level);
            }
            var port = pinPort[output];
            if(port == null)
            {
                return;
            }
            if(owned)
            {
                port.DrivePeripheral(pinNumber[output], level);
            }
            else
            {
                port.ReleasePeripheral(pinNumber[output]);
            }
        }

        private class Gen
        {
            public ushort Pwmcon, Iocon, Fclcon, Pdc, Phase, Dtr, Altdtr, Sdc, Sphase, Trig, Trgcon, Strig, Lebcon, Lebdly, Auxcon;
            public LimitTimer Timer;
            public ulong SegStart, Next, Cycle;
            public int TrigCount, StartWait;
            public bool FaultLatched, ClActive;
            public readonly ulong[] Rises = new ulong[2];
        }

        private readonly dsPIC33F_SystemControl system;
        private readonly dsPIC33F_ADC1 adc;
        private readonly ulong frequency;
        private readonly int count;
        private readonly Gen[] gens;
        private readonly LimitTimer master, secondary;
        private readonly dsPIC30_GPIOPort[] pinPort;
        private readonly int[] pinNumber;
        private readonly bool[] faultLevel = new bool[33];
        private readonly bool[] cmpLevel = new bool[5];
        private ushort ptcon, ptcon2, ptper, sevtcmp, mdc, stcon, stcon2, stper, ssevtcmp, chop;
        private ulong masterPos, masterNext, secondaryPos, secondaryNext, sevCount, ssevCount;
        private int unlockStage;
        private bool unlocked;
    }

    /// <summary>
    /// dsPIC33E 32-bit quadrature encoder interface (DS70000689 section 17), 0x24 bytes: QEIxCON, QEIxIOC,
    /// QEIxSTAT, POSxCNTL/H, POSxHLD, VELxCNT, INTxTMRL/H, INTxHLDL/H, INDXxCNTL/H, INDXxHLD, QEIxGECL/H (=
    /// QEIxICL/H), QEIxLECL/H. Inputs: 0 QEA, 1 QEB, 2 INDX, 3 HOME (from the pin select; QEAPOL, QEBPOL,
    /// IDXPOL, HOMPOL invert; SWPAB swaps A and B), and <see cref="Move"/> / <see cref="Index"/> /
    /// <see cref="Home"/> from the monitor.
    /// CCM: 00 x4 quadrature, 01 external clock (QEA) with direction (QEB), 10 external clock counting up;
    /// CNTPOL reverses the direction. Every count also counts VELxCNT
    /// (cleared when read) and moves the interval timer (INTxTMR, Fcy / 2^INTDIV) into INTxHLD.
    /// PIMOD: 001 every index resets POSxCNT, 010 the next index loads QEIxIC, 011/100 the first/second
    /// index after a home event loads QEIxIC, 101 POSxCNT = QEIxGEC resets it, 110 modulo count between
    /// QEIxLEC and QEIxGEC. Index pulses count INDXxCNT. Reading POSxCNTL (INDXxCNTL) latches the high
    /// word into POSxHLD (INDXxHLD); writing POSxCNTL loads POSxHLD into the high word.
    /// Status/interrupts: PCHEQ (POSxCNT >= QEIxGEC), PCLEQ (POSxCNT <= QEIxLEC), POSOV (32-bit overflow),
    /// PCI (position initialised), HOM, IDX; an IRQ when an enabled one is set (status bits clear when 0 is
    /// written to them).
    /// Not modelled: CCM 11 (internal timer counting into POSxCNT), the input filters, the count gate, IMV
    /// index match qualification, VELOV.
    /// </summary>
    public class dsPIC33E_QEI : dsPIC30_Sfr, IGPIOReceiver
    {
        public dsPIC33E_QEI(IMachine machine, IdsPIC_System system = null, ulong frequency = 60000000) : base(machine, 0x24)
        {
            this.system = system;
            this.frequency = frequency;
            IRQ = new GPIO();
            intTimer = new LimitTimer(machine.ClockSource, 1000000, this, "qeiint", limit: 0xFFFFFFFFUL, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: false);
            if(system != null)
            {
                system.ClockChanged += _ => Retime();
            }
            Reset();
        }

        public GPIO IRQ { get; }

        /// <summary>Move the encoder by <paramref name="counts"/> x4 counts (quadrature mode) or clock pulses.</summary>
        public void Move(int counts)
        {
            for(var i = 0; i < Math.Abs(counts); i++)
            {
                Count(counts > 0 ? +1 : -1);
            }
        }

        /// <summary>An index pulse.</summary>
        public void Index() => IndexEvent();

        /// <summary>A home pulse.</summary>
        public void Home() => HomeEvent();

        public override void Reset()
        {
            con = ioc = stat = 0;
            pos = gec = lec = 0;
            posHld = indxHld = 0;
            vel = 0;
            indx = 0;
            intHld = 0;
            homeSeen = 0;
            loadArmed = true;
            a = b = false;
            Retime();
        }

        public void OnGPIO(int number, bool value)
        {
            switch(number)
            {
            case 0: case 1:
            {
                var raw = value ^ Bit(ioc, number == 0 ? 4 : 5);
                var isA = (number == 0) ^ Bit(ioc, 8);
                if(isA)
                {
                    if(raw == a) { return; }
                    a = raw;
                }
                else
                {
                    if(raw == b) { return; }
                    b = raw;
                }
                switch(con & 3)
                {
                case 0:
                {
                    // x4: A leads B = up
                    var up = isA ? a != b : a == b;
                    Count(up ? +1 : -1);
                    break;
                }
                case 1: if(isA && a) { Count(b ? -1 : +1); } break;
                case 2: if(isA && a) { Count(+1); } break;
                }
                break;
            }
            case 2:
                if(value ^ Bit(ioc, 6))
                {
                    IndexEvent();
                }
                break;
            case 3:
                if(value ^ Bit(ioc, 7))
                {
                    HomeEvent();
                }
                break;
            }
        }

        protected override ushort Read(long offset)
        {
            switch(offset)
            {
            case 0x00: return con;
            case 0x02: return (ushort)((ioc & 0xFFF0) | (a ? 1 : 0) | (b ? 2 : 0));
            case 0x04: return stat;
            case 0x06: posHld = (ushort)(pos >> 16); return (ushort)pos;
            case 0x08: return (ushort)(pos >> 16);
            case 0x0A: return posHld;
            case 0x0C: { var v = (ushort)vel; vel = 0; return v; }
            case 0x0E: return (ushort)IntTimer;
            case 0x10: return (ushort)(IntTimer >> 16);
            case 0x12: return (ushort)intHld;
            case 0x14: return (ushort)(intHld >> 16);
            case 0x16: indxHld = (ushort)(indx >> 16); return (ushort)indx;
            case 0x18: return (ushort)(indx >> 16);
            case 0x1A: return indxHld;
            case 0x1C: return (ushort)gec;
            case 0x1E: return (ushort)(gec >> 16);
            case 0x20: return (ushort)lec;
            case 0x22: return (ushort)(lec >> 16);
            default: return 0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0x00:
                con = (ushort)(Merge(con, value, mask) & 0xBF7F);
                loadArmed = true;
                homeSeen = 0;
                Retime();
                break;
            case 0x02: ioc = (ushort)(Merge(ioc, value, mask) & 0xFFF0); break;
            case 0x04:
            {
                // enables are written; the status bits (HS, R/C) only clear when 0 is written
                var w = Merge(stat, value, mask);
                stat = (ushort)((stat & w & 0x2AAA) | (w & 0x1555));
                break;
            }
            case 0x06: pos = ((uint)posHld << 16) | Merge((ushort)pos, value, mask); Compare(); break;
            case 0x08: pos = (pos & 0xFFFF) | ((uint)Merge((ushort)(pos >> 16), value, mask) << 16); Compare(); break;
            case 0x0A: posHld = Merge(posHld, value, mask); break;
            case 0x0C: vel = (short)Merge((ushort)vel, value, mask); break;
            case 0x0E: SetIntTimer((IntTimer & 0xFFFF0000) | Merge((ushort)IntTimer, value, mask)); break;
            case 0x10: SetIntTimer((IntTimer & 0xFFFF) | ((uint)Merge((ushort)(IntTimer >> 16), value, mask) << 16)); break;
            case 0x16: indx = ((uint)indxHld << 16) | Merge((ushort)indx, value, mask); break;
            case 0x18: indx = (indx & 0xFFFF) | ((uint)Merge((ushort)(indx >> 16), value, mask) << 16); break;
            case 0x1A: indxHld = Merge(indxHld, value, mask); break;
            case 0x1C: gec = (gec & 0xFFFF0000) | Merge((ushort)gec, value, mask); break;
            case 0x1E: gec = (gec & 0xFFFF) | ((uint)Merge((ushort)(gec >> 16), value, mask) << 16); break;
            case 0x20: lec = (lec & 0xFFFF0000) | Merge((ushort)lec, value, mask); break;
            case 0x22: lec = (lec & 0xFFFF) | ((uint)Merge((ushort)(lec >> 16), value, mask) << 16); break;
            }
        }

        private bool On => Bit(con, 15);
        private int Pimod => (con >> 10) & 7;
        private double Fcy => system?.CpuFrequency ?? frequency;
        private double TimerClock => Fcy / (1 << ((con >> 4) & 7));
        private uint IntTimer => (uint)intTimer.Value;

        private void SetIntTimer(uint v)
        {
            intTimer.Value = v;
        }

        private void Retime()
        {
            intTimer.Frequency = Math.Max(1UL, (ulong)Math.Round(TimerClock));
            intTimer.Enabled = On;
        }

        private void Count(int dir)
        {
            if(!On)
            {
                return;
            }
            if(Bit(con, 3))
            {
                dir = -dir;
            }
            var old = pos;
            if(Pimod == 6)
            {
                if(dir > 0 && pos == gec) { pos = lec; }
                else if(dir < 0 && pos == lec) { pos = gec; }
                else { pos = (uint)(pos + dir); }
            }
            else
            {
                pos = (uint)(pos + dir);
                if((dir > 0 && old == 0x7FFFFFFF) || (dir < 0 && old == 0x80000000))
                {
                    SetStatus(9);                    // POSOVIRQ
                }
                if(Pimod == 5 && pos == gec)
                {
                    pos = 0;
                    SetStatus(7);
                }
            }
            vel = (short)(vel + dir);
            intHld = IntTimer;
            intTimer.Value = 0;
            Compare(old);
        }

        private void Compare(uint? old = null)
        {
            var ge = (int)pos >= (int)gec;
            var le = (int)pos <= (int)lec;
            var wasGe = old.HasValue && (int)old.Value >= (int)gec;
            var wasLe = old.HasValue && (int)old.Value <= (int)lec;
            if(ge && !wasGe)
            {
                SetStatus(13);
            }
            if(le && !wasLe)
            {
                SetStatus(11);
            }
        }

        private void IndexEvent()
        {
            if(!On)
            {
                return;
            }
            indx = (uint)(indx + 1);
            SetStatus(1);
            switch(Pimod)
            {
            case 1:
                pos = 0;
                SetStatus(7);
                break;
            case 2:
                if(loadArmed)
                {
                    pos = gec;
                    loadArmed = false;
                    SetStatus(7);
                }
                break;
            case 3: case 4:
                if(homeSeen > 0 && loadArmed)
                {
                    if(homeSeen == (Pimod == 3 ? 1 : 2))
                    {
                        pos = gec;
                        loadArmed = false;
                        SetStatus(7);
                    }
                    else
                    {
                        homeSeen++;
                    }
                }
                break;
            }
            Compare();
        }

        private void HomeEvent()
        {
            if(!On)
            {
                return;
            }
            SetStatus(3);
            if(homeSeen == 0)
            {
                homeSeen = 1;
            }
        }

        // set IRQ status bit n (odd); interrupt when its enable (n - 1) is set
        private void SetStatus(int n)
        {
            stat |= (ushort)(1 << n);
            if(Bit(stat, n - 1))
            {
                IRQ.Blink();
            }
        }

        private readonly IdsPIC_System system;
        private readonly ulong frequency;
        private readonly LimitTimer intTimer;
        private ushort con, ioc, stat, posHld, indxHld;
        private uint pos, gec, lec, indx, intHld;
        private short vel;
        private int homeSeen;
        private bool loadArmed, a, b;
    }

    /// <summary>
    /// dsPIC33E charge time measurement unit at 0x033A (DS70000689 section 22): CTMUCON1 (CTMUEN, CTMUSIDL,
    /// TGEN, EDGEN, EDGSEQEN, IDISSEN, CTTRIG), CTMUCON2 (EDG1MOD, EDG1POL, EDG1SEL, EDG2STAT, EDG1STAT,
    /// EDG2MOD, EDG2POL, EDG2SEL), CTMUICON (ITRIM, IRNG).
    /// The current source (0.55 uA x 1000/1/10/100 for IRNG 00/01/10/11, ITRIM +-2 % per step) flows while
    /// CTMUEN is set and EDG1STAT differs from EDG2STAT, into the ADC1 input CH0 samples
    /// (<c>adc</c>): its voltage rises by I t / C, C = <c>capacitance</c> (pF, the ADC hold capacitor plus
    /// the circuit; per channel overrides in <c>channelCapacitance</c>, "ch:pF,..."). IDISSEN grounds it.
    /// Edges (EDGEN): GPIO input n is the edge source with EDGxSEL code n (0 Timer1, 1 OC1, 2 CTED2 pin,
    /// 3 CTED1 pin; the platform wires the pins), with polarity EDGxPOL; EDGSEQEN makes edge 2 wait for
    /// edge 1. EDGxMOD (edge or level) is stored: inputs act on their active level change. With CTTRIG the ADC is triggered (SSRC 110) when both edges have occurred.
    /// TGEN (pulse generation) is stored only.
    /// </summary>
    public class dsPIC33E_CTMU : dsPIC30_Sfr, IGPIOReceiver
    {
        public dsPIC33E_CTMU(IMachine machine, dsPIC33F_ADC1 adc = null, double capacitance = 5.0,
            string channelCapacitance = "") : base(machine, 6)
        {
            this.adc = adc;
            this.capacitance = capacitance;
            foreach(var item in (channelCapacitance ?? "").Split(new[] { ',' }, StringSplitOptions.RemoveEmptyEntries))
            {
                var kv = item.Split(':');
                perChannel[int.Parse(kv[0])] = double.Parse(kv[1], System.Globalization.CultureInfo.InvariantCulture);
            }
            clock = new LimitTimer(machine.ClockSource, 100000000, this, "ctmu", limit: ulong.MaxValue >> 8,
                direction: Direction.Ascending, workMode: WorkMode.OneShot, eventEnabled: false);
            Reset();
        }

        /// <summary>Total charge time so far in seconds (since the last discharge).</summary>
        public double ChargeTime { get; private set; }

        public override void Reset()
        {
            con1 = con2 = icon = 0;
            charging = false;
            clock.Enabled = false;
            ChargeTime = 0;
        }

        public void OnGPIO(int number, bool value)
        {
            if(!Bit(con1, 15) || !Bit(con1, 11) || number < 0 || number > 15)
            {
                return;
            }
            for(var e = 0; e < 2; e++)
            {
                var sel = (con2 >> (e == 0 ? 10 : 2)) & 0xF;
                if(sel != number)
                {
                    continue;
                }
                var pol = Bit(con2, e == 0 ? 14 : 6);
                var active = value ^ !pol;          // EDGxPOL 1: positive edge/level
                if(!active)
                {
                    continue;
                }
                if(e == 1 && Bit(con1, 10) && !Bit(con2, 8))
                {
                    continue;                        // EDGSEQEN: edge 2 only after edge 1
                }
                Settle();
                con2 |= (ushort)(1 << (e == 0 ? 8 : 9));
                Update();
                if(Bit(con2, 8) && Bit(con2, 9) && Bit(con1, 8))
                {
                    adc?.SourceTrigger(0, 6);
                }
            }
        }

        protected override ushort Read(long offset)
        {
            switch(offset)
            {
            case 0: return con1;
            case 2: return con2;
            default: return icon;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            Settle();
            switch(offset)
            {
            case 0: con1 = (ushort)(Merge(con1, value, mask) & 0xBF00); break;
            case 2: con2 = (ushort)(Merge(con2, value, mask) & 0xFFFC); break;
            default: icon = (ushort)(Merge(icon, value, mask) & 0xFF00); break;
            }
            if(Bit(con1, 9))
            {
                SetVoltage(0);
                ChargeTime = 0;
            }
            Update();
        }

        private double Current
        {
            get
            {
                var range = new[] { 1000.0, 1.0, 10.0, 100.0 }[(icon >> 8) & 3];
                var trim = (icon >> 10) & 0x3F;
                var signed = trim >= 32 ? trim - 64 : trim;
                return 0.55e-6 * range * (1 + 0.02 * signed);
            }
        }

        private void Update()
        {
            var on = Bit(con1, 15) && !Bit(con1, 9) && (Bit(con2, 8) != Bit(con2, 9));
            if(on && !charging)
            {
                charging = true;
                channel = adc?.SampledInput ?? 0;
                clock.Value = 0;
                clock.Enabled = true;
            }
            else if(!on && charging)
            {
                Settle();
                charging = false;
                clock.Enabled = false;
            }
        }

        // move the charge accumulated so far onto the node
        private void Settle()
        {
            if(!charging)
            {
                return;
            }
            var dt = clock.Value / 1e8;
            clock.Value = 0;
            if(dt <= 0)
            {
                return;
            }
            ChargeTime += dt;
            var c = (perChannel.TryGetValue(channel, out var pf) ? pf : capacitance) * 1e-12;
            var v = (adc == null ? 0 : adc.ChannelVoltage(channel)) + Current * dt / c;
            SetVoltage(v);
        }

        private void SetVoltage(double v)
        {
            if(adc == null)
            {
                return;
            }
            var ch = charging ? channel : adc.SampledInput;
            v = Math.Max(0, Math.Min(3.6, v));
            try
            {
                adc.SetVoltage((uint)Math.Round(v * 1e6), ch);
            }
            catch(Exceptions.RecoverableException)
            {
            }
        }

        private readonly dsPIC33F_ADC1 adc;
        private readonly double capacitance;
        private readonly Dictionary<int, double> perChannel = new Dictionary<int, double>();
        private readonly LimitTimer clock;
        private ushort con1, con2, icon;
        private bool charging;
        private int channel;
    }

    /// <summary>
    /// dsPIC33E peripheral trigger generator at 0x0AC0 (DS70000689 section 25): PTGCST, PTGCON, PTGBTE, PTGHOLD,
    /// PTGT0LIM, PTGT1LIM, PTGSDLIM, PTGC0LIM, PTGC1LIM, PTGADJ, PTGL0, PTGQPTR, PTGQUE0-15 (32 step bytes,
    /// STEP0 in the low byte of PTGQUE0).
    /// With PTGEN and PTGSTRT the sequencer executes one step per PTG clock (PTGCLK: Fp, Fosc, TAD (taken as
    /// Fp), T1CLK (Fp), T2CLK, T3CLK; divided by PTGDIV + 1), plus PTGSDLIM clocks after each step when the
    /// step delay is enabled. Commands: PTGCTRL (step delay on/off, wait for PTG timer 0/1, wait for PTGSWT,
    /// copy counter 0/1 or PTGL0 to AD1CHS0, broadcast PTGBTE), PTGADD / PTGCOPY (PTGADJ / PTGHOLD into a
    /// limit or PTGL0), PTGSTRB (AD1CHS0 CH0SA), PTGWHI / PTGWLO (wait for an input edge, inputs 0-15 per
    /// table 25-1: PWM special event, PWM sync, PWM1-5, OC1, OC2, IC1, CMP1-4, ADC done, INT2), PTGIRQ (PTG0-3
    /// interrupts), PTGTRIG (PTGOn pulse, or toggle with PTGTOGL), PTGJMP, PTGJMPC0/1.
    /// PTGO12-PTGO15 trigger the ADC (SSRCG 1, SSRC 011-110). The watchdog (PTGWDT) ends a wait that takes too
    /// long (PTGWDTO, its interrupt, the sequencer stops). Single-step mode raises the step interrupt.
    /// Outputs: 0-31 PTGOn, 32-35 PTG0-3 interrupts, 36 step interrupt, 37 watchdog interrupt.
    /// </summary>
    public class dsPIC33E_PTG : dsPIC30_Sfr, IGPIOReceiver, INumberedGPIOOutput
    {
        public dsPIC33E_PTG(IMachine machine, IdsPIC_System system = null, dsPIC33F_ADC1 adc = null,
            dsPIC30_TimerPair timer23 = null, ulong frequency = 60000000) : base(machine, 0x38)
        {
            this.system = system;
            this.adc = adc;
            this.timer23 = timer23;
            this.frequency = frequency;
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 38; i++)
            {
                c[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            step = new LimitTimer(machine.ClockSource, 1000000, this, "ptg", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            step.LimitReached += OnClock;
            if(adc != null)
            {
                adc.ConversionDone += () => OnGPIO(14, true);
            }
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public override void Reset()
        {
            cst = ptgcon = bte = hold = t0lim = t1lim = sdlim = c0lim = c1lim = adj = l0 = 0;
            qptr = 0;
            Array.Clear(queue, 0, queue.Length);
            c0 = c1 = 0;
            stepDelay = false;
            wait = Wait.None;
            step.Enabled = false;
            foreach(var o in Connections.Values)
            {
                o.Unset();
            }
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number > 15)
            {
                return;
            }
            var old = inputLevel[number];
            inputLevel[number] = value;
            // pulse sources (interrupts) come as a rising edge followed by a falling one
            if(wait == Wait.High && waitInput == number && value && !old)
            {
                EndWait();
            }
            else if(wait == Wait.Low && waitInput == number && !value && old)
            {
                EndWait();
            }
        }

        protected override ushort Read(long offset)
        {
            var visible = Bit(cst, 8);
            switch(offset)
            {
            case 0x00: return cst;
            case 0x02: return ptgcon;
            case 0x04: return bte;
            case 0x06: return hold;
            case 0x08: return visible && wait == Wait.Timer0 ? (ushort)waitCount : t0lim;
            case 0x0A: return visible && wait == Wait.Timer1 ? (ushort)waitCount : t1lim;
            case 0x0C: return sdlim;
            case 0x0E: return visible ? c0 : c0lim;
            case 0x10: return visible ? c1 : c1lim;
            case 0x12: return adj;
            case 0x14: return l0;
            case 0x16: return qptr;
            default:
                var i = (int)(offset - 0x18);
                return i >= 0 && i < 32 ? (ushort)(queue[i] | (queue[i + 1] << 8)) : (ushort)0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0x00:
            {
                var old = cst;
                cst = (ushort)(Merge(cst, value, mask) & 0xB7C3);
                if(Bit(cst, 10) && !Bit(old, 10) && wait == Wait.Software)
                {
                    EndWait();
                }
                cst &= unchecked((ushort)~0x0400);              // PTGSWT is a strobe here
                if(!Bit(cst, 15) || !Bit(cst, 7))
                {
                    step.Enabled = false;
                    wait = Wait.None;
                }
                else if(!Bit(old, 7) || !Bit(old, 15))
                {
                    Arm(1);
                }
                break;
            }
            case 0x02: ptgcon = (ushort)(Merge(ptgcon, value, mask) & 0xFFF7); break;
            case 0x04: bte = Merge(bte, value, mask); break;
            case 0x06: hold = Merge(hold, value, mask); break;
            case 0x08: t0lim = Merge(t0lim, value, mask); break;
            case 0x0A: t1lim = Merge(t1lim, value, mask); break;
            case 0x0C: sdlim = Merge(sdlim, value, mask); break;
            case 0x0E: c0lim = Merge(c0lim, value, mask); break;
            case 0x10: c1lim = Merge(c1lim, value, mask); break;
            case 0x12: adj = Merge(adj, value, mask); break;
            case 0x14: l0 = Merge(l0, value, mask); break;
            case 0x16: qptr = (ushort)(Merge(qptr, value, mask) & 0x1F); break;
            default:
                var i = (int)(offset - 0x18);
                if(i >= 0 && i < 32)
                {
                    var w = Merge((ushort)(queue[i] | (queue[i + 1] << 8)), value, mask);
                    queue[i] = (byte)w;
                    queue[i + 1] = (byte)(w >> 8);
                }
                break;
            }
        }

        private enum Wait { None, Timer0, Timer1, Software, High, Low, Delay }

        private double Clock
        {
            get
            {
                var fcy = system?.CpuFrequency ?? frequency;
                double f;
                switch((ptgcon >> 13) & 7)
                {
                case 1: f = 2.0 * fcy; break;
                case 4: f = timer23?.TickFrequency(0) ?? fcy; break;
                case 5: f = timer23?.TickFrequency(1) ?? fcy; break;
                default: f = fcy; break;
                }
                return f / (((ptgcon >> 8) & 0x1F) + 1);
            }
        }

        private void Arm(ulong clocks)
        {
            step.Enabled = false;
            step.Frequency = Math.Max(1UL, (ulong)Math.Round(Clock));
            step.Limit = Math.Max(1UL, clocks);
            step.Value = 0;
            step.Enabled = true;
        }

        private void OnClock()
        {
            if(!Bit(cst, 15) || !Bit(cst, 7))
            {
                step.Enabled = false;
                return;
            }
            switch(wait)
            {
            case Wait.Timer0: case Wait.Timer1: case Wait.Delay:
                EndWait();
                return;
            case Wait.High: case Wait.Low: case Wait.Software:
                // watchdog
                var wdt = ptgcon & 7;
                if(wdt != 0)
                {
                    cst |= 0x40;
                    cst &= unchecked((ushort)~0x80);
                    wait = Wait.None;
                    step.Enabled = false;
                    Connections[37].Blink();
                }
                else
                {
                    step.Enabled = false;            // wait without a watchdog: until the input arrives
                }
                return;
            }
            Execute();
        }

        private void EndWait()
        {
            var w = wait;
            wait = Wait.None;
            if(w != Wait.Delay && stepDelay && sdlim > 0 && (w == Wait.High || w == Wait.Low) && (cst & 3) != 1 && (cst & 3) != 3)
            {
                wait = Wait.Delay;
                Arm(sdlim);
                return;
            }
            Arm(1);
        }

        private void Execute()
        {
            var cmd = queue[qptr & 0x1F];
            var op = cmd >> 4;
            var opt = cmd & 0xF;
            var next = (ushort)((qptr + 1) & 0x1F);
            switch(op)
            {
            case 0x0:
                switch(opt)
                {
                case 0x2: stepDelay = false; break;
                case 0x6: stepDelay = true; break;
                case 0x8: qptr = next; StartWait(Wait.Timer0, (ulong)t0lim + 1); return;
                case 0x9: qptr = next; StartWait(Wait.Timer1, (ulong)t1lim + 1); return;
                case 0xB: qptr = next; StartWait(Wait.Software, 0); return;
                case 0xC: SetChs0(c0); break;
                case 0xD: SetChs0(c1); break;
                case 0xE: SetChs0(l0); break;
                case 0xF:
                    for(var i = 0; i < 16; i++)
                    {
                        if(Bit(bte, i))
                        {
                            Trigger(i);
                        }
                    }
                    break;
                }
                break;
            case 0x1:
                switch(opt)
                {
                case 0x0: c0lim += adj; break;
                case 0x1: c1lim += adj; break;
                case 0x2: t0lim += adj; break;
                case 0x3: t1lim += adj; break;
                case 0x4: sdlim += adj; break;
                case 0x5: l0 += adj; break;
                case 0x8: c0lim = hold; break;
                case 0x9: c1lim = hold; break;
                case 0xA: t0lim = hold; break;
                case 0xB: t1lim = hold; break;
                case 0xC: sdlim = hold; break;
                case 0xD: l0 = hold; break;
                }
                break;
            case 0x2: case 0x3:
                if(adc != null)
                {
                    adc.ChannelSelect = (ushort)((adc.ChannelSelect & ~0x1F) | (cmd & 0x1F));
                }
                break;
            case 0x4: qptr = next; waitInput = opt; StartWait(Wait.High, 0); return;
            case 0x5: qptr = next; waitInput = opt; StartWait(Wait.Low, 0); return;
            case 0x7:
                if(opt < 4)
                {
                    Connections[32 + opt].Blink();
                }
                break;
            case 0x8: case 0x9: Trigger(cmd & 0x1F); break;
            case 0xA: case 0xB: next = (ushort)(cmd & 0x1F); break;
            case 0xC: case 0xD:
                if(c0 == c0lim) { c0 = 0; }
                else { c0++; next = (ushort)(cmd & 0x1F); }
                break;
            case 0xE: case 0xF:
                if(c1 == c1lim) { c1 = 0; }
                else { c1++; next = (ushort)(cmd & 0x1F); }
                break;
            }
            qptr = next;
            if(Bit(cst, 9))
            {
                Connections[36].Blink();
            }
            if(stepDelay && sdlim > 0)
            {
                wait = Wait.Delay;
                Arm((ulong)sdlim + 1);
                return;
            }
            Arm(1);
        }

        private void StartWait(Wait w, ulong clocks)
        {
            wait = w;
            waitCount = 0;
            if(w == Wait.Timer0 || w == Wait.Timer1)
            {
                Arm(clocks);
                return;
            }
            var wdt = ptgcon & 7;
            if(wdt != 0)
            {
                Arm(new ulong[] { 0, 8, 16, 32, 64, 128, 256, 512 }[wdt]);
            }
            else
            {
                step.Enabled = false;
            }
        }

        private void SetChs0(ushort value)
        {
            if(adc != null)
            {
                adc.ChannelSelect = value;
            }
        }

        private void Trigger(int n)
        {
            if(n >= 12 && n <= 15)
            {
                adc?.SourceTrigger(1, 3 + (n - 12));
            }
            if(Bit(cst, 12))
            {
                Connections[n].Toggle();
            }
            else
            {
                Connections[n].Blink();
            }
        }

        private readonly IdsPIC_System system;
        private readonly dsPIC33F_ADC1 adc;
        private readonly dsPIC30_TimerPair timer23;
        private readonly ulong frequency;
        private readonly LimitTimer step;
        private readonly byte[] queue = new byte[33];
        private readonly bool[] inputLevel = new bool[16];
        private ushort cst, ptgcon, bte, hold, t0lim, t1lim, sdlim, c0lim, c1lim, adj, l0, qptr, c0, c1;
        private bool stepDelay;
        private Wait wait;
        private int waitInput;
        private ulong waitCount;
    }
}
