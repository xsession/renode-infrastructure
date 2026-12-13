//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.TIC2000
{
    /// <summary>PIE vector table RAM (0x0D00, 256 words, 512 with 16 channels per group; writes need EALLOW).</summary>
    public class C2000_PIEVectors : C2000_Peripheral
    {
        public C2000_PIEVectors(IMachine machine, int words = 0x100) : base(machine, words)
        {
            vectors = new ushort[words];
            Reset();
        }

        public uint Vector(int entry) => (vectors[2 * entry] | ((uint)vectors[2 * entry + 1] << 16)) & 0x3FFFFF;

        public override void Reset()
        {
            Array.Clear(vectors, 0, vectors.Length);
        }

        protected override ushort Read(int word) => word < vectors.Length ? vectors[word] : (ushort)0;

        protected override void Write(int word, ushort value)
        {
            if(word < vectors.Length && Eallow)
            {
                vectors[word] = value;
            }
        }

        private readonly ushort[] vectors;
    }

    /// <summary>
    /// Peripheral interrupt expansion (0x0CE0, 0x20 words): 12 groups of 8 interrupts.
    ///
    /// GPIO input (group - 1) x 8 + (channel - 1) is INTx.y; a rising edge sets PIEIFRx.y.
    /// When PIEIFRx &amp; PIEIERx is non-zero and PIEACK.x is clear the PIE sets PIEACK.x and
    /// pulses output x - 1 (CPU INTx). When the CPU takes INTx the PIE supplies the vector of the
    /// highest-priority (lowest channel) pending, enabled interrupt and clears its flag; the
    /// handler writes PIEACK to allow the next one. With PIECTRL.ENPIE all CPU vectors come
    /// from the vector RAM (entries 0-31, INTx.y at 32 + 8(x-1) + y-1); otherwise from the
    /// boot ROM table (0x3FFFC0). PIECTRL.PIEVECT reads the address of the last vector.
    /// With <c>channels</c> 16 (F2837xD, F28004x and later) input (group - 1) x 16 + (channel - 1) is INTx.y and
    /// channels 9-16 take their vectors at 128 + 8(x-1) + y-9.
    /// </summary>
    public class C2000_PIE : C2000_Peripheral, IGPIOReceiver, INumberedGPIOOutput
    {
        public C2000_PIE(IMachine machine, CPU.C2000 cpu, C2000_PIEVectors vectors, int channels = 8) : base(machine, 0x20)
        {
            if(channels != 8 && channels != 16)
            {
                throw new Exceptions.ConstructionException("a PIE group has 8 or 16 channels");
            }
            this.channels = channels;
            levels = new bool[12 * channels];
            this.vectors = vectors;
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 12; i++)
            {
                c[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            if(cpu != null)
            {
                cpu.VectorProvider = GetVector;
            }
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public override void Reset()
        {
            pieCtrl = 0;
            pieAck = 0;
            Array.Clear(ier, 0, 12);
            Array.Clear(ifr, 0, 12);
            Array.Clear(levels, 0, levels.Length);
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= levels.Length)
            {
                return;
            }
            lock(sync)
            {
                var rising = value && !levels[number];
                levels[number] = value;
                if(rising)
                {
                    var g = number / channels;
                    ifr[g] |= (ushort)(1 << (number % channels));
                    Evaluate(g);
                }
            }
        }

        /// <summary>Pending flags of group (1-12).</summary>
        public ushort Flags(int group) => ifr[group - 1];

        protected override ushort Read(int word)
        {
            switch(word)
            {
            case 0: return pieCtrl;
            case 1: return pieAck;
            default:
                if(word >= 2 && word < 26)
                {
                    var g = (word - 2) / 2;
                    return (word & 1) == 0 ? ier[g] : ifr[g];
                }
                return 0;
            }
        }

        protected override void Write(int word, ushort value)
        {
            lock(sync)
            {
                switch(word)
                {
                case 0: pieCtrl = (ushort)((pieCtrl & 0xFFFE) | (value & 1)); return;
                case 1:
                    pieAck &= (ushort)~value;      // write 1 to clear
                    for(var g = 0; g < 12; g++)
                    {
                        if(Bit(value, g))
                        {
                            Evaluate(g);
                        }
                    }
                    return;
                default:
                    if(word >= 2 && word < 26)
                    {
                        var g = (word - 2) / 2;
                        if((word & 1) == 0)
                        {
                            ier[g] = (ushort)(value & Mask);
                        }
                        else
                        {
                            ifr[g] = (ushort)(value & Mask);
                        }
                        Evaluate(g);
                    }
                    return;
                }
            }
        }

        private void Evaluate(int g)
        {
            if(!Bit(pieAck, g) && (ifr[g] & ier[g]) != 0)
            {
                pieAck |= (ushort)(1 << g);
                Connections[g].Blink();
            }
        }

        private long GetVector(int vec)
        {
            if(!Bit(pieCtrl, 0))
            {
                return -1;
            }
            int entry = vec;
            if(vec >= 1 && vec <= 12)
            {
                lock(sync)
                {
                    var g = vec - 1;
                    var pending = ifr[g] & ier[g];
                    var ch = 0;
                    if(pending != 0)
                    {
                        while(((pending >> ch) & 1) == 0)
                        {
                            ch++;
                        }
                        ifr[g] &= (ushort)~(1 << ch);
                    }
                    entry = ch < 8 ? 32 + 8 * g + ch : 128 + 8 * g + ch - 8;
                }
            }
            pieCtrl = (ushort)((pieCtrl & 1) | ((0x0D00 + 2 * entry) & 0xFFFE));
            return vectors == null ? -1 : (long)vectors.Vector(entry);
        }

        private int Mask => channels == 16 ? 0xFFFF : 0xFF;

        private readonly int channels;
        private ushort pieCtrl, pieAck;
        private readonly ushort[] ier = new ushort[12], ifr = new ushort[12];
        private readonly bool[] levels;
        private readonly object sync = new object();
        private readonly C2000_PIEVectors vectors;
    }

    /// <summary>
    /// CPU timer (0x0C00 + 8n): 32-bit down counter TIM reloaded from PRD, prescaler
    /// TPR/TPRH (TDDR + 1 SYSCLKOUT cycles per count). TCR: TSS stop (bit 4), TRB reload (5),
    /// FREE/SOFT (11, 10), TIE (14), TIF (15, write 1 to clear). At zero TIF is set and IRQ
    /// pulses when TIE. Reset: TIM = PRD = <c>resetValue</c> (0xFFFFFFFF on the F2806x; 0 on the F28M35x,
    /// SPRUH22 table 1-17), running. TINT pulses at every zero whatever TIE (DMA trigger TINTn).
    /// Periods shorter than 256 timer clocks raise one event per whole multiple of the period (at least
    /// 256 clocks), so interrupts and DMA triggers come at most that often; TIM reads stay exact. Without
    /// TIE such a short-period timer raises no events at all and TIF reads set while it runs.
    /// </summary>
    public class C2000_CpuTimer : C2000_Peripheral
    {
        public C2000_CpuTimer(IMachine machine, uint resetValue = 0xFFFFFFFF) : base(machine, 8)
        {
            this.resetValue = resetValue;
            IRQ = new GPIO();
            TINT = new GPIO();
            timer = new LimitTimer(machine.ClockSource, 1, this, "timer", limit: 0x100000000UL, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            timer.LimitReached += OnZero;
            Reset();
        }

        public GPIO IRQ { get; }

        /// <summary>Pulses at every zero (DMA trigger), whatever TCR.TIE.</summary>
        public GPIO TINT { get; }

        public override void Reset()
        {
            prd = resetValue;
            tcr = 0x0001;
            tddr = 0;
            psc = 0;
            Apply(true);
        }

        protected override void OnSystemConnected()
        {
            System.ClockChanged += () => Apply(false);
            Apply(false);
        }

        protected override ushort Read(int word)
        {
            switch(word)
            {
            case 0: return (ushort)Tim;
            case 1: return (ushort)(Tim >> 16);
            case 2: return (ushort)prd;
            case 3: return (ushort)(prd >> 16);
            case 4: return (ushort)(tcr | (!timer.EventEnabled && !Bit(tcr, 4) ? 0x8000 : 0));
            case 6: return (ushort)((psc & 0xFF) << 8 | (tddr & 0xFF));
            case 7: return (ushort)((psc & 0xFF00) | (tddr >> 8));
            default: return 0;
            }
        }

        protected override void Write(int word, ushort value)
        {
            switch(word)
            {
            case 0: SetTim((Tim & 0xFFFF0000) | value); break;
            case 1: SetTim((Tim & 0xFFFF) | ((uint)value << 16)); break;
            case 2: prd = (prd & 0xFFFF0000) | value; break;
            case 3: prd = (prd & 0xFFFF) | ((uint)value << 16); break;
            case 4:
                if(Bit(value, 15))
                {
                    tcr &= 0x7FFF;      // TIF write 1 to clear
                }
                tcr = (ushort)((tcr & 0x8000) | (value & 0x4C30));
                if(Bit(value, 5))
                {
                    tcr &= 0xFFDF;      // TRB reads 0
                    Apply(true);
                }
                else
                {
                    Apply(false);
                }
                break;
            case 6: tddr = (ushort)((tddr & 0xFF00) | (value & 0xFF)); Apply(false); break;
            case 7: tddr = (ushort)((tddr & 0xFF) | (value & 0xFF) << 8); Apply(false); break;
            }
        }

        private uint Tim
        {
            get
            {
                SyncTime(machine);
                if(firstLong)
                {
                    return (uint)(timer.Limit - 1 - Math.Min(timer.Limit - 1, timer.Value));
                }
                var period = (ulong)prd + 1;
                return (uint)(period - 1 - timer.Value % period);
            }
        }

        private void SetTim(uint value)
        {
            var period = (ulong)prd + 1;
            if(value >= period)
            {
                // a count above PRD (e.g. TIM written before PRD): one long first period
                timer.Enabled = false;
                timer.Limit = (ulong)value + 1;
                timer.Value = 0;
                firstLong = true;
                timer.EventEnabled = true;
                timer.Enabled = !Bit(tcr, 4);
                return;
            }
            timer.Value = timer.Limit - period + (period - 1 - value);
        }

        private void Apply(bool reload)
        {
            var running = timer.Enabled;
            timer.Enabled = false;
            timer.Frequency = Math.Max(1, SysClk / (tddr + 1UL));
            // periods below MinEventCycles are coalesced into one event per whole multiple (per-cycle
            // events at 150 MHz would stall the emulation; F28M35x timers reset with PRD = 0)
            var period = (ulong)prd + 1;
            var events = Bit(tcr, 14) || period >= MinEventCycles || firstLong;
            // without events the clock entry only has to keep the phase: a long whole multiple of the period
            var minimum = events ? MinEventCycles : QuietCycles;
            var limit = period >= minimum ? period : period * ((minimum + period - 1) / period);
            if(!reload && timer.Value >= limit)
            {
                timer.Value %= limit;      // keep the phase within the new (shorter) limit
            }
            timer.Limit = limit;
            // a short period without TIE needs no events (TIF reads set, see Read): avoids a needless event
            // stream from the F28M35x reset state (PRD = 0, running)
            timer.EventEnabled = events;
            firstLong = false;
            if(reload)
            {
                timer.Value = 0;
            }
            timer.Enabled = !Bit(tcr, 4);
            _ = running;
        }

        private void OnZero()
        {
            if(firstLong)
            {
                // the long first period (TIM written above PRD) is over: count PRD periods from here
                Apply(true);
            }
            tcr |= 0x8000;
            TINT.Blink();
            if(Bit(tcr, 14))
            {
                IRQ.Blink();
            }
        }

        private uint prd;
        private ushort tcr, tddr, psc;
        private readonly uint resetValue;
        private bool firstLong;
        private const ulong MinEventCycles = 256;
        private const ulong QuietCycles = 1UL << 24;
        private readonly LimitTimer timer;
    }

    /// <summary>
    /// External interrupts XINT1-3 (XINT1-5 with <c>count</c> 5; 0x7070): XINTnCR ENABLE (bit 0), POLARITY (3:2: 00/10 falling,
    /// 01 rising, 11 both); XINTnCTR counts SYSCLKOUT since the last edge (16-bit, reset on edge).
    /// The source pin is GPIOXINTnSEL of the GPIO block. Outputs XINT1, XINT2, XINT3 pulse.
    /// </summary>
    public class C2000_XINT : C2000_Peripheral
    {
        public C2000_XINT(IMachine machine, IC2000_PinSource gpio = null, int count = 3) : base(machine, 0x10)
        {
            this.count = count;
            XINT4 = new GPIO();
            XINT5 = new GPIO();
            XINT1 = new GPIO();
            XINT2 = new GPIO();
            XINT3 = new GPIO();
            this.gpio = gpio;
            if(gpio != null)
            {
                gpio.PinChanged += OnPin;
            }
            Reset();
        }

        public GPIO XINT1 { get; }
        public GPIO XINT2 { get; }
        public GPIO XINT3 { get; }
        public GPIO XINT4 { get; }
        public GPIO XINT5 { get; }

        public override void Reset()
        {
            Array.Clear(cr, 0, cr.Length);
            Array.Clear(edgeTime, 0, edgeTime.Length);
        }

        protected override ushort Read(int word)
        {
            if(word < count)
            {
                return cr[word];
            }
            if(word >= 8 && word < 11)
            {
                var elapsed = machine.LocalTimeSource.ElapsedVirtualTime.TotalMicroseconds - edgeTime[word - 8];
                return (ushort)Math.Min(0xFFFF, elapsed * SysClk / 1e6);
            }
            return 0;
        }

        protected override void Write(int word, ushort value)
        {
            if(word < count)
            {
                cr[word] = (ushort)(value & 0x000D);
            }
        }

        private void OnPin(int pin, bool level)
        {
            for(var n = 0; n < count; n++)
            {
                if(gpio.XintSource(n) != pin || !Bit(cr[n], 0))
                {
                    continue;
                }
                var pol = (cr[n] >> 2) & 3;
                var fire = pol == 3 || (pol == 1 ? level : !level);
                if(fire)
                {
                    edgeTime[n] = machine.LocalTimeSource.ElapsedVirtualTime.TotalMicroseconds;
                    (n == 0 ? XINT1 : n == 1 ? XINT2 : n == 2 ? XINT3 : n == 3 ? XINT4 : XINT5).Blink();
                }
            }
        }

        private readonly int count;
        private readonly ushort[] cr = new ushort[5];
        private readonly double[] edgeTime = new double[5];
        private readonly IC2000_PinSource gpio;
    }

    /// <summary>
    /// NMI watchdog (0x7060): NMICFG.CLOCKFAIL enables the NMI on a clock failure (system
    /// control <see cref="C2000_SysCtrl.FailOscillator"/>); NMIFLG (NMIINT, CLOCKFAIL), NMIFLGCLR,
    /// NMIFLGFRC; NMIWDCNT counts SYSCLKOUT while a flag is set and resets the device at NMIWDPRD.
    /// Output NMI goes to the CPU NMI input. With <c>extended</c> (F2837xD, F28004x) NMICFG bit 0 is NMIE, the
    /// flags are NMIINT 0, CLOCKFAIL 1, RAMUNCERR 2, FLUNCERR 3, PIEVECTERR 6, SYSDBGNMI 9 and NMISHDFLG (word 6)
    /// keeps them over the reset.
    /// </summary>
    public class C2000_NMIWatchdog : C2000_Peripheral, IGPIOReceiver
    {
        public C2000_NMIWatchdog(IMachine machine, IC2000_ClockFailSource sysctrl = null, bool extended = false) : base(machine, 0x10)
        {
            this.extended = extended;
            NMI = new GPIO();
            counter = new LimitTimer(machine.ClockSource, 1, this, "nmiwd", limit: 0xFFFF, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            counter.LimitReached += () => { this.Log(LogLevel.Info, "NMI watchdog reset"); sysctrl?.NmiWatchdogReset(); machine.RequestReset(); };
            if(sysctrl != null)
            {
                sysctrl.ClockFailed += () => Raise(1 << 1);
            }
            Reset();
        }

        public GPIO NMI { get; }

        /// <summary>A rising edge on input n sets NMI flag n (8: CLB of the F28004x).</summary>
        public void OnGPIO(int number, bool value)
        {
            if(value && number > 0 && number < 16)
            {
                Raise((ushort)(1 << number));
            }
        }

        public override void Reset()
        {
            cfg = 0;
            flg = 0;
            prd = 0xFFFF;
            counter.Enabled = false;
            counter.Value = 0;
        }

        protected override ushort Read(int word)
        {
            switch(word)
            {
            case 0: return cfg;
            case 1: return flg;
            case 4: SyncTime(machine); return (ushort)counter.Value;
            case 5: return prd;
            case 6: return shadow;
            default: return 0;
            }
        }

        protected override void Write(int word, ushort value)
        {
            if(!Eallow)
            {
                return;
            }
            switch(word)
            {
            case 0: cfg |= (ushort)(value & (extended ? 1 : 2)); break;      // can only be set
            case 2:
                flg &= (ushort)~value;
                if((flg & (extended ? 0x3FE : 2)) == 0)
                {
                    flg &= 0xFFFE;
                    counter.Enabled = false;
                    counter.Value = 0;
                }
                break;
            case 3: Raise((ushort)(value & (extended ? 0x3FF : 3))); break;
            case 5: prd = value; counter.Limit = Math.Max(1UL, value); break;
            }
        }

        private void Raise(int bits)
        {
            var pending = extended && Bit(flg, 0);      // no further NMI before NMIINT is cleared
            flg |= (ushort)(bits | 1);
            shadow |= flg;
            if(extended ? !Bit(cfg, 0) : Bit((uint)bits, 1) && !Bit(cfg, 1))
            {
                return;
            }
            if(pending)
            {
                return;
            }
            NMI.Blink();
            counter.Frequency = Math.Max(1, SysClk);
            counter.Limit = Math.Max(1UL, prd);
            counter.Enabled = true;
        }

        private readonly bool extended;
        private ushort cfg, flg, prd, shadow;
        private readonly LimitTimer counter;
    }

    /// <summary>
    /// Simple register files: flash control (wait states, power, status), code security module
    /// (unsecured: erased passwords), device emulation/ID registers, BOR configuration.
    /// Registers keep written values; <c>readOnly</c> words return their reset values.
    /// </summary>
    public class C2000_Registers : C2000_Peripheral
    {
        public C2000_Registers(IMachine machine, int words = 0x20, string resetValues = "", bool protectedWrites = true)
            : base(machine, words)
        {
            values = new ushort[words];
            initial = new ushort[words];
            this.protectedWrites = protectedWrites;
            if(!string.IsNullOrEmpty(resetValues))
            {
                // "offset=value,offset=value" (hex)
                foreach(var kv in resetValues.Split(','))
                {
                    var p = kv.Split('=');
                    if(p.Length == 2)
                    {
                        initial[Convert.ToInt32(p[0], 16)] = Convert.ToUInt16(p[1], 16);
                    }
                }
            }
            Reset();
        }

        public override void Reset()
        {
            Array.Copy(initial, values, values.Length);
        }

        protected override ushort Read(int word) => word < values.Length ? values[word] : (ushort)0;

        protected override void Write(int word, ushort value)
        {
            if(word < values.Length && (!protectedWrites || Eallow))
            {
                values[word] = value;
            }
        }

        private readonly ushort[] values, initial;
        private readonly bool protectedWrites;
    }
}
