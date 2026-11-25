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

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>
    /// One up-counting dsPIC timer: TMR counts at clock / prescale and resets after TMR == PR.
    ///
    /// Eager mode raises <see cref="PeriodMatch"/> every period. Lazy mode (nobody needs the event:
    /// interrupt disabled, no output compare or ADC trigger) lets the underlying timer run over many
    /// periods per event and derives TMR and the number of period matches from its count, so a
    /// 300 kHz timer costs nothing while its flag is only polled.
    /// </summary>
    internal class dsPIC30_TimerUnit
    {
        public dsPIC30_TimerUnit(IMachine machine, IPeripheral owner, string name, ulong frequency)
        {
            timer = new LimitTimer(machine.ClockSource, Math.Max(1, frequency), owner, name, limit: 0x10000, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            timer.LimitReached += OnLimit;
            this.frequency = frequency;
        }

        public event Action PeriodMatch;

        /// <summary>Apply control: on, prescale, counting clock (Hz), PR.</summary>
        public void Configure(bool on, int prescale, ulong clock, ulong pr, ulong range = 0x10000)
        {
            var value = Value;
            var matches = Matches;
            if(clock == 0)
            {
                on = false;
                clock = 1;
            }
            period = Math.Max(1, Math.Min(pr + 1, range));
            timer.Enabled = false;
            timer.Frequency = clock;
            timer.Divider = (ulong)Math.Max(1, prescale);
            this.on = on;
            Rebase(value, matches);
        }

        /// <summary>Gate (TGATE pin low) or freeze (Sleep/Idle): stop counting, keep the count.</summary>
        public void Hold(bool gated, bool frozen)
        {
            if(this.gated == gated && this.frozen == frozen)
            {
                return;
            }
            var value = Value;
            var matches = Matches;
            this.gated = gated;
            this.frozen = frozen;
            Rebase(value, matches);
        }

        public bool Eager
        {
            get => eager;
            set
            {
                if(eager == value)
                {
                    return;
                }
                var v = Value;
                var m = Matches;
                eager = value;
                Rebase(v, m);
            }
        }

        public ulong Value
        {
            get => timer.Value % period;
            set
            {
                var m = Matches;
                Rebase(value < period ? value : 0, m);
            }
        }

        /// <summary>Period matches since the timer was created (monotonic).</summary>
        public ulong Matches => baseMatches + laps * lapLength + timer.Value / period;

        public bool Running => on && !gated && !frozen;
        public ulong Period => period;
        public double TickFrequency => (double)timer.Frequency / timer.Divider;

        public void Reset()
        {
            timer.Enabled = false;
            timer.Frequency = Math.Max(1, frequency);
            timer.Divider = 1;
            on = gated = frozen = false;
            eager = false;
            period = 0x10000;
            laps = 0;
            baseMatches = 0;
            Rebase(0, 0);
        }

        private void Rebase(ulong value, ulong matches)
        {
            timer.Enabled = false;
            // lazy: one event per lapLength periods (about a quarter of a second)
            lapLength = eager ? 1 : (ulong)Math.Max(1, Math.Min(1UL << 20, TickFrequency * 0.25 / period));
            laps = 0;
            baseMatches = matches;
            timer.Limit = period * lapLength;
            timer.Value = value;
            timer.Enabled = Running;
        }

        private void OnLimit()
        {
            if(eager)
            {
                baseMatches++;
                PeriodMatch?.Invoke();
            }
            else
            {
                laps++;
            }
        }

        private bool on, gated, frozen, eager;
        private ulong period = 0x10000, lapLength = 1, laps, baseMatches;
        private readonly ulong frequency;
        private readonly LimitTimer timer;
    }

    /// <summary>Common base of the timers: clock from <see cref="IdsPIC_System"/>, lazy flags, power gating.</summary>
    public abstract class dsPIC30_TimerBase : dsPIC30_Sfr
    {
        protected dsPIC30_TimerBase(IMachine machine, long size, IdsPIC_System system, ulong frequency,
            dsPIC30_InterruptController intc) : base(machine, size)
        {
            this.system = system;
            this.intc = intc;
            fallbackFrequency = frequency;
            if(system != null)
            {
                system.ClockChanged += _ => Apply();
                system.PowerChanged += _ => Apply();
            }
        }

        protected ulong Fcy => system?.CpuFrequency ?? fallbackFrequency;



        protected bool Frozen(ushort tcon, bool externalClock)
        {
            var state = system?.PowerState ?? dsPIC30_PowerState.Run;
            return (state == dsPIC30_PowerState.Sleep && !externalClock) || (state == dsPIC30_PowerState.Idle && Bit(tcon, 13));
        }

        /// <summary>Register `unit`'s period flag as interrupt source `source` of the controller (lazy when disabled).</summary>
        internal void Lazy(dsPIC30_TimerUnit unit, int source, Func<bool> flagSuppressed)
        {
            if(intc == null || source < 0)
            {
                unit.Eager = true;
                return;
            }
            var lastMatches = 0UL;
            interruptEnabled[unit] = false;
            intc.RegisterLazySource(source,
                poll: () =>
                {
                    var m = unit.Matches;
                    if(m != lastMatches)
                    {
                        lastMatches = m;
                        if(!flagSuppressed())
                        {
                            intc.SetFlag(source);
                        }
                    }
                },
                enableChanged: enabled =>
                {
                    lastMatches = unit.Matches;
                    interruptEnabled[unit] = enabled;
                    UpdateEager(unit);
                });
            unit.PeriodMatch += () => lastMatches = unit.Matches;
        }

        internal void UpdateEager(dsPIC30_TimerUnit unit)
        {
            interruptEnabled.TryGetValue(unit, out var irq);
            subscribers.TryGetValue(unit, out var users);
            unit.Eager = intc == null || irq || (users != null && users.Count > 0);
        }

        internal void Require(dsPIC30_TimerUnit unit, object owner, bool need)
        {
            if(!subscribers.TryGetValue(unit, out var users))
            {
                subscribers[unit] = users = new HashSet<object>();
            }
            if(need)
            {
                users.Add(owner);
            }
            else
            {
                users.Remove(owner);
            }
            UpdateEager(unit);
        }

        protected abstract void Apply();

        internal static int Prescale(ushort tcon) => new[] { 1, 8, 64, 256 }[(tcon >> 4) & 3];

        protected readonly IdsPIC_System system;
        protected readonly dsPIC30_InterruptController intc;
        private readonly ulong fallbackFrequency;
        private readonly Dictionary<dsPIC30_TimerUnit, bool> interruptEnabled = new Dictionary<dsPIC30_TimerUnit, bool>();
        private readonly Dictionary<dsPIC30_TimerUnit, HashSet<object>> subscribers = new Dictionary<dsPIC30_TimerUnit, HashSet<object>>();
    }

    /// <summary>
    /// dsPIC30F Timer1 (type A) at 0x0100: TMR1, PR1, T1CON (TON, TSIDL, TGATE, TCKPS, TSYNC, TCS).
    /// TCS = 1 counts the secondary oscillator / T1CK (<c>externalFrequency</c>, 32.768 kHz) and keeps
    /// counting in Sleep. TGATE counts while GPIO input 0 (T1CK) is high and sets the flag on its
    /// falling edge. Fcy comes from <c>system</c> (or <c>frequency</c>). With <c>intc</c> the period flag
    /// is computed lazily while the interrupt is disabled.
    /// </summary>
    public class dsPIC30_Timer1 : dsPIC30_TimerBase, IGPIOReceiver
    {
        public dsPIC30_Timer1(IMachine machine, IdsPIC_System system = null, dsPIC30_InterruptController intc = null,
            ulong frequency = 30000000, ulong externalFrequency = 32768, int source = 3)
            : base(machine, 6, system, frequency, intc)
        {
            this.externalFrequency = externalFrequency;
            IRQ = new GPIO();
            unit = new dsPIC30_TimerUnit(machine, this, "timer1", frequency);
            unit.PeriodMatch += () => { if(!Bit(tcon, 6)) { IRQ.Blink(); } };
            Lazy(unit, intc == null ? -1 : source, () => Bit(tcon, 6));
            Reset();
        }

        public GPIO IRQ { get; }

        public override void Reset()
        {
            unit.Reset();
            pr = 0xFFFF;
            tcon = 0;
            gate = false;
            UpdateEager(unit);
            Apply();
        }

        public void OnGPIO(int number, bool value)
        {
            var was = gate;
            gate = value;
            if(Bit(tcon, 6) && !Bit(tcon, 1))
            {
                Apply();
                if(was && !value && Bit(tcon, 15))
                {
                    IRQ.Blink();
                }
            }
        }

        protected override ushort Read(long offset)
        {
            if(offset == 0)
            {
                SyncTime(machine);
            }
            switch(offset)
            {
            case 0: return (ushort)unit.Value;
            case 2: return pr;
            case 4: return tcon;
            default: return 0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0: unit.Value = Merge((ushort)unit.Value, value, mask); break;
            case 2: pr = Merge(pr, value, mask); Apply(); break;
            case 4: tcon = (ushort)(Merge(tcon, value, mask) & 0xA076); Apply(); break;
            }
        }

        protected override void Apply()
        {
            var external = Bit(tcon, 1);
            unit.Configure(Bit(tcon, 15), Prescale(tcon), external ? externalFrequency : Fcy, pr);
            unit.Hold(Bit(tcon, 6) && !external && !gate, Frozen(tcon, external));
        }

        private ushort pr, tcon;
        private bool gate;
        private readonly ulong externalFrequency;
        private readonly dsPIC30_TimerUnit unit;
    }

    /// <summary>
    /// dsPIC30F timer pair (type B + type C): Timer2/Timer3 at 0x0106 or Timer4/Timer5 at 0x0114.
    /// Layout: TMRx, TMRyHLD, TMRy, PRx, PRy, TxCON, TyCON. TxCON.T32 joins them into a 32-bit timer
    /// (PRy:PRx, interrupt and gate of the type C timer... as on the device: the type B control bits,
    /// the type C interrupt), TMRyHLD latched when TMRx is read and written before TMRx.
    /// IRQ outputs: 0 = Timer2/4, 1 = Timer3/5. GPIO inputs 0/1: TxCK pins (gate, or external clock
    /// at <c>externalFrequency</c>). <c>sources</c>: the two interrupt source numbers for lazy flags.
    /// Output compare, input capture and the ADC use <see cref="PeriodMatch"/>, <see cref="Counter"/>
    /// and <see cref="RequireEvents"/>.
    /// </summary>
    public class dsPIC30_TimerPair : dsPIC30_TimerBase, INumberedGPIOOutput, IGPIOReceiver
    {
        public dsPIC30_TimerPair(IMachine machine, IdsPIC_System system = null, dsPIC30_InterruptController intc = null,
            ulong frequency = 30000000, ulong externalFrequency = 0, string name = "timer2", int sourceB = 6, int sourceC = 7)
            : base(machine, 0x0E, system, frequency, intc)
        {
            this.externalFrequency = externalFrequency;
            Connections = new System.Collections.ObjectModel.ReadOnlyDictionary<int, IGPIO>(
                new Dictionary<int, IGPIO> { { 0, new GPIO() }, { 1, new GPIO() } });
            units = new[] { new dsPIC30_TimerUnit(machine, this, name + "b", frequency), new dsPIC30_TimerUnit(machine, this, name + "c", frequency) };
            units[0].PeriodMatch += () => Match(0);
            units[1].PeriodMatch += () => Match(1);
            if(intc != null)
            {
                intc.RegisterLazySource(sourceB, () => PollLazy(0, sourceB), en => { lazyIrq[0] = en; UpdateUnits(); });
                intc.RegisterLazySource(sourceC, () => PollLazy(1, sourceC), en => { lazyIrq[1] = en; UpdateUnits(); });
            }
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        /// <summary>Timer 0 (type B) or 1 (type C) reached its period and reset. In 32-bit mode only 1 fires.
        /// Raised only while some subscriber needs it (<see cref="RequireEvents"/>) or the interrupt is enabled.</summary>
        public event Action<int> PeriodMatch;

        public bool Is32Bit => Bit(tcon[0], 3);

        public ulong Counter(int which) => units[Unit(which)].Value;

        /// <summary>Period matches of timer `which` so far (monotonic; for lazy consumers).</summary>
        public ulong Matches(int which) => units[Unit(which)].Matches;

        public double TickFrequency(int which) => units[Unit(which)].TickFrequency;

        public ulong Period(int which) => Is32Bit ? ((ulong)pr[1] << 16 | pr[0]) : pr[which];

        public bool Running(int which) => units[Unit(which)].Running;

        /// <summary>Control, period or counter changed (consumers re-plan their compares).</summary>
        public event Action Configured;

        /// <summary>A consumer (output compare, ADC) needs <see cref="PeriodMatch"/> events of timer `which`.</summary>
        public void RequireEvents(int which, object owner, bool need)
        {
            consumers[which].Remove(owner);
            if(need)
            {
                consumers[which].Add(owner);
            }
            UpdateUnits();
        }

        public override void Reset()
        {
            units[0].Reset();
            units[1].Reset();
            pr[0] = pr[1] = 0xFFFF;
            tcon[0] = tcon[1] = 0;
            hld = 0;
            gate[0] = gate[1] = false;
            lastMatches[0] = lastMatches[1] = 0;
            UpdateUnits();
            Apply();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number > 1)
            {
                return;
            }
            var was = gate[number];
            gate[number] = value;
            var which = Is32Bit ? 0 : number;
            if(Is32Bit && number == 1)
            {
                return;
            }
            Apply();
            if(Bit(tcon[which], 6) && !Bit(tcon[which], 1) && was && !value && Bit(tcon[which], 15))
            {
                Connections[Is32Bit ? 1 : which].Blink();
            }
        }

        protected override ushort Read(long offset)
        {
            if(offset == 0x0 || offset == 0x4)
            {
                SyncTime(machine);
            }
            switch(offset)
            {
            case 0x0:
                if(Is32Bit)
                {
                    var v = units[0].Value;
                    hld = (ushort)(v >> 16);
                    return (ushort)v;
                }
                return (ushort)units[0].Value;
            case 0x2: return hld;
            case 0x4: return Is32Bit ? hld : (ushort)units[1].Value;
            case 0x6: return pr[0];
            case 0x8: return pr[1];
            case 0xA: return tcon[0];
            case 0xC: return tcon[1];
            default: return 0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0x0:
                if(Is32Bit)
                {
                    units[0].Value = ((ulong)hld << 16) | Merge(0, value, mask);
                }
                else
                {
                    units[0].Value = Merge((ushort)units[0].Value, value, mask);
                }
                break;
            case 0x2: hld = Merge(hld, value, mask); break;
            case 0x4: if(!Is32Bit) { units[1].Value = Merge((ushort)units[1].Value, value, mask); } break;
            case 0x6: pr[0] = Merge(pr[0], value, mask); Apply(); break;
            case 0x8: pr[1] = Merge(pr[1], value, mask); Apply(); break;
            case 0xA: tcon[0] = (ushort)(Merge(tcon[0], value, mask) & 0xA07A); UpdateUnits(); Apply(); break;
            case 0xC: tcon[1] = (ushort)(Merge(tcon[1], value, mask) & 0xA072); Apply(); break;
            }
        }

        private int Unit(int which) => Is32Bit ? 0 : which;

        private void PollLazy(int which, int source)
        {
            // in 32-bit mode the type C flag follows the 32-bit counter and the type B flag never sets
            if(Is32Bit && which == 0)
            {
                return;
            }
            var unit = units[Unit(which)];
            var m = unit.Matches;
            if(m != lastMatches[which])
            {
                lastMatches[which] = m;
                if(!Bit(tcon[Unit(which)], 6))
                {
                    intc.SetFlag(source);
                }
            }
        }

        private void UpdateUnits()
        {
            for(var u = 0; u < 2; u++)
            {
                var eager = intc == null;
                for(var which = 0; which < 2; which++)
                {
                    if(Unit(which) != u)
                    {
                        continue;
                    }
                    eager |= lazyIrq[which] || consumers[which].Count > 0;
                }
                if(Is32Bit && u == 1)
                {
                    eager = false;
                }
                units[u].Eager = eager;
                lastMatches[u] = units[u].Matches;
            }
            if(Is32Bit)
            {
                lastMatches[1] = units[0].Matches;
            }
        }

        private void Match(int unit)
        {
            var source = Is32Bit ? 1 : unit;
            lastMatches[source] = units[unit].Matches;
            if(!Bit(tcon[unit], 6))
            {
                Connections[source].Blink();
            }
            PeriodMatch?.Invoke(source);
        }

        protected override void Apply()
        {
            if(Is32Bit)
            {
                var external = Bit(tcon[0], 1);
                units[0].Configure(Bit(tcon[0], 15), Prescale(tcon[0]), external ? externalFrequency : Fcy, Period(0), 0x100000000UL);
                units[0].Hold(Bit(tcon[0], 6) && !external && !gate[0], Frozen(tcon[0], external));
                units[1].Configure(false, 1, Fcy, 0xFFFF);
                return;
            }
            for(var i = 0; i < 2; i++)
            {
                var external = Bit(tcon[i], 1);
                units[i].Configure(Bit(tcon[i], 15), Prescale(tcon[i]), external ? externalFrequency : Fcy, pr[i]);
                units[i].Hold(Bit(tcon[i], 6) && !external && !gate[i], Frozen(tcon[i], external));
            }
            Configured?.Invoke();
        }

        private ushort hld;
        private readonly ushort[] pr = new ushort[2];
        private readonly ushort[] tcon = new ushort[2];
        private readonly bool[] gate = new bool[2];
        private readonly bool[] lazyIrq = new bool[2];
        private readonly ulong[] lastMatches = new ulong[2];
        private readonly HashSet<object>[] consumers = { new HashSet<object>(), new HashSet<object>() };
        private readonly ulong externalFrequency;
        private readonly dsPIC30_TimerUnit[] units;
    }
}
