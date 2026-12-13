//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Timers
{
    /// <summary>
    /// The clock of a small microcontroller: counts its cycles in virtual time, at a frequency that may change while the
    /// program runs, and runs actions a number of cycles ahead (<see cref="Alarm"/>). Stopped while the chip sleeps.
    /// </summary>
    public class CycleClock
    {
        public CycleClock(IMachine machine, IPeripheral owner, double frequency, string name = "clock")
        {
            this.machine = machine;
            this.owner = owner;
            this.frequency = Math.Max(1, (ulong)Math.Round(frequency));
            counter = new LimitTimer(machine.ClockSource, this.frequency, owner, name, limit: ulong.MaxValue,
                                     direction: Direction.Ascending, enabled: true, workMode: WorkMode.Periodic);
        }

        public double Frequency
        {
            get => frequency;
            set
            {
                var f = Math.Max(1, (ulong)Math.Round(value));
                if(f == frequency)
                {
                    return;
                }
                Sync();
                frequency = f;
                counter.Frequency = f;
                foreach(var a in alarms)
                {
                    a.SetFrequency(f);
                }
                Changed?.Invoke();
            }
        }

        public event Action Changed;

        /// <summary>The chip's oscillator is off: no cycles pass and no alarm goes off.</summary>
        public bool Stopped
        {
            get => stopped;
            set
            {
                if(stopped == value)
                {
                    return;
                }
                Sync();
                stopped = value;
                counter.Enabled = !value;
                foreach(var a in alarms)
                {
                    a.Pause(value);
                }
            }
        }

        /// <summary>Cycles so far, exact also within the time slice of the CPU.</summary>
        public ulong Now
        {
            get
            {
                Sync();
                return counter.Value;
            }
        }

        public Alarm NewAlarm(string name, Action action)
        {
            var alarm = new Alarm(this, name, action);
            alarms.Add(alarm);
            return alarm;
        }

        private void Sync()
        {
            if(machine.SystemBus.TryGetCurrentCPU(out var c) && c is BaseCPU b && b.OnPossessedThread)
            {
                b.SyncTime();
            }
        }

        public class Alarm
        {
            internal Alarm(CycleClock clock, string name, Action action)
            {
                this.clock = clock;
                timer = new LimitTimer(clock.machine.ClockSource, clock.frequency, clock.owner, name, limit: ulong.MaxValue,
                                       direction: Direction.Ascending, enabled: false, workMode: WorkMode.OneShot, eventEnabled: true);
                timer.LimitReached += () =>
                {
                    timer.Enabled = false;
                    Pending = false;
                    action();
                };
            }

            public bool Pending { get; private set; }

            public void In(ulong cycles)
            {
                timer.Enabled = false;
                timer.Value = 0;
                timer.Limit = Math.Max(1, cycles);
                Pending = true;
                timer.Enabled = !clock.stopped;
            }

            public void At(ulong cycle)
            {
                var now = clock.Now;
                In(cycle > now ? cycle - now : 1);
            }

            public void Cancel()
            {
                timer.Enabled = false;
                Pending = false;
            }

            internal void SetFrequency(ulong frequency)
            {
                timer.Frequency = frequency;
            }

            internal void Pause(bool pause)
            {
                timer.Enabled = Pending && !pause;
            }

            private readonly CycleClock clock;
            private readonly LimitTimer timer;
        }

        private readonly IMachine machine;
        private readonly IPeripheral owner;
        private readonly LimitTimer counter;
        private readonly List<Alarm> alarms = new List<Alarm>();
        private ulong frequency;
        private bool stopped;
    }

    /// <summary>
    /// A hardware counter on a <see cref="CycleClock"/>: counts up every <see cref="Divider"/> cycles from 0 to
    /// <see cref="Modulo"/> - 1, then from <see cref="Reload"/> again, without an event per count.
    /// </summary>
    public class CycleCounter
    {
        public CycleCounter(CycleClock clock, string name, ulong modulo, Action overflow)
        {
            this.clock = clock;
            this.name = name;
            this.modulo = modulo;
            this.overflow = overflow;
            alarm = alarms[clock] = clock.NewAlarm(name, OnAlarm);
        }

        /// <summary>The clock it counts; the count stays when it changes.</summary>
        public CycleClock Clock
        {
            get => clock;
            set
            {
                if(value == clock)
                {
                    return;
                }
                var v = Value;
                alarm.Cancel();
                clock = value;
                if(!alarms.TryGetValue(clock, out alarm))
                {
                    alarm = alarms[clock] = clock.NewAlarm(name, OnAlarm);
                }
                Set(v);
            }
        }

        /// <summary>The value changed other than by counting, or the counter was started, stopped or overflowed.</summary>
        public event Action Moved;

        public ulong Divider { get; private set; } = 1;

        public bool Running { get; private set; }

        public ulong Modulo
        {
            get => modulo;
            set
            {
                if(value != modulo)
                {
                    var v = Value;
                    modulo = value;
                    Set(v, 0);
                }
            }
        }

        public ulong Value
        {
            get
            {
                if(!Running)
                {
                    return start;
                }
                var now = clock.Now;
                return now < origin ? start : Math.Min(start + (now - origin) / Divider, Math.Max(start, Math.Max(modulo, wrap) - 1));
            }
        }

        /// <summary>What it starts again from after an overflow.</summary>
        public ulong Reload { get; set; }

        /// <summary>Where the counter wraps when it was set above its modulo (a period register that was lowered).</summary>
        public ulong Full { get; set; }

        /// <summary>Sets the count; it goes on after <paramref name="delay"/> cycles.</summary>
        public void Set(ulong value, ulong delay = 0)
        {
            start = value;
            wrap = value >= modulo && Full > modulo ? Full : modulo;
            origin = Running ? clock.Now + delay : 0;
            Arm();
            Moved?.Invoke();
        }

        public void Configure(bool running, ulong divider)
        {
            if(running == Running && divider == Divider)
            {
                return;
            }
            var v = Value;
            Running = running;
            Divider = divider;
            Set(v);
        }

        /// <summary>Counts an external event (with the counter not running from the clock).</summary>
        public void Count(ulong n = 1)
        {
            var v = start + n;
            var overflowed = v >= modulo;
            Set(overflowed ? v - modulo + Reload : v);
            if(overflowed)
            {
                overflow();
            }
        }

        /// <summary>Cycles until the counter next holds <paramref name="value"/>, or null if it does not run.</summary>
        public ulong? CyclesUntil(ulong value)
        {
            if(!Running)
            {
                return null;
            }
            var now = clock.Now;
            var elapsed = now < origin ? 0 : now - origin;
            var target = value > start ? value - start : value + modulo - start;
            var at = target * Divider;
            return at > elapsed ? at - elapsed + (origin > now ? origin - now : 0) : at + modulo * Divider - elapsed;
        }

        private void OnAlarm()
        {
            start = Math.Min(Reload, modulo - 1);
            wrap = modulo;
            origin = due;
            Arm();
            Moved?.Invoke();
            overflow();
        }

        private void Arm()
        {
            if(!Running)
            {
                alarm.Cancel();
                return;
            }
            due = origin + (wrap - Math.Min(start, wrap - 1)) * Divider;
            alarm.At(due);
        }

        private readonly Dictionary<CycleClock, CycleClock.Alarm> alarms = new Dictionary<CycleClock, CycleClock.Alarm>();
        private readonly string name;
        private readonly Action overflow;
        private CycleClock clock;
        private CycleClock.Alarm alarm;
        private ulong start, origin, due, modulo, wrap;
    }
}
