//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Timers
{
    /// <summary>
    /// An up-counter for timer and PWM models whose events (period start, compare matches) happen at their exact
    /// virtual time: it counts 0..<see cref="Top"/> at <see cref="Frequency"/> counts per second and calls
    /// <see cref="PeriodStart"/> when it wraps to 0 and <see cref="Match"/>(channel) when the count reaches
    /// <see cref="Compare"/>[channel]. The count is derived from virtual time, so reading it is exact too.
    /// Change <see cref="Frequency"/>, <see cref="Top"/> or the compare values, then call <see cref="Reschedule"/>.
    /// </summary>
    public class PwmCounter
    {
        public PwmCounter(IMachine machine, int channels)
        {
            this.machine = machine;
            Compare = new ulong[channels];
        }

        public double Frequency { get; set; } = 1;

        public ulong Top { get; set; } = 0xFFFF;

        public ulong[] Compare { get; }

        public bool Running => running;

        /// <summary>The count wrapped from <see cref="Top"/> to 0 (overflow / update event).</summary>
        public event Action PeriodStart;

        /// <summary>The count reached a compare value.</summary>
        public event Action<int> Match;

        public void Start()
        {
            if(running)
            {
                return;
            }
            running = true;
            periodStart = Now() - stoppedCount / Frequency;
            Reschedule();
        }

        public void Stop()
        {
            if(!running)
            {
                return;
            }
            stoppedCount = Value;
            running = false;
            generation++;
        }

        /// <summary>Current count.</summary>
        public ulong Value
        {
            get
            {
                if(!running)
                {
                    return stoppedCount;
                }
                var counts = (Now() - periodStart) * Frequency;
                return (ulong)Math.Max(0, Math.Min(Top, Math.Floor(counts + 1e-9)));
            }
            set
            {
                if(running)
                {
                    periodStart = Now() - value / Frequency;
                    Reschedule();
                }
                else
                {
                    stoppedCount = value;
                }
            }
        }

        /// <summary>Restart the count from 0 now (a period starts).</summary>
        public void Restart()
        {
            stoppedCount = 0;
            if(running)
            {
                periodStart = Now();
                PeriodStart?.Invoke();
                Reschedule();
            }
        }

        /// <summary>Schedule the next event after a change of the frequency, top or compare values.</summary>
        public void Reschedule()
        {
            generation++;
            if(!running || Frequency <= 0)
            {
                return;
            }
            var now = Now();
            var periodLength = (Top + 1) / Frequency;
            // catch up whole periods that ended (e.g. after a lower top value)
            while(now >= periodStart + periodLength)
            {
                periodStart += periodLength;
            }
            var count = (now - periodStart) * Frequency;
            // the next compare value above the current count within this period
            var next = Compare.Select((c, i) => (c, i)).Where(x => x.c <= Top && x.c > count + 1e-9).OrderBy(x => x.c).ToList();
            double at;
            int channel;
            if(next.Count > 0)
            {
                at = periodStart + next[0].c / Frequency;
                channel = next[0].i;
            }
            else
            {
                at = periodStart + periodLength;
                channel = -1;
            }
            var g = generation;
            var delay = Math.Max(0, at - now);
            machine.ScheduleAction(TimeInterval.FromTicks((ulong)Math.Max(1, Math.Round(delay * TimeInterval.TicksPerSecond))), _ =>
            {
                if(g != generation || !running)
                {
                    return;
                }
                if(channel < 0)
                {
                    periodStart = at;
                    PeriodStart?.Invoke();
                }
                else
                {
                    // every channel with this compare value matches at once
                    var value = Compare[channel];
                    for(var i = 0; i < Compare.Length; i++)
                    {
                        if(Compare[i] == value)
                        {
                            Match?.Invoke(i);
                        }
                    }
                }
                if(g == generation)
                {
                    Reschedule();
                }
            });
        }

        // virtual time in seconds, exact to the instruction when called from the CPU thread
        private double Now()
        {
            if(machine.SystemBus.TryGetCurrentCPU(out var c) && c is BaseCPU b && b.OnPossessedThread)
            {
                b.SyncTime();
            }
            return machine.ElapsedVirtualTime.TimeElapsed.TotalSeconds;
        }

        private readonly IMachine machine;
        private bool running;
        private double periodStart;
        private ulong stoppedCount;
        private int generation;
    }
}
