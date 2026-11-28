//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// <summary>
    /// The counter of the SAMD1x TC and TCC: counts up or down (or up and down, dual slope) between 0 and
    /// <see cref="Top"/> at <see cref="Frequency"/>, and reports compare matches and overflows.
    /// The count follows virtual time exactly: it is computed from the time the counter was at a known value, and
    /// every event whose time has passed is processed in order (at the timer wake-up, or at any access that reads
    /// the count first), so a late wake-up never stretches the waveform.
    /// </summary>
    public class SAMD1x_CounterCore
    {
        public SAMD1x_CounterCore(IMachine machine, IPeripheral owner, string name, int channels)
        {
            this.machine = machine;
            Compare = new ulong[channels];
            timer = new LimitTimer(machine.ClockSource, WakeFrequency, owner, name, limit: uint.MaxValue, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            timer.LimitReached += OnWake;
        }

        public void Reset()
        {
            timer.Reset();
            count = 0;
            down = false;
            Running = false;
            dualSlope = false;
            OneShot = false;
            Array.Clear(Compare, 0, Compare.Length);
            top = 0xFFFF;
            frequency = 1;
        }

        /// <summary>A compare channel matched (channel, counting down).</summary>
        public event Action<int, bool> Match;

        /// <summary>The counter wrapped (overflow at the top counting up, underflow at 0 counting down; in dual
        /// slope: true at the top, false at the bottom).</summary>
        public event Action<bool> Overflow;

        public ulong[] Compare { get; }

        public ulong Top
        {
            get => top;
            set
            {
                CatchUp();
                top = value;
            }
        }

        public bool Down
        {
            get => down;
            set
            {
                CatchUp();
                down = value;
            }
        }

        public bool DualSlope
        {
            get => dualSlope;
            set
            {
                CatchUp();
                dualSlope = value;
            }
        }

        public bool OneShot { get; set; }

        public bool Running { get; private set; }

        public long Frequency
        {
            get => frequency;
            set
            {
                if(value == frequency)
                {
                    return;
                }
                CatchUp();
                frequency = value;
                baseTime = Now;
            }
        }

        public ulong Count
        {
            get
            {
                CatchUp();
                return count;
            }
            set
            {
                CatchUp();
                count = value;
                baseTime = Now;
                Reschedule();
            }
        }

        public void Start()
        {
            CatchUp();
            if(!Running)
            {
                Running = true;
                baseTime = Now;
            }
            Reschedule();
        }

        public void Stop()
        {
            CatchUp();
            Running = false;
            timer.Enabled = false;
        }

        /// <summary>Restart from the beginning (0 up, top down).</summary>
        public void Retrigger()
        {
            CatchUp();
            count = down ? top : 0;
            Running = true;
            baseTime = Now;
            Reschedule();
        }

        /// <summary>After any change of top, compares, direction or frequency: arm the wake-up for the next event.</summary>
        public void Reschedule()
        {
            CatchUp();
            Arm();
        }

        // the clock the timers run on: it advances with the executed instructions, not only at sync points
        private decimal Now => machine.ClockSource.CurrentValue.Ticks;

        private bool Counting => Running && frequency > 0;

        /// <summary>Whole counter ticks since <see cref="baseTime"/>.</summary>
        private ulong ElapsedTicks()
        {
            var elapsed = Now - baseTime;
            if(elapsed <= 0)
            {
                return 0;
            }
            return (ulong)Math.Floor(elapsed * frequency / TimeInterval.TicksPerSecond);
        }

        private void Advance(ulong ticks)
        {
            count = down ? count - ticks : count + ticks;
            baseTime += (decimal)ticks * TimeInterval.TicksPerSecond / frequency;
        }

        /// <summary>Processes every event whose time has passed, then the ticks after the last one.</summary>
        private void CatchUp()
        {
            if(catchingUp || !Counting)
            {
                return;
            }
            catchingUp = true;
            try
            {
                for(var guard = 0; guard < 1000000 && Counting; guard++)
                {
                    var elapsed = ElapsedTicks();
                    var next = TicksToNextEvent();
                    if(elapsed < next)
                    {
                        Advance(elapsed);
                        return;
                    }
                    Advance(next);
                    Event();
                }
            }
            finally
            {
                catchingUp = false;
            }
        }

        private void Arm()
        {
            timer.Enabled = false;
            if(!Counting)
            {
                return;
            }
            var eventTime = baseTime + (decimal)TicksToNextEvent() * TimeInterval.TicksPerSecond / frequency;
            var delay = (eventTime - Now) * WakeFrequency / TimeInterval.TicksPerSecond;
            timer.Value = 0;
            timer.Limit = (ulong)Math.Max(1, Math.Ceiling(delay));
            timer.Enabled = true;
        }

        private void OnWake()
        {
            CatchUp();
            Arm();
        }

        private ulong TicksToNextEvent()
        {
            ulong best;
            if(!down)
            {
                if(dualSlope)
                {
                    best = count < top ? top - count : 1;
                }
                else
                {
                    best = count <= top ? top - count + 1 : (ulong.MaxValue - count) + 1;
                }
                foreach(var c in Compare)
                {
                    if(c > count && c <= top)
                    {
                        best = Math.Min(best, c - count);
                    }
                }
            }
            else
            {
                best = dualSlope ? Math.Max(count, 1) : count + 1;
                foreach(var c in Compare)
                {
                    if(c < count)
                    {
                        best = Math.Min(best, count - c);
                    }
                }
            }
            return Math.Max(best, 1);
        }

        /// <summary>The count has just reached an event point (or gone one past the end of its range).</summary>
        private void Event()
        {
            if(!down)
            {
                if(dualSlope && count >= top)
                {
                    count = top;
                    down = true;
                    Overflow?.Invoke(true);
                }
                else if(!dualSlope && count > top)
                {
                    count = 0;
                    Overflow?.Invoke(true);
                    if(OneShot)
                    {
                        Running = false;
                    }
                }
            }
            else
            {
                if(dualSlope && (count == 0 || count > top))
                {
                    count = 0;
                    down = false;
                    Overflow?.Invoke(false);
                }
                else if(!dualSlope && count > top)
                {
                    // wrapped below zero
                    count = top;
                    Overflow?.Invoke(false);
                    if(OneShot)
                    {
                        Running = false;
                    }
                }
            }
            for(var i = 0; i < Compare.Length; i++)
            {
                if(Compare[i] == count && Compare[i] <= top)
                {
                    Match?.Invoke(i, down);
                }
            }
        }

        private ulong count;
        private ulong top;
        private bool down;
        private bool dualSlope;
        private long frequency;
        private decimal baseTime;
        private bool catchingUp;
        private readonly IMachine machine;
        private readonly LimitTimer timer;

        // wake-ups are timed in nanoseconds
        private const ulong WakeFrequency = 1000000000;
    }
}
