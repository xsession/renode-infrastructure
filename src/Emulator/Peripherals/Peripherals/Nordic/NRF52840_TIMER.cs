//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Nordic
{
    /// <summary>
    /// nRF52840 TIMER: timer mode (16 MHz / 2^PRESCALER) or counter mode (COUNT task), BITMODE 16/8/24/32,
    /// 4 or 6 capture/compare registers, CAPTURE[n] (latches the counter into CC[n]), CLEAR, START, STOP, SHUTDOWN,
    /// COMPARE[n] events at 0x140 + 4n, SHORTS COMPAREn_CLEAR (bit n) and COMPAREn_STOP (bit 8 + n).
    /// The counter is kept as a start time plus an offset, so CAPTURE reads the exact count at the current
    /// virtual time; compare events are scheduled at the virtual time the counter reaches CC[n].
    /// </summary>
    public class NRF52840_TIMER : NRF52_Base
    {
        public NRF52840_TIMER(IMachine machine, int numberOfEvents = 4) : base(machine)
        {
            channels = numberOfEvents;
            Reset();
        }

        public override void Reset()
        {
            running = false;
            offset = 0;
            token++;
            base.Reset();
        }

        /// <summary>Current counter value (for tests).</summary>
        public ulong Counter => Now();

        protected override void OnTask(long task)
        {
            switch(task)
            {
            case 0x00: // START
                if(!running)
                {
                    offset = Now();
                    startTime = Elapsed();
                    doneTick = ulong.MaxValue;
                    running = true;
                    Reschedule();
                }
                break;
            case 0x04: // STOP
            case 0x10: // SHUTDOWN
                offset = Now();
                running = false;
                token++;
                break;
            case 0x08: // COUNT
                if(running && Mode() != 0)
                {
                    offset = (offset + 1) & Mask();
                    for(var n = 0; n < channels; n++)
                    {
                        if(offset == (R(0x540 + 4 * n) & Mask()))
                        {
                            CompareMatch(n);
                        }
                    }
                }
                break;
            case 0x0C: // CLEAR
                offset = 0;
                startTime = Elapsed();
                    doneTick = ulong.MaxValue;
                Reschedule();
                break;
            default:
                if(task >= 0x40 && task < 0x40 + 4 * channels) // CAPTURE[n]
                {
                    W(0x540 + (task - 0x40), (uint)Now());
                    if(running)
                    {
                        // drivers capture on every tick read (mbed's us_ticker): keep the pending match if it stays
                        Reschedule(keepIfUnchanged: true);
                    }
                }
                break;
            }
        }

        protected override void OnWrite(long reg, uint oldValue, uint value)
        {
            if(reg == 0x504 || reg == 0x508 || reg == 0x510 || (reg >= 0x540 && reg < 0x540 + 4 * channels))
            {
                if(running && reg != 0x504 && reg != 0x508 && reg != 0x510)
                {
                    Reschedule();
                }
                else if(running)
                {
                    offset = Now();
                    startTime = Elapsed();
                    doneTick = ulong.MaxValue;
                    Reschedule();
                }
            }
        }

        private int Mode() => (int)(R(0x504) & 3); // 0 timer, 1 counter, 2 low-power counter

        private ulong Mask()
        {
            switch(R(0x508) & 3)
            {
            case 0: return 0xFFFF;
            case 1: return 0xFF;
            case 2: return 0xFFFFFF;
            default: return 0xFFFFFFFF;
            }
        }

        private double Frequency() => 16e6 / (1 << (int)Math.Min(9u, R(0x510) & 0xF));

        private TimeInterval Elapsed() => machine.ElapsedVirtualTime.TimeElapsed;

        private ulong Now()
        {
            if(!running || Mode() != 0)
            {
                return offset;
            }
            var ticks = (ulong)Math.Floor((Elapsed() - startTime).TotalSeconds * Frequency() + 1e-6);
            if(doneTick != ulong.MaxValue && ticks < doneTick)
            {
                ticks = doneTick;
            }
            return (offset + ticks) & Mask();
        }

        /// <summary>Schedule the next compare match. Ticks are counted from <c>startTime</c> (where the counter was
        /// <c>offset</c>); <c>doneTick</c> is the last tick whose matches were already raised, so a match is never
        /// raised twice and rounding of the virtual time cannot make it fire early. With <c>keepIfUnchanged</c> an
        /// already pending match for the same tick is kept instead of being replaced by a new scheduled action.</summary>
        private void Reschedule(bool keepIfUnchanged = false)
        {
            if(!running || Mode() != 0)
            {
                token++;
                return;
            }
            var mask = Mask();
            var period = mask + 1;
            var elapsed = (ulong)Math.Floor((Elapsed() - startTime).TotalSeconds * Frequency());
            var after = Math.Max(elapsed, doneTick + 1);
            if(doneTick == ulong.MaxValue)
            {
                after = elapsed;
            }
            ulong best = ulong.MaxValue;
            for(var n = 0; n < channels; n++)
            {
                var k = ((R(0x540 + 4 * n) & mask) - offset) & mask; // first tick with counter == CC
                if(k < after)
                {
                    k += ((after - k + period - 1) / period) * period;
                }
                if(k == 0 && doneTick == ulong.MaxValue && elapsed == 0)
                {
                    k = period; // CC equal to the start value: the first match is one period away
                }
                best = Math.Min(best, k);
            }
            if(keepIfUnchanged && scheduledToken == token && scheduledTarget == best)
            {
                return;
            }
            token++;
            if(best == ulong.MaxValue)
            {
                return;
            }
            var t = token;
            var target = best;
            scheduledToken = t;
            scheduledTarget = best;
            var delay = Math.Max(0, target / Frequency() - (Elapsed() - startTime).TotalSeconds);
            machine.ScheduleAction(TimeInterval.FromSeconds(delay), _ =>
            {
                if(t != token)
                {
                    return;
                }
                doneTick = target;
                var value = (offset + target) & mask;
                for(var n = 0; n < channels && t == token; n++)
                {
                    if((R(0x540 + 4 * n) & mask) == value)
                    {
                        CompareMatch(n);
                    }
                }
                if(t == token)
                {
                    Reschedule();
                }
            });
        }

        private void CompareMatch(int n)
        {
            RaiseEvent(0x140 + 4 * n);
            if(Short(n)) // COMPAREn_CLEAR
            {
                offset = 0;
                startTime = Elapsed();
                    doneTick = ulong.MaxValue;
                token++;
                if(running)
                {
                    Reschedule();
                }
            }
            if(Short(8 + n)) // COMPAREn_STOP
            {
                offset = Now();
                running = false;
                token++;
            }
        }

        private readonly int channels;
        private bool running;
        private ulong offset;
        private TimeInterval startTime;
        private ulong doneTick = ulong.MaxValue;
        private int token;
        private int scheduledToken = -1;
        private ulong scheduledTarget;
    }
}
