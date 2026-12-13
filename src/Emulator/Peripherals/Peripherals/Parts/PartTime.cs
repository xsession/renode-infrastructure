//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Timing helpers for pin-level parts (sensors, actuators, displays driven by GPIO): the exact virtual
    /// time in the middle of the CPU's quantum, delayed actions and pin waveforms.
    /// </summary>
    public static class PartTime
    {
        /// <summary>Virtual time in seconds, exact to the CPU instruction (the CPU reports its progress first).</summary>
        public static double Now(IMachine machine)
        {
            if(machine.ClockSource is BaseClockSource clock && clock.UpdateInProgress)
            {
                // a pin edge made by a hardware timer: the CPU cannot report its progress in the middle of it
                return clock.CurrentValue.TotalSeconds;
            }
            if(machine.SystemBus.TryGetCurrentCPU(out var c) && c is BaseCPU b && b.OnPossessedThread)
            {
                b.SyncTime();
            }
            return machine.ElapsedVirtualTime.TimeElapsed.TotalSeconds;
        }

        /// <summary>Run <paramref name="action"/> <paramref name="seconds"/> of virtual time from now.</summary>
        public static void After(IMachine machine, double seconds, Action action)
        {
            var ticks = (ulong)Math.Max(1, Math.Round(seconds * TimeInterval.TicksPerSecond));
            machine.ScheduleAction(TimeInterval.FromTicks(ticks), _ => action());
        }
    }

    /// <summary>
    /// A pin waveform: a list of (duration in seconds, level) segments played on a GPIO; each level is set
    /// when its segment starts. <see cref="Cancel"/> stops it (a new waveform cancels the old one).
    /// </summary>
    public class PinWaveform
    {
        public PinWaveform(IMachine machine, GPIO pin)
        {
            this.machine = machine;
            this.pin = pin;
        }

        public bool Running => running;

        public void Play(IEnumerable<(double, bool)> segments, Action done = null, double startDelay = 0)
        {
            generation++;
            var queue = new Queue<(double, bool)>(segments);
            var g = generation;
            running = true;
            Action step = null;
            step = () =>
            {
                if(g != generation)
                {
                    return;
                }
                if(queue.Count == 0)
                {
                    running = false;
                    done?.Invoke();
                    return;
                }
                var (duration, level) = queue.Dequeue();
                pin.Set(level);
                PartTime.After(machine, duration, step);
            };
            if(startDelay > 0)
            {
                PartTime.After(machine, startDelay, step);
            }
            else
            {
                step();
            }
        }

        public void Cancel()
        {
            generation++;
            running = false;
        }

        private readonly IMachine machine;
        private readonly GPIO pin;
        private int generation;
        private bool running;
    }
}
