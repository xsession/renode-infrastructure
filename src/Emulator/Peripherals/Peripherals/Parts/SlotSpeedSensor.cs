//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Slotted optical speed sensor module with its encoder disc: HC-020K, FC-03 / FC-33 (an IR slot interrupter and an
    /// LM393 comparator; listings: 20-slot disc, one pulse per slot, an LED flashing with each pulse). The disc turns at
    /// <see cref="Rpm"/>; OUT (<see cref="Output"/>) gives <see cref="Slots"/> pulses a turn, each slot half the pitch
    /// (a 50 % duty cycle). <see cref="Turn"/> moves the disc by a number of slots at once (a wheel pushed by hand).
    /// Not stated in the sources read, and so chosen here: the output level while the beam is blocked
    /// (<c>highWhenBlocked</c>, true), the duty cycle, the start position (on a slot, beam open). The comparator's missing
    /// hysteresis (ProtoSupplies: the bare LM393 chatters on slow edges) is not modelled.
    /// </summary>
    public class SlotSpeedSensor : IPeripheral
    {
        public SlotSpeedSensor(IMachine machine, int slots = 20, double rpm = 0, bool highWhenBlocked = true)
        {
            this.machine = machine;
            Slots = Math.Max(1, slots);
            HighWhenBlocked = highWhenBlocked;
            this.rpm = rpm;
            Output = new GPIO();
            Reset();
        }

        public GPIO Output { get; }

        public int Slots { get; }

        public bool HighWhenBlocked { get; }

        public double Rpm { get => rpm; set { rpm = value; Restart(); } }

        /// <summary>Beam interruptions (blocked edges) so far.</summary>
        public long Pulses { get; private set; }

        public bool Blocked { get; private set; }

        public void Reset()
        {
            Pulses = 0;
            SetBlocked(false);
            Restart();
        }

        /// <summary>Move the disc by <paramref name="slots"/> slot pitches (each gives one pulse), 2 ms per half pitch.</summary>
        public void Turn(int slots)
        {
            ++generation;
            var edges = Math.Max(0, slots) * 2;
            Action step = null;
            step = () =>
            {
                if(edges-- <= 0)
                {
                    Restart();
                    return;
                }
                SetBlocked(!Blocked);
                PartTime.After(machine, 0.002, step);
            };
            step();
        }

        private void Restart()
        {
            var g = ++generation;
            if(rpm <= 0)
            {
                return;
            }
            var half = 60.0 / (rpm * Slots) / 2;
            Action tick = null;
            tick = () =>
            {
                if(g != generation)
                {
                    return;
                }
                SetBlocked(!Blocked);
                PartTime.After(machine, half, tick);
            };
            PartTime.After(machine, half, tick);
        }

        private void SetBlocked(bool blocked)
        {
            if(blocked && !Blocked)
            {
                Pulses++;
            }
            Blocked = blocked;
            Output.Set(blocked == HighWhenBlocked);
        }

        private readonly IMachine machine;
        private double rpm;
        private int generation;
    }
}
