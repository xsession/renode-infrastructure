//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Senba AM312 mini PIR motion sensor (digital output, no trimmers). <see cref="Motion"/> is a body moving in the
    /// field of view: OUT (<see cref="Output"/>) goes high and stays high for <see cref="HoldTime"/> after the last motion
    /// (repeatable trigger: motion while high extends it; 2 s as the AM312 listings give it), then low; for
    /// <see cref="BlockTime"/> after it falls the output stays low whatever happens (the Senba manual's "low level output
    /// blockade time" TOL, 2.3 s, not adjustable). <see cref="MotionFor"/> keeps moving for a time.
    /// Not stated in the sources read, and so not modelled: the power-on settling time, range and angle (3-5 m, about
    /// 100 degrees in the listings: the scene decides whether there is motion).
    /// </summary>
    public class AM312 : IPeripheral
    {
        public AM312(IMachine machine, double holdTime = 2.0, double blockTime = 2.3)
        {
            this.machine = machine;
            HoldTime = holdTime;
            BlockTime = blockTime;
            Output = new GPIO();
            Reset();
        }

        public GPIO Output { get; }

        public double HoldTime { get; set; }

        public double BlockTime { get; set; }

        public bool Active { get; private set; }

        /// <summary>Times the output went high.</summary>
        public int Detections { get; private set; }

        public void Reset()
        {
            generation++;
            Active = false;
            blockedUntil = -1;
            Detections = 0;
            Output.Set(false);
        }

        public void Motion()
        {
            var now = PartTime.Now(machine);
            if(!Active && now < blockedUntil)
            {
                return;
            }
            if(!Active)
            {
                Detections++;
            }
            Active = true;
            Output.Set(true);
            var g = ++generation;
            PartTime.After(machine, HoldTime, () =>
            {
                if(g != generation)
                {
                    return;
                }
                Active = false;
                Output.Set(false);
                blockedUntil = PartTime.Now(machine) + BlockTime;
            });
        }

        /// <summary>Motion repeated every 0.1 s for <paramref name="seconds"/>.</summary>
        public void MotionFor(double seconds)
        {
            var end = PartTime.Now(machine) + seconds;
            Action step = null;
            step = () =>
            {
                Motion();
                if(PartTime.Now(machine) + 0.1 <= end + 1e-9)
                {
                    PartTime.After(machine, 0.1, step);
                }
            };
            step();
        }

        private readonly IMachine machine;
        private double blockedUntil;
        private int generation;
    }
}
