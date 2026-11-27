//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// HC-SR04 ultrasonic distance sensor. Input 0 is TRIG (connect the MCU pin's push-pull output; on an AVR
    /// port output n), <see cref="Echo"/> goes to the ECHO pin's input. A trigger pulse (10 µs in the datasheet; 2 µs and longer are accepted, as the PING))) uses 5 µs) starts
    /// a measurement: 450 µs after its falling edge (the 8-cycle 40 kHz burst) ECHO goes high for the sound's
    /// round trip, 2·<see cref="Distance"/> / <see cref="SpeedOfSound"/> (58 µs per cm at 343 m/s), or 38 ms
    /// when nothing is within <see cref="MaxRange"/> (4 m).
    /// </summary>
    public class HCSR04 : IGPIOReceiver
    {
        public HCSR04(IMachine machine)
        {
            this.machine = machine;
            Echo = new GPIO();
            Reset();
        }

        public GPIO Echo { get; }

        /// <summary>Distance to the target in metres.</summary>
        public double Distance { get; set; } = 0.20;

        public double SpeedOfSound { get; set; } = 343.0;

        public double MaxRange { get; set; } = 4.0;

        public int Measurements { get; private set; }

        public void Reset()
        {
            Echo.Unset();
            highSince = -1;
            busy = false;
            Measurements = 0;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0)
            {
                return;
            }
            var now = PartTime.Now(machine);
            if(value)
            {
                highSince = now;
                return;
            }
            if(highSince < 0)
            {
                return;
            }
            var width = now - highSince;
            highSince = -1;
            if(width < 2e-6 || busy)
            {
                return;
            }
            busy = true;
            var echo = Distance > MaxRange || Distance <= 0 ? 0.038 : 2 * Distance / SpeedOfSound;
            PartTime.After(machine, 450e-6, () =>
            {
                Echo.Set(true);
                PartTime.After(machine, echo, () =>
                {
                    Echo.Set(false);
                    Measurements++;
                    // the module needs about 60 ms between measurements
                    PartTime.After(machine, Math.Max(0, 0.010), () => busy = false);
                });
            });
        }

        private readonly IMachine machine;
        private double highSince;
        private bool busy;
    }
}
