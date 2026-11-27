//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Hobby RC servo (SG90, MG996R, ...) on its signal pin (input 0: the MCU pin's push-pull output). The
    /// width of each high pulse sets the target angle linearly from <see cref="MinPulse"/> (0°) to
    /// <see cref="MaxPulse"/> (<see cref="Range"/>, 180°); the defaults are the Arduino Servo library's 544 µs
    /// and 2400 µs. Pulses outside 400-2600 µs are ignored. The horn moves towards the target at
    /// <see cref="Speed"/> degrees per second (SG90: 0.1 s/60° = 600 °/s; MG996R about 330 °/s at 5 V) while
    /// pulses keep arriving; <see cref="Angle"/> is the horn position now.
    /// </summary>
    public class Servo : IGPIOReceiver
    {
        public Servo(IMachine machine, double minPulse = 544e-6, double maxPulse = 2400e-6, double range = 180, double speed = 600)
        {
            this.machine = machine;
            MinPulse = minPulse;
            MaxPulse = maxPulse;
            Range = range;
            Speed = speed;
            Reset();
        }

        public double MinPulse { get; set; }
        public double MaxPulse { get; set; }
        public double Range { get; set; }
        public double Speed { get; set; }

        /// <summary>Width of the last pulse in microseconds.</summary>
        public double PulseWidth { get; private set; }

        /// <summary>Time between the last two rising edges in milliseconds.</summary>
        public double Period { get; private set; }

        public int Pulses { get; private set; }

        public double TargetAngle { get; private set; }

        public double Angle
        {
            get
            {
                Move(PartTime.Now(machine));
                return angle;
            }
        }

        public void Reset()
        {
            highSince = -1;
            lastRise = -1;
            lastUpdate = 0;
            Pulses = 0;
            PulseWidth = 0;
            angle = TargetAngle = Range / 2;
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
                if(lastRise >= 0)
                {
                    Period = (now - lastRise) * 1e3;
                }
                lastRise = now;
                highSince = now;
                return;
            }
            if(highSince < 0)
            {
                return;
            }
            var width = now - highSince;
            highSince = -1;
            if(width < 400e-6 || width > 2600e-6)
            {
                return;
            }
            Move(now);
            PulseWidth = width * 1e6;
            Pulses++;
            var a = (width - MinPulse) / (MaxPulse - MinPulse) * Range;
            TargetAngle = Math.Max(0, Math.Min(Range, a));
        }

        private void Move(double now)
        {
            var dt = now - lastUpdate;
            lastUpdate = now;
            // a servo without pulses holds no position; it only moves while it is driven
            if(lastRise < 0 || now - lastRise > 0.1)
            {
                return;
            }
            var step = Speed * dt;
            var d = TargetAngle - angle;
            angle = Math.Abs(d) <= step ? TargetAngle : angle + Math.Sign(d) * step;
        }

        private readonly IMachine machine;
        private double highSince, lastRise, lastUpdate, angle;
    }
}
