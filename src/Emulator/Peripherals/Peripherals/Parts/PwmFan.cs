//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// A 4-wire PWM-controlled fan (Intel "4-Wire Pulse Width Modulation (PWM) Controlled Fans" specification, rev. 1.2,
    /// July 2004). GPIO input 0 is the control pin (pin 4, blue); <see cref="Tach"/> is the sense pin (pin 3, green).
    /// <list type="bullet">
    /// <item>PWM (2.4): target 25 kHz (21-28 kHz). The duty cycle is measured over windows of at least 10 ms (the
    /// fraction of time the pin was high); with no edges in a window the duty is the pin's level. The fan pulls its own
    /// control input up, so an unwired pin is "no control signal" and the fan runs at maximum speed (3.3).
    /// <see cref="Frequency"/> shows the measured PWM frequency (the specification's range is not enforced).</item>
    /// <item>Speed (3.1-3.4): maximum speed (<c>maxRpm</c>) at 100 %; at and above the minimum duty
    /// (<c>minDuty</c>) the speed in percent of maximum equals the duty in percent (the specification asks it to match
    /// within ±10 %), not below the minimum speed (<c>minRpm</c>, at most 30 % of maximum). Below the minimum duty, by
    /// <c>type</c>: "A" stays at the minimum speed; "B" stays at the minimum speed and stops at 0 %; "C" keeps
    /// following the duty while it runs but stops below half the minimum duty and starts again only at the minimum
    /// duty (where it stops is the vendor's; half is chosen here).</item>
    /// <item>Speed changes as a first-order lag with time constant <c>timeConstant</c> (s); the specification gives
    /// no spin-up figure: 1 s is chosen. The optional start pulse (3.2) is not modelled.</item>
    /// <item>Tach (2.3): two pulses per revolution, open collector (<see cref="Tach"/> low = transistor on; high =
    /// released, as the board's pull-up makes it). Each pulse is low for half its period. A locked rotor
    /// (<see cref="Locked"/>) stops the fan and the tach.</item>
    /// </list>
    /// <see cref="Rpm"/>, <see cref="Duty"/>, <see cref="TargetRpm"/>, <see cref="TachPulses"/> (falling edges since reset).
    /// </summary>
    public class PwmFan : IGPIOReceiver
    {
        public PwmFan(IMachine machine, double maxRpm = 2000, double minRpm = 400, double minDuty = 0.2, string type = "B",
            double timeConstant = 1.0)
        {
            this.machine = machine;
            if(minRpm > 0.3 * maxRpm + 1e-9)
            {
                throw new ConstructionException("PwmFan: the specified minimum speed is at most 30 % of the maximum (3.2)");
            }
            Type = type.ToUpperInvariant();
            if(Type != "A" && Type != "B" && Type != "C")
            {
                throw new ConstructionException("PwmFan: type is A, B or C");
            }
            MaxRpm = maxRpm;
            MinRpm = minRpm;
            MinDuty = minDuty;
            TimeConstant = timeConstant;
            Tach = new GPIO();
            Reset();
        }

        public GPIO Tach { get; }

        public string Type { get; }
        public double MaxRpm { get; set; }
        public double MinRpm { get; set; }
        public double MinDuty { get; set; }
        public double TimeConstant { get; set; }

        public bool Locked
        {
            get => locked;
            set
            {
                Advance(PartTime.Now(machine));
                locked = value;
                if(locked)
                {
                    rpm = 0;
                }
                Schedule();
            }
        }

        public double Rpm
        {
            get
            {
                Advance(PartTime.Now(machine));
                return rpm;
            }
        }

        public double Duty
        {
            get
            {
                Measure(PartTime.Now(machine));
                return duty;
            }
        }

        public double Frequency
        {
            get
            {
                Measure(PartTime.Now(machine));
                return frequency;
            }
        }

        public double TargetRpm
        {
            get
            {
                Advance(PartTime.Now(machine));
                return Target();
            }
        }

        public long TachPulses { get; private set; }

        public void Reset()
        {
            level = true;                     // the fan's own pull-up: no control signal = full speed
            duty = 1;
            frequency = 0;
            highTime = 0;
            edges = 0;
            rises = 0;
            rpm = 0;
            phase = 0;
            running = false;
            locked = false;
            TachPulses = 0;
            var now = PartTime.Now(machine);
            last = windowStart = lastLevelChange = now;
            tachLow = false;
            Tach.Set(true);
            Schedule();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0 || value == level)
            {
                return;
            }
            var now = PartTime.Now(machine);
            Advance(now);
            Measure(now);
            if(level)
            {
                highTime += now - lastLevelChange;
            }
            lastLevelChange = now;
            level = value;
            edges++;
            if(value)
            {
                rises++;
            }
        }

        private void Measure(double now)
        {
            var span = now - windowStart;
            if(span < Window)
            {
                return;
            }
            var high = highTime + (level ? now - lastLevelChange : 0);
            duty = edges == 0 ? (level ? 1 : 0) : high / span;
            frequency = rises / span;
            windowStart = lastLevelChange = now;
            highTime = 0;
            edges = 0;
            rises = 0;
        }

        private double Target()
        {
            if(locked)
            {
                return 0;
            }
            var d = duty;
            if(d >= MinDuty)
            {
                running = true;
                return Math.Max(MinRpm, MaxRpm * d);
            }
            switch(Type)
            {
            case "A":
                running = true;
                return MinRpm;
            case "B":
                running = d > 0;
                return d > 0 ? MinRpm : 0;
            default:
                running = running && d >= MinDuty / 2;
                return running ? MaxRpm * d : 0;
            }
        }

        // speed and tach phase up to now; toggles the tach at every half pulse crossed
        private void Advance(double now)
        {
            Measure(now);
            var dt = now - last;
            if(dt <= 0)
            {
                return;
            }
            var target = Target();
            var a = Math.Exp(-dt / Math.Max(1e-6, TimeConstant));
            // revolutions turned: integral of the first-order speed (rpm / 60 per second)
            var turned = (target * dt + (rpm - target) * TimeConstant * (1 - a)) / 60;
            rpm = target + (rpm - target) * a;
            if(locked)
            {
                rpm = 0;
                turned = 0;
            }
            last = now;
            // 2 pulses per revolution: 4 level changes, one every quarter turn
            var before = Math.Floor(phase * 4);
            phase += Math.Max(0, turned);
            var after = Math.Floor(phase * 4);
            for(var q = before; q < after; q++)
            {
                tachLow = !tachLow;
                if(tachLow)
                {
                    TachPulses++;
                }
                Tach.Set(!tachLow);
            }
        }

        private void Tick()
        {
            Advance(PartTime.Now(machine));
            Schedule();
        }

        // the next update near the next quarter turn (0.1 ms .. 10 ms ahead)
        private void Schedule()
        {
            var g = ++generation;
            var speed = Math.Max(rpm, Target());
            var wait = MaxWait;
            if(speed > 1)
            {
                var toNext = (Math.Floor(phase * 4) + 1) / 4 - phase;
                wait = Math.Max(MinWait, Math.Min(MaxWait, toNext * 60 / speed));
            }
            PartTime.After(machine, wait, () =>
            {
                if(g == generation)
                {
                    Tick();
                }
            });
        }

        private const double Window = 0.01, MinWait = 1e-4, MaxWait = 0.01;

        private readonly IMachine machine;
        private bool level, running, locked, tachLow;
        private double duty, frequency, highTime, rpm, phase, last, windowStart, lastLevelChange;
        private long edges, rises;
        private int generation;
    }
}
