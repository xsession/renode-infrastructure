//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// STEP/DIR stepper driver with a bipolar motor (A4988, DRV8825, TMC2208/2209 in step mode): input 0 STEP,
    /// 1 DIR, 2 ENABLE (active low), 3 SLEEP (active low, high = awake; unconnected = awake). Each STEP rising
    /// edge while enabled and awake moves one microstep, forward with DIR high. A pulse shorter than
    /// <see cref="MinPulse"/> (A4988 1 µs, DRV8825 1.9 µs) counts as <see cref="MissedSteps"/>.
    /// <see cref="Position"/> is in microsteps, <see cref="Angle"/> in degrees for <see cref="StepsPerRevolution"/>
    /// full steps (200 for a 1.8° NEMA17) times <see cref="Microsteps"/>.
    /// </summary>
    public class StepDirDriver : IGPIOReceiver
    {
        public StepDirDriver(IMachine machine, int stepsPerRevolution = 200, int microsteps = 1, double minPulse = 1e-6)
        {
            this.machine = machine;
            StepsPerRevolution = stepsPerRevolution;
            Microsteps = microsteps;
            MinPulse = minPulse;
            Reset();
        }

        public int StepsPerRevolution { get; set; }
        public int Microsteps { get; set; }
        public double MinPulse { get; set; }

        public long Position { get; private set; }
        public long MissedSteps { get; private set; }
        public double Angle => Position * 360.0 / (StepsPerRevolution * Math.Max(1, Microsteps));

        /// <summary>Step rate over the last two steps (steps per second).</summary>
        public double StepRate { get; private set; }

        public bool Enabled => !enableHigh && sleepHigh;

        public void Reset()
        {
            Position = 0;
            MissedSteps = 0;
            dir = false;
            enableHigh = false;
            sleepHigh = true;
            stepHigh = false;
            lastStep = -1;
            StepRate = 0;
        }

        public void OnGPIO(int number, bool value)
        {
            switch(number)
            {
            case 0:
            {
                var now = PartTime.Now(machine);
                if(value && !stepHigh)
                {
                    riseTime = now;
                }
                else if(!value && stepHigh)
                {
                    if(!Enabled)
                    {
                        break;
                    }
                    if(now - riseTime < MinPulse)
                    {
                        MissedSteps++;
                    }
                    else
                    {
                        Position += dir ? 1 : -1;
                        if(lastStep >= 0 && riseTime > lastStep)
                        {
                            StepRate = 1 / (riseTime - lastStep);
                        }
                        lastStep = riseTime;
                    }
                }
                stepHigh = value;
                break;
            }
            case 1: dir = value; break;
            case 2: enableHigh = value; break;
            case 3: sleepHigh = value; break;
            default: break;
            }
        }

        private readonly IMachine machine;
        private bool dir, enableHigh, sleepHigh, stepHigh;
        private double riseTime, lastStep;
    }
}
