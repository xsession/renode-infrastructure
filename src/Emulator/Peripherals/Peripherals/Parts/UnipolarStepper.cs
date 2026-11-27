//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// 28BYJ-48 unipolar stepper motor on a ULN2003 driver board: inputs 0-3 are IN1-IN4 (the MCU pins'
    /// push-pull outputs; coils A, B, C, D). Each change of the energised coil pattern to a neighbouring
    /// half-step position moves the rotor one half step (two for a full-step jump); the Arduino Stepper
    /// library's 4-wire sequence 1010, 0110, 0101, 1001 (IN1..IN4) is full stepping. <see cref="Steps"/>
    /// counts half steps (positive: the IN1→IN2→IN3→IN4 direction); the output shaft turns 360° in
    /// <see cref="HalfStepsPerRevolution"/> (4076 with the 63.68:1 gearbox).
    /// </summary>
    public class UnipolarStepper : IGPIOReceiver
    {
        public UnipolarStepper(IMachine machine, double halfStepsPerRevolution = 4076)
        {
            HalfStepsPerRevolution = halfStepsPerRevolution;
            Reset();
        }

        public double HalfStepsPerRevolution { get; set; }

        public long Steps { get; private set; }

        public double Angle => Steps * 360.0 / HalfStepsPerRevolution;

        public int Coils => coils;

        public void Reset()
        {
            coils = 0;
            phase = -1;
            Steps = 0;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number > 3)
            {
                return;
            }
            coils = value ? coils | (1 << number) : coils & ~(1 << number);
            var p = Phase(coils);
            if(p < 0)
            {
                return;     // all off, opposite coils or a transient pattern while the pins change one by one
            }
            if(phase >= 0 && p != phase)
            {
                var d = (p - phase + 8) % 8;
                if(d <= 2)
                {
                    Steps += d;
                }
                else if(d >= 6)
                {
                    Steps -= 8 - d;
                }
            }
            phase = p;
        }

        // half-step position of a coil pattern (bit 0 = A ... bit 3 = D): A, AB, B, BC, C, CD, D, DA
        private static int Phase(int c)
        {
            switch(c)
            {
            case 0x1: return 0;
            case 0x3: return 1;
            case 0x2: return 2;
            case 0x6: return 3;
            case 0x4: return 4;
            case 0xC: return 5;
            case 0x8: return 6;
            case 0x9: return 7;
            default: return -1;
            }
        }

        private int coils, phase;
    }
}
