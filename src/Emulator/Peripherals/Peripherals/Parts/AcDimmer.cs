//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// AC phase-control dimmer module (RobotDyn-style "AC Light Dimmer Module": an opto-isolated zero-cross detector
    /// output Z-C and an opto-triac driving a TRIAC from the gate input PWM/PSM) with a resistive load on
    /// <c>frequency</c> Hz mains. This is a behavioural model from TRIAC phase-control physics; the module's own timing
    /// is not published, so the zero-cross pulse is an argument:
    /// <list type="bullet">
    /// <item><see cref="ZeroCross"/> (GPIO output) goes high for <c>zcPulse</c> (default 200 µs, assumed) at every zero
    /// crossing of the mains voltage (2 per period), the first one <c>phase</c> s after start.</item>
    /// <item>Gate (GPIO input 0, MCU pin, high = LED of the opto-triac on): the TRIAC fires the first time the gate is
    /// high in a half cycle (a gate held high fires it at the crossing) and conducts to the end of that half cycle
    /// (it turns off when the current passes zero); a gate pulse in a half cycle after it fired changes nothing.</item>
    /// <item>For a resistive load, a half cycle fired at angle α (0..π) delivers P/Pmax = 1 - α/π + sin(2α)/(2π) of the
    /// full-wave power; the RMS voltage is the square root of that.</item>
    /// </list>
    /// <see cref="Power"/> (mean over the last <c>average</c> complete half cycles, 0..1), <see cref="RmsFraction"/>,
    /// <see cref="LastFiringDelay"/> (s after the crossing, -1 = not fired), <see cref="FiredHalfCycles"/>,
    /// <see cref="HalfCycles"/>, <see cref="Conducting"/> (now).
    /// </summary>
    public class AcDimmer : IGPIOReceiver
    {
        public AcDimmer(IMachine machine, double frequency = 50, double zcPulse = 200e-6, double phase = 0.001, int average = 10)
        {
            this.machine = machine;
            Frequency = frequency;
            ZcPulse = zcPulse;
            this.phase = phase;
            Average = average;
            ZeroCross = new GPIO();
            Reset();
        }

        public GPIO ZeroCross { get; }
        public double Frequency { get; }
        public double ZcPulse { get; }
        public int Average { get; }
        public int HalfCycles { get; private set; }
        public int FiredHalfCycles { get; private set; }
        public double LastFiringDelay { get; private set; }
        public bool Conducting => firedAt >= 0;

        public double Power
        {
            get
            {
                if(recent.Count == 0)
                {
                    return 0;
                }
                var s = 0.0;
                foreach(var p in recent)
                {
                    s += p;
                }
                return s / recent.Count;
            }
        }

        public double RmsFraction => Math.Sqrt(Power);

        public void Reset()
        {
            recent.Clear();
            HalfCycles = FiredHalfCycles = 0;
            LastFiringDelay = -1;
            firedAt = -1;
            gate = false;
            generation++;
            ZeroCross.Set(false);
            var g = generation;
            PartTime.After(machine, phase, () => Crossing(g));
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0)
            {
                return;
            }
            gate = value;
            if(value && firedAt < 0 && halfStart >= 0)
            {
                firedAt = PartTime.Now(machine);
            }
        }

        private void Crossing(int g)
        {
            if(g != generation)
            {
                return;
            }
            var now = PartTime.Now(machine);
            var half = 0.5 / Frequency;
            if(halfStart >= 0)
            {
                // close the half cycle that ends now
                HalfCycles++;
                double p = 0;
                if(firedAt >= 0)
                {
                    FiredHalfCycles++;
                    var delay = Math.Max(0, firedAt - halfStart);
                    LastFiringDelay = delay;
                    var alpha = Math.PI * Math.Min(1, delay / half);
                    p = 1 - alpha / Math.PI + Math.Sin(2 * alpha) / (2 * Math.PI);
                }
                else
                {
                    LastFiringDelay = -1;
                }
                recent.Add(p);
                while(recent.Count > Average)
                {
                    recent.RemoveAt(0);
                }
            }
            halfStart = now;
            firedAt = gate ? now : -1;
            ZeroCross.Set(true);
            PartTime.After(machine, ZcPulse, () =>
            {
                if(g == generation)
                {
                    ZeroCross.Set(false);
                }
            });
            PartTime.After(machine, half, () => Crossing(g));
        }

        private readonly IMachine machine;
        private readonly double phase;
        private readonly List<double> recent = new List<double>();
        private double halfStart = -1, firedAt = -1;
        private bool gate;
        private int generation;
    }
}
