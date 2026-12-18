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
    /// CR Powtech PT4115 step-down constant-current LED driver (30 V, 1.2 A; data sheet PT4115_DS Rev EN_2.9), as on
    /// the "PT4115 LED driver module" with its DIM pin wired to an MCU pin (GPIO input 0, push-pull, <c>sourceHigh</c>
    /// volts when high).
    /// <list type="bullet">
    /// <item>Nominal average current IOUT = 0.1 V / RS (RS ≥ 0.082 Ω; <c>rs</c>), valid with DIM floating (pulled up
    /// to the internal 5 V regulator by 200 kΩ) or above 2.5 V.</item>
    /// <item>DIM below 0.3 V: output off. DC dimming between 0.5 V and 2.5 V: IOUT = VDIM / 2.5 · 0.1 / RS (application
    /// notes); between 0.3 and 0.5 V the data sheet gives no figure (taken as the same line here).</item>
    /// <item>PWM dimming (100 Hz to more than 20 kHz; 4 % minimum duty at 20 kHz): IOUT = 0.1 · D / RS for a pulse
    /// level of 2.5-5 V, Vpulse · 0.1 · D / (2.5 · RS) for 0.5-2.5 V. The duty is measured over the last
    /// <c>window</c> seconds of the pin (default 20 ms; with no edge in the window the pin's level counts).</item>
    /// <item>Supply 6-30 V (<c>vin</c>): below 6 V the driver is taken as off (the UVLO threshold value is not given).
    /// Thermal shutdown at 160 °C (<see cref="DieTemperature"/>; release assumed below 140 °C).</item>
    /// </list>
    /// An unwired DIM (no MCU pin) floats high: full current. <see cref="Current"/> (A, average), <see cref="Brightness"/>
    /// (Current / nominal), <see cref="Duty"/>, <see cref="Frequency"/> (from the last rising edges).
    /// </summary>
    public class PT4115 : IGPIOReceiver
    {
        public PT4115(IMachine machine, double rs = 0.13, double vin = 12, double sourceHigh = 5.0, double window = 0.02)
        {
            this.machine = machine;
            Rs = rs;
            Vin = vin;
            SourceHigh = sourceHigh;
            Window = window;
            Reset();
        }

        public double Rs { get; set; }
        public double Vin { get; set; }
        public double SourceHigh { get; set; }
        public double Window { get; set; }
        public double DieTemperature
        {
            get => temperature;
            set
            {
                temperature = value;
                if(value >= 160)
                {
                    hot = true;
                }
                else if(value < 140)
                {
                    hot = false;
                }
            }
        }

        public double Nominal => 0.1 / Rs;

        /// <summary>Duty of the DIM pin: over the whole PWM periods (rising edge to rising edge) inside the last
        /// <c>window</c> s when there are at least two rising edges in it and the pin has toggled in the last period,
        /// otherwise the pin's level.</summary>
        public double Duty
        {
            get
            {
                var now = PartTime.Now(machine);
                Prune(now);
                var rises = new List<double>();
                foreach(var e in edges)
                {
                    if(e.Level)
                    {
                        rises.Add(e.Time);
                    }
                }
                var lastLevel = edges.Count > 0 ? edges[edges.Count - 1].Level : levelBefore;
                if(rises.Count < 2 || now - edges[edges.Count - 1].Time > 2 * (rises[rises.Count - 1] - rises[rises.Count - 2]))
                {
                    return lastLevel ? 1 : 0;
                }
                double from = rises[0], to = rises[rises.Count - 1], high = 0, t = from;
                var level = true;
                foreach(var e in edges)
                {
                    if(e.Time <= from || e.Time > to)
                    {
                        continue;
                    }
                    if(level)
                    {
                        high += e.Time - t;
                    }
                    t = e.Time;
                    level = e.Level;
                }
                return high / (to - from);
            }
        }

        public double Current
        {
            get
            {
                if(Vin < 6 || hot)
                {
                    return 0;
                }
                if(!wired)
                {
                    return Nominal;
                }
                var v = SourceHigh;
                var scale = v >= 2.5 ? 1 : v < 0.3 ? 0 : v / 2.5;
                return Nominal * Duty * scale;
            }
        }

        public double Brightness => Current / Nominal;

        public double Frequency => period > 0 ? 1 / period : 0;

        public void Reset()
        {
            edges.Clear();
            levelBefore = false;
            wired = false;
            lastRise = -1;
            period = 0;
            temperature = 25;
            hot = false;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0)
            {
                return;
            }
            var now = PartTime.Now(machine);
            if(!wired)
            {
                wired = true;
                levelBefore = false;
            }
            if(value && lastRise >= 0)
            {
                period = now - lastRise;
            }
            if(value)
            {
                lastRise = now;
            }
            edges.Add(new Edge { Time = now, Level = value });
            Prune(now);
        }

        private void Prune(double now)
        {
            while(edges.Count > 0 && edges[0].Time <= now - Window)
            {
                levelBefore = edges[0].Level;
                edges.RemoveAt(0);
            }
        }

        private struct Edge
        {
            public double Time;
            public bool Level;
        }

        private readonly IMachine machine;
        private readonly List<Edge> edges = new List<Edge>();
        private bool levelBefore, wired, hot;
        private double lastRise, period, temperature;
    }
}
