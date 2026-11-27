//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// <summary>
    /// A square-wave source for testing timer input capture, pulse counters and comparators: output 0
    /// (<see cref="Output"/>) toggles at <see cref="Frequency"/> Hz with <see cref="DutyCycle"/> (0-1) while
    /// <see cref="Running"/>; <see cref="Pulses"/> limits the number of periods (0: endless). Wire it in a .repl as
    /// <c>gen: Miscellaneous.SignalGenerator @ gpioPortA 0</c> / <c>    -> gpioPortA@0</c> and start it with
    /// <c>gen Frequency 1000</c> and <c>gen Running true</c>; <see cref="Voltage"/> is the analog level while high
    /// (for models that read it).
    /// </summary>
    public class SignalGenerator : IPeripheral, IGPIOSender, INumberedGPIOOutput
    {
        public SignalGenerator(IMachine machine, double frequency = 1000, double dutyCycle = 0.5, bool running = false)
        {
            this.machine = machine;
            Output = new GPIO();
            Connections = new Dictionary<int, IGPIO> { { 0, Output } };
            Frequency = frequency;
            DutyCycle = dutyCycle;
            initiallyRunning = running;
            Reset();
        }

        public void Reset()
        {
            token++;
            Output.Unset();
            Edges = 0;
            running = false;
            if(initiallyRunning)
            {
                Running = true;
            }
        }

        public bool Running
        {
            get => running;
            set
            {
                if(value == running)
                {
                    return;
                }
                running = value;
                token++;
                if(running)
                {
                    left = Pulses;
                    High(token);
                }
                else
                {
                    Output.Unset();
                }
            }
        }

        public double Frequency { get; set; }

        public double DutyCycle { get; set; }

        public int Pulses { get; set; }

        public double Voltage { get; set; } = 3.3;

        public int Edges { get; private set; }

        public bool Level => Output.IsSet;

        public GPIO Output { get; }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        private void High(int t)
        {
            if(t != token)
            {
                return;
            }
            Output.Set();
            Edges++;
            var period = 1.0 / Math.Max(1e-6, Frequency);
            var high = period * Math.Min(1, Math.Max(0, DutyCycle));
            machine.ScheduleAction(TimeInterval.FromSeconds(high), _ => Low(t, period - high));
        }

        private void Low(int t, double rest)
        {
            if(t != token)
            {
                return;
            }
            Output.Unset();
            Edges++;
            if(Pulses > 0 && --left <= 0)
            {
                running = false;
                return;
            }
            machine.ScheduleAction(TimeInterval.FromSeconds(rest), _ => High(t));
        }

        private readonly IMachine machine;
        private readonly bool initiallyRunning;
        private bool running;
        private int left;
        private int token;
    }
}
