//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Common part of the Allegro ratiometric Hall-effect current sensors with an analog output (<see cref="ACS758"/>,
    /// <see cref="ACS723"/>): VIOUT = VIOUT(Q) + Sens·IP, both scaled by VCC/5 V (the parts are trimmed at 5 V and
    /// ratiometric), written to ADC channel <c>channel</c>. Bidirectional variants ("..B") rest at VCC/2, unidirectional
    /// ones ("..U") at a fraction of VCC given by each part. The current is <see cref="Current"/> (DC) plus an AC part of
    /// <see cref="AcCurrent"/> A rms at <see cref="Frequency"/> Hz; with an AC part the output is updated
    /// <see cref="StepsPerCycle"/> times a cycle (as <see cref="SCT013"/> does). The output stays between the part's
    /// saturation limits.
    /// Not modelled: offset and sensitivity errors, noise, the bandwidth, the response time and magnetic hysteresis.
    /// </summary>
    public abstract class AllegroCurrentSensor : IPeripheral
    {
        protected AllegroCurrentSensor(IMachine machine, IAnalogInputs adc, int channel, double current, double vcc)
        {
            this.machine = machine;
            this.adc = adc;
            this.channel = channel;
            this.current = current;
            this.vcc = vcc;
        }

        /// <summary>DC primary current, A.</summary>
        public double Current { get => current; set { current = value; Restart(); } }

        /// <summary>AC primary current, A rms (0: none).</summary>
        public double AcCurrent { get => acCurrent; set { acCurrent = value; Restart(); } }

        public double Frequency { get => frequency; set { frequency = value; Restart(); } }

        public int StepsPerCycle { get; set; } = 100;

        public double Vcc { get => vcc; set { vcc = value; Restart(); } }

        /// <summary>The variant's sensitivity at VCC = 5 V, V per A.</summary>
        public abstract double Sensitivity { get; }

        /// <summary>The variant measures one direction only.</summary>
        public abstract bool Unidirectional { get; }

        /// <summary>The variant's IPR (full scale), A.</summary>
        public abstract double Range { get; }

        public double Voltage { get; private set; }

        public void Reset()
        {
            Restart();
        }

        /// <summary>Zero-current output as a fraction of VCC for a unidirectional variant.</summary>
        protected abstract double UnidirectionalZero { get; }

        /// <summary>Lowest and highest output at <paramref name="supply"/>.</summary>
        protected abstract (double, double) Saturation(double supply);

        private void Restart()
        {
            var g = ++generation;
            var start = PartTime.Now(machine);
            Action tick = null;
            tick = () =>
            {
                if(g != generation)
                {
                    return;
                }
                var i = current;
                if(acCurrent != 0 && frequency > 0)
                {
                    i += acCurrent * Math.Sqrt(2) * Math.Sin(2 * Math.PI * frequency * (PartTime.Now(machine) - start));
                }
                Output(i);
                if(acCurrent != 0 && frequency > 0)
                {
                    PartTime.After(machine, 1.0 / (frequency * Math.Max(4, StepsPerCycle)), tick);
                }
            };
            tick();
        }

        private void Output(double i)
        {
            var ratio = vcc / 5.0;
            var zero = Unidirectional ? UnidirectionalZero * vcc : vcc / 2;
            var v = zero + Sensitivity * ratio * i;
            var (lo, hi) = Saturation(vcc);
            Voltage = Math.Max(lo, Math.Min(hi, v));
            adc?.SetVoltage(channel, Voltage);
        }

        private readonly IMachine machine;
        private readonly IAnalogInputs adc;
        private readonly int channel;
        private double current, acCurrent, frequency, vcc;
        private int generation;
    }
}
