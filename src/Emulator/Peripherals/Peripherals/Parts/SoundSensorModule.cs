//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// KY-038 (and KY-037) sound sensor module: an electret capsule with its bias resistor, AO (ADC channel
    /// <c>channel</c>) the capsule's voltage, and an LM393 comparator against a trimmer giving DO (<see cref="DigitalOut"/>),
    /// high while the sound is above the threshold (Joy-IT sensor kit page; there the analog output is called inverted:
    /// a louder sound gives a lower voltage). With no amplifier the module's AO is the bias plus the capsule's small AC
    /// signal: AO = <see cref="Bias"/> - A·sin(2·pi·f·t), A = <see cref="Amplitude"/> volts peak at
    /// <see cref="Frequency"/> Hz (a tone), updated <see cref="StepsPerCycle"/> times a cycle; DO is high while AO is
    /// below <see cref="Threshold"/>, so it pulses at the tone's frequency once A exceeds Bias - Threshold.
    /// <see cref="Burst"/> plays the tone for a time (a clap). Not stated in the sources read, and so chosen here: the bias
    /// (VCC/2), the trimmer (bias - 0.05 V), a linear capsule; sound pressure in dB SPL is not converted (no capsule
    /// sensitivity is given for these boards): set the amplitude at AO instead.
    /// </summary>
    public class SoundSensorModule : IPeripheral
    {
        public SoundSensorModule(IMachine machine, IAnalogInputs adc, int channel, double vcc = 5.0, double amplitude = 0, double frequency = 1000,
                                 double threshold = double.NaN)
        {
            this.machine = machine;
            this.adc = adc;
            this.channel = channel;
            Vcc = vcc;
            Bias = vcc / 2;
            threshold_ = double.IsNaN(threshold) ? Bias - 0.05 : threshold;
            amplitude_ = amplitude;
            frequency_ = frequency;
            DigitalOut = new GPIO();
            Reset();
        }

        public GPIO DigitalOut { get; }

        public double Vcc { get; }

        public double Bias { get; set; }

        /// <summary>Peak amplitude of the tone at AO, V (0: quiet).</summary>
        public double Amplitude { get => amplitude_; set { amplitude_ = value; Restart(); } }

        public double Frequency { get => frequency_; set { frequency_ = value; Restart(); } }

        public double Threshold { get => threshold_; set { threshold_ = value; Restart(); } }

        public int StepsPerCycle { get; set; } = 20;

        public double Voltage { get; private set; }

        /// <summary>DO's rising edges so far (each a detected peak).</summary>
        public int Pulses { get; private set; }

        public void Reset()
        {
            Pulses = 0;
            Restart();
        }

        /// <summary>The tone at <paramref name="amplitude"/> V for <paramref name="seconds"/>, then quiet.</summary>
        public void Burst(double amplitude, double seconds)
        {
            Amplitude = amplitude;
            var g = generation;
            PartTime.After(machine, seconds, () =>
            {
                if(g == generation)
                {
                    Amplitude = 0;
                }
            });
        }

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
                var t = PartTime.Now(machine) - start;
                Output(Bias - amplitude_ * Math.Sin(2 * Math.PI * frequency_ * t));
                if(amplitude_ > 0 && frequency_ > 0)
                {
                    PartTime.After(machine, 1.0 / (frequency_ * Math.Max(4, StepsPerCycle)), tick);
                }
            };
            tick();
        }

        private void Output(double v)
        {
            Voltage = Math.Max(0, Math.Min(Vcc, v));
            adc?.SetVoltage(channel, Voltage);
            var high = Voltage < threshold_;
            if(high && !doHigh)
            {
                Pulses++;
            }
            doHigh = high;
            DigitalOut.Set(high);
        }

        private readonly IMachine machine;
        private readonly IAnalogInputs adc;
        private readonly int channel;
        private double amplitude_, frequency_, threshold_;
        private bool doHigh;
        private int generation;
    }
}
