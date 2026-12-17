//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// FC-28 / YL-69 (HL-69) resistive soil moisture probe on its LM393 comparator board (YL-38 and copies): the probe's
    /// resistance between AO and GND under a fixed resistor to VCC, so AO falls as the soil gets wetter; an LM393 compares AO
    /// (pin 3) with the trimmer's voltage (pin 2) and DO, its open-collector output with the board's pull-up, is high while AO is
    /// above the trimmer (drier than the threshold) and low (the DO LED on) when wetter. AO goes to ADC channel
    /// <c>channel</c>, <see cref="DigitalOut"/> to a pin.
    /// <para>Set <see cref="Moisture"/> (0 = dry soil, 100 = saturated) or the probe's resistance directly
    /// (<see cref="ProbeResistance"/>, ohms; a probe in air is open: AO = VCC). <see cref="Threshold"/> is the trimmer's voltage.</para>
    /// These modules have no data sheet. From the tutorials and shops: supply 3.3-5 V, LM393 with a 10 kΩ trimmer, AO lower when
    /// wetter, DO low when wetter than the threshold; at 5 V a 10-bit ADC reads about 850 in dry soil and 400 in saturated
    /// soil. Chosen here, as no source gives them: the fixed resistor (<c>seriesResistance</c>, 10 kΩ), the probe's resistance
    /// from the two readings above (49 kΩ dry, 6.4 kΩ saturated) and logarithmic between them, the trimmer at VCC/2.
    /// Not modelled: the comparator's chatter near the threshold (the board has no hysteresis), the probe's corrosion and
    /// polarisation, the dependence on the soil's salts and temperature.
    /// </summary>
    public class ResistiveSoilModule : IPeripheral
    {
        public ResistiveSoilModule(IMachine machine, IAnalogInputs adc, int channel, double vcc = 5.0, double moisture = 0,
                                   double threshold = double.NaN, double seriesResistance = 10000)
        {
            this.adc = adc;
            this.channel = channel;
            Vcc = vcc;
            SeriesResistance = seriesResistance;
            DigitalOut = new GPIO();
            threshold_ = double.IsNaN(threshold) ? vcc / 2 : threshold;
            Moisture = moisture;
        }

        public GPIO DigitalOut { get; }

        public double Vcc { get; set; }

        public double SeriesResistance { get; }

        /// <summary>Soil moisture, 0 (dry soil) to 100 (saturated); setting it sets <see cref="ProbeResistance"/>.</summary>
        public double Moisture
        {
            get => moisture;
            set
            {
                moisture = Math.Max(0, Math.Min(100, value));
                probe = DryResistance * Math.Pow(WetResistance / DryResistance, moisture / 100);
                Update();
            }
        }

        /// <summary>The probe's resistance, ohms (a very large value: the probe is in air).</summary>
        public double ProbeResistance
        {
            get => probe;
            set
            {
                probe = Math.Max(0, value);
                moisture = double.NaN;
                Update();
            }
        }

        /// <summary>The trimmer's voltage at the comparator, V.</summary>
        public double Threshold
        {
            get => threshold_;
            set
            {
                threshold_ = value;
                Update();
            }
        }

        public double AnalogVoltage { get; private set; }

        /// <summary>DO is high (drier than the threshold).</summary>
        public bool Dry { get; private set; }

        public void Reset()
        {
            Update();
        }

        private void Update()
        {
            AnalogVoltage = double.IsPositiveInfinity(probe) ? Vcc : Vcc * probe / (probe + SeriesResistance);
            adc?.SetVoltage(channel, AnalogVoltage);
            Dry = AnalogVoltage > threshold_;
            DigitalOut.Set(Dry);
        }

        private readonly IAnalogInputs adc;
        private readonly int channel;
        private double moisture, probe, threshold_;

        private const double DryResistance = 48800, WetResistance = 6400;
    }
}
