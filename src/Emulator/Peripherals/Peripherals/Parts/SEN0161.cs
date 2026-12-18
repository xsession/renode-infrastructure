//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// DFRobot analog pH meter (SEN0161: pH electrode + signal board, 5 V), output to ADC channel <c>channel</c>.
    /// The electrode gives the Nernst voltage E = -59.16 mV·(T + 273.15)/298.15 per pH unit away from pH 7 (0 V at pH 7);
    /// the board turns it into OUT = 2.0 V - G·E. DFRobot's wiki fixes both numbers: its sample code reads
    /// pH = 3.5·OUT + Offset (Offset 0), and its calibration has pH 7.00 (or the BNC input shorted) read 7.00, then the gain
    /// trimmer turned until pH 4.00 reads 4.00 - so OUT is 2.0 V at pH 7 and 1/3.5 V per pH at 25 C, G = 4.83.
    /// <see cref="Offset"/> (V at OUT) and <see cref="Gain"/> stand for the board's trimmer and an uncalibrated probe.
    /// Not modelled: probe ageing, response time (wiki: up to a minute), the measuring range limit (0-14).
    /// </summary>
    public class SEN0161 : IPeripheral
    {
        public SEN0161(IMachine machine, IAnalogInputs adc, int channel, double ph = 7, double temperature = 25, double vcc = 5.0)
        {
            this.adc = adc;
            this.channel = channel;
            this.ph = ph;
            this.temperature = temperature;
            Vcc = vcc;
            gain = 1 / 3.5 / 0.05916;
            Reset();
        }

        public double Ph { get => ph; set { ph = value; Update(); } }

        /// <summary>Solution temperature, C (the electrode slope).</summary>
        public double Temperature { get => temperature; set { temperature = value; Update(); } }

        /// <summary>Board gain from electrode volts to OUT volts.</summary>
        public double Gain { get => gain; set { gain = value; Update(); } }

        /// <summary>OUT at pH 7 (0 V electrode), V.</summary>
        public double Offset { get => offset; set { offset = value; Update(); } }

        public double Vcc { get; }

        /// <summary>The electrode's voltage, V.</summary>
        public double ElectrodeVoltage { get; private set; }

        public double Voltage { get; private set; }

        public void Reset()
        {
            Update();
        }

        private void Update()
        {
            ElectrodeVoltage = -0.05916 * (temperature + 273.15) / 298.15 * (ph - 7);
            Voltage = Math.Max(0, Math.Min(Vcc, offset - gain * ElectrodeVoltage));
            adc?.SetVoltage(channel, Voltage);
        }

        private readonly IAnalogInputs adc;
        private readonly int channel;
        private double ph, temperature, gain, offset = 2.0;
    }
}
