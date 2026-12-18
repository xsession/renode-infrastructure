//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// DFRobot Gravity analog TDS sensor / meter (SEN0244), output to ADC channel <c>channel</c>. DFRobot's wiki: 3.3 to
    /// 5.5 V supply, output 0 to 2.3 V, 0 to 1000 ppm, +-10 % F.S. at 25 C. The only transfer function published is the
    /// one in DFRobot's sample code (TDS = (133.42·V^3 - 255.86·V^2 + 857.39·V)·0.5 with V the voltage divided by the
    /// temperature coefficient 1 + 0.02·(T - 25)); the model solves it for the voltage: given <see cref="Tds"/> (ppm) and
    /// the water <see cref="Temperature"/> (C), OUT = V·(1 + 0.02·(T - 25)), held within 0..2.3 V. So a sketch using
    /// DFRobot's formula reads back the TDS set (to its ADC resolution); a real probe deviates by the stated accuracy.
    /// Not modelled: the board's AC excitation, probe cell constant and polarisation, response time.
    /// </summary>
    public class SEN0244 : IPeripheral
    {
        public SEN0244(IMachine machine, IAnalogInputs adc, int channel, double tds = 0, double temperature = 25)
        {
            this.adc = adc;
            this.channel = channel;
            this.tds = tds;
            this.temperature = temperature;
            Reset();
        }

        /// <summary>Total dissolved solids, ppm.</summary>
        public double Tds { get => tds; set { tds = value; Update(); } }

        public double Temperature { get => temperature; set { temperature = value; Update(); } }

        public double Voltage { get; private set; }

        public void Reset()
        {
            Update();
        }

        /// <summary>DFRobot's sample-code conversion at 25 C, ppm from V.</summary>
        public static double TdsOf(double v) => (133.42 * v * v * v - 255.86 * v * v + 857.39 * v) * 0.5;

        private void Update()
        {
            double lo = 0, hi = 2.3;
            var target = Math.Max(0, tds);
            for(var i = 0; i < 60; i++)                                  // TdsOf rises monotonically on 0..2.3 V
            {
                var mid = (lo + hi) / 2;
                if(TdsOf(mid) < target)
                {
                    lo = mid;
                }
                else
                {
                    hi = mid;
                }
            }
            var v = (lo + hi) / 2 * (1 + 0.02 * (temperature - 25));
            Voltage = Math.Max(0, Math.Min(2.3, v));
            adc?.SetVoltage(channel, Voltage);
        }

        private readonly IAnalogInputs adc;
        private readonly int channel;
        private double tds, temperature;
    }
}
