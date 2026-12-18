//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Honeywell SS49E linear Hall-effect sensor (also the KY-035 / "49E" analog Hall modules), output to ADC channel
    /// <c>channel</c>. Honeywell's SS49E table: null (0 G) 2.50 V typical at 5 V, sensitivity 1.4 mV/G typical
    /// (1.0 to 1.75), span 0.95 V to VS - 0.95 V typical, range +-1000 G typical (+-650 minimum). OUT =
    /// VS/2 + 1.4 mV/G·(VS/5 V)·B with B in gauss (positive for a south pole at the branded face), held within the span.
    /// Older SS49E data-sheet revisions give 1.8 mV/G (V2.00) or 2.5 mV/G (V3.10): <see cref="Sensitivity"/> sets another value.
    /// Not stated in the sources read, and so assumed: the null and the sensitivity scale with VS (ratiometric);
    /// the sign convention. Not modelled: null offset spread, temperature drift, noise.
    /// </summary>
    public class SS49E : IPeripheral
    {
        public SS49E(IMachine machine, IAnalogInputs adc, int channel, double fluxDensity = 0, double vcc = 5.0, double sensitivity = 1.4)
        {
            this.adc = adc;
            this.channel = channel;
            this.flux = fluxDensity;
            Vcc = vcc;
            this.sensitivity = sensitivity;
            Reset();
        }

        /// <summary>Magnetic flux density at the sensor, gauss.</summary>
        public double FluxDensity { get => flux; set { flux = value; Update(); } }

        /// <summary>mV per gauss at 5 V.</summary>
        public double Sensitivity { get => sensitivity; set { sensitivity = value; Update(); } }

        public double Vcc { get; }

        public double Voltage { get; private set; }

        public void Reset()
        {
            Update();
        }

        private void Update()
        {
            var v = Vcc / 2 + sensitivity / 1000 * (Vcc / 5) * flux;
            Voltage = Math.Max(0.95, Math.Min(Vcc - 0.95, v));
            adc?.SetVoltage(channel, Voltage);
        }

        private readonly IAnalogInputs adc;
        private readonly int channel;
        private double flux, sensitivity;
    }
}
