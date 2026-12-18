//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Lapis (ROHM) ML8511 UV sensor with a voltage output, as on the SparkFun SEN-12705 / GY-8511 breakouts (3.3 V),
    /// output to ADC channel <c>channel</c>. Data sheet (FEDL8511A): about 1.0 V in the dark ("shading", 0.95 to 1.05 V)
    /// and 2.2 V at 10 mW/cm2 at the 365 nm peak (2.08 to 2.32 V); the model is the straight line through those typical
    /// points, OUT = 1.0 V + 0.12 V·cm2/mW·<see cref="Intensity"/>, held below VDD. SparkFun's example maps 0.99..2.8 V
    /// to 0..15 mW/cm2 (a slightly different line; a sketch using it reads 9.3 at 10 mW/cm2).
    /// GPIO input 0 is EN (high: active, low: standby); while EN is not driven the part is active (the breakouts' EN
    /// is usually tied to 3.3 V). Not stated in the data sheet, and so chosen here: the output in standby (0 V), the
    /// wake-up time (none).
    /// </summary>
    public class ML8511 : IGPIOReceiver
    {
        public ML8511(IMachine machine, IAnalogInputs adc, int channel, double intensity = 0, double vdd = 3.3)
        {
            this.adc = adc;
            this.channel = channel;
            this.intensity = intensity;
            Vdd = vdd;
            Reset();
        }

        /// <summary>UV irradiance at 365 nm, mW/cm2.</summary>
        public double Intensity { get => intensity; set { intensity = value; Update(); } }

        public double Vdd { get; }

        public bool Enabled { get; private set; } = true;

        public double Voltage { get; private set; }

        public void Reset()
        {
            Enabled = true;
            Update();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                Enabled = value;
                Update();
            }
        }

        private void Update()
        {
            Voltage = Enabled ? Math.Min(Vdd, 1.0 + 0.12 * Math.Max(0, intensity)) : 0;
            adc?.SetVoltage(channel, Voltage);
        }

        private readonly IAnalogInputs adc;
        private readonly int channel;
        private double intensity;
    }
}
