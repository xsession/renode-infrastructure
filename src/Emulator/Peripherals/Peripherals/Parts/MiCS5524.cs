//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// SGX (Amphenol) MiCS-5524 metal-oxide gas sensor on its breakout (Adafruit 3199 and copies): the sensing resistance
    /// Rs in series with a load resistor RL from VCC, AO = VCC·RL/(RL + Rs) to ADC channel <c>channel</c>, so the voltage
    /// rises with reducing gas (Adafruit's guide). Rs = R0·ratio; in clean air ratio = 1 (data sheet: R0 is Rs in synthetic
    /// air, 100 to 1500 kOhm). <see cref="CO"/> sets carbon monoxide by ESPHome's fit to the data sheet's indicative curve,
    /// ppm = 1.0·ratio^-1.2; other gases (the data sheet's curves for H2, ethanol, NH3, CH4 are images with no fit in a
    /// source read) can be given as a ratio with <see cref="Ratio"/>. GPIO input 0 is EN: high turns the heater off
    /// (Adafruit: "pull it high to 5V to turn off"; ESPHome: active low); with the heater off the layer is cold and AO
    /// reads 0 V (assumed). Not stated by the sources read, and so chosen here: RL 10 kOhm (ESPHome's default), R0
    /// 250 kOhm, the heater's warm-up (none: Adafruit says to wait a second).
    /// </summary>
    public class MiCS5524 : IGPIOReceiver
    {
        public MiCS5524(IMachine machine, IAnalogInputs adc, int channel, double co = 0, double vcc = 5.0, double loadResistance = 10000,
                        double r0 = 250000)
        {
            this.adc = adc;
            this.channel = channel;
            Vcc = vcc;
            LoadResistance = loadResistance;
            R0 = r0;
            this.co = co;
            Reset();
        }

        /// <summary>Carbon monoxide, ppm (sets <see cref="Ratio"/>).</summary>
        public double CO { get => co; set { co = value; ratio = double.NaN; Update(); } }

        /// <summary>Rs/R0; setting it directly stands for any gas mix.</summary>
        public double Ratio
        {
            get => double.IsNaN(ratio) ? RatioFor(co) : ratio;
            set { ratio = Math.Max(1e-4, value); Update(); }
        }

        public double Vcc { get; }

        public double LoadResistance { get; }

        public double R0 { get; }

        public bool HeaterOn { get; private set; } = true;

        public double Voltage { get; private set; }

        public void Reset()
        {
            HeaterOn = true;
            Update();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                HeaterOn = !value;
                Update();
            }
        }

        private static double RatioFor(double ppm) => ppm <= 1 ? 1 : Math.Pow(ppm / 1.0, 1 / -1.2);

        private void Update()
        {
            var rs = R0 * Ratio;
            Voltage = HeaterOn ? Vcc * LoadResistance / (LoadResistance + rs) : 0;
            adc?.SetVoltage(channel, Voltage);
        }

        private readonly IAnalogInputs adc;
        private readonly int channel;
        private double co, ratio = double.NaN;
    }
}
