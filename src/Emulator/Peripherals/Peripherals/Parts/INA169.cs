//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// TI INA169 high-side current-shunt monitor on its breakout (Adafruit 1164: 0.1 Ohm shunt, 10 kOhm load resistor,
    /// 1 V per A, 5 A continuous; SparkFun SEN-12040 ships with other values, so both are constructor arguments).
    /// The output current is gm·VSENSE with gm = 1000 uA/V (data sheet SBOS181F, Electrical Characteristics), so
    /// OUT = I·Rs·RL / 1 kOhm into ADC channel <c>channel</c>. The output is a current source: it cannot go below 0 V
    /// (current flowing backwards reads 0) and swings up to the lower of (V+) - 0.9 V and VCM - 0.6 V (the data sheet's
    /// typical swing limits; <see cref="Supply"/> is V+, <see cref="CommonMode"/> the voltage at VIN+).
    /// Not modelled: offset, gain error, the 440 kHz bandwidth (with RL = 10 kOhm) and output filter capacitors.
    /// </summary>
    public class INA169 : IPeripheral
    {
        public INA169(IMachine machine, IAnalogInputs adc, int channel, double current = 0, double shunt = 0.1, double loadResistance = 10000,
                      double supply = 5.0, double commonMode = 5.0)
        {
            this.adc = adc;
            this.channel = channel;
            Shunt = shunt;
            LoadResistance = loadResistance;
            this.supply = supply;
            this.commonMode = commonMode;
            this.current = current;
            Reset();
        }

        /// <summary>Load current through the shunt, A (positive from VIN+ to VIN-).</summary>
        public double Current { get => current; set { current = value; Update(); } }

        public double Shunt { get; }

        public double LoadResistance { get; }

        /// <summary>V+ of the chip, V (2.7 to 60 V).</summary>
        public double Supply { get => supply; set { supply = value; Update(); } }

        /// <summary>The voltage at VIN+ (the supply of the measured load), V.</summary>
        public double CommonMode { get => commonMode; set { commonMode = value; Update(); } }

        public double Voltage { get; private set; }

        public void Reset()
        {
            Update();
        }

        private void Update()
        {
            var ideal = current * Shunt * LoadResistance / 1000.0;
            var top = Math.Min(supply - 0.9, commonMode - 0.6);
            Voltage = Math.Max(0, Math.Min(Math.Max(0, top), ideal));
            adc?.SetVoltage(channel, Voltage);
        }

        private readonly IAnalogInputs adc;
        private readonly int channel;
        private double current, supply, commonMode;
    }
}
