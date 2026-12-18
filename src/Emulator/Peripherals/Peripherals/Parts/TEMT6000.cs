//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Vishay TEMT6000 ambient light phototransistor on its breakout (SparkFun and copies): collector to VCC, the emitter
    /// through a 10 kOhm resistor (<c>loadResistance</c>) to GND, SIG at the emitter to ADC channel <c>channel</c>, so SIG
    /// rises with the light.
    /// Data sheet: light current 50 uA typ at 100 lx (illuminant A, VCE 5 V), 10 uA typ (3.5-16) at 20 lx, dark current
    /// 3 nA typ (50 nA max). The model's current is <see cref="Sensitivity"/> (0.5 uA/lx, the 100 lx point) times
    /// <see cref="Illuminance"/> plus the dark current, and SIG = current · load, at most VCC - 0.2 V (the transistor
    /// saturates).
    /// Not in the data sheet, so chosen here: linearity between and beyond the two points (the 20 lx point's typical 10 uA
    /// lies on the same line), the saturation voltage (0.2 V), the spectrum (illuminant A only), no temperature drift.
    /// The breakout's resistor value is the 10 kOhm ESPHome's TEMT6000 recipe uses.
    /// </summary>
    public class TEMT6000 : IPeripheral
    {
        public TEMT6000(IMachine machine, IAnalogInputs adc, int channel, double illuminance = 100, double vcc = 5.0,
                        double loadResistance = 10000)
        {
            this.adc = adc;
            this.channel = channel;
            Vcc = vcc;
            LoadResistance = loadResistance;
            this.lux = illuminance;
            Update();
        }

        public double Vcc { get; set; }

        public double LoadResistance { get; }

        /// <summary>A per lux.</summary>
        public double Sensitivity { get; set; } = 0.5e-6;

        public double DarkCurrent { get; set; } = 3e-9;

        /// <summary>Illuminance, lux.</summary>
        public double Illuminance
        {
            get => lux;
            set
            {
                lux = Math.Max(0, value);
                Update();
            }
        }

        public double Current { get; private set; }

        public double Voltage { get; private set; }

        public void Reset()
        {
            Update();
        }

        private void Update()
        {
            Current = Sensitivity * lux + DarkCurrent;
            Voltage = Math.Min(Current * LoadResistance, Vcc - 0.2);
            adc?.SetVoltage(channel, Voltage);
        }

        private readonly IAnalogInputs adc;
        private readonly int channel;
        private double lux;
    }
}
