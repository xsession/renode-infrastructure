//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// 10 kOhm NTC thermistor module (KY-013 and the like): the NTC and a fixed resistor (<c>fixedResistance</c>, 10 kOhm)
    /// in a divider between VCC and GND, the junction (S) to ADC channel <c>channel</c>.
    /// The NTC follows the B-parameter equation R = R25·exp(B·(1/T - 1/298.15 K)) with R25 = 10 kOhm and B = 3950 K (the
    /// MF52-type B3950 part these modules carry; arduinomodules.info and Joy-IT both use B 3950).
    /// <c>wiring</c>: "ntc-high" (default: NTC between VCC and S, fixed resistor to GND, S rises with temperature; the
    /// wiring arduinomodules.info's KY-013 page computes with, R_ntc = R1·(1023/code - 1)) or "ntc-low" (NTC to GND, S
    /// falls with temperature; Joy-IT's sensor-kit page). The sources disagree about which the KY-013 is and note that
    /// readings come out inverted on some modules: both are offered.
    /// Not modelled: self-heating, the tolerance of R25 and B, the thermal time constant (the voltage follows
    /// <see cref="Temperature"/> at once).
    /// </summary>
    public class NtcThermistorModule : IPeripheral
    {
        public NtcThermistorModule(IMachine machine, IAnalogInputs adc, int channel, double temperature = 25, string wiring = "ntc-high",
                                   double vcc = 5.0, double fixedResistance = 10000, double r25 = 10000, double beta = 3950)
        {
            this.adc = adc;
            this.channel = channel;
            if(wiring != "ntc-high" && wiring != "ntc-low")
            {
                throw new RecoverableException("NtcThermistorModule: wiring must be ntc-high or ntc-low");
            }
            Wiring = wiring;
            Vcc = vcc;
            FixedResistance = fixedResistance;
            R25 = r25;
            Beta = beta;
            this.temperature = temperature;
            Update();
        }

        public string Wiring { get; }

        public double Vcc { get; set; }

        public double FixedResistance { get; }

        public double R25 { get; }

        public double Beta { get; }

        /// <summary>°C.</summary>
        public double Temperature
        {
            get => temperature;
            set
            {
                temperature = value;
                Update();
            }
        }

        public double Resistance { get; private set; }

        public double Voltage { get; private set; }

        public void Reset()
        {
            Update();
        }

        private void Update()
        {
            var t = Math.Max(1, temperature + 273.15);
            Resistance = R25 * Math.Exp(Beta * (1 / t - 1 / 298.15));
            Voltage = Wiring == "ntc-high" ? Vcc * FixedResistance / (FixedResistance + Resistance) : Vcc * Resistance / (FixedResistance + Resistance);
            adc?.SetVoltage(channel, Voltage);
        }

        private readonly IAnalogInputs adc;
        private readonly int channel;
        private double temperature;
    }
}
