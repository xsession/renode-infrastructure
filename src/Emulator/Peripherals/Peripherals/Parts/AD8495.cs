//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Analog Devices AD8495 K-type thermocouple amplifier with cold-junction compensation, as on the Adafruit 1778
    /// breakout (TLVH431 1.25 V reference on REF, so OUT = 1.25 V + 5 mV/C; Adafruit's guide), output to ADC channel
    /// <c>channel</c>. The output follows AN-1087's model of the part: OUT = 122.4·(E(T_MJ) - E(T_RJ)) + 4.95 mV/C·T_RJ
    /// + 1.25 mV + VREF, where E is the NIST ITS-90 type K reference function (its coefficients from the NIST SRD 60
    /// coefficient file), T_MJ the measurement junction (<see cref="Temperature"/>) and T_RJ the reference junction, the
    /// chip itself (<see cref="Ambient"/>). So the reading has the thermocouple's real non-linearity around the ideal
    /// 5 mV/C (AN-1087: 1 V at 25 C ambient is 200.5 C, not 200 C). An open thermocouple (<see cref="Open"/>) drives the
    /// output to the positive rail (the data sheet's open-thermocouple behaviour with the inputs' bias resistor is assumed
    /// here). Not stated in the sources read, and so chosen here: the output is held between 0 V and <c>vcc</c> - 0.1 V.
    /// </summary>
    public class AD8495 : IPeripheral
    {
        public AD8495(IMachine machine, IAnalogInputs adc, int channel, double temperature = 25, double ambient = 25, double reference = 1.25,
                      double vcc = 5.0)
        {
            this.adc = adc;
            this.channel = channel;
            this.temperature = temperature;
            this.ambient = ambient;
            Reference = reference;
            Vcc = vcc;
            Reset();
        }

        /// <summary>Measurement (hot) junction, C.</summary>
        public double Temperature { get => temperature; set { temperature = value; Update(); } }

        /// <summary>Reference junction (the board), C.</summary>
        public double Ambient { get => ambient; set { ambient = value; Update(); } }

        public bool Open { get => open; set { open = value; Update(); } }

        public double Reference { get; }

        public double Vcc { get; }

        public double Voltage { get; private set; }

        public void Reset()
        {
            Update();
        }

        /// <summary>Type K thermoelectric voltage in mV at <paramref name="t"/> C (NIST ITS-90 reference function).</summary>
        public static double TypeK(double t)
        {
            double e = 0;
            var c = t < 0 ? Below : Above;
            for(var i = c.Length - 1; i >= 0; i--)
            {
                e = e * t + c[i];
            }
            if(t >= 0)
            {
                e += 0.118597600000 * Math.Exp(-0.118343200000e-3 * (t - 126.9686) * (t - 126.9686));
            }
            return e;
        }

        private void Update()
        {
            double v;
            if(open)
            {
                v = Vcc;
            }
            else
            {
                v = 122.4 * (TypeK(temperature) - TypeK(ambient)) / 1000 + 0.00495 * ambient + 0.00125 + Reference;
            }
            Voltage = Math.Max(0, Math.Min(Vcc - 0.1, v));
            adc?.SetVoltage(channel, Voltage);
        }

        private readonly IAnalogInputs adc;
        private readonly int channel;
        private double temperature, ambient;
        private bool open;

        private static readonly double[] Below =
        {
            0.0, 0.394501280250e-1, 0.236223735980e-4, -0.328589067840e-6, -0.499048287770e-8, -0.675090591730e-10,
            -0.574103274280e-12, -0.310888728940e-14, -0.104516093650e-16, -0.198892668780e-19, -0.163226974860e-22,
        };

        private static readonly double[] Above =
        {
            -0.176004136860e-1, 0.389212049750e-1, 0.185587700320e-4, -0.994575928740e-7, 0.318409457190e-9,
            -0.560728448890e-12, 0.560750590590e-15, -0.320207200030e-18, 0.971511471520e-22, -0.121047212750e-25,
        };
    }
}
