//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Sharp GP2Y0A21YK0F infrared distance sensor, 10 to 80 cm, analog output (Vcc 4.5-5.5 V): the voltage goes to ADC
    /// channel <c>channel</c>.
    /// <list type="bullet">
    /// <item>The output follows the data sheet's Fig. 2 (white paper, reflectance 90 %), read off the figure at the points of
    /// <see cref="Curve"/> and interpolated linearly: 2.31 V at 10 cm, 1.32 V at 20 cm, 0.94 V at 30 cm, 0.42 V at 80 cm. The
    /// table's typical values agree: 0.4 V (0.25-0.55) at 80 cm and 1.9 V (1.65-2.15) between 10 and 80 cm. Below about 6 cm
    /// the voltage falls again (3.1 V at its peak), so a near object reads like a far one, as on the real part.</item>
    /// <item>A measurement takes 38.3 ms (± 9.6 ms); the output changes when one is over (at most 5 ms later) and holds until
    /// the next. Before the first one is over the output is "unstable"; the model gives 0 V then.</item>
    /// </list>
    /// Set <see cref="Distance"/> in cm. <see cref="Noise"/> (V rms, default 0) adds Gaussian noise to each measurement.
    /// Not stated in the data sheet, and so chosen here: the voltage beyond 80 cm (the 80 cm one is kept), the noise
    /// (no figure is given), the exact delay of the output after a measurement (none) and the period (the typical one).
    /// Not modelled: the reflectance of the object (the grey-paper curve of Fig. 2 nearly lies on the white one), the supply
    /// current spikes.
    /// </summary>
    public class GP2Y0A21YK0F : IPeripheral
    {
        public GP2Y0A21YK0F(IMachine machine, IAnalogInputs adc, int channel, double distance = 30, double noise = 0)
        {
            this.machine = machine;
            this.adc = adc;
            this.channel = channel;
            Distance = distance;
            Noise = noise;
            Reset();
        }

        /// <summary>The distance to the object, cm.</summary>
        public double Distance { get; set; }

        /// <summary>Noise on each measurement, V rms.</summary>
        public double Noise { get; set; }

        /// <summary>The output voltage now.</summary>
        public double Voltage { get; private set; }

        public int Measurements { get; private set; }

        public void Reset()
        {
            generation++;
            Measurements = 0;
            Output(0);
            var g = generation;
            Action measure = null;
            measure = () =>
            {
                if(g != generation)
                {
                    return;
                }
                var volts = Transfer(Distance);
                if(Noise > 0)
                {
                    volts += Noise * Gaussian();
                }
                Measurements++;
                Output(Math.Max(0, volts));
                PartTime.After(machine, Period, measure);
            };
            PartTime.After(machine, Period, measure);
        }

        /// <summary>The output for an object at <paramref name="cm"/>, from Fig. 2.</summary>
        public static double Transfer(double cm)
        {
            if(cm <= Curve[0, 0])
            {
                return Curve[0, 1];
            }
            var last = Curve.GetLength(0) - 1;
            if(cm >= Curve[last, 0])
            {
                return Curve[last, 1];
            }
            var i = 1;
            while(Curve[i, 0] < cm)
            {
                i++;
            }
            var share = (cm - Curve[i - 1, 0]) / (Curve[i, 0] - Curve[i - 1, 0]);
            return Curve[i - 1, 1] + share * (Curve[i, 1] - Curve[i - 1, 1]);
        }

        private void Output(double volts)
        {
            Voltage = volts;
            adc?.SetVoltage(channel, volts);
        }

        private double Gaussian()
        {
            var u = 1 - random.NextDouble();
            var v = random.NextDouble();
            return Math.Sqrt(-2 * Math.Log(u)) * Math.Cos(2 * Math.PI * v);
        }

        private readonly IMachine machine;
        private readonly IAnalogInputs adc;
        private readonly int channel;
        private readonly Random random = new Random(1);
        private int generation;

        private const double Period = 0.0383;

        /// <summary>cm, V: Fig. 2 of the data sheet, white paper.</summary>
        private static readonly double[,] Curve =
        {
            { 0, 0 }, { 1, 0.52 }, { 2, 1.17 }, { 3, 1.85 }, { 4, 2.53 }, { 5, 3.08 }, { 5.5, 3.11 }, { 6, 3.11 }, { 6.5, 3.04 },
            { 7, 2.97 }, { 8, 2.74 }, { 9, 2.50 }, { 10, 2.31 }, { 11, 2.19 }, { 12, 2.05 }, { 13, 1.93 }, { 14, 1.81 },
            { 15, 1.67 }, { 17, 1.52 }, { 20, 1.32 }, { 22, 1.22 }, { 25, 1.08 }, { 27, 1.03 }, { 30, 0.935 }, { 35, 0.84 },
            { 40, 0.745 }, { 45, 0.675 }, { 50, 0.615 }, { 55, 0.565 }, { 60, 0.515 }, { 65, 0.48 }, { 70, 0.45 },
            { 75, 0.435 }, { 80, 0.42 },
        };
    }
}
