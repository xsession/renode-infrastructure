//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Sharp GP2Y0A02YK0F infrared distance sensor, 20 to 150 cm, analog output (Vcc 4.5-5.5 V): the voltage goes to ADC
    /// channel <c>channel</c>. Built like the tree's <see cref="GP2Y0A21YK0F"/> (same measuring cycle, same output
    /// behaviour) with its own distance table.
    /// <list type="bullet">
    /// <item>The data sheet's table gives the output at 150 cm (0.4 V typ, 0.25-0.55) and the difference between 20 cm
    /// and 150 cm (2.05 V typ, 1.8-2.45), so 2.45 V at 20 cm. Fig. 2 (output vs distance) could not be read; between
    /// 20 and 150 cm the model uses V = A/(d + k) through those two typical points (A = 62.15 V·cm, k = 5.37 cm), the
    /// shape (V about proportional to 1/distance) the distributors' pages describe; it gives 1.76 V at 30 cm, 1.12 V at
    /// 50 cm, 0.73 V at 80 cm and 0.59 V at 100 cm. Below 20 cm the curve rises to 2.8 V at 15 cm (SparkFun's product
    /// page) and folds back towards 0 V at 0 cm (chosen shape), so a near object reads like a far one, as on the real part.</item>
    /// <item>A measurement takes 38.3 ms (± 9.6 ms); the output changes when one is over and holds until the next. Before
    /// the first one is over the output is "unstable"; the model gives 0 V then.</item>
    /// </list>
    /// Set <see cref="Distance"/> in cm. <see cref="Noise"/> (V rms, default 0) adds Gaussian noise to each measurement.
    /// Not stated in the data sheet, and so chosen here: the points between 20 and 150 cm (above), the fold-back below
    /// 15 cm, the voltage beyond 150 cm (the 150 cm one is kept), the noise, the period (the typical one).
    /// </summary>
    public class GP2Y0A02YK0F : IPeripheral
    {
        public GP2Y0A02YK0F(IMachine machine, IAnalogInputs adc, int channel, double distance = 60, double noise = 0)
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

        /// <summary>The output for an object at <paramref name="cm"/>, from the table above.</summary>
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

        /// <summary>cm, V: A/(d + k) through the table's typical 2.45 V at 20 cm and 0.4 V at 150 cm; below 20 cm chosen.</summary>
        private static readonly double[,] Curve =
        {
            { 0, 0 }, { 3, 0.6 }, { 6, 1.3 }, { 9, 2.0 }, { 12, 2.5 }, { 15, 2.8 }, { 20, 2.45 }, { 25, 2.047 }, { 30, 1.757 },
            { 35, 1.54 }, { 40, 1.37 }, { 45, 1.234 }, { 50, 1.122 }, { 60, 0.951 }, { 70, 0.825 }, { 80, 0.728 }, { 90, 0.652 },
            { 100, 0.59 }, { 110, 0.539 }, { 120, 0.496 }, { 130, 0.459 }, { 140, 0.428 }, { 150, 0.4 },
        };
    }
}
