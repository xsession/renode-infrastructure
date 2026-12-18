//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// SGX (Amphenol) MiCS-6814 triple metal-oxide gas sensor on an analog breakout (CJMCU-6814 style: each element in
    /// series with a load resistor from VCC, AO = VCC·RL/(RL + Rs)): RED element to ADC channel <c>redChannel</c>, OX to
    /// <c>oxChannel</c>, NH3 to <c>nh3Channel</c> (a negative channel leaves that output unconnected).
    /// Rs = R0·ratio. The gas curves are the fits of Seeed's Grove Multichannel Gas Sensor library (calcGas): on the NH3
    /// element NH3 = ratio^-1.67/1.47, C3H8 = 570.164·ratio^-2.518, C4H10 = 398.107·ratio^-2.138; on the RED element
    /// CO = 4.385·ratio^-1.179, CH4 = 630.957·ratio^-4.363, H2 = 0.73·ratio^-1.8, C2H5OH = 1.622·ratio^-1.552; on the OX
    /// element NO2 = ratio^1.007/6.855 (an oxidising gas: Rs rises). In clean air every ratio is 1, so a reducing gas only
    /// lowers its element's ratio below 1 and NO2 only raises OX's above 1; with several gases on one element the
    /// strongest effect counts. <see cref="SetGas"/> takes co, no2, nh3, c3h8, c4h10, ch4, h2, c2h5oh in ppm.
    /// The data sheet gives R0 ranges (RED 100-1500 kOhm, OX 0.8-20 kOhm, NH3 10-1500 kOhm); the values used here
    /// (RED 250 k, OX 5 k, NH3 250 k), the load resistors (equal to R0), the heater and its warm-up (not modelled) are
    /// chosen, as no source read gives a breakout's values. The Grove v1 board (an ATmega168 behind I2C) is not modelled.
    /// </summary>
    public class MiCS6814 : IPeripheral
    {
        public MiCS6814(IMachine machine, IAnalogInputs adc, int redChannel = 0, int oxChannel = 1, int nh3Channel = 2, double vcc = 5.0,
                        double redR0 = 250000, double oxR0 = 5000, double nh3R0 = 250000, double redLoad = 250000, double oxLoad = 5000,
                        double nh3Load = 250000)
        {
            this.adc = adc;
            channels = new[] { redChannel, oxChannel, nh3Channel };
            r0 = new[] { redR0, oxR0, nh3R0 };
            load = new[] { redLoad, oxLoad, nh3Load };
            Vcc = vcc;
            Reset();
        }

        public double Vcc { get; }

        public double CO { get => GetGas("co"); set => SetGas("co", value); }

        public double NO2 { get => GetGas("no2"); set => SetGas("no2", value); }

        public double NH3 { get => GetGas("nh3"); set => SetGas("nh3", value); }

        public double RedRatio => ratio[0];

        public double OxRatio => ratio[1];

        public double Nh3Ratio => ratio[2];

        public double RedVoltage => volts[0];

        public double OxVoltage => volts[1];

        public double Nh3Voltage => volts[2];

        public void SetGas(string gas, double ppm)
        {
            gas = (gas ?? "").ToLowerInvariant();
            if(!Curves.ContainsKey(gas))
            {
                throw new RecoverableException($"MiCS6814: gas must be one of {string.Join(", ", Curves.Keys)}");
            }
            gases[gas] = Math.Max(0, ppm);
            Update();
        }

        public double GetGas(string gas) => gases.TryGetValue((gas ?? "").ToLowerInvariant(), out var v) ? v : 0;

        public void Reset()
        {
            Update();
        }

        private void Update()
        {
            ratio[0] = ratio[1] = ratio[2] = 1;
            foreach(var kv in gases)
            {
                if(kv.Value <= 0)
                {
                    continue;
                }
                var (element, a, b) = Curves[kv.Key];
                var r = Math.Pow(kv.Value / a, 1 / b);              // ppm = a * ratio^b
                ratio[element] = element == 1 ? Math.Max(ratio[element], r) : Math.Min(ratio[element], r);
            }
            for(var i = 0; i < 3; i++)
            {
                var rs = r0[i] * ratio[i];
                volts[i] = Vcc * load[i] / (load[i] + rs);
                if(channels[i] >= 0)
                {
                    adc?.SetVoltage(channels[i], volts[i]);
                }
            }
        }

        private readonly IAnalogInputs adc;
        private readonly int[] channels;
        private readonly double[] r0, load;
        private readonly double[] ratio = new double[3];
        private readonly double[] volts = new double[3];
        private readonly Dictionary<string, double> gases = new Dictionary<string, double>();

        // element (0 RED, 1 OX, 2 NH3), a, b of ppm = a * ratio^b (Seeed's calcGas)
        private static readonly Dictionary<string, (int, double, double)> Curves = new Dictionary<string, (int, double, double)>
        {
            ["co"] = (0, 4.385, -1.179), ["ch4"] = (0, 630.957, -4.363), ["h2"] = (0, 0.73, -1.8), ["c2h5oh"] = (0, 1.622, -1.552),
            ["no2"] = (1, 1 / 6.855, 1.007),
            ["nh3"] = (2, 1 / 1.47, -1.67), ["c3h8"] = (2, 570.164, -2.518), ["c4h10"] = (2, 398.107, -2.138),
        };
    }
}
