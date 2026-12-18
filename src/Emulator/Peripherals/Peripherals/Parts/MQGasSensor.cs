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
    /// Hanwei / Winsen MQ-series tin-dioxide gas sensor on its comparator module board (FC-22 and copies): the sensing
    /// resistance Rs in series with the load resistor RL (<c>loadResistance</c>) from VCC, AO = VCC·RL/(RL+Rs) to ADC
    /// channel <c>channel</c>; an LM393 compares AO with the trimmer's voltage (<see cref="Threshold"/>) and DO
    /// (<see cref="DigitalOut"/>, open collector with the board's pull-up) goes low while AO is above it (gas above the
    /// threshold; <c>doActiveLow</c> false gives the boards wired the other way).
    /// <para><c>type</c> picks the sensor: mq2, mq3, mq4, mq5, mq6, mq7, mq8, mq9, mq131 or mq135. Each has the curves of its data
    /// sheet's sensitivity figure as ppm = a·(Rs/R0)^b fits (MQUnifiedsensor's per-gas a, b, fitted to those figures;
    /// the figures are images, so their points were not read off directly), R0 (<see cref="R0"/>) as the data sheet
    /// defines it (MQ-2/MQ-5: Rs at 1000 ppm H2; MQ-3: 0.4 mg/L alcohol; MQ-4: 1000 ppm CH4; MQ-9: 1000 ppm LPG; MQ-135:
    /// 100 ppm NH3; MQ-8, MQ-7 per the fit, about 1000 ppm H2 / 100 ppm CO) and the clean-air ratio Rs/R0 (9.83, 60, 4.4,
    /// 6.5, 27.5, 70, 9.6, 3.6): Rs never exceeds R0 times it.</para>
    /// <para>Gases: <see cref="Ppm"/> is the concentration of the type's main gas (MQ-2 lpg, MQ-3 alcohol in mg/L, MQ-4
    /// ch4, MQ-5 lpg, MQ-7 co, MQ-8 h2, MQ-9 lpg, MQ-135 co2 above the outdoor baseline as the fit has it);
    /// <see cref="SetGas"/> sets any gas of the type's list (mq2: lpg h2 co alcohol propane; mq3: alcohol benzene;
    /// mq4: ch4 lpg; mq5: lpg ch4 h2; mq7: co; mq8: h2; mq9: lpg ch4 co; mq135: co2 nh4 co alcohol). With several gases
    /// the lowest Rs (the dominant gas) counts.</para>
    /// <para>MQ-6 (LPG; gases lpg ch4 h2 alcohol, clean air Rs/R0 10) and MQ-131 (ozone; gases o3 cl2, clean air 15) use
    /// MQUnifiedsensor's example fits too; its MQ-131 O3 fit has Rs falling with ozone, as its figure was read (the real
    /// MQ-131's sensing layer is oxidised by O3, so Rs may rise instead: not settled by a source read). MQ-131's 6 V heater
    /// and its long preheat are not modelled. The NOx fit of that example (negative a) is left out.</para>
    /// <para>Heater: MQ-7 and MQ-9 are run with a 5 V / 1.4-1.5 V heater cycle (60 s / 90 s); CO is read in the low phase,
    /// the combustible gases in the high one (MQ-9 data sheet). With <c>heaterCycling</c> true, GPIO input 0 is the heater
    /// drive (high: 5 V phase, low: low phase) and only that phase's gases count; otherwise every gas counts.
    /// Warm-up: after power-up (reset) Rs starts at 10 % of its settled value (the output reads high) and approaches it
    /// as 1 - 0.9·e^(-3t/<see cref="WarmUpTime"/>), updated in 50 steps.</para>
    /// Not in the data sheets, so chosen here: the board's RL (1 kOhm, the FC-22 value forum users give; the data sheets
    /// leave RL adjustable, 5-47 kOhm in their test circuits), R0 (10 kOhm, a part's own value must be calibrated), the
    /// trimmer voltage (1 V), the warm-up shape and time (20 s; the data sheets' 24-48 h preheat is for their stated
    /// accuracy and is not modelled), the dominant-gas rule for mixtures, the instant change between heater phases (the
    /// real Rs settles during each phase), temperature and humidity dependence (not modelled).
    /// </summary>
    public class MQGasSensor : IGPIOReceiver
    {
        public MQGasSensor(IMachine machine, IAnalogInputs adc, int channel, string type = "mq2", double ppm = 0,
                           double vcc = 5.0, double loadResistance = 1000, double r0 = 10000, double threshold = 1.0,
                           double warmUpTime = 20, bool heaterCycling = false, bool doActiveLow = true)
        {
            this.machine = machine;
            this.adc = adc;
            this.channel = channel;
            Type = type.ToLowerInvariant().Replace("-", "");
            if(!Types.TryGetValue(Type, out spec))
            {
                throw new RecoverableException($"MQGasSensor: type must be one of {string.Join(", ", Types.Keys)}");
            }
            Vcc = vcc;
            LoadResistance = loadResistance;
            this.r0 = r0;
            threshold_ = threshold;
            WarmUpTime = warmUpTime;
            HeaterCycling = heaterCycling;
            DoActiveLow = doActiveLow;
            DigitalOut = new GPIO();
            gases[spec.Gases[0].Name] = Math.Max(0, ppm);
            Reset();
        }

        public string Type { get; }

        public GPIO DigitalOut { get; }

        public double Vcc { get; set; }

        public double LoadResistance { get; }

        public bool HeaterCycling { get; }

        public bool DoActiveLow { get; }

        public double WarmUpTime { get; set; }

        /// <summary>Rs in the data sheet's R0 condition, ohms.</summary>
        public double R0
        {
            get => r0;
            set
            {
                r0 = value;
                Update();
            }
        }

        /// <summary>The main gas's concentration (ppm; MQ-3 alcohol in mg/L).</summary>
        public double Ppm
        {
            get => gases[spec.Gases[0].Name];
            set => SetGas(spec.Gases[0].Name, value);
        }

        /// <summary>The trimmer's voltage at the comparator, V.</summary>
        public double Threshold
        {
            get => threshold_;
            set
            {
                threshold_ = value;
                Update();
            }
        }

        /// <summary>The heater is in its high (5 V) phase.</summary>
        public bool HeaterHigh { get; private set; } = true;

        public double Rs { get; private set; }

        public double Ratio => Rs / r0;

        public double AnalogVoltage { get; private set; }

        /// <summary>DO is in its alarm state (gas above the threshold).</summary>
        public bool Alarm { get; private set; }

        public bool WarmedUp => PartTime.Now(machine) - poweredAt >= WarmUpTime;

        public string Gases => string.Join(" ", Array.ConvertAll(spec.Gases, g => g.Name));

        public void SetGas(string gas, double ppm)
        {
            gas = gas.ToLowerInvariant();
            if(Array.FindIndex(spec.Gases, g => g.Name == gas) < 0)
            {
                throw new RecoverableException($"MQGasSensor {Type}: gas must be one of {Gases}");
            }
            gases[gas] = Math.Max(0, ppm);
            Update();
        }

        public double GetGas(string gas) => gases.TryGetValue(gas.ToLowerInvariant(), out var v) ? v : 0;

        public void Reset()
        {
            generation++;
            HeaterHigh = true;
            poweredAt = PartTime.Now(machine);
            Update();
            if(WarmUpTime > 0)
            {
                var g = generation;
                var step = WarmUpTime / 50;
                var n = 0;
                Action tick = null;
                tick = () =>
                {
                    if(g != generation)
                    {
                        return;
                    }
                    Update();
                    if(++n <= 50)
                    {
                        PartTime.After(machine, step, tick);
                    }
                };
                PartTime.After(machine, step, tick);
            }
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0 && HeaterCycling && value != HeaterHigh)
            {
                HeaterHigh = value;
                Update();
            }
        }

        /// <summary>Rs/R0 of the settled sensor for the gases set now.</summary>
        public double SettledRatio()
        {
            var ratio = spec.CleanAir;
            foreach(var g in spec.Gases)
            {
                if(!gases.TryGetValue(g.Name, out var ppm) || ppm <= 0)
                {
                    continue;
                }
                if(HeaterCycling && g.LowPhase == HeaterHigh)
                {
                    continue;
                }
                ratio = Math.Min(ratio, Math.Pow(ppm / g.A, 1 / g.B));
            }
            return ratio;
        }

        private void Update()
        {
            var t = PartTime.Now(machine) - poweredAt;
            var warm = WarmUpTime <= 0 || t >= WarmUpTime ? 1.0 : 1 - 0.9 * Math.Exp(-3 * t / WarmUpTime);
            Rs = r0 * SettledRatio() * warm;
            AnalogVoltage = Vcc * LoadResistance / (LoadResistance + Rs);
            adc?.SetVoltage(channel, AnalogVoltage);
            Alarm = AnalogVoltage > threshold_;
            DigitalOut.Set(Alarm != DoActiveLow);
        }

        private readonly IMachine machine;
        private readonly IAnalogInputs adc;
        private readonly int channel;
        private readonly Spec spec;
        private readonly Dictionary<string, double> gases = new Dictionary<string, double>();
        private double r0, threshold_, poweredAt;
        private int generation;

        private class Gas
        {
            public Gas(string name, double a, double b, bool lowPhase = false)
            {
                Name = name;
                A = a;
                B = b;
                LowPhase = lowPhase;
            }

            public string Name { get; }
            public double A { get; }
            public double B { get; }
            /// <summary>Read in the low heater phase (MQ-7/MQ-9 CO).</summary>
            public bool LowPhase { get; }
        }

        private class Spec
        {
            public Spec(double cleanAir, params Gas[] gases)
            {
                CleanAir = cleanAir;
                Gases = gases;
            }

            public double CleanAir { get; }
            public Gas[] Gases { get; }
        }

        // ppm = a * (Rs/R0)^b (MQUnifiedsensor's fits to each data sheet's sensitivity figure); clean-air Rs/R0
        private static readonly Dictionary<string, Spec> Types = new Dictionary<string, Spec>
        {
            ["mq2"] = new Spec(9.83, new Gas("lpg", 574.25, -2.222), new Gas("h2", 987.99, -2.162), new Gas("co", 36974, -3.109),
                               new Gas("alcohol", 3616.1, -2.675), new Gas("propane", 658.71, -2.168)),
            ["mq3"] = new Spec(60, new Gas("alcohol", 0.3934, -1.504), new Gas("benzene", 4.8387, -2.68)),
            ["mq4"] = new Spec(4.4, new Gas("ch4", 1012.7, -2.786), new Gas("lpg", 3811.9, -3.113)),
            ["mq5"] = new Spec(6.5, new Gas("lpg", 80.897, -2.431), new Gas("ch4", 177.65, -2.56), new Gas("h2", 1163.8, -3.874)),
            // MQ-6 and MQ-131: MQUnifiedsensor examples MQ-6.ino and MQ-131.ino (clean air 10 and 15)
            ["mq6"] = new Spec(10, new Gas("lpg", 1009.2, -2.35), new Gas("ch4", 2127.2, -2.526), new Gas("h2", 88158, -3.597),
                               new Gas("alcohol", 50000000, -6.017)),
            ["mq131"] = new Spec(15, new Gas("o3", 23.943, -1.11), new Gas("cl2", 47.209, -1.186)),
            ["mq7"] = new Spec(27.5, new Gas("co", 99.042, -1.518, true)),
            ["mq8"] = new Spec(70, new Gas("h2", 976.97, -0.688)),
            ["mq9"] = new Spec(9.6, new Gas("lpg", 1000.5, -2.186), new Gas("ch4", 4269.6, -2.648), new Gas("co", 599.65, -2.244, true)),
            ["mq135"] = new Spec(3.6, new Gas("co2", 110.47, -2.862), new Gas("nh4", 102.2, -2.473), new Gas("co", 605.18, -3.937),
                                 new Gas("alcohol", 77.255, -3.18)),
        };
    }
}
