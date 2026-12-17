//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Bosch BME680 and BME688 (<c>variant: "BME688"</c>): temperature, pressure, humidity and the resistance of a heated
    /// gas layer. I2C 0x76 (SDO low) or 0x77, or SPI with the registers in two pages (bit 4 of 73).
    /// <list type="bullet">
    /// <item>CHIP_ID D0 = 0x61; VARIANT_ID F0 = 0 or 1. Reset E0 = 0xB6. Calibration 8A-A0, E1-EE and 00-04, with sizes a
    /// real part has, not those of one part.</item>
    /// <item>CTRL_HUM 72, CTRL_MEAS 74 (osrs_t, osrs_p, mode 1: one measurement), CONFIG 75 (filter), CTRL_GAS_0 70
    /// (heat_off), CTRL_GAS_1 71 (run_gas, which is bit 4 in the BME680 and bit 5 in the BME688; the heater step), RES_HEAT
    /// 5A-63, GAS_WAIT 64-6D.</item>
    /// <item>Field 0, 1D-2D: new_data, gas_measuring and measuring, the step, pressure, temperature, humidity, then the gas
    /// value with its range, gas_valid and heat_stab. It is in 2A-2B in the BME680, in 2C-2D in the BME688.</item>
    /// <item>A measurement takes 1.963 ms for each oversampling cycle and 4.3 ms more, and with gas the heating time.
    /// heat_stab comes when a heater resistance is set and the heating time is at least 20 ms.</item>
    /// </list>
    /// The raw values are found by running the data sheet's integer compensation backwards. <see cref="GasResistance"/> is
    /// what the layer has at the temperature the firmware chose: it does not follow the heater. The parallel mode of the
    /// BME688 is not modelled.
    /// </summary>
    [Chip("BME680", 0x77)]
    [Chip("BME688", 0x77, "variant=BME688")]
    public class BME680 : RegisterChip
    {
        public BME680(IMachine machine, string variant = "BME680") : base(machine)
        {
            newer = variant.ToUpperInvariant() == "BME688";
            Reset();
        }

        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;
        [Measures("hPa", 300, 1100)] public double Pressure { get; set; } = 1013.25;
        [Measures("%", 0, 100)] public double Humidity { get; set; } = 45;
        [Measures("Ohm", 1000, 1000000)] public double GasResistance { get; set; } = 50000;

        protected override void PowerOn()
        {
            Registers[0xD0] = 0x61;
            Registers[0xF0] = (byte)(newer ? 1 : 0);
            Registers[0x1F] = Registers[0x22] = Registers[0x25] = 0x80;
            Little(0x8A, T2);
            Registers[0x8C] = T3;
            Little(0x8E, P1);
            Little(0x90, P2);
            Registers[0x92] = P3;
            Little(0x94, P4);
            Little(0x96, P5);
            Registers[0x98] = P7;
            Registers[0x99] = P6;
            Little(0x9C, P8);
            Little(0x9E, P9);
            Registers[0xA0] = P10;
            Registers[0xE1] = H2 >> 4;
            Registers[0xE2] = (H2 & 0x0F) << 4 | H1 & 0x0F;
            Registers[0xE3] = H1 >> 4;
            Registers[0xE4] = H3;
            Registers[0xE5] = H4;
            Registers[0xE6] = H5;
            Registers[0xE7] = H6;
            Registers[0xE8] = unchecked((byte)H7);
            Little(0xE9, T1);
            Little(0xEB, G2);
            Registers[0xED] = unchecked((byte)G1);
            Registers[0xEE] = G3;
            Registers[0x00] = HeaterValue;
            Registers[0x02] = HeaterRange << 4;
            Registers[0x04] = SwitchingError << 4;
            filled = false;
        }

        protected override int SpiAddress(byte first) => first & 0x7F | (Bit(Page, 4) ? 0 : 0x80);

        protected override int SpiNext(int register) => register & 0x80 | register + 1 & 0x7F;

        protected override byte ReadRegister(int register)
        {
            if(register == Field && Bit(Field, 5) && WithGas && Now >= gasAt)
            {
                return (byte)(Registers[Field] | 0x40);
            }
            return Registers[register == (Page | 0x80) ? Page : register];  // the page register is in both pages
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register == (Page | 0x80))
            {
                register = Page;
            }
            if(register == 0xE0)
            {
                if(value == 0xB6)
                {
                    Reset();
                }
                return;
            }
            if(register < 0x50 || register > Config)
            {
                return;
            }
            Registers[register] = value;
            if(register == Config)
            {
                filled = false;
            }
            else if(register == Measure)
            {
                var mode = Bits(Measure, 0, 2);
                if(mode == 1)
                {
                    Start();
                }
                else if(mode == 0)
                {
                    StopSampling();
                    Registers[Field] &= 0x8F;
                }
                else
                {
                    this.Log(LogLevel.Warning, "Mode {0} is not modelled; nothing is measured", mode);
                }
            }
        }

        protected override void Sample()
        {
            var temperature = RawSearch.Find(Temperature * 5120, 0, 0xFFFFF, raw => Fine(raw));
            var fine = Fine(temperature);
            var pressure = RawSearch.Find(Pressure * 100, 0, 0xFFFFF, raw => Pascal(raw, fine));
            var weight = (1 << Bits(Config, 2, 3)) - 1;
            filteredTemperature = filled ? (filteredTemperature * weight + temperature) / (weight + 1) : temperature;
            filteredPressure = filled ? (filteredPressure * weight + pressure) / (weight + 1) : pressure;
            filled = true;
            Big(0x1F, (Bits(Measure, 2, 3) != 0 ? (int)Math.Round(filteredPressure) : 0x80000) << 4, 3);
            Big(0x22, (Bits(Measure, 5, 3) != 0 ? (int)Math.Round(filteredTemperature) : 0x80000) << 4, 3);
            Big(0x25, Bits(0x72, 0, 3) != 0 ? RawSearch.Find(Humidity, LowestHumidity(fine), 0xFFFF, raw => Percent(raw, fine)) : 0x8000);
            var step = Bits(GasControl, 0, 4);
            var status = 0;
            if(WithGas)
            {
                status = 0x20 | (step < 10 && !Bit(0x70, 3) && Registers[0x5A + step] != 0 && HeatingTime(step) >= 0.02 ? 0x10 : 0);
            }
            FindGas(out var range, out var adc);
            var gas = newer ? 0x2C : 0x2A;
            Registers[gas] = (byte)(adc >> 2);
            Registers[gas + 1] = (byte)(adc << 6 | status | range);
            Registers[Field] = (byte)(0x80 | (WithGas ? step : 0));
            Registers[Measure] &= 0xFC;
        }

        private void Start()
        {
            var cycles = Cycles[Bits(Measure, 5, 3)] + Cycles[Bits(Measure, 2, 3)] + Cycles[Bits(0x72, 0, 3)];
            var step = Bits(GasControl, 0, 4);
            var others = cycles * 1963e-6 + 4293e-6;
            gasAt = Now + others;
            Registers[Field] = (byte)(Registers[Field] & 0x80 | 0x20);
            Single(others + (WithGas && step < 10 ? HeatingTime(step) : 0));
        }

        private bool WithGas => Bit(GasControl, newer ? 5 : 4);

        private double HeatingTime(int step) => Bits(0x64 + step, 0, 6) * (1 << 2 * Bits(0x64 + step, 6, 2)) / 1000.0;

        private void FindGas(out int range, out int adc)
        {
            // The chip picks the range; here it is the one in which the value is nearest to the middle of the converter.
            range = 0;
            adc = 0;
            var best = double.MaxValue;
            for(var r = 0; r < 16; r++)
            {
                var at = r;
                var value = RawSearch.Find(GasResistance, 0, 1023, raw => Ohm(raw, at));
                var off = Math.Abs(Ohm(value, r) / GasResistance - 1) > 0.01 ? 10000 : Math.Abs(value - 512);
                if(off < best)
                {
                    best = off;
                    range = r;
                    adc = value;
                }
            }
        }

        private double Ohm(int raw, int range)
        {
            if(newer)
            {
                return 1e6 * (262144 >> range) / (4096 + 3 * (raw - 512));
            }
            var first = (1340 + 5 * SwitchingError) * (long)RangeFactor[range] >> 16;
            var second = ((long)raw << 15) - 16777216 + first;
            return ((RangeScale[range] * first >> 9) + (second >> 1)) / second;
        }

        // The data sheet's t_fine: temperature in 1/5120 degree.
        private static int Fine(int raw)
        {
            var above = (raw >> 3) - (T1 << 1);
            return (int)((long)above * T2 >> 11) + (int)((((long)(above >> 1) * (above >> 1) >> 12) * (T3 << 4)) >> 14);
        }

        private static double Pascal(int raw, int fine)
        {
            var x = (fine >> 1) - 64000;
            var square = (x >> 2) * (x >> 2);
            var offset = ((square >> 11) * P6 >> 2) + (x * P5 << 1);
            offset = (offset >> 2) + (P4 << 16);
            var slope = ((square >> 13) * (P3 << 5) >> 3) + (P2 * x >> 1) >> 18;
            slope = (32768 + slope) * P1 >> 15;
            var pressure = (long)(1048576 - raw - (offset >> 12)) * 3125 * 2 / slope;
            var correction = (P9 * ((pressure >> 3) * (pressure >> 3) >> 13) >> 12) + ((pressure >> 2) * P8 >> 13)
                + ((pressure >> 8) * (pressure >> 8) * (pressure >> 8) * P10 >> 17) + (P7 << 7);
            return pressure + (correction >> 4);
        }

        private static double Percent(int raw, int fine)
        {
            var hundredths = fine * 5 + 128 >> 8;
            long x = raw - H1 * 16 - (hundredths * H3 / 100 >> 1);
            x *= H2 * (hundredths * H4 / 100 + ((hundredths * (hundredths * H5 / 100) >> 6) / 100) + 16384) >> 10;
            var square = (x >> 14) * (x >> 14) >> 10;
            var bend = (H6 << 7) + hundredths * H7 / 100 >> 4;
            return ((x + (bend * square >> 1) >> 10) * 1000 >> 12) / 1000.0;
        }

        private static int LowestHumidity(int fine) => H1 * 16 + ((fine * 5 + 128 >> 8) * H3 / 100 >> 1);

        private readonly bool newer;
        private double filteredTemperature, filteredPressure, gasAt;
        private bool filled;

        private const int Field = 0x1D;
        private const int GasControl = 0x71;
        private const int Page = 0x73;
        private const int Measure = 0x74;
        private const int Config = 0x75;

        private const int T1 = 26100, T2 = 26400, T3 = 3;
        private const int P1 = 36500, P2 = -10400, P3 = 88, P4 = 7200, P5 = -130, P6 = 30, P7 = 40, P8 = -900, P9 = -2500, P10 = 30;
        private const int H1 = 780, H2 = 1010, H3 = 0, H4 = 45, H5 = 20, H6 = 120, H7 = -100;
        private const int G1 = -30, G2 = -12000, G3 = 18, HeaterRange = 1, HeaterValue = 45, SwitchingError = 1;

        private static readonly int[] Cycles = { 0, 1, 2, 4, 8, 16, 16, 16 };
        private static readonly uint[] RangeFactor =
        {
            2147483647, 2147483647, 2147483647, 2147483647, 2147483647, 2126008810, 2147483647, 2130303777,
            2147483647, 2147483647, 2143188679, 2136746228, 2147483647, 2126008810, 2147483647, 2147483647
        };
        private static readonly long[] RangeScale =
        {
            4096000000, 2048000000, 1024000000, 512000000, 255744255, 127110228, 64000000, 32258064,
            16016016, 8000000, 4000000, 2000000, 1000000, 500000, 250000, 125000
        };
    }
}
