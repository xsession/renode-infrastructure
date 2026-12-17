//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>What the models of the sensors share that give raw numbers and leave the compensation to the firmware.</summary>
    public static class RawSearch
    {
        /// <summary>The raw value in low..high whose compensated result is nearest to <paramref name="wanted"/>; the result
        /// must only rise or only fall over that range.</summary>
        public static int Find(double wanted, int low, int high, Func<int, double> result)
        {
            var rising = result(high) > result(low);
            while(high - low > 1)
            {
                var middle = low + (high - low) / 2;
                if(result(middle) < wanted == rising)
                {
                    low = middle;
                }
                else
                {
                    high = middle;
                }
            }
            return Math.Abs(result(low) - wanted) < Math.Abs(result(high) - wanted) ? low : high;
        }
    }

    /// <summary>
    /// Bosch BMP085 and BMP180 (<c>variant: "BMP180"</c>) pressure sensors, 300 to 1100 hPa, I2C 0x77.
    /// <list type="bullet">
    /// <item>CHIP_ID D0 = 0x55. Calibration AA-BF: eleven 16-bit words, high byte first. They are sizes a real part has,
    /// not those of one part.</item>
    /// <item>CTRL F4: 0x2E starts a temperature conversion, 0x34 + 0x40 * OSS a pressure conversion; bit 5 stays set until
    /// the result is in F6-F8. 4.5 ms, and 4.5 / 7.5 / 13.5 / 25.5 ms for pressure: the data sheet's longest times.</item>
    /// <item>BMP180: 0xB6 to E0 resets. BMP085: <see cref="SensorChip.Interrupt"/> is EOC, high when no conversion runs.</item>
    /// </list>
    /// The raw values are found by running the data sheet's integer compensation backwards. XCLR is not modelled.
    /// </summary>
    [Chip("BMP085", 0x77)]
    [Chip("BMP180", 0x77, "variant=BMP180")]
    public class BMP085 : RegisterChip
    {
        public BMP085(IMachine machine, string variant = "BMP085") : base(machine)
        {
            newer = variant.ToUpperInvariant() == "BMP180";
            Reset();
        }

        [Measures("hPa", 300, 1100)] public double Pressure { get; set; } = 1013.25;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override void PowerOn()
        {
            Registers[0xD0] = 0x55;
            Registers[Out] = 0x80;
            for(var i = 0; i < Calibration.Length; i++)
            {
                Big(0xAA + 2 * i, Calibration[i]);
            }
            Interrupt.Set(!newer);
        }

        protected override bool InterruptUsed => !newer;

        protected override void WriteRegister(int register, byte value)
        {
            if(register == 0xE0 && value == 0xB6 && newer)
            {
                Reset();
            }
            else if(register == Control)
            {
                Registers[Control] = value;
                var pressure = (value & 0x1F) == 0x14;
                if(!pressure && (value & 0x1F) != 0x0E)
                {
                    this.Log(LogLevel.Warning, "Control value 0x{0:X2} starts nothing the data sheet names", value);
                    return;
                }
                if((value & 0x20) != 0)
                {
                    Single(pressure ? new[] { 0.0045, 0.0075, 0.0135, 0.0255 }[value >> 6] : 0.0045);
                    if(!newer)
                    {
                        Interrupt.Set(false);
                    }
                }
            }
        }

        protected override void Sample()
        {
            var rawTemperature = RawSearch.Find(Temperature * 160 - 8, LowestRaw, 0xFFFF, raw => Heat(raw));
            if((Registers[Control] & 0x1F) == 0x0E)
            {
                Big(Out, rawTemperature);
                Registers[Out + 2] = 0;
            }
            else
            {
                var oversampling = Bits(Control, 6, 2);
                var heat = Heat(rawTemperature);
                var raw = RawSearch.Find(Pressure * 100, 0, (1 << 16 + oversampling) - 1, up => Pascal(up, heat, oversampling));
                Big(Out, raw << 8 - oversampling, 3);
            }
            Put(Control, 5, false);
            if(!newer)
            {
                Interrupt.Set(true);
            }
        }

        // The data sheet's B5: temperature in 1/160 degree.
        private static long Heat(int raw)
        {
            var first = (raw - AC6) * (long)AC5 >> 15;
            return first + (MC << 11) / (first + MD);
        }

        private static long Pascal(int raw, long heat, int oversampling)
        {
            var b6 = heat - 4000;
            var square = b6 * b6 >> 12;
            var b3 = ((AC1 * 4L + (B2 * square >> 11) + (AC2 * b6 >> 11) << oversampling) + 2) / 4;
            var b4 = AC4 * (((AC3 * b6 >> 13) + (B1 * square >> 16) + 2 >> 2) + 32768) >> 15;
            var pressure = (raw - b3) * (50000 >> oversampling) * 2 / b4;
            var correction = ((pressure >> 8) * (pressure >> 8) * 3038 >> 16) + (-7357 * pressure >> 16);
            return pressure + (correction + 3791 >> 4);
        }

        private readonly bool newer;

        private const int Control = 0xF4;
        private const int Out = 0xF6;
        private const int LowestRaw = AC6 - 2000;                       // -140 °C; the formula has a pole below

        private const int AC1 = 7115, AC2 = -1077, AC3 = -14703, AC4 = 31656, AC5 = 32629, AC6 = 23153;
        private const int B1 = 5498, B2 = 56, MB = -32768, MC = -8711, MD = 2868;
        private static readonly int[] Calibration = { AC1, AC2, AC3, AC4, AC5, AC6, B1, B2, MB, MC, MD };
    }

    /// <summary>
    /// Bosch BMP388 and BMP390 (<c>variant: "BMP390"</c>) pressure sensors, 300 to 1250 hPa, I2C 0x76 (SDO low) or 0x77, or
    /// SPI (one dummy byte before the data of a read).
    /// <list type="bullet">
    /// <item>CHIP_ID 00 = 0x50 or 0x60; STATUS 03: cmd_rdy, drdy_press, drdy_temp (cleared by reading the data); DATA 04-09,
    /// pressure and temperature of 24 bits, low byte first; SENSORTIME 0C-0E; EVENT 10.</item>
    /// <item>PWR_CTRL 1B: press_en, temp_en, mode (sleep, forced once, normal); OSR 1C; ODR 1D: 5 ms * 2^n; CONFIG 1F: the
    /// filter; CMD 7E: 0xB6 resets.</item>
    /// <item>A measurement takes 234 µs + 392 µs + 2^osr_p * 2020 µs + 163 µs + 2^osr_t * 2020 µs. When that does not fit
    /// into the rate, conf_err is set and nothing is measured.</item>
    /// <item>INT_CTRL 19: drdy_en puts data ready on <see cref="SensorChip.Interrupt"/> and into INT_STATUS 11.</item>
    /// </list>
    /// The calibration 31-45 is made up with sizes a real part has. The FIFO is only storage. The pin stays active until the
    /// status or the data are read, latched or not.
    /// </summary>
    [Chip("BMP388", 0x77)]
    [Chip("BMP390", 0x77, "variant=BMP390")]
    public class BMP388 : RegisterChip
    {
        public BMP388(IMachine machine, string variant = "BMP388") : base(machine)
        {
            chipId = (byte)(variant.ToUpperInvariant().StartsWith("BMP390") ? 0x60 : 0x50);
            Reset();
        }

        [Measures("hPa", 300, 1250)] public double Pressure { get; set; } = 1013.25;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override void PowerOn()
        {
            Registers[0x00] = chipId;
            Registers[0x01] = 0x01;
            Registers[Status] = 0x10;
            Registers[0x06] = Registers[0x09] = 0x80;
            Registers[Event] = 0x01;
            Registers[0x15] = 0x01;
            Registers[0x17] = 0x02;
            Registers[0x18] = 0x02;
            Registers[IntControl] = 0x02;
            Registers[Oversampling] = 0x02;
            Little(0x31, T1);
            Little(0x33, T2);
            Registers[0x35] = unchecked((byte)T3);
            Little(0x36, P1);
            Little(0x38, P2);
            Registers[0x3A] = P3;
            Registers[0x3B] = P4;
            Little(0x3C, P5);
            Little(0x3E, P6);
            Registers[0x40] = unchecked((byte)P7);
            Registers[0x41] = unchecked((byte)P8);
            Little(0x42, P9);
            Registers[0x44] = P10;
            Registers[0x45] = unchecked((byte)P11);
            filled = false;
            ShowReady();
        }

        protected override bool InterruptUsed => Bit(IntControl, 6);

        protected override int SpiDummyBytes => 1;

        protected override byte ReadRegister(int register)
        {
            if(register >= SensorTime && register < SensorTime + 3)
            {
                Little(SensorTime, (int)((long)(Now * 25600) & 0xFFFFFF), 3);       // the rate is not stated in the data sheet
            }
            var value = Registers[register];
            if(register == 0x02 || register == Event || register == IntStatus)
            {
                Registers[register] &= (byte)(register == 0x02 ? 0x01 : 0x00);
                ShowReady();
            }
            else if(register >= 0x04 && register <= 0x09)
            {
                Put(Status, register < 0x07 ? 5 : 6, false);
                ShowReady();
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register == 0x7E)
            {
                if(value == 0xB6)
                {
                    Reset();
                }
                return;                                                 // 0xB0 empties the FIFO, which holds nothing
            }
            if(register < 0x15 || register > 0x1F)
            {
                return;
            }
            Registers[register] = value;
            if(register == Config)
            {
                filled = false;
            }
            else if(register == Power || register == Rate || register == Oversampling)
            {
                Start(register == Power);
            }
            ShowReady();
        }

        protected override void Sample()
        {
            var rawTemperature = RawSearch.Find(Temperature, 0, 0xFFFFFF, Celsius);
            var pressure = Bit(Power, 0) ? RawSearch.Find(Pressure * 100, 0, 0xFFFFFF, up => Pascal(up, Celsius(rawTemperature))) : Skipped;
            var temperature = Bit(Power, 1) ? rawTemperature : Skipped;
            var coefficient = (1 << Bits(Config, 1, 3)) - 1;
            filteredPressure = filled ? (filteredPressure * coefficient + pressure) / (coefficient + 1) : pressure;
            filteredTemperature = filled ? (filteredTemperature * coefficient + temperature) / (coefficient + 1) : temperature;
            filled = true;
            Little(0x04, (int)Math.Round(filteredPressure), 3);
            Little(0x07, (int)Math.Round(filteredTemperature), 3);
            Registers[Status] |= (byte)((Bit(Power, 0) ? 0x20 : 0) | (Bit(Power, 1) ? 0x40 : 0));
            if(Bit(IntControl, 6))
            {
                Registers[IntStatus] |= 0x08;
            }
            if(Period <= 0)
            {
                Registers[Power] &= 0xCF;                               // forced mode ends in sleep mode
            }
            ShowReady();
        }

        private void Start(bool asked)
        {
            var duration = 234e-6 + (Bit(Power, 0) ? 392e-6 + 2020e-6 * (1 << Math.Min(5, Bits(Oversampling, 0, 3))) : 0)
                + (Bit(Power, 1) ? 163e-6 + 2020e-6 * (1 << Math.Min(5, Bits(Oversampling, 3, 3))) : 0);
            var mode = Bits(Power, 4, 2);
            if(mode == 0 || (Registers[Power] & 0x03) == 0)
            {
                StopSampling();
            }
            else if(mode == 3)
            {
                var period = 0.005 * (1 << Math.Min(17, Bits(Rate, 0, 5)));
                Put(0x02, 2, duration > period);
                if(duration > period)
                {
                    StopSampling();
                }
                else
                {
                    Continuous(period);
                }
            }
            else if(asked)
            {
                Single(duration);
            }
        }

        private void ShowReady()
        {
            Interrupt.Set((Bit(IntControl, 6) && Bit(IntStatus, 3) && (Registers[Status] & 0x60) != 0) == Bit(IntControl, 1));
        }

        // Bosch's integer algorithm with its shifts written as powers of two: degrees.
        private static double Celsius(int raw)
        {
            var above = raw - 256.0 * T1;
            return (T2 * above * 262144 + T3 * above * above) / 4294967296 / 65536;
        }

        private static double Pascal(int raw, double celsius)
        {
            var t = celsius * 65536;
            var square = t * t;
            var cube = square * t / 16384;
            var offset = P5 * 140737488355328.0 + P8 * cube / 32 + P7 * square * 16 + P6 * t * 4194304;
            var slope = (P1 - 16384) * 70368744177664.0 + P4 * cube / 32 + P3 * square * 4 + (P2 - 16384) * t * 2097152;
            var sum = offset / 4 + slope / 16777216 * raw + (P10 * t + 65536.0 * P9) * raw / 8192 * raw / 512
                + (double)P11 * raw * raw / 65536 * raw / 128;
            return sum * 25 / 1099511627776 / 100;
        }

        private readonly byte chipId;
        private double filteredPressure, filteredTemperature;
        private bool filled;

        private const int Status = 0x03;
        private const int SensorTime = 0x0C;
        private const int Event = 0x10;
        private const int IntStatus = 0x11;
        private const int IntControl = 0x19;
        private const int Power = 0x1B;
        private const int Oversampling = 0x1C;
        private const int Rate = 0x1D;
        private const int Config = 0x1F;
        private const int Skipped = 0x800000;

        private const int T1 = 27400, T2 = 18900, T3 = -7;
        private const int P1 = -900, P2 = -1200, P3 = 35, P4 = 0, P5 = 25100, P6 = 30100, P7 = -8, P8 = -6, P9 = 13500, P10 = 25, P11 = -60;
    }

    /// <summary>
    /// Bosch BMP580, BMP581 and BMP585 (<c>variant: "BMP585"</c>) pressure sensors, 300 to 1250 hPa, I2C 0x46 (SDO low) or
    /// 0x47, or SPI. They compensate themselves.
    /// <list type="bullet">
    /// <item>CHIP_ID 01 = 0x50 or 0x51; TEMP_DATA 1D-1F 1/65536 °C, PRESS_DATA 20-22 1/64 Pa, low byte first; a value that
    /// was not measured yet is 0x7F7F7F. INT_STATUS 27 (data ready, and bit 4 after a reset) clears when it is read.
    /// STATUS 28 = 0x02.</item>
    /// <item>OSR_CONFIG 36: osr_t, osr_p, press_en; ODR_CONFIG 37: mode (standby, normal, forced once, continuous) and the
    /// rate; OSR_EFF 38: what is in use and odr_is_valid. CMD 7E: 0xB6 resets.</item>
    /// <item>INT_SOURCE 15 bit 0 with INT_CONFIG 14 puts data ready on <see cref="SensorChip.Interrupt"/>; without the
    /// source the status bit does not come either. A pulsed pin is shown as one that holds until the status is read.</item>
    /// <item>DSP_CONFIG 30 and DSP_IIR 31: the filter, when the data registers are set to show it.</item>
    /// </list>
    /// The FIFO, the out-of-range interrupt and the user memory are only storage.
    /// </summary>
    [Chip("BMP581", 0x47)]
    [Chip("BMP580", 0x47)]
    [Chip("BMP585", 0x47, "variant=BMP585")]
    public class BMP581 : RegisterChip
    {
        public BMP581(IMachine machine, string variant = "BMP581") : base(machine)
        {
            chipId = (byte)(variant.ToUpperInvariant() == "BMP585" ? 0x51 : 0x50);
            Reset();
        }

        [Measures("hPa", 300, 1250)] public double Pressure { get; set; } = 1013.25;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override void PowerOn()
        {
            Registers[0x01] = chipId;
            Registers[0x02] = 0x32;
            Registers[0x13] = 0x30;
            Registers[IntConfig] = 0x35;
            for(var i = TemperatureOut; i < PressureOut + 3; i++)
            {
                Registers[i] = 0x7F;
            }
            Registers[IntStatus] = 0x10;
            Registers[0x28] = 0x02;
            Registers[0x29] = 0x7F;
            Registers[DspConfig] = 0x03;
            Registers[Rate] = 0x70;
            filled = false;
            ShowReady();
        }

        protected override bool InterruptUsed => Bit(IntConfig, 3) && Bit(IntSource, 0);

        protected override byte ReadRegister(int register)
        {
            var value = Registers[register];
            if(register == IntStatus)
            {
                Registers[IntStatus] = 0;
                ShowReady();
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register == 0x7E)
            {
                if(value == 0xB6)
                {
                    Reset();
                }
                return;
            }
            if(register < 0x13 || register == 0x17 || register > 0x18 && register < 0x2B || register > Rate)
            {
                return;
            }
            if((register == DspConfig || register == DspFilter || register == 0x16 || register == 0x18) && Bits(Rate, 0, 2) != 0)
            {
                this.Log(LogLevel.Warning, "Register 0x{0:X2} can only be written in standby mode", register);
                return;
            }
            Registers[register] = value;
            if(register == DspFilter)
            {
                filled = false;
            }
            else if(register == Rate || register == Oversampling)
            {
                Start(register == Rate);
            }
            ShowReady();
        }

        protected override void Sample()
        {
            var temperature = Signed(Temperature * 65536, 24);
            var signed = temperature << 8 >> 8;
            var pressure = Unsigned(Pressure * 6400, 24);
            var temperatureWeight = (1 << Bits(DspFilter, 0, 3)) - 1;
            var pressureWeight = (1 << Bits(DspFilter, 3, 3)) - 1;
            filteredTemperature = filled ? (filteredTemperature * temperatureWeight + signed) / (temperatureWeight + 1) : signed;
            filteredPressure = filled ? (filteredPressure * pressureWeight + pressure) / (pressureWeight + 1) : pressure;
            filled = true;
            Little(TemperatureOut, Bit(DspConfig, 3) ? (int)Math.Round(filteredTemperature) : temperature, 3);
            if(Bit(Oversampling, 6))
            {
                Little(PressureOut, Bit(DspConfig, 5) ? (int)Math.Round(filteredPressure) : pressure, 3);
            }
            if(Bit(IntSource, 0))
            {
                Registers[IntStatus] |= 0x01;
            }
            if(Period <= 0)
            {
                Registers[Rate] &= 0xFC;                                // forced mode ends in standby mode
            }
            ShowReady();
        }

        private void Start(bool asked)
        {
            var mode = Bits(Rate, 0, 2);
            var period = 1.0 / Rates[Bits(Rate, 2, 5)];
            var valid = Duration(Bits(Oversampling, 0, 3), Bits(Oversampling, 3, 3)) <= period;
            var effective = valid ? Registers[Oversampling] & 0x3F : period <= 1.0 / 160 ? 0x00 : 0x09;
            Registers[0x38] = (byte)(effective | (valid ? 0x80 : 0));
            var duration = Duration(Bits(Oversampling, 0, 3), Bits(Oversampling, 3, 3));
            if(mode == 0)
            {
                StopSampling();
            }
            else if(mode != 2)
            {
                Continuous(mode == 1 ? period : duration);
            }
            else if(asked)
            {
                Single(duration);
            }
        }

        private double Duration(int temperature, int pressure)
        {
            return (TemperatureTimes[temperature] + (Bit(Oversampling, 6) ? PressureTimes[pressure] : 0)) / 1000;
        }

        private void ShowReady()
        {
            Interrupt.Set((Bit(IntConfig, 3) && Bit(IntSource, 0) && Bit(IntStatus, 0)) == Bit(IntConfig, 1));
        }

        private readonly byte chipId;
        private double filteredPressure, filteredTemperature;
        private bool filled;

        private const int IntConfig = 0x14;
        private const int IntSource = 0x15;
        private const int TemperatureOut = 0x1D;
        private const int PressureOut = 0x20;
        private const int IntStatus = 0x27;
        private const int DspConfig = 0x30;
        private const int DspFilter = 0x31;
        private const int Oversampling = 0x36;
        private const int Rate = 0x37;

        private static readonly double[] TemperatureTimes = { 1.0, 1.1, 1.5, 2.1, 3.3, 5.8, 10.8, 20.8 };
        private static readonly double[] PressureTimes = { 1.0, 1.7, 2.9, 5.4, 10.4, 20.4, 40.4, 80.4 };
        private static readonly double[] Rates =
        {
            240, 218.537, 199.111, 179.2, 160, 149.333, 140, 129.855, 120, 110.164, 100.299, 89.6, 80, 70, 60, 50.056,
            45.025, 40, 35, 30, 25.005, 20, 15, 10, 5, 4, 3, 2, 1, 0.5, 0.25, 0.125
        };
    }
}
