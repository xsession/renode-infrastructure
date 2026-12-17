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
    /// Infineon DPS310, 300 to 1200 hPa, and Goertek SPA06-003 (<c>variant: "SPA06_003"</c>), 300 to 1100 hPa; I2C 0x76
    /// (SDO low) or 0x77, or SPI.
    /// <list type="bullet">
    /// <item>ID 0D = 0x10 or 0x11. PSR 00-02 and TMP 03-05, 24 bits, high byte first, scaled by the oversampling's factor.
    /// Coefficients 10-21 (SPA06: two more, to 24), sizes a real part has, not those of one part.</item>
    /// <item>MEAS_CFG 08: one measurement or the background modes; sensor ready after 12 ms, coefficients after 40 ms;
    /// the ready bits clear when their result is read. PRS_CFG 06 and TMP_CFG 07: rate and oversampling. RESET 0C.</item>
    /// <item>CFG_REG 09 puts data ready on <see cref="SensorChip.Interrupt"/> and into INT_STS 0A, which clears when read.
    /// The shift bits have to be set above 8 times oversampling: without them the model only warns.</item>
    /// </list>
    /// The FIFO is only storage. In the background modes both values come at the faster of the two rates. TMP_EXT is not
    /// looked at.
    /// </summary>
    [Chip("DPS310", 0x77)]
    [Chip("SPA06_003", 0x77, "variant=SPA06_003")]
    public class DPS310 : RegisterChip
    {
        public DPS310(IMachine machine, string variant = "DPS310") : base(machine)
        {
            newer = variant.ToUpperInvariant().StartsWith("SPA06");
            Reset();
        }

        [Measures("hPa", 300, 1100)] public double Pressure { get; set; } = 1013.25;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override void PowerOn()
        {
            Registers[0x0D] = (byte)(newer ? 0x11 : 0x10);
            Registers[0x0B] = 0x01;
            Registers[0x28] = 0x80;
            Registers[0x10] = C0 >> 4;
            Registers[0x11] = (C0 & 0x0F) << 4 | C1 >> 8 & 0x0F;
            Registers[0x12] = C1 & 0xFF;
            Big(0x13, C00 << 4 | C10 >> 16 & 0x0F, 3);
            Big(0x16, C10 & 0xFFFF);
            Big(0x18, C01);
            Big(0x1A, C11);
            Big(0x1C, C20);
            Big(0x1E, C21);
            Big(0x20, C30);
            if(newer)
            {
                Big(0x22, (C31 & 0xFFF) << 12 | C40 & 0xFFF, 3);
            }
            started = Now;
            ShowReady();
        }

        protected override bool InterruptUsed => (Registers[Config] & 0x30) != 0;

        protected override byte ReadRegister(int register)
        {
            if(register == Measure)
            {
                var up = Now - started;
                Put(Measure, 6, up >= 0.012);
                Put(Measure, 7, up >= 0.040);
            }
            var value = Registers[register];
            if(register < 0x06)
            {
                Put(Measure, register < 0x03 ? 4 : 5, false);
            }
            else if(register == IntStatus)
            {
                Registers[IntStatus] = 0;
                ShowReady();
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register == 0x0C)
            {
                if((value & 0x0F) == 0x09)
                {
                    Reset();
                }
            }
            else if(register == Measure)
            {
                Registers[Measure] = (byte)(Registers[Measure] & 0xF0 | value & 0x07);
                Start(true);
            }
            else if(register == PressureConfig || register == TemperatureConfig || register == Config)
            {
                Registers[register] = value;
                Start(false);
                ShowReady();
            }
        }

        protected override void Sample()
        {
            var mode = Bits(Measure, 0, 3);
            var temperature = Scaled(TemperatureConfig, 3, (Temperature - C0 * 0.5) / C1);
            if((mode & 2) != 0)
            {
                Big(0x03, temperature & 0xFFFFFF, 3);
                Put(Measure, 5, true);
                Put(IntStatus, 1, Bit(Config, 5));
            }
            if((mode & 1) != 0)
            {
                var t = temperature / (double)Scale(TemperatureConfig);
                // The result falls as the raw value rises.
                var raw = RawSearch.Find(Pressure * 100, -0x800000, 0x7FFFFF, p => Pascal(p / (double)Scale(PressureConfig), t));
                if(Bits(PressureConfig, 0, 4) > 3 && !Bit(Config, 2))
                {
                    this.Log(LogLevel.Warning, "More than 8 times oversampling needs the shift bit in CFG_REG");
                }
                Big(0x00, raw & 0xFFFFFF, 3);
                Put(Measure, 4, true);
                Put(IntStatus, 0, Bit(Config, 4));
            }
            if(Period <= 0)
            {
                Registers[Measure] &= 0xF8;
            }
            ShowReady();
        }

        private void Start(bool asked)
        {
            var mode = Bits(Measure, 0, 3);
            if(mode >= 5)
            {
                Continuous(1 / Math.Max((mode & 1) != 0 ? Rate(PressureConfig) : 0, (mode & 2) != 0 ? Rate(TemperatureConfig) : 0));
            }
            else if(mode == 1 || mode == 2)
            {
                if(asked)
                {
                    Single(Times[Bits(mode == 1 ? PressureConfig : TemperatureConfig, 0, 3)] / 1000);
                }
            }
            else
            {
                StopSampling();
            }
        }

        private double Rate(int register)
        {
            var code = newer ? Bits(register, 4, 4) : Bits(register, 4, 3);
            return code < 8 ? 1 << code : SlowAndFast[code - 8];
        }

        private int Scale(int register) => Scales[Bits(register, 0, 3)];

        private int Scaled(int register, int shiftBit, double value)
        {
            if(Bits(register, 0, 4) > 3 && !Bit(Config, shiftBit))
            {
                this.Log(LogLevel.Warning, "More than 8 times oversampling needs the shift bit in CFG_REG");
            }
            return Clamp(value * Scale(register), -0x800000, 0x7FFFFF);
        }

        private double Pascal(double p, double t)
        {
            return C00 + p * (C10 + p * (C20 + p * (C30 + (newer ? p * C40 : 0)))) + t * C01
                + t * p * (C11 + p * (C21 + (newer ? p * C31 : 0)));
        }

        private void ShowReady()
        {
            Interrupt.Set((Registers[IntStatus] != 0) == Bit(Config, 7));
        }

        private readonly bool newer;
        private double started;

        private const int PressureConfig = 0x06;
        private const int TemperatureConfig = 0x07;
        private const int Measure = 0x08;
        private const int Config = 0x09;
        private const int IntStatus = 0x0A;

        private const int C0 = 205, C1 = -263;
        private const int C00 = 80500, C10 = -56300, C20 = -10600, C30 = -1480;
        private const int C01 = -2170, C11 = 1390, C21 = 170, C31 = -45, C40 = 60;

        private static readonly int[] Scales = { 524288, 1572864, 3670016, 7864320, 253952, 516096, 1040384, 2088960 };
        private static readonly double[] Times = { 3.6, 5.2, 8.4, 14.8, 27.6, 53.2, 104.4, 206.8 };
        private static readonly double[] SlowAndFast = { 25.0 / 16, 25.0 / 8, 25.0 / 4, 25.0 / 2, 25, 50, 100, 200 };
    }
}
