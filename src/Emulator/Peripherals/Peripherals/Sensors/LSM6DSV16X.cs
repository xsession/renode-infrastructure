//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// ST LSM6DSV16X accelerometer and gyroscope, I2C 0x6A (SA0 low) or 0x6B, or SPI. Data sheet DS13510 rev 4, ST lsm6dsv16x-pid,
    /// Linux st_lsm6dsx:
    /// <list type="bullet">
    /// <item>WHO_AM_I 0F = 0x70. FUNC_CFG_ACCESS 01: SW_POR 2 (a full reset, clears itself). IF_CFG 03: H_LACTIVE 4.
    /// INT1_CTRL 0D: INT1_DRDY_XL 0, INT1_DRDY_G 1. INT2_CTRL 0E the same for <see cref="Interrupt2"/>.</item>
    /// <item>CTRL1 10 / CTRL2 11: ODR 3..0 (off, 1.875, 7.5, 15, 30, 60, 120, 240, 480, 960, 1920, 3840, 7680 Hz), OP_MODE 6..4.
    /// CTRL3 12 (reset 0x44): BOOT 7 and SW_RESET 0 clear themselves, BDU 6, IF_INC 2. CTRL6 15: FS_G 3..0 (±125, 250, 500,
    /// 1000, 2000, 4000 for 0-4 and C: 4.375-140 m°/s per LSB). CTRL8 17: FS_XL 1..0 (±2-16 g: 0.061-0.488 mg per LSB).</item>
    /// <item>STATUS_REG 1E: XLDA 0, GDA 1, TDA 2. OUT_TEMP 20-21 (256 LSB/°C, 0 at 25 °C), OUTX_L_G 22-27, OUTX_L_A 28-2D,
    /// low byte first.</item>
    /// </list>
    /// Not found in the sources opened: how the STATUS_REG flags clear (here by reading the high byte of an output, as the LSM6
    /// model does), the SPI read bit (bit 7 as on ST's other parts), and the reset values of registers not listed above
    /// (0). The thermometer runs at the faster of the other two rates, at most 60 Hz (the sheet's refresh). FIFO, filters,
    /// the embedded functions, SFLP, the sensor hub, OIS and the analog hub are only storage.
    /// </summary>
    [Chip("LSM6DSV16X", 0x6A)]
    public class LSM6DSV16X : RegisterChip
    {
        public LSM6DSV16X(IMachine machine) : base(machine)
        {
            Interrupt2 = new GPIO();
            Reset();
        }

        public GPIO Interrupt2 { get; }

        [Measures("g", -16, 16)] public double AccelerationX { get; set; }
        [Measures("g", -16, 16)] public double AccelerationY { get; set; }
        [Measures("g", -16, 16)] public double AccelerationZ { get; set; } = 1;
        [Measures("deg/s", -4000, 4000)] public double AngularRateX { get; set; }
        [Measures("deg/s", -4000, 4000)] public double AngularRateY { get; set; }
        [Measures("deg/s", -4000, 4000)] public double AngularRateZ { get; set; }
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override bool InterruptUsed => (Registers[0x0D] & 3) != 0 && Interrupt.IsConnected || (Registers[0x0E] & 3) != 0 && Interrupt2.IsConnected;

        protected override void PowerOn()
        {
            clock.Stop();
            Registers[WhoAmI] = 0x70;
            Registers[Control3] = 0x44;
            ShowPins();
        }

        protected override int Next(int register) => Bit(Control3, 2) ? register + 1 & 0x7F : register;

        protected override int Address(byte first) => first & 0x7F;

        protected override byte ReadRegister(int register)
        {
            var value = Registers[register];
            if(register == 0x21 || register == 0x27 || register == 0x2D)
            {
                Registers[Status] &= (byte)~(register == 0x21 ? 0x04 : register == 0x27 ? 0x02 : 0x01);
                ShowPins();
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register == WhoAmI || register >= 0x1E && register <= 0x2D)
            {
                return;
            }
            if(register == 0x01 && (value & 0x04) != 0 || register == Control3 && (value & 0x01) != 0)
            {
                StopSampling();
                Reset();
                return;
            }
            Registers[register] = value;
            switch(register)
            {
            case Control3:
                Put(Control3, 7, false);
                break;
            case Control1:
            case Control2:
            case 0x0D:
            case 0x0E:
                SetRates();
                ShowPins();
                break;
            case 0x03:
                ShowPins();
                break;
            }
        }

        protected override void Sample()
        {
            if(clock.Due(0))
            {
                var perG = 1 / (0.061e-3 * (1 << Bits(Control8, 0, 2)));
                var axes = new[] { AccelerationX, AccelerationY, AccelerationZ };
                for(var i = 0; i < 3; i++)
                {
                    Little(0x28 + 2 * i, Signed(axes[i] * perG, 16));
                }
                Registers[Status] |= 0x01;
            }
            if(clock.Due(1))
            {
                var code = Bits(Control6, 0, 4);
                var milli = code <= 4 ? 4.375 * (1 << code) : code == 0xC ? 140 : 4.375;
                var rates = new[] { AngularRateX, AngularRateY, AngularRateZ };
                for(var i = 0; i < 3; i++)
                {
                    Little(0x22 + 2 * i, Signed(rates[i] / (milli / 1000), 16));
                }
                Registers[Status] |= 0x02;
            }
            if(clock.Due(2))
            {
                Little(0x20, Signed((Temperature - 25) * 256, 16));
                Registers[Status] |= 0x04;
            }
            ShowPins();
        }

        private void SetRates()
        {
            clock[0] = Rate(Bits(Control1, 0, 4));
            clock[1] = Rate(Bits(Control2, 0, 4));
            clock[2] = Math.Min(60, Math.Max(clock[0], clock[1]));
            if(clock.Fastest > 0)
            {
                Continuous(1 / clock.Fastest);
            }
            else
            {
                StopSampling();
            }
        }

        private static double Rate(int code) => code == 0 || code > 0xC ? 0 : code == 1 ? 1.875 : 7.5 * (1 << code - 2);

        private void ShowPins()
        {
            var low = Bit(0x03, 4);
            Interrupt.Set(((Registers[0x0D] & Registers[Status] & 3) != 0) != low);
            Interrupt2.Set(((Registers[0x0E] & Registers[Status] & 3) != 0) != low);
        }

        private readonly SampleClock clock = new SampleClock(3);

        private const int WhoAmI = 0x0F;
        private const int Control1 = 0x10;
        private const int Control2 = 0x11;
        private const int Control3 = 0x12;
        private const int Control6 = 0x15;
        private const int Control8 = 0x17;
        private const int Status = 0x1E;
    }
}
