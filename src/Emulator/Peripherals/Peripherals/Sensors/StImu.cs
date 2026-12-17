//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// ST's LSM6 family of accelerometer and gyroscope, I2C 0x6A (SA0 low) or 0x6B, or SPI. The variant is the part.
    /// <list type="bullet">
    /// <item>WHO_AM_I 0F: 0x69 LSM6DS33 and LSM6DS3, 0x6A LSM6DS3TR-C and LSM6DSL, 0x6C LSM6DSO, LSM6DSOX and LSM6DSO32,
    /// 0x6B ISM330DHCX.</item>
    /// <item>CTRL1_XL 10 and CTRL2_G 11: rate 12.5-6660 Hz and full scale, off after power-on; ±4-32 g in the LSM6DSO32,
    /// ±4000 °/s in the ISM330DHCX; 1.6 Hz (LSM6DSO32: 6.5 Hz) for the accelerometer in the parts that have it.</item>
    /// <item>CTRL3_C 12: SW_RESET, BLE, IF_INC (set after power-on), H_LACTIVE. FUNC_CFG_ACCESS 01 opens the other
    /// register banks, which are only storage.</item>
    /// <item>STATUS_REG 1E (XLDA, GDA, TDA), OUT_TEMP 20-21 (256 digits/°C, 16 in the LSM6DS3 and LSM6DS33, around
    /// 25 °C), gyroscope 22-27, accelerometer 28-2D. Reading a high byte clears the flag.</item>
    /// <item>INT1 (<see cref="SensorChip.Interrupt"/>) carries data ready by INT1_CTRL 0D, INT2 by INT2_CTRL 0E.</item>
    /// </list>
    /// The thermometer runs at up to 52 Hz with the other two. FIFO, filters, self-test, the motion and step functions and
    /// the sensor hub are only storage; the settling time after switching on is one period.
    /// </summary>
    [Chip("LSM6DS33", 0x6A, "variant=LSM6DS33")]
    [Chip("LSM6DS3", 0x6A, "variant=LSM6DS3")]
    [Chip("LSM6DS3TRC", 0x6A, "variant=LSM6DS3TRC")]
    [Chip("LSM6DSL", 0x6A, "variant=LSM6DSL")]
    [Chip("LSM6DSO", 0x6A, "variant=LSM6DSO")]
    [Chip("LSM6DSOX", 0x6A, "variant=LSM6DSOX")]
    [Chip("LSM6DSO32", 0x6A, "variant=LSM6DSO32")]
    [Chip("ISM330DHCX", 0x6A, "variant=ISM330DHCX")]
    public class LSM6 : RegisterChip
    {
        public LSM6(IMachine machine, string variant = "LSM6DSOX") : base(machine)
        {
            switch(variant)
            {
            case "LSM6DS33":
            case "LSM6DS3":
                identity = 0x69;
                perDegree = 16;
                break;
            case "LSM6DS3TRC":
            case "LSM6DSL":
                identity = 0x6A;
                lowestRate = 1.6;
                break;
            case "LSM6DSO":
            case "LSM6DSOX":
                identity = 0x6C;
                lowestRate = 1.6;
                break;
            case "LSM6DSO32":
                identity = 0x6C;
                lowestRate = 6.5;
                rangeFactor = 2;
                break;
            case "ISM330DHCX":
                identity = 0x6B;
                lowestRate = 1.6;
                fastGyroscope = true;
                break;
            default:
                throw new Exceptions.ConstructionException($"{variant} is not one of the LSM6 family");
            }
            Interrupt2 = new GPIO();
            Reset();
        }

        public GPIO Interrupt2 { get; }

        [Measures("g", -32, 32)] public double AccelerationX { get; set; }
        [Measures("g", -32, 32)] public double AccelerationY { get; set; }
        [Measures("g", -32, 32)] public double AccelerationZ { get; set; } = 1;
        [Measures("deg/s", -4000, 4000)] public double AngularRateX { get; set; }
        [Measures("deg/s", -4000, 4000)] public double AngularRateY { get; set; }
        [Measures("deg/s", -4000, 4000)] public double AngularRateZ { get; set; }
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override bool InterruptUsed => Bits(Int1Control, 0, 2) != 0 && Interrupt.IsConnected
            || Bits(Int2Control, 0, 3) != 0 && Interrupt2.IsConnected;

        protected override void PowerOn()
        {
            clock.Stop();
            Array.Clear(otherBank, 0, otherBank.Length);
            Registers[0x0F] = identity;
            Registers[Control3] = 0x04;
            Interrupt.Unset();
            Interrupt2.Unset();
        }

        protected override int Next(int register) => Bit(Control3, 2) ? register + 1 & 0x7F : register;

        protected override byte ReadRegister(int register)
        {
            if(OtherBank && register != Access)
            {
                return otherBank[register];
            }
            var value = Registers[register];
            var flags = register == HighByte(0x20) ? 0x04 : register == HighByte(0x22) || register == HighByte(0x24) || register == HighByte(0x26) ? 0x02
                : register == HighByte(0x28) || register == HighByte(0x2A) || register == HighByte(0x2C) ? 0x01 : 0;
            if((Registers[Status] & flags) != 0)
            {
                Registers[Status] &= (byte)~flags;
                Pins();
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(OtherBank && register != Access)
            {
                otherBank[register] = value;
                return;
            }
            if(register == 0x0F || register >= 0x1A && register < 0x56)
            {
                return;
            }
            if(register == Control3 && (value & 0x01) != 0)
            {
                StopSampling();
                Array.Clear(Registers, 0, Registers.Length);
                PowerOn();
                return;
            }
            Registers[register] = value;
            switch(register)
            {
            case Control1:
            case Control2:
                SetRates();
                break;
            case Control3:
                Put(Control3, 7, false);                                // BOOT is done at once
                Pins();
                break;
            case Int1Control:
            case Int2Control:
                if(Converting)
                {
                    Continuous(Period);
                }
                Pins();
                break;
            }
        }

        protected override void Sample()
        {
            var order = new[] { AngularRateX, AngularRateY, AngularRateZ, AccelerationX, AccelerationY, AccelerationZ };
            if(clock.Due(0))
            {
                var digit = new[] { 0.000061, 0.000488, 0.000122, 0.000244 }[Bits(Control1, 2, 2)] * rangeFactor;
                for(var i = 3; i < 6; i++)
                {
                    Output(0x22 + 2 * i, order[i] / digit);
                }
                Put(Status, 0, true);
            }
            if(clock.Due(1))
            {
                var digit = fastGyroscope && Bit(Control2, 0) ? 0.14
                    : Bit(Control2, 1) ? 0.004375 : new[] { 0.00875, 0.0175, 0.035, 0.07 }[Bits(Control2, 2, 2)];
                for(var i = 0; i < 3; i++)
                {
                    Output(0x22 + 2 * i, order[i] / digit);
                }
                Put(Status, 1, true);
            }
            if(clock.Due(2))
            {
                Output(0x20, (Temperature - 25) * perDegree);
                Put(Status, 2, true);
            }
            if(Bit(0x0B, 7) && identity != 0x69)                        // data ready as a pulse
            {
                Pulse(Interrupt, Bits(Int1Control, 0, 2));
                Pulse(Interrupt2, Bits(Int2Control, 0, 3));
            }
            else
            {
                Pins();
            }
        }

        private void SetRates()
        {
            var acceleration = Bits(Control1, 4, 4);
            clock[0] = acceleration == 11 ? lowestRate : Rate(acceleration);
            clock[1] = Rate(Bits(Control2, 4, 4));
            clock[2] = clock[1] > 0 ? Math.Min(52, clock.Fastest) : Math.Min(52, clock[0]);
            if(clock.Fastest > 0)
            {
                Continuous(1 / clock.Fastest);
            }
            else
            {
                StopSampling();
            }
        }

        private static double Rate(int code) => new[] { 0, 12.5, 26, 52, 104, 208, 416, 833, 1666, 3333, 6666, 0, 0, 0, 0, 0 }[code];

        private void Output(int register, double digits)
        {
            if(BigEndian)
            {
                Big(register, Signed(digits, 16));
            }
            else
            {
                Little(register, Signed(digits, 16));
            }
        }

        private void Pins()
        {
            Interrupt.Set((Registers[Status] & Bits(Int1Control, 0, 2)) != 0 != Bit(Control3, 5));
            Interrupt2.Set((Registers[Status] & Bits(Int2Control, 0, 3)) != 0 != Bit(Control3, 5));
        }

        private void Pulse(GPIO pin, int flags)
        {
            if((Registers[Status] & flags) != 0)
            {
                pin.Set(!Bit(Control3, 5));
                pin.Set(Bit(Control3, 5));
            }
        }

        private int HighByte(int register) => BigEndian ? register : register + 1;

        // BLE is in the older parts only
        private bool BigEndian => (identity == 0x69 || identity == 0x6A) && Bit(Control3, 1);
        private bool OtherBank => (Registers[Access] & 0xC0) != 0;

        private readonly byte identity;
        private readonly double lowestRate, rangeFactor = 1, perDegree = 256;
        private readonly bool fastGyroscope;
        private readonly SampleClock clock = new SampleClock(3);
        private readonly byte[] otherBank = new byte[256];

        private const int Access = 0x01;
        private const int Int1Control = 0x0D;
        private const int Int2Control = 0x0E;
        private const int Control1 = 0x10;
        private const int Control2 = 0x11;
        private const int Control3 = 0x12;
        private const int Status = 0x1E;
    }

    /// <summary>
    /// Accelerometer and gyroscope of ST's LSM9DS1, I2C 0x6B (SDO_A/G high) or 0x6A, or SPI; its magnetometer is
    /// <see cref="LIS3MDL"/>.
    /// <list type="bullet">
    /// <item>WHO_AM_I 0F = 0x68, CTRL_REG1_G 10 (14.9-952 Hz, ±245/500/2000 °/s; off after power-on), CTRL_REG6_XL 20
    /// (10-952 Hz, ±2/4/8/16 g). With the gyroscope on both run at its rate.</item>
    /// <item>CTRL_REG8 22: SW_RESET, BLE, IF_ADD_INC (set after power-on), H_LACTIVE. CTRL_REG4 1E and CTRL_REG5_XL 1F
    /// enable the axes.</item>
    /// <item>STATUS_REG 17 and 27 (XLDA, GDA, TDA), OUT_TEMP 15-16 (16 digits/°C around 25 °C), gyroscope 18-1D,
    /// accelerometer 28-2D. INT1_A/G (<see cref="SensorChip.Interrupt"/>) carries data ready by INT1_CTRL 0C.</item>
    /// </list>
    /// FIFO, filters, self-test and the threshold interrupts are only storage.
    /// </summary>
    [Chip("LSM9DS1_IMU", 0x6B)]
    public class LSM9DS1_Motion : RegisterChip
    {
        public LSM9DS1_Motion(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("g", -16, 16)] public double AccelerationX { get; set; }
        [Measures("g", -16, 16)] public double AccelerationY { get; set; }
        [Measures("g", -16, 16)] public double AccelerationZ { get; set; } = 1;
        [Measures("deg/s", -2000, 2000)] public double AngularRateX { get; set; }
        [Measures("deg/s", -2000, 2000)] public double AngularRateY { get; set; }
        [Measures("deg/s", -2000, 2000)] public double AngularRateZ { get; set; }
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override bool InterruptUsed => Bits(IntControl, 0, 2) != 0 && Interrupt.IsConnected;

        protected override void PowerOn()
        {
            Registers[0x0F] = 0x68;
            Registers[0x1E] = 0x38;
            Registers[0x1F] = 0x38;
            Registers[Control8] = 0x04;
            Interrupt.Unset();
        }

        protected override int Address(byte first) => first & 0x7F;

        protected override int Next(int register) => Bit(Control8, 2) ? register + 1 & 0x7F : register;

        protected override byte ReadRegister(int register)
        {
            if(register == 0x27)
            {
                return Registers[Status];
            }
            var value = Registers[register];
            var flags = register == 0x16 ? 0x04 : register == 0x1D ? 0x02 : register == 0x2D ? 0x01 : 0;
            if((Registers[Status] & flags) != 0)
            {
                Registers[Status] &= (byte)~flags;
                Pin();
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register == 0x0F || register >= 0x14 && register < 0x1E || register >= 0x26 && register < 0x2E)
            {
                return;
            }
            if(register == Control8 && (value & 0x01) != 0)
            {
                StopSampling();
                Array.Clear(Registers, 0, Registers.Length);
                PowerOn();
                return;
            }
            Registers[register] = value;
            switch(register)
            {
            case Control1:
            case Control6:
                if(Rate > 0)
                {
                    Continuous(1 / Rate);
                }
                else
                {
                    StopSampling();
                }
                break;
            case Control8:
            case IntControl:
                Put(Control8, 7, false);
                if(Converting)
                {
                    Continuous(Period);
                }
                Pin();
                break;
            }
        }

        protected override void Sample()
        {
            var acceleration = new[] { AccelerationX, AccelerationY, AccelerationZ };
            var rate = new[] { AngularRateX, AngularRateY, AngularRateZ };
            var gyroscope = Bits(Control1, 5, 3) != 0;
            for(var i = 0; i < 3; i++)
            {
                if(Bit(0x1F, 3 + i))
                {
                    Output(0x28 + 2 * i, acceleration[i] / new[] { 0.000061, 0.000732, 0.000122, 0.000244 }[Bits(Control6, 3, 2)]);
                }
                if(gyroscope && Bit(0x1E, 3 + i))
                {
                    Output(0x18 + 2 * i, rate[i] / new[] { 0.00875, 0.0175, 0.07, 0.07 }[Bits(Control1, 3, 2)]);
                }
            }
            Output(0x15, (Temperature - 25) * 16);
            Registers[Status] |= (byte)(gyroscope ? 0x07 : 0x05);
            Pin();
        }

        private double Rate
        {
            get
            {
                var gyroscope = Bits(Control1, 5, 3);
                return gyroscope != 0 ? new[] { 0, 14.9, 59.5, 119, 238, 476, 952, 0 }[gyroscope]
                    : new[] { 0.0, 10, 50, 119, 238, 476, 952, 0 }[Bits(Control6, 5, 3)];
            }
        }

        private void Output(int register, double digits)
        {
            if(Bit(Control8, 1))
            {
                Big(register, Signed(digits, 16));
            }
            else
            {
                Little(register, Signed(digits, 16));
            }
        }

        private void Pin()
        {
            Interrupt.Set((Registers[Status] & Bits(IntControl, 0, 2)) != 0 != Bit(Control8, 5));
        }

        private const int IntControl = 0x0C;
        private const int Control1 = 0x10;
        private const int Status = 0x17;
        private const int Control6 = 0x20;
        private const int Control8 = 0x22;
    }

    /// <summary>
    /// ST L3GD20H gyroscope, I2C 0x6A (SDO low) or 0x6B, or SPI, and the gyroscope of the LSM9DS0 (usually 0x6B).
    /// <list type="bullet">
    /// <item>WHO_AM_I 0F = 0xD7 (LSM9DS0: 0xD4), CTRL1 20 (rate, PD, axes; 0x07 after power-on: powered down), CTRL3 22
    /// (data ready on INT2, which is <see cref="SensorChip.Interrupt"/> here), CTRL4 23 (±245/500/2000 °/s, BLE, BDU).</item>
    /// <item>STATUS 27, OUT 28-2D. LOW_ODR 39 of the L3GD20H: 12.5-50 Hz and SW_RES.</item>
    /// <item>OUT_TEMP 26 of the L3GD20H: -1 digit/°C, 25 °C is zero here; ST gives no zero, and its own driver counts
    /// upwards.</item>
    /// </list>
    /// FIFO, filters, self-test and the threshold interrupt are only storage.
    /// </summary>
    [Chip("L3GD20H", 0x6B, "variant=L3GD20H")]
    [Chip("LSM9DS0_Gyroscope", 0x6B, "variant=LSM9DS0")]
    public class L3GD20H : StAxisChip
    {
        public L3GD20H(IMachine machine, string variant = "L3GD20H") : base(machine)
        {
            older = variant == "LSM9DS0";
            Reset();
        }

        [Measures("deg/s", -2000, 2000)] public double AngularRateX { get; set; }
        [Measures("deg/s", -2000, 2000)] public double AngularRateY { get; set; }
        [Measures("deg/s", -2000, 2000)] public double AngularRateZ { get; set; }
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override bool InterruptUsed => Bit(Control3, 3) && Interrupt.IsConnected;

        protected override void PowerOn()
        {
            Registers[0x0F] = (byte)(older ? 0xD4 : 0xD7);
            Registers[Control1] = 0x07;
            Interrupt.Unset();
        }

        protected override byte ReadRegister(int register)
        {
            var value = Registers[register];
            if(Taken(register, Output, Status))
            {
                Interrupt.Unset();
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register < Control1 || Within(register, 0x26, Output + 5) || register == 0x2F || register == 0x31)
            {
                return;
            }
            if(register == LowRate && !older && (value & 0x04) != 0)
            {
                StopSampling();
                Array.Clear(Registers, 0, Registers.Length);
                PowerOn();
                return;
            }
            Registers[register] = value;
            switch(register)
            {
            case Control1:
            case LowRate:
                if(!Bit(Control1, 3))
                {
                    StopSampling();
                    break;
                }
                var code = Bits(Control1, 6, 2);
                var rate = older ? new[] { 95.0, 190, 380, 760 }[code]
                    : Bit(LowRate, 0) ? new[] { 12.5, 25, 50, 50 }[code] : new[] { 100.0, 200, 400, 800 }[code];
                Continuous(1 / rate);
                break;
            case Control3:
                if(Converting)
                {
                    Continuous(Period);
                }
                break;
            case 0x24:
                Put(0x24, 7, false);                                    // BOOT is done at once
                break;
            }
        }

        protected override void Sample()
        {
            var digit = new[] { 0.00875, 0.0175, 0.07, 0.07 }[Bits(Control4, 4, 2)];
            var axes = new[] { AngularRateX, AngularRateY, AngularRateZ };
            for(var i = 0; i < 3; i++)
            {
                if(Bit(Control1, older && i < 2 ? 1 - i : i))
                {
                    var value = Signed(axes[i] / digit, 16);
                    Latch(Output, Status, i, Bit(Control4, 6) ? (value & 0xFF) << 8 | value >> 8 : value);
                }
            }
            Latched(Status);
            if(!older)
            {
                Registers[0x26] = (byte)Signed(25 - Temperature, 8);
            }
            if(Bit(Control3, 3))
            {
                Interrupt.Set();
            }
        }

        private readonly bool older;

        private const int Control1 = 0x20;
        private const int Control3 = 0x22;
        private const int Control4 = 0x23;
        private const int Status = 0x27;
        private const int Output = 0x28;
        private const int LowRate = 0x39;
    }

    /// <summary>
    /// Accelerometer and magnetometer of ST's LSM9DS0, I2C 0x1D (SDO_XM high) or 0x1E, or SPI; its gyroscope is
    /// <see cref="L3GD20H"/>.
    /// <list type="bullet">
    /// <item>WHO_AM_I 0F = 0x49. CTRL_REG1_XM 20 (3.125-1600 Hz, BDU, axes; powered down after power-on), CTRL_REG2_XM 21
    /// (±2/4/6/8/16 g), CTRL_REG5_XM 24 (TEMP_EN, 3.125-100 Hz for the magnetometer), CTRL_REG6_XM 25 (±2/4/8/12 G),
    /// CTRL_REG7_XM 26 (continuous, single, powered down as after power-on).</item>
    /// <item>STATUS_REG_M 07, magnetometer 08-0D, OFFSET_M 16-1B (subtracted), STATUS_REG_A 27, accelerometer 28-2D.</item>
    /// <item>OUT_TEMP 05-06: 12 bits, 8 digits/°C; the data sheet gives no offset, 21 °C is zero here.</item>
    /// <item>CTRL_REG3_XM 22 puts data ready of either one on INT1_XM (<see cref="SensorChip.Interrupt"/>).</item>
    /// </list>
    /// FIFO, filters, self-test and the threshold interrupts are only storage.
    /// </summary>
    [Chip("LSM9DS0_Motion", 0x1D)]
    public class LSM9DS0_Motion : StAxisChip
    {
        public LSM9DS0_Motion(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("g", -16, 16)] public double AccelerationX { get; set; }
        [Measures("g", -16, 16)] public double AccelerationY { get; set; }
        [Measures("g", -16, 16)] public double AccelerationZ { get; set; } = 1;
        [Measures("uT", -1200, 1200)] public double MagneticFieldX { get; set; } = 20;
        [Measures("uT", -1200, 1200)] public double MagneticFieldY { get; set; }
        [Measures("uT", -1200, 1200)] public double MagneticFieldZ { get; set; } = -40;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override bool InterruptUsed => Bits(Control3, 1, 2) != 0 && Interrupt.IsConnected;

        protected override void PowerOn()
        {
            clock.Stop();
            Registers[0x0F] = 0x49;
            Registers[Control1] = 0x07;
            Registers[Control5] = 0x18;
            Registers[Control6] = 0x20;
            Registers[Control7] = 0x02;
            Interrupt.Unset();
        }

        protected override byte ReadRegister(int register)
        {
            var value = Registers[register];
            if(Taken(register, OutputA, StatusA) || Taken(register, OutputM, StatusM))
            {
                Pin();
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register < 0x12 || register == 0x13 || Within(register, StatusA, OutputA + 5) || register == 0x2F)
            {
                return;
            }
            Registers[register] = value;
            switch(register)
            {
            case 0x1F:
                Put(0x1F, 7, false);                                    // BOOT is done at once
                break;
            case Control1:
            case Control5:
            case Control7:
                var code = Bits(Control1, 4, 4);
                clock[0] = code == 0 || code > 10 ? 0 : 3.125 * (1 << code - 1);
                clock[1] = Bits(Control7, 0, 2) > 1 ? 0 : 3.125 * (1 << Math.Min(5, Bits(Control5, 2, 3)));
                if(clock.Fastest > 0)
                {
                    Continuous(1 / clock.Fastest);
                }
                else
                {
                    StopSampling();
                }
                break;
            case Control3:
                if(Converting)
                {
                    Continuous(Period);
                }
                Pin();
                break;
            }
        }

        protected override void Sample()
        {
            if(clock.Due(0))
            {
                var digit = new[] { 0.061, 0.122, 0.183, 0.244, 0.732, 0.732, 0.732, 0.732 }[Bits(0x21, 3, 3)] / 1000;
                var axes = new[] { AccelerationX, AccelerationY, AccelerationZ };
                for(var i = 0; i < 3; i++)
                {
                    if(Bit(Control1, i))
                    {
                        Latch(OutputA, StatusA, i, Signed(axes[i] / digit, 16));
                    }
                }
                Latched(StatusA);
            }
            if(clock.Due(1))
            {
                var digit = new[] { 0.08, 0.16, 0.32, 0.48 }[Bits(Control6, 5, 2)] / 10;    // uT
                var axes = new[] { MagneticFieldX, MagneticFieldY, MagneticFieldZ };
                for(var i = 0; i < 3; i++)
                {
                    var offset = (short)(Registers[0x16 + 2 * i] | Registers[0x17 + 2 * i] << 8);
                    Latch(OutputM, StatusM, i, Signed(axes[i] / digit - offset, 16));
                }
                Latched(StatusM);
                if(Bit(Control5, 7))
                {
                    Little(0x05, Signed((Temperature - 21) * 8, 12) << 20 >> 20);
                }
                if(Bits(Control7, 0, 2) == 1)
                {
                    Registers[Control7] |= 0x03;
                    clock[1] = 0;
                    if(clock.Fastest == 0)
                    {
                        StopSampling();
                    }
                }
            }
            Pin();
        }

        private void Pin()
        {
            Interrupt.Set(Bit(Control3, 2) && Bit(StatusA, 3) || Bit(Control3, 1) && Bit(StatusM, 3));
        }

        private readonly SampleClock clock = new SampleClock(2);

        private const int StatusM = 0x07;
        private const int OutputM = 0x08;
        private const int Control1 = 0x20;
        private const int Control3 = 0x22;
        private const int Control5 = 0x24;
        private const int Control6 = 0x25;
        private const int Control7 = 0x26;
        private const int StatusA = 0x27;
        private const int OutputA = 0x28;
    }
}
