//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// InvenSense ICM-20649 and ICM-20948 accelerometer and gyroscope, I2C 0x68 (AD0 low) or 0x69, or SPI.
    /// <list type="bullet">
    /// <item>REG_BANK_SEL 7F chooses one of four banks. Bank 0: WHO_AM_I 00 (0xE1, 0xEA), USER_CTRL 03, PWR_MGMT_1 06
    /// (DEVICE_RESET, SLEEP, which is set after power-on), PWR_MGMT_2 07 (axes off), INT_PIN_CFG 0F, INT_ENABLE_1 11 and
    /// INT_STATUS_1 1A (raw data ready).</item>
    /// <item>Data 2D-3A, high byte first: accelerometer, gyroscope, temperature (333.87 digits/°C around 21 °C).</item>
    /// <item>Bank 2: GYRO_SMPLRT_DIV 00, GYRO_CONFIG_1 01, ACCEL_SMPLRT_DIV 10-11, ACCEL_CONFIG 14: 1125 Hz divided, or
    /// 9000 and 4500 Hz without the filter (FCHOICE 0).</item>
    /// <item>Bank 3: the I2C master, see <see cref="ICM20948_Motion"/>.</item>
    /// </list>
    /// The INT1 pin (<see cref="SensorChip.Interrupt"/>) pulses with each sample, or stays with INT1_LATCH_EN until the status is
    /// read. FIFO, DMP, filters, self-test, offsets, wake-on-motion, FSYNC and the duty-cycled modes are only storage.
    /// </summary>
    public abstract class InvensenseIcm : RegisterChip
    {
        protected InvensenseIcm(IMachine machine, byte identity) : base(machine)
        {
            this.identity = identity;
            for(var i = 1; i < banks.Length; i++)
            {
                banks[i] = new byte[128];
            }
        }

        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected abstract double[] Acceleration { get; }
        protected abstract double[] AngularRate { get; }

        /// <summary>g and °/s at the setting 0 of the full scale's bits.</summary>
        protected abstract double DigitsPerG { get; }
        protected abstract double DigitsPerDegree(int range);

        protected override bool InterruptUsed => Bit(InterruptEnable, 0) && Interrupt.IsConnected;

        protected override void PowerOn()
        {
            clock.Stop();
            Registers[0x00] = identity;
            Registers[Power] = 0x41;
            for(var i = 1; i < banks.Length; i++)
            {
                Array.Clear(banks[i], 0, banks[i].Length);
            }
            banks[2][0x01] = 0x01;
            banks[2][0x14] = 0x01;
            Interrupt.Unset();
        }

        protected override int Address(byte first) => first & 0x7F;

        protected override int Next(int register) => register + 1 & 0x7F;

        protected override byte ReadRegister(int register)
        {
            var bank = Bits(BankSelect, 4, 2);
            if(bank != 0 && register != BankSelect)
            {
                return banks[bank][register];
            }
            var value = Registers[register];
            if(register == InterruptStatus || Bit(0x0F, 4) && register == 0x2D)
            {
                Registers[InterruptStatus] = 0;
                Interrupt.Set(Bit(0x0F, 7));
            }
            else if(register == 0x17)
            {
                Registers[register] = 0;                                // I2C_MST_STATUS
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            var bank = Bits(BankSelect, 4, 2);
            if(register == BankSelect)
            {
                Registers[register] = (byte)(value & 0x30);
                return;
            }
            if(bank != 0)
            {
                banks[bank][register] = value;
                if(bank == 2)
                {
                    SetRates();
                }
                else if(bank == 3)
                {
                    MasterWritten(register);
                }
                return;
            }
            if(register == 0x00 || register >= 0x17 && register < 0x66)
            {
                return;
            }
            if(register == Power && (value & 0x80) != 0)
            {
                StopSampling();
                Array.Clear(Registers, 0, Registers.Length);
                PowerOn();
                return;
            }
            Registers[register] = value;
            switch(register)
            {
            case 0x03:
                Registers[register] &= 0xF1;                            // the resets are done at once
                break;
            case Power:
            case 0x07:
            case InterruptEnable:
                SetRates();
                break;
            case 0x0F:
                Interrupt.Set(Bit(0x0F, 7));
                break;
            }
        }

        protected override void Sample()
        {
            if(clock.Due(0))
            {
                var perG = DigitsPerG / (1 << (banks[2][0x14] >> 1 & 3));
                for(var i = 0; i < 3; i++)
                {
                    Big(0x2D + 2 * i, Signed(Acceleration[i] * perG, 16));
                }
            }
            if(clock.Due(1))
            {
                var perDegree = DigitsPerDegree(banks[2][0x01] >> 1 & 3);
                for(var i = 0; i < 3; i++)
                {
                    Big(0x33 + 2 * i, Signed(AngularRate[i] * perDegree, 16));
                }
            }
            if(!Bit(Power, 3))
            {
                Big(0x39, Signed((Temperature - 21) * 333.87, 16));
            }
            MasterCycle();
            Registers[InterruptStatus] = 1;
            if(Bit(InterruptEnable, 0))
            {
                Interrupt.Set(!Bit(0x0F, 7));
                if(!Bit(0x0F, 5))
                {
                    Interrupt.Set(Bit(0x0F, 7));
                }
            }
        }

        protected virtual void MasterWritten(int register)
        {
        }

        protected virtual void MasterCycle()
        {
        }

        protected byte[] MasterBank => banks[3];

        private void SetRates()
        {
            var awake = !Bit(Power, 6);
            var acceleration = (banks[2][0x10] & 0x0F) << 8 | banks[2][0x11];
            clock[0] = !awake || Bits(0x07, 3, 3) == 7 ? 0 : (banks[2][0x14] & 1) != 0 ? 1125.0 / (1 + acceleration) : 4500;
            clock[1] = !awake || Bits(0x07, 0, 3) == 7 ? 0 : (banks[2][0x01] & 1) != 0 ? 1125.0 / (1 + banks[2][0x00]) : 9000;
            if(clock.Fastest > 0)
            {
                Continuous(1 / clock.Fastest);
            }
            else
            {
                StopSampling();
            }
        }

        private readonly byte identity;
        private readonly byte[][] banks = new byte[4][];
        private readonly SampleClock clock = new SampleClock(2);

        private const int Power = 0x06;
        private const int InterruptEnable = 0x11;
        private const int InterruptStatus = 0x1A;
        private const int BankSelect = 0x7F;
    }

    /// <summary>ICM-20649, see <see cref="InvensenseIcm"/>: ±4/8/16/30 g and ±500/1000/2000/4000 °/s. Its I2C master finds nothing.</summary>
    [Chip("ICM20649", 0x68)]
    public class ICM20649 : InvensenseIcm
    {
        public ICM20649(IMachine machine) : base(machine, 0xE1)
        {
            Reset();
        }

        [Measures("g", -30, 30)] public double AccelerationX { get; set; }
        [Measures("g", -30, 30)] public double AccelerationY { get; set; }
        [Measures("g", -30, 30)] public double AccelerationZ { get; set; } = 1;
        [Measures("deg/s", -4000, 4000)] public double AngularRateX { get; set; }
        [Measures("deg/s", -4000, 4000)] public double AngularRateY { get; set; }
        [Measures("deg/s", -4000, 4000)] public double AngularRateZ { get; set; }

        protected override double[] Acceleration => new[] { AccelerationX, AccelerationY, AccelerationZ };
        protected override double[] AngularRate => new[] { AngularRateX, AngularRateY, AngularRateZ };
        protected override double DigitsPerG => 8192;
        protected override double DigitsPerDegree(int range) => new[] { 65.5, 32.8, 16.4, 8.2 }[range];
    }

    /// <summary>
    /// ICM-20948, see <see cref="InvensenseIcm"/>: ±2/4/8/16 g and ±250/500/1000/2000 °/s, with an AK09916 magnetometer behind it.
    /// <list type="bullet">
    /// <item>The chip's own I2C master reaches it at 0x0C: with I2C_MST_EN in USER_CTRL, SLV0-SLV3 of bank 3 (03-12) read into
    /// EXT_SLV_SENS_DATA 3B.. or write with each sample, SLV4 (13-17) does one byte at a time and reports in
    /// I2C_MST_STATUS 17. Other addresses are not acknowledged.</item>
    /// <item>AK09916: WIA 00-01 = 0x48 0x09, ST1 10, data 11-16 (low byte first, 0.15 uT per digit), ST2 18, CNTL2 31
    /// (powered down, single, 10/20/50/100 Hz), CNTL3 32 (reset). A read of ST2 ends the protection of the data.</item>
    /// </list>
    /// INT_PIN_CFG BYPASS_EN, which puts the AK09916 onto the outer bus, cannot be followed: add the model AK09916 at 0x0C there.
    /// The field is given in the magnetometer's axes, of which Y and Z point against those of the other two.
    /// </summary>
    [Chip("ICM20948", 0x69)]
    public class ICM20948_Motion : InvensenseIcm
    {
        public ICM20948_Motion(IMachine machine) : base(machine, 0xEA)
        {
            Reset();
        }

        [Measures("g", -16, 16)] public double AccelerationX { get; set; }
        [Measures("g", -16, 16)] public double AccelerationY { get; set; }
        [Measures("g", -16, 16)] public double AccelerationZ { get; set; } = 1;
        [Measures("deg/s", -2000, 2000)] public double AngularRateX { get; set; }
        [Measures("deg/s", -2000, 2000)] public double AngularRateY { get; set; }
        [Measures("deg/s", -2000, 2000)] public double AngularRateZ { get; set; }
        [Measures("uT", -4900, 4900)] public double MagneticFieldX { get; set; } = 20;
        [Measures("uT", -4900, 4900)] public double MagneticFieldY { get; set; }
        [Measures("uT", -4900, 4900)] public double MagneticFieldZ { get; set; } = -40;

        protected override double[] Acceleration => new[] { AccelerationX, AccelerationY, AccelerationZ };
        protected override double[] AngularRate => new[] { AngularRateX, AngularRateY, AngularRateZ };
        protected override double DigitsPerG => 16384;
        protected override double DigitsPerDegree(int range) => new[] { 131, 65.5, 32.8, 16.4 }[range];

        protected override void PowerOn()
        {
            base.PowerOn();
            ResetMagnetometer();
        }

        protected override void MasterWritten(int register)
        {
            if(register != 0x15 || (MasterBank[0x15] & 0x80) == 0 || !Bit(0x03, 5))
            {
                return;
            }
            MasterBank[0x15] &= 0x7F;
            var found = (MasterBank[0x13] & 0x7F) == 0x0C;
            if(found && (MasterBank[0x13] & 0x80) != 0)
            {
                MasterBank[0x17] = ReadMagnetometer(MasterBank[0x14]);
            }
            else if(found)
            {
                WriteMagnetometer(MasterBank[0x14], MasterBank[0x16]);
            }
            Registers[MasterStatus] |= (byte)(found ? 0x40 : 0x50);
        }

        protected override void MasterCycle()
        {
            if(!Bit(0x03, 5))
            {
                return;
            }
            var place = 0;
            for(var slave = 0; slave < 4; slave++)
            {
                var at = 0x03 + 4 * slave;
                var control = MasterBank[at + 2];
                if((control & 0x80) == 0)
                {
                    continue;
                }
                if((MasterBank[at] & 0x7F) != 0x0C)
                {
                    Registers[MasterStatus] |= (byte)(1 << slave);
                    continue;
                }
                if((MasterBank[at] & 0x80) == 0)
                {
                    WriteMagnetometer(MasterBank[at + 1], MasterBank[at + 3]);
                    continue;
                }
                for(var i = 0; i < (control & 0x0F) && place < 24; i++)
                {
                    Registers[0x3B + place++] = ReadMagnetometer(MasterBank[at + 1] + i);
                }
            }
        }

        private void ResetMagnetometer()
        {
            Array.Clear(magnetometer, 0, magnetometer.Length);
            magnetometer[0x00] = 0x48;
            magnetometer[0x01] = 0x09;
            next = double.MaxValue;
            locked = false;
        }

        private byte ReadMagnetometer(int register)
        {
            if(Now >= next && !locked)
            {
                var axes = new[] { MagneticFieldX, MagneticFieldY, MagneticFieldZ };
                for(var i = 0; i < 3; i++)
                {
                    var value = Clamp(axes[i] / 0.15, -32752, 32752);
                    magnetometer[0x11 + 2 * i] = (byte)value;
                    magnetometer[0x12 + 2 * i] = (byte)(value >> 8);
                }
                magnetometer[0x10] = 1;
                var period = MagnetometerPeriod;
                next = period > 0 ? next + period * Math.Floor((Now - next) / period + 1) : double.MaxValue;
                if(period == 0)
                {
                    magnetometer[0x31] = 0;
                }
            }
            if(register >= magnetometer.Length)
            {
                return 0;
            }
            var answer = magnetometer[register];
            if(register >= 0x11 && register <= 0x16)
            {
                locked = true;
            }
            else if(register == 0x18)
            {
                locked = false;
                magnetometer[0x10] = 0;
            }
            return answer;
        }

        private void WriteMagnetometer(int register, byte value)
        {
            if(register == 0x32 && (value & 1) != 0)
            {
                ResetMagnetometer();
            }
            else if(register == 0x31 && magnetometer[0x31] != (value & 0x1F))
            {
                magnetometer[0x31] = (byte)(value & 0x1F);
                next = value == 0 ? double.MaxValue : Now + (value == 1 ? 0.0072 : MagnetometerPeriod);
            }
        }

        private double MagnetometerPeriod => magnetometer[0x31] == 2 ? 0.1 : magnetometer[0x31] == 4 ? 0.05 : magnetometer[0x31] == 6 ? 0.02
            : magnetometer[0x31] == 8 ? 0.01 : 0;

        private readonly byte[] magnetometer = new byte[0x40];
        private double next;
        private bool locked;

        private const int MasterStatus = 0x17;
    }
}
