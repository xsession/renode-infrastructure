//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Linq;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// What ST's motion sensors share: three axes of 16 bits, low byte first, a status with XDA-ZDA, ZYXDA and the overrun
    /// bits above them, and a sub-address whose bit 7 (bit 6 over SPI) makes it advance.
    /// </summary>
    public abstract class StAxisChip : RegisterChip
    {
        protected StAxisChip(IMachine machine) : base(machine)
        {
        }

        protected virtual bool AlwaysAdvances => false;

        protected override int Address(byte first)
        {
            advances = AlwaysAdvances || (first & 0x80) != 0;
            return first & 0x7F;
        }

        protected override int SpiAddress(byte first)
        {
            advances = AlwaysAdvances || (first & 0x40) != 0;
            return first & (AlwaysAdvances ? 0x7F : 0x3F);
        }

        protected override int Next(int register) => advances ? register + 1 & 0x7F : register;

        /// <summary>New data of one axis.</summary>
        protected void Latch(int output, int status, int axis, int value)
        {
            Little(output + 2 * axis, value);
            Put(status, 4 + axis, Bit(status, axis));
            Put(status, axis, true);
        }

        /// <summary>All axes have new data.</summary>
        protected void Latched(int status)
        {
            Put(status, 7, Bit(status, 3));
            Put(status, 3, true);
        }

        /// <summary>A register was read: the high byte of an axis clears its bits. True when that was the last one.</summary>
        protected bool Taken(int register, int output, int status)
        {
            if(register < output || register >= output + 6 || (register & 1) == (output & 1) || (Registers[status] & 0x0F) == 0)
            {
                return false;
            }
            Registers[status] &= (byte)~(0x11 << (register - output) / 2);
            if((Registers[status] & 0x07) != 0)
            {
                return false;
            }
            Registers[status] &= 0x77;
            return true;
        }

        protected static bool Within(int register, int first, int last) => register >= first && register <= last;

        private bool advances;
    }

    /// <summary>Several measurements with rates of their own in one series: it runs at the fastest rate, the others take every so many of its samples.</summary>
    public sealed class SampleClock
    {
        public SampleClock(int sources)
        {
            rates = new double[sources];
            phases = new double[sources];
        }

        public double Fastest => rates.Max();

        public double this[int source]
        {
            get => rates[source];
            set
            {
                if(rates[source] != value)
                {
                    rates[source] = value;
                    phases[source] = 0;
                }
            }
        }

        /// <summary>Ask once for each sample and source.</summary>
        public bool Due(int source)
        {
            if(rates[source] <= 0)
            {
                return false;
            }
            phases[source] += rates[source] / Fastest;
            if(phases[source] < 1 - 1e-9)
            {
                return false;
            }
            phases[source] -= 1;
            return true;
        }

        public void Stop()
        {
            Array.Clear(rates, 0, rates.Length);
            Array.Clear(phases, 0, phases.Length);
        }

        private readonly double[] rates, phases;
    }

    /// <summary>
    /// ST LIS331HH (±6/12/24 g) and H3LIS331DL (±100/200/400 g) accelerometers, I2C 0x18 (SA0 low) or 0x19, or SPI.
    /// <list type="bullet">
    /// <item>WHO_AM_I 0F = 0x32, CTRL_REG1 20 (power mode, rate, axes; 0x07 after power-on: powered down), CTRL_REG3 22
    /// (I1_CFG = 2 puts data ready on <see cref="SensorChip.Interrupt"/>, IHL inverts it), CTRL_REG4 23 (BDU, BLE, FS).</item>
    /// <item>STATUS_REG 27, OUT 28-2D: 12 bits, left-justified.</item>
    /// <item>50-1000 Hz in normal and 0.5-10 Hz in low-power mode.</item>
    /// </list>
    /// The filters, self-test and the threshold interrupts are only storage.
    /// </summary>
    public abstract class LIS331 : StAxisChip
    {
        protected LIS331(IMachine machine) : base(machine)
        {
        }

        /// <summary>g per digit of 12 bits, by FS = 0, 1, 3.</summary>
        protected abstract double Digit(int range);
        protected abstract double[] Axes { get; }

        protected override bool InterruptUsed => Bits(Control3, 0, 2) == 2 && Interrupt.IsConnected;

        protected override void PowerOn()
        {
            Registers[0x0F] = 0x32;
            Registers[Control1] = 0x07;
            Interrupt.Unset();
        }

        protected override byte ReadRegister(int register)
        {
            var value = Registers[register];
            if(Taken(register, Output, Status))
            {
                Pin();
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register < Control1 || Within(register, Status, Output + 5) || register == 0x31 || register == 0x35)
            {
                return;
            }
            Registers[register] = value;
            if(register == Control1)
            {
                var mode = Bits(Control1, 5, 3);
                var rate = mode == 1 ? new[] { 50.0, 100, 400, 1000 }[Bits(Control1, 3, 2)] : new[] { 0, 0, 0.5, 1, 2, 5, 10, 0 }[mode];
                if(rate == 0)
                {
                    StopSampling();
                }
                else
                {
                    Continuous(1 / rate);
                }
            }
            else if(register == Control2)
            {
                Put(Control2, 7, false);                                // BOOT is done at once
            }
            else if(register == Control3)
            {
                if(Converting)
                {
                    Continuous(Period);
                }
                Pin();
            }
        }

        protected override void Sample()
        {
            var digit = Digit(Bits(Control4, 4, 2));
            for(var i = 0; i < 3; i++)
            {
                if(Bit(Control1, i))
                {
                    var value = Signed(Axes[i] / digit, 12) << 4;
                    Latch(Output, Status, i, Bit(Control4, 6) ? (value & 0xFF) << 8 | value >> 8 : value);
                }
            }
            Latched(Status);
            Pin();
        }

        private void Pin()
        {
            Interrupt.Set((Bits(Control3, 0, 2) == 2 && Bit(Status, 3)) != Bit(Control3, 7));
        }

        private const int Control1 = 0x20;
        private const int Control2 = 0x21;
        private const int Control3 = 0x22;
        private const int Control4 = 0x23;
        private const int Status = 0x27;
        private const int Output = 0x28;
    }

    /// <summary>The ±6/12/24 g part of <see cref="LIS331"/>: 3, 6 and 12 mg per digit.</summary>
    [Chip("LIS331HH", 0x18)]
    public class LIS331HH : LIS331
    {
        public LIS331HH(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("g", -24, 24)] public double AccelerationX { get; set; }
        [Measures("g", -24, 24)] public double AccelerationY { get; set; }
        [Measures("g", -24, 24)] public double AccelerationZ { get; set; } = 1;

        protected override double Digit(int range) => new[] { 0.003, 0.006, 0.006, 0.012 }[range];
        protected override double[] Axes => new[] { AccelerationX, AccelerationY, AccelerationZ };
    }

    /// <summary>The ±100/200/400 g part of <see cref="LIS331"/>: 49, 98 and 195 mg per digit.</summary>
    [Chip("H3LIS331DL", 0x18)]
    public class H3LIS331DL : LIS331
    {
        public H3LIS331DL(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("g", -400, 400)] public double AccelerationX { get; set; }
        [Measures("g", -400, 400)] public double AccelerationY { get; set; }
        [Measures("g", -400, 400)] public double AccelerationZ { get; set; } = 1;

        protected override double Digit(int range) => new[] { 0.049, 0.098, 0.098, 0.195 }[range];
        protected override double[] Axes => new[] { AccelerationX, AccelerationY, AccelerationZ };
    }

    /// <summary>
    /// ST LIS2DH12 accelerometer: a <see cref="LIS3DH"/> without the ADC inputs. Its temperature (TEMP_CFG_REG 1F = 0xC0)
    /// has 10 bits of 0.25 °C in OUT_TEMP 0C-0D, 8 bits of 1 °C in low-power mode, around 25 °C.
    /// </summary>
    [Chip("LIS2DH12", 0x18)]
    public class LIS2DH12_Accelerometer : LIS3DH
    {
        public LIS2DH12_Accelerometer(IMachine machine) : base(machine)
        {
        }

        protected override byte ReadRegister(int register)
        {
            var value = base.ReadRegister(register);
            if(register == 0x0D)
            {
                Registers[StatusAux] = 0;
            }
            return value;
        }

        protected override void Sample()
        {
            var unread = Bit(StatusAux, 2);
            base.Sample();
            if(Bits(0x1F, 6, 2) == 3)
            {
                Little(0x0C, Bit(0x20, 3) ? Signed(Temperature - 25, 8) << 8 : Signed((Temperature - 25) * 4, 10) << 6);
                Registers[StatusAux] = (byte)(unread ? 0x44 : 0x04);
            }
        }

        private const int StatusAux = 0x07;
    }

    /// <summary>
    /// The accelerometer of ST's LSM303DLHC, I2C 0x19: registers and scales of the <see cref="LIS3DH"/>. WHO_AM_I reads 0x33
    /// as the part does; its data sheet does not list the register. There is no thermometer on this die: the temperature
    /// set here goes nowhere.
    /// </summary>
    [Chip("LSM303DLHC_Accelerometer", 0x19)]
    public class LSM303DLHC_Acceleration : LIS3DH
    {
        public LSM303DLHC_Acceleration(IMachine machine) : base(machine)
        {
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register >= 0x20)
            {
                base.WriteRegister(register, value);
            }
        }
    }

    /// <summary>
    /// The magnetometer of ST's LSM303DLHC, I2C 0x1E: high byte first, in the order X, Z, Y, and a gain for Z of its own.
    /// <list type="bullet">
    /// <item>CRA_REG 00 (rate 0.75-220 Hz, TEMP_EN), CRB_REG 01 (gain ±1.3 to ±8.1 G), MR_REG 02 (continuous, single,
    /// asleep after power-on), OUT 03-08: 12 bits, sign-extended; -4096 when the field is too strong.</item>
    /// <item>SR_REG 09: DRDY, also on the DRDY pin (<see cref="SensorChip.Interrupt"/>). IRA-IRC 0A-0C = "H43".</item>
    /// <item>TEMP_OUT 31-32: 12 bits, left-justified, high byte first, 8 digits/°C. The data sheet gives no offset;
    /// 20 °C is zero here.</item>
    /// </list>
    /// </summary>
    [Chip("LSM303DLHC_Magnetic", 0x1E)]
    public class LSM303DLHC_Field : RegisterChip
    {
        public LSM303DLHC_Field(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("uT", -810, 810)] public double MagneticFieldX { get; set; } = 20;
        [Measures("uT", -810, 810)] public double MagneticFieldY { get; set; }
        [Measures("uT", -810, 810)] public double MagneticFieldZ { get; set; } = -40;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override bool InterruptUsed => Interrupt.IsConnected;

        protected override void PowerOn()
        {
            Registers[0x00] = 0x10;
            Registers[0x01] = 0x20;
            Registers[Mode] = 0x03;
            Registers[0x0A] = 0x48;
            Registers[0x0B] = 0x34;
            Registers[0x0C] = 0x33;
            Interrupt.Unset();
        }

        protected override int Address(byte first) => first & 0x7F;

        protected override byte ReadRegister(int register)
        {
            if(register == Output + 5)
            {
                Registers[Status] = 0;
                Interrupt.Unset();
            }
            return Registers[register];
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register > Mode)
            {
                return;
            }
            Registers[register] = value;
            if(register == 0x01)
            {
                return;
            }
            var period = 1 / new[] { 0.75, 1.5, 3, 7.5, 15, 30, 75, 220 }[Bits(0x00, 2, 3)];
            switch(Bits(Mode, 0, 2))
            {
            case 0:
                Continuous(period);
                break;
            case 1:
                if(register == Mode)
                {
                    Single(period);
                }
                break;
            default:
                StopSampling();
                break;
            }
        }

        protected override void Sample()
        {
            var gain = Bits(0x01, 5, 3);
            double xy = new[] { 1100, 1100, 855, 670, 450, 400, 330, 230 }[gain];       // digits per gauss
            double z = new[] { 980, 980, 760, 600, 400, 355, 295, 205 }[gain];
            var digits = new[] { MagneticFieldX / 100 * xy, MagneticFieldZ / 100 * z, MagneticFieldY / 100 * xy };
            for(var i = 0; i < 3; i++)
            {
                Big(Output + 2 * i, Math.Abs(digits[i]) > 2047 ? -4096 : (int)Math.Round(digits[i]));
            }
            if(Bit(0x00, 7))
            {
                Big(0x31, Signed((Temperature - 20) * 8, 12) << 4);
            }
            if(Bits(Mode, 0, 2) == 1)
            {
                Registers[Mode] |= 0x03;
            }
            Registers[Status] = 1;
            Interrupt.Set();
        }

        private const int Mode = 0x02;
        private const int Output = 0x03;
        private const int Status = 0x09;
    }

    /// <summary>
    /// ST LIS3MDL magnetometer, I2C 0x1C (SDO low) or 0x1E, or SPI, and the magnetometer of the LSM9DS1 (usually 0x1E), which
    /// has the same registers, offsets in 05-0A and no thermometer.
    /// <list type="bullet">
    /// <item>WHO_AM_I 0F = 0x3D, CTRL_REG1 20 (0.625-80 Hz, FAST_ODR with 155-1000 Hz by the operating mode, TEMP_EN),
    /// CTRL_REG2 21 (FS ±4/8/12/16 G, SOFT_RST), CTRL_REG3 22 (continuous, single, powered down as after power-on),
    /// CTRL_REG4 23 (BLE), CTRL_REG5 24 (BDU).</item>
    /// <item>STATUS_REG 27, OUT 28-2D, TEMP_OUT 2E-2F: 8 digits/°C around 25 °C.</item>
    /// <item>The DRDY pin (<see cref="SensorChip.Interrupt"/>) follows ZYXDA. The threshold interrupt is only storage.</item>
    /// </list>
    /// After a single conversion the chip is powered down again; that the mode bits say so is an assumption.
    /// </summary>
    [Chip("LIS3MDL", 0x1C, "variant=LIS3MDL")]
    [Chip("LSM9DS1_Magnetic", 0x1E, "variant=LSM9DS1")]
    public class LIS3MDL : StAxisChip
    {
        public LIS3MDL(IMachine machine, string variant = "LIS3MDL") : base(machine)
        {
            second = variant == "LSM9DS1";
            Reset();
        }

        [Measures("uT", -1600, 1600)] public double MagneticFieldX { get; set; } = 20;
        [Measures("uT", -1600, 1600)] public double MagneticFieldY { get; set; }
        [Measures("uT", -1600, 1600)] public double MagneticFieldZ { get; set; } = -40;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override bool InterruptUsed => Interrupt.IsConnected;

        protected override void PowerOn()
        {
            Registers[0x0F] = 0x3D;
            Registers[Control1] = 0x10;
            Registers[Control3] = 0x03;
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
            if(second && Within(register, 0x05, 0x0A))
            {
                Registers[register] = value;
                return;
            }
            if(register < Control1 || Within(register, Status, 0x2F) || register == 0x31)
            {
                return;
            }
            if(register == Control2 && (value & 0x04) != 0)
            {
                StopSampling();
                Array.Clear(Registers, 0x05, Registers.Length - 0x05);
                PowerOn();
                return;
            }
            Registers[register] = value;
            if(register == Control2)
            {
                Put(Control2, 3, false);                                // REBOOT is done at once
            }
            if(register != Control1 && register != Control3)
            {
                return;
            }
            var rate = Bit(Control1, 1) ? new[] { 1000.0, 560, 300, 155 }[Bits(Control1, 5, 2)] : 0.625 * (1 << Bits(Control1, 2, 3));
            switch(Bits(Control3, 0, 2))
            {
            case 0:
                Continuous(1 / rate);
                break;
            case 1:
                if(register == Control3)
                {
                    Single(1 / rate);
                }
                break;
            default:
                StopSampling();
                break;
            }
        }

        protected override void Sample()
        {
            var range = Bits(Control2, 5, 2);
            var perGauss = second ? new[] { 1000 / 0.14, 1000 / 0.29, 1000 / 0.43, 1000 / 0.58 }[range] : new[] { 6842.0, 3421, 2281, 1711 }[range];
            var axes = new[] { MagneticFieldX, MagneticFieldY, MagneticFieldZ };
            for(var i = 0; i < 3; i++)
            {
                var offset = second ? (short)(Registers[0x05 + 2 * i] | Registers[0x06 + 2 * i] << 8) : 0;
                var value = Signed(axes[i] / 100 * perGauss - offset, 16);
                Latch(Output, Status, i, Bit(0x23, 1) ? (value & 0xFF) << 8 | value >> 8 : value);
            }
            Latched(Status);
            if(Bit(Control1, 7) && !second)
            {
                Little(0x2E, Signed((Temperature - 25) * 8, 16));
            }
            if(Bits(Control3, 0, 2) == 1)
            {
                Registers[Control3] |= 0x03;
            }
            Interrupt.Set();
        }

        private readonly bool second;

        private const int Control1 = 0x20;
        private const int Control2 = 0x21;
        private const int Control3 = 0x22;
        private const int Status = 0x27;
        private const int Output = 0x28;
    }

    /// <summary>
    /// ST LIS2MDL magnetometer, I2C 0x1E, or SPI: ±50 G in steps of 1.5 mG.
    /// <list type="bullet">
    /// <item>WHO_AM_I 4F = 0x40, CFG_REG_A 60 (continuous at 10-100 Hz, single, idle as after power-on; SOFT_RST),
    /// CFG_REG_C 62 (DRDY on the pin, <see cref="SensorChip.Interrupt"/>; BLE), OFFSET 45-4A, which is subtracted.</item>
    /// <item>STATUS 67, OUT 68-6D, TEMP_OUT 6E-6F: 8 digits/°C around 25 °C.</item>
    /// </list>
    /// A single conversion takes 10 ms here. The threshold interrupt and the filters are only storage.
    /// </summary>
    [Chip("LIS2MDL", 0x1E)]
    public class LIS2MDL : StAxisChip
    {
        public LIS2MDL(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("uT", -4915, 4915)] public double MagneticFieldX { get; set; } = 20;
        [Measures("uT", -4915, 4915)] public double MagneticFieldY { get; set; }
        [Measures("uT", -4915, 4915)] public double MagneticFieldZ { get; set; } = -40;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override bool AlwaysAdvances => true;

        protected override bool InterruptUsed => Bit(ConfigC, 0) && Interrupt.IsConnected;

        protected override void PowerOn()
        {
            Registers[0x4F] = 0x40;
            Registers[ConfigA] = 0x03;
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
            if(!Within(register, 0x45, 0x4A) && !Within(register, ConfigA, 0x63) && !Within(register, 0x65, 0x66))
            {
                return;
            }
            if(register == ConfigA && (value & 0x20) != 0)
            {
                StopSampling();
                Array.Clear(Registers, 0, Registers.Length);
                PowerOn();
                return;
            }
            Registers[register] = value;
            if(register == ConfigC && Converting && Period > 0)
            {
                Continuous(Period);
            }
            if(register != ConfigA)
            {
                return;
            }
            Put(ConfigA, 6, false);
            switch(Bits(ConfigA, 0, 2))
            {
            case 0:
                Continuous(1.0 / new[] { 10, 20, 50, 100 }[Bits(ConfigA, 2, 2)]);
                break;
            case 1:
                Single(0.01);
                break;
            default:
                StopSampling();
                break;
            }
        }

        protected override void Sample()
        {
            var axes = new[] { MagneticFieldX, MagneticFieldY, MagneticFieldZ };
            for(var i = 0; i < 3; i++)
            {
                var offset = (short)(Registers[0x45 + 2 * i] | Registers[0x46 + 2 * i] << 8);
                var value = Signed(axes[i] / 0.15 - offset, 16);
                Latch(Output, Status, i, Bit(ConfigC, 3) ? (value & 0xFF) << 8 | value >> 8 : value);
            }
            Latched(Status);
            Little(0x6E, Signed((Temperature - 25) * 8, 16));
            if(Bits(ConfigA, 0, 2) == 1)
            {
                Registers[ConfigA] |= 0x03;
            }
            if(Bit(ConfigC, 0))
            {
                Interrupt.Set();
            }
        }

        private const int ConfigA = 0x60;
        private const int ConfigC = 0x62;
        private const int Status = 0x67;
        private const int Output = 0x68;
    }
}
