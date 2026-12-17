//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Analog Devices ADXL345, ADXL343 (±2-16 g) and ADXL375 (±200 g) accelerometers, I2C 0x53 (SDO low) or 0x1D, or SPI
    /// (bit 7 reads, bit 6 makes the address advance).
    /// <list type="bullet">
    /// <item>DEVID 00 = 0xE5 in all three. BW_RATE 2C (0.1-3200 Hz, 100 Hz after power-on), POWER_CTL 2D (Measure,
    /// Sleep; standby after power-on), DATA_FORMAT 31 (range, FULL_RES, Justify, INT_INVERT).</item>
    /// <item>DATA 32-37, low byte first: 3.9 mg per digit (256 digits/g) with FULL_RES or at ±2 g, otherwise 10 bits over the
    /// range; the ADXL375 has 49 mg per digit and no ranges. OFS 1E-20: 4 of the finest digits each.</item>
    /// <item>INT_ENABLE 2E, INT_MAP 2F, INT_SOURCE 30: DATA_READY, Watermark and Overrun, on INT1
    /// (<see cref="SensorChip.Interrupt"/>) or INT2.</item>
    /// <item>FIFO_CTL 38 (bypass, FIFO and stream mode), FIFO_STATUS 39: 32 samples, the next one after DATAZ1 was read.</item>
    /// </list>
    /// Tap, activity, free fall, self-test, the trigger mode and the slower rates of sleep are only storage.
    /// </summary>
    public abstract class ADXL34x : RegisterChip
    {
        protected ADXL34x(IMachine machine) : base(machine)
        {
            Interrupt2 = new GPIO();
        }

        public GPIO Interrupt2 { get; }

        protected abstract double[] Axes { get; }

        /// <summary>g per digit in full resolution.</summary>
        protected abstract double Digit { get; }
        protected virtual bool HasRanges => true;

        protected override bool InterruptUsed => (Registers[Enable] & 0x83) != 0 && (Interrupt.IsConnected || Interrupt2.IsConnected);

        protected override void PowerOn()
        {
            samples.Clear();
            overrun = unread = false;
            Registers[0x00] = 0xE5;
            Registers[Rate] = 0x0A;
            Registers[Source] = 0x02;
            Interrupt.Unset();
            Interrupt2.Unset();
        }

        protected override int SpiAddress(byte first)
        {
            stays = (first & 0x40) == 0;
            return first & 0x3F;
        }

        protected override int SpiNext(int register) => stays ? register : register + 1 & 0x3F;

        protected override byte ReadRegister(int register)
        {
            if(register == Source)
            {
                return (byte)Sources;
            }
            if(register == FifoStatus)
            {
                return (byte)Math.Min(samples.Count, 32);
            }
            if(register < Data || register > Data + 5)
            {
                return Registers[register];
            }
            if(register == Data && samples.Count > 0)
            {
                Array.Copy(samples.Peek(), 0, Registers, Data, 6);
            }
            var value = Registers[register];
            if(register == Data + 5)
            {
                if(samples.Count > 0)
                {
                    samples.Dequeue();
                }
                overrun = unread = false;
                Pins();
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register < 0x1D || register == 0x2B || register == Source || register > Data - 1 && register != FifoControl)
            {
                return;
            }
            Registers[register] = value;
            switch(register)
            {
            case Rate:
            case Power:
            case Enable:
                if(!Bit(Power, 3))
                {
                    StopSampling();
                }
                else if(register != Enable || Period > 0)
                {
                    Continuous((1 << 15 - Bits(Rate, 0, 4)) / 3200.0);
                }
                break;
            case FifoControl:
                samples.Clear();
                break;
            }
            Pins();
        }

        protected override void Sample()
        {
            var mode = Bits(FifoControl, 6, 2);
            if(mode != 0 && samples.Count >= 32)
            {
                overrun = true;
                if(mode == 1)
                {
                    Pins();
                    return;
                }
                samples.Dequeue();
            }
            overrun |= mode == 0 && unread;
            var range = HasRanges ? Bits(Format, 0, 2) : 0;
            var full = Bit(Format, 3) || !HasRanges;
            var bits = !HasRanges ? 13 : full ? 10 + range : 10;
            var latched = new byte[6];
            for(var i = 0; i < 3; i++)
            {
                var digits = Axes[i] / Digit + 4 * (sbyte)Registers[0x1E + i];
                var value = Signed(full ? digits : digits / (1 << range), bits) << 32 - bits >> 32 - bits;
                if(Bit(Format, 2))
                {
                    value <<= 16 - bits;
                }
                latched[2 * i] = (byte)value;
                latched[2 * i + 1] = (byte)(value >> 8);
            }
            if(mode == 0)
            {
                Array.Copy(latched, 0, Registers, Data, 6);
            }
            else
            {
                samples.Enqueue(latched);
            }
            unread = true;
            Pins();
        }

        private int Sources => (Bits(FifoControl, 6, 2) == 0 ? unread : samples.Count > 0) ? 0x80 | Watermark : Watermark;

        // as the part after power-on, whose Watermark bit is set with nothing in the FIFO
        private int Watermark => (samples.Count >= Bits(FifoControl, 0, 5) ? 0x02 : 0) | (overrun ? 0x01 : 0);

        private void Pins()
        {
            var active = Sources & Registers[Enable];
            Interrupt.Set((active & ~Registers[Map]) != 0 != Bit(Format, 5));
            Interrupt2.Set((active & Registers[Map]) != 0 != Bit(Format, 5));
        }

        private readonly Queue<byte[]> samples = new Queue<byte[]>();
        private bool overrun, unread, stays;

        private const int Rate = 0x2C;
        private const int Power = 0x2D;
        private const int Enable = 0x2E;
        private const int Map = 0x2F;
        private const int Source = 0x30;
        private const int Format = 0x31;
        private const int Data = 0x32;
        private const int FifoControl = 0x38;
        private const int FifoStatus = 0x39;
    }

    /// <summary>The ±2-16 g parts of <see cref="ADXL34x"/>.</summary>
    [Chip("ADXL345", 0x53)]
    [Chip("ADXL343", 0x53)]
    public class ADXL343 : ADXL34x
    {
        public ADXL343(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("g", -16, 16)] public double AccelerationX { get; set; }
        [Measures("g", -16, 16)] public double AccelerationY { get; set; }
        [Measures("g", -16, 16)] public double AccelerationZ { get; set; } = 1;

        protected override double[] Axes => new[] { AccelerationX, AccelerationY, AccelerationZ };
        protected override double Digit => 1 / 256.0;
    }

    /// <summary>The ±200 g part of <see cref="ADXL34x"/>.</summary>
    [Chip("ADXL375", 0x53)]
    public class ADXL375 : ADXL34x
    {
        public ADXL375(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("g", -200, 200)] public double AccelerationX { get; set; }
        [Measures("g", -200, 200)] public double AccelerationY { get; set; }
        [Measures("g", -200, 200)] public double AccelerationZ { get; set; } = 1;

        protected override double[] Axes => new[] { AccelerationX, AccelerationY, AccelerationZ };
        protected override double Digit => 0.049;
        protected override bool HasRanges => false;
    }

    /// <summary>
    /// MEMSensing MSA301 (14 bits, I2C 0x26) and MSA311 (12 bits, 0x62) accelerometers.
    /// <list type="bullet">
    /// <item>PARTID 01 = 0x13 in both, OUT 02-07: low byte first, left-justified. RESRANGE 0F (±2/4/8/16 g; 8-14 bits in
    /// the MSA301), ODR 10 (1-1000 Hz, axes off), POWERMODE 11 (normal, low power, suspended).</item>
    /// <item>New data: DATAINT 0A bit 0, and the INT1 pin (<see cref="SensorChip.Interrupt"/>) with INTSET1 17 bit 4 and
    /// INTMAP1 1A bit 0. Reading the data ends it here; the part does so by itself after a fixed time.</item>
    /// <item>Soft reset through register 00.</item>
    /// </list>
    /// Suspended, with 500 Hz chosen, after power-on is an assumption. Tap, motion, orientation and free fall are only storage.
    /// </summary>
    [Chip("MSA301", 0x26, "variant=MSA301")]
    [Chip("MSA311", 0x62, "variant=MSA311")]
    public class MSA301 : RegisterChip
    {
        public MSA301(IMachine machine, string variant = "MSA301") : base(machine)
        {
            twelveBits = variant == "MSA311";
            Reset();
        }

        [Measures("g", -16, 16)] public double AccelerationX { get; set; }
        [Measures("g", -16, 16)] public double AccelerationY { get; set; }
        [Measures("g", -16, 16)] public double AccelerationZ { get; set; } = 1;

        protected override bool InterruptUsed => Bit(0x17, 4) && Bit(0x1A, 0) && Interrupt.IsConnected;

        protected override void PowerOn()
        {
            Registers[0x01] = 0x13;
            Registers[Rate] = 0x09;
            Registers[Power] = 0xC0;
            Interrupt.Unset();
        }

        protected override byte ReadRegister(int register)
        {
            var value = Registers[register];
            if(register == Data + 5)
            {
                Put(DataInterrupt, 0, false);
                Interrupt.Unset();
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register == 0x00)
            {
                if((value & 0x24) != 0)
                {
                    StopSampling();
                    Array.Clear(Registers, 0, Registers.Length);
                    PowerOn();
                }
                return;
            }
            if(register < Range)
            {
                return;
            }
            Registers[register] = value;
            if(register != Rate && register != Power && register != 0x17 && register != 0x1A)
            {
                return;
            }
            if(Bits(Power, 6, 2) > 1)
            {
                StopSampling();
            }
            else
            {
                Continuous(1 / new[] { 1, 1.95, 3.9, 7.81, 15.63, 31.25, 62.5, 125, 250, 500, 1000 }[Math.Min(10, Bits(Rate, 0, 4))]);
            }
        }

        protected override void Sample()
        {
            var bits = twelveBits ? 12 : 14 - 2 * Bits(Range, 2, 2);
            var perG = (1 << bits - 2) >> Bits(Range, 0, 2);
            var axes = new[] { AccelerationX, AccelerationY, AccelerationZ };
            for(var i = 0; i < 3; i++)
            {
                if(!Bit(Rate, 7 - i))
                {
                    Little(Data + 2 * i, Signed(axes[i] * perG, bits) << 16 - bits);
                }
            }
            if(Bit(0x17, 4))
            {
                Put(DataInterrupt, 0, true);
                Interrupt.Set(Bit(0x1A, 0));
            }
        }

        private readonly bool twelveBits;

        private const int Data = 0x02;
        private const int DataInterrupt = 0x0A;
        private const int Range = 0x0F;
        private const int Rate = 0x10;
        private const int Power = 0x11;
    }

    /// <summary>
    /// What NXP's MMA8451 and FXOS8700 share: the accelerometer.
    /// <list type="bullet">
    /// <item>CTRL_REG1 2A: active, F_READ (high bytes only), rate 1.56-800 Hz; registers other than that bit and the reset
    /// take writes in standby only, as the data sheet demands. CTRL_REG2 2B bit 6 resets.</item>
    /// <item>STATUS 00 (ZYXDR, overrun), OUT 01-06: 14 bits, left-justified, high byte first; XYZ_DATA_CFG 0E: ±2/4/8 g;
    /// SYSMOD 0B, INT_SOURCE 0C. Data ready by CTRL_REG4 2D on INT1 (<see cref="SensorChip.Interrupt"/>) or INT2 by
    /// CTRL_REG5 2E, active low unless CTRL_REG3 2C says otherwise.</item>
    /// </list>
    /// The FIFO, offsets, auto-sleep and the orientation, motion and tap functions are only storage.
    /// </summary>
    public abstract class NxpAccelerometer : RegisterChip
    {
        protected NxpAccelerometer(IMachine machine, byte identity) : base(machine)
        {
            this.identity = identity;
            Interrupt2 = new GPIO();
        }

        public GPIO Interrupt2 { get; }

        protected abstract double[] Acceleration { get; }

        protected override bool InterruptUsed => Bit(Control4, 0) && (Interrupt.IsConnected || Interrupt2.IsConnected);

        protected override void PowerOn()
        {
            Registers[0x0D] = identity;
            Pins();
        }

        protected override int Next(int register)
        {
            if(register >= 1 && register <= 6 && Bit(Control1, 1))
            {
                return register >= 5 ? AfterAcceleration : register + 2;
            }
            return register == 6 ? AfterAcceleration : register + 1 & 0x7F;
        }

        protected virtual int AfterAcceleration => 0;

        protected override byte ReadRegister(int register)
        {
            if(register == 0x0B)
            {
                return (byte)(Bit(Control1, 0) ? 1 : 0);
            }
            if(register == 0x0C)
            {
                return (byte)(Bit(Status, 3) ? 1 : 0);
            }
            var value = Registers[register];
            Taken(register, 0x01, Status);
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register < 0x09 || register > 0x0A && register < 0x0E || register == 0x16 || register == 0x22)
            {
                return;
            }
            if(register == Control2 && (value & 0x40) != 0)
            {
                StopSampling();
                Array.Clear(Registers, 0, Registers.Length);
                PowerOn();
                return;
            }
            if(Bit(Control1, 0) && (register != Control1 || (value & 1) != 0))
            {
                if(Registers[register] != value)
                {
                    this.Log(LogLevel.Warning, "Register 0x{0:X2} is written while the chip is active: ignored", register);
                }
                return;
            }
            Registers[register] = value;
            if(register == Control1)
            {
                if(Bit(Control1, 0))
                {
                    Continuous(RateFactor / new[] { 800, 400, 200, 100, 50, 12.5, 6.25, 1.5625 }[Bits(Control1, 3, 3)]);
                }
                else
                {
                    StopSampling();
                }
            }
            Pins();
        }

        /// <summary>How many times longer than by the rate table a sample takes.</summary>
        protected virtual double RateFactor => 1;

        protected override void Sample()
        {
            Latch(0x01, Status, Array.ConvertAll(Acceleration, g => Signed(g * (4096 >> Math.Min(2, Bits(0x0E, 0, 2))), 14) << 2));
            Pins();
        }

        protected void Latch(int output, int status, int[] values)
        {
            for(var i = 0; i < 3; i++)
            {
                Big(output + 2 * i, values[i]);
            }
            Registers[status] = (byte)((Registers[status] & 0x0F) << 4 | 0x0F);
        }

        /// <summary>The high byte of an axis clears its flags.</summary>
        protected void Taken(int register, int output, int status)
        {
            if(register < output || register > output + 5 || (register & 1) != (output & 1) || Registers[status] == 0)
            {
                return;
            }
            Registers[status] &= (byte)~(0x11 << (register - output) / 2);
            if((Registers[status] & 0x07) == 0)
            {
                Registers[status] = 0;
                Pins();
            }
        }

        private void Pins()
        {
            var active = Bit(Control4, 0) && DataReady;
            var high = Bit(0x2C, 1);
            Interrupt.Set((active && Bit(0x2E, 0)) == high);
            Interrupt2.Set((active && !Bit(0x2E, 0)) == high);
        }

        protected virtual bool DataReady => Bit(Status, 3);

        private readonly byte identity;

        private const int Status = 0x00;
        private const int Control1 = 0x2A;
        private const int Control2 = 0x2B;
        private const int Control4 = 0x2D;
    }

    /// <summary>NXP MMA8451 accelerometer, I2C 0x1D (SA0 high) or 0x1C: WHO_AM_I 0D = 0x1A, see <see cref="NxpAccelerometer"/>.</summary>
    [Chip("MMA8451", 0x1D)]
    public class MMA8451 : NxpAccelerometer
    {
        public MMA8451(IMachine machine) : base(machine, 0x1A)
        {
            Reset();
        }

        [Measures("g", -8, 8)] public double AccelerationX { get; set; }
        [Measures("g", -8, 8)] public double AccelerationY { get; set; }
        [Measures("g", -8, 8)] public double AccelerationZ { get; set; } = 1;

        protected override double[] Acceleration => new[] { AccelerationX, AccelerationY, AccelerationZ };
    }

    /// <summary>
    /// NXP FXOS8700 accelerometer and magnetometer, I2C 0x1F (SA1 = SA0 = 1) or 0x1C-0x1E: WHO_AM_I 0D = 0xC7, the accelerometer
    /// of <see cref="NxpAccelerometer"/> and
    /// <list type="bullet">
    /// <item>M_CTRL_REG1 5B: accelerometer, magnetometer or both, which halves the rates. M_DR_STATUS 32, M_OUT 33-38:
    /// 0.1 uT per digit, high byte first. M_CTRL_REG2 5C hyb_autoinc_mode: 0x33 follows 0x06.</item>
    /// <item>TEMP 51: 0.96 °C per digit, 8 bits, while the magnetometer runs; the data sheet calls it uncalibrated.</item>
    /// </list>
    /// The magnetic offsets, minimum, maximum and interrupts are only storage.
    /// </summary>
    [Chip("FXOS8700", 0x1F)]
    public class FXOS8700 : NxpAccelerometer
    {
        public FXOS8700(IMachine machine) : base(machine, 0xC7)
        {
            Reset();
        }

        [Measures("g", -8, 8)] public double AccelerationX { get; set; }
        [Measures("g", -8, 8)] public double AccelerationY { get; set; }
        [Measures("g", -8, 8)] public double AccelerationZ { get; set; } = 1;
        [Measures("uT", -1200, 1200)] public double MagneticFieldX { get; set; } = 20;
        [Measures("uT", -1200, 1200)] public double MagneticFieldY { get; set; }
        [Measures("uT", -1200, 1200)] public double MagneticFieldZ { get; set; } = -40;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override double[] Acceleration => new[] { AccelerationX, AccelerationY, AccelerationZ };

        protected override int AfterAcceleration => Bit(0x5C, 5) ? MagneticOutput : 0;

        protected override double RateFactor => Bits(Mode, 0, 2) == 3 ? 2 : 1;

        protected override bool DataReady => base.DataReady || Bit(MagneticStatus, 3);

        protected override byte ReadRegister(int register)
        {
            var value = base.ReadRegister(register);
            Taken(register, MagneticOutput, MagneticStatus);
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register < MagneticStatus || register > 0x3E && register != 0x51)
            {
                base.WriteRegister(register, value);
            }
        }

        protected override void Sample()
        {
            if(Bits(Mode, 0, 1) == 1)
            {
                Latch(MagneticOutput, MagneticStatus, Array.ConvertAll(new[] { MagneticFieldX, MagneticFieldY, MagneticFieldZ }, v => Signed(v * 10, 16)));
                Registers[0x51] = (byte)Signed(Temperature / 0.96, 8);
            }
            if(Bits(Mode, 0, 2) != 1)
            {
                base.Sample();
            }
        }

        private const int MagneticStatus = 0x32;
        private const int MagneticOutput = 0x33;
        private const int Mode = 0x5B;
    }

    /// <summary>
    /// NXP FXAS21002C gyroscope, I2C 0x21 (SA0 high) or 0x20.
    /// <list type="bullet">
    /// <item>WHO_AM_I 0C = 0xD7, CTRL_REG0 0D (±2000/1000/500/250 °/s), CTRL_REG1 13 (standby, ready, active; 12.5-800 Hz;
    /// reset), CTRL_REG2 14 (data ready on INT1, which is <see cref="SensorChip.Interrupt"/>, or INT2).</item>
    /// <item>STATUS 00, OUT 01-06: 16 bits, high byte first, 7.8125 m°/s per digit at ±250 °/s. INT_SOURCE_FLAG 0B.
    /// TEMP 12: 1 °C per digit.</item>
    /// <item>The first data come 60 ms and a period after standby, 5 ms and a period after ready.</item>
    /// </list>
    /// FIFO, filters, self-test and the rate threshold are only storage.
    /// </summary>
    [Chip("FXAS21002", 0x21)]
    public class FXAS21002 : RegisterChip
    {
        public FXAS21002(IMachine machine) : base(machine)
        {
            Interrupt2 = new GPIO();
            Reset();
        }

        public GPIO Interrupt2 { get; }

        [Measures("deg/s", -2000, 2000)] public double AngularRateX { get; set; }
        [Measures("deg/s", -2000, 2000)] public double AngularRateY { get; set; }
        [Measures("deg/s", -2000, 2000)] public double AngularRateZ { get; set; }
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override bool InterruptUsed => Bit(Control2, 2) && (Interrupt.IsConnected || Interrupt2.IsConnected);

        protected override void PowerOn()
        {
            Registers[0x0C] = 0xD7;
            Pins();
        }

        protected override int Next(int register) => register == 6 ? Bit(0x15, 3) ? 1 : 0 : register + 1 & 0x7F;

        protected override byte ReadRegister(int register)
        {
            if(register == 0x0B)
            {
                return (byte)(Bit(Status, 3) ? 1 : 0);
            }
            var value = Registers[register];
            if(register == 1 || register == 3 || register == 5)
            {
                Registers[Status] &= (byte)~(0x11 << register / 2);
                if((Registers[Status] & 0x07) == 0)
                {
                    Registers[Status] = 0;
                    Pins();
                }
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register < 0x09 || register > 0x09 && register < 0x0D || register == 0x0F || register == 0x12)
            {
                return;
            }
            if(register == Control1)
            {
                if((value & 0x40) != 0)
                {
                    StopSampling();
                    Array.Clear(Registers, 0, Registers.Length);
                    PowerOn();
                    return;
                }
                var before = Bits(Control1, 0, 2);
                Registers[Control1] = value;
                if((value & 0x03) < 2)
                {
                    StopSampling();
                }
                else if(before > 1)
                {
                    Continuous(SamplePeriod);
                }
                else
                {
                    Single((before == 0 ? 0.06 : 0.005) + SamplePeriod);
                }
                return;
            }
            Registers[register] = value;
            Pins();
        }

        protected override void Sample()
        {
            var digit = 0.0625 / (1 << Bits(0x0D, 0, 2));
            var axes = new[] { AngularRateX, AngularRateY, AngularRateZ };
            for(var i = 0; i < 3; i++)
            {
                Big(1 + 2 * i, Signed(axes[i] / digit, 16));
            }
            Registers[Status] = (byte)((Registers[Status] & 0x0F) << 4 | 0x0F);
            Registers[0x12] = (byte)Signed(Temperature, 8);
            if(Period == 0)
            {
                Continuous(SamplePeriod);
            }
            Pins();
        }

        private double SamplePeriod => 1 / new[] { 800, 400, 200, 100, 50, 25, 12.5, 12.5 }[Bits(Control1, 2, 3)];

        private void Pins()
        {
            var active = Bit(Control2, 2) && Bit(Status, 3);
            var high = Bit(Control2, 1);
            Interrupt.Set((active && Bit(Control2, 3)) == high);
            Interrupt2.Set((active && !Bit(Control2, 3)) == high);
        }

        private const int Status = 0x00;
        private const int Control1 = 0x13;
        private const int Control2 = 0x14;
    }
}
