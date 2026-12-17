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
    /// QST QMC5883P magnetometer, I2C 0x2C.
    /// <list type="bullet">
    /// <item>CHIPID 00 = 0x80, OUT 01-06 (16 bits, low byte first), STATUS 09 (DRDY, OVFL), CTRL1 0A (suspended as after
    /// power-on, normal at 10/50/100/200 Hz, single, continuous), CTRL2 0B (±30/12/8/2 G: 1000/2500/3750/15000
    /// digits/G; soft reset, self-test).</item>
    /// </list>
    /// Assumed, because the sources do not say it: DRDY goes when the last data byte is read, a single conversion and those
    /// of the continuous mode take 5 ms. The oversampling settings and the self-test do nothing else.
    /// </summary>
    [Chip("QMC5883P", 0x2C)]
    public class QMC5883P : RegisterChip
    {
        public QMC5883P(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("uT", -3000, 3000)] public double MagneticFieldX { get; set; } = 20;
        [Measures("uT", -3000, 3000)] public double MagneticFieldY { get; set; }
        [Measures("uT", -3000, 3000)] public double MagneticFieldZ { get; set; } = -40;

        protected override void PowerOn()
        {
            Registers[0x00] = 0x80;
        }

        protected override byte ReadRegister(int register)
        {
            if(register == 0x06)
            {
                Put(Status, 0, false);
            }
            return Registers[register];
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register < Control1 || register > Control2 && register != 0x29)
            {
                return;
            }
            if(register == Control2 && (value & 0x80) != 0)
            {
                StopSampling();
                Array.Clear(Registers, 0, Registers.Length);
                PowerOn();
                return;
            }
            Registers[register] = value;
            if(register == Control2)
            {
                Put(Control2, 6, false);
                return;
            }
            if(register != Control1)
            {
                return;
            }
            switch(Bits(Control1, 0, 2))
            {
            case 0:
                StopSampling();
                break;
            case 1:
                Continuous(1.0 / new[] { 10, 50, 100, 200 }[Bits(Control1, 2, 2)]);
                break;
            case 2:
                Single(0.005);
                break;
            case 3:
                Continuous(0.005);
                break;
            }
        }

        protected override void Sample()
        {
            var perGauss = new[] { 1000, 2500, 3750, 15000 }[Bits(Control2, 2, 2)];
            var axes = new[] { MagneticFieldX, MagneticFieldY, MagneticFieldZ };
            var overflow = false;
            for(var i = 0; i < 3; i++)
            {
                var digits = axes[i] / 100 * perGauss;
                overflow |= Math.Abs(digits) > 32767;
                Little(0x01 + 2 * i, Signed(digits, 16));
            }
            Registers[Status] = (byte)(overflow ? 0x03 : 0x01);
            if(Bits(Control1, 0, 2) == 2)
            {
                Registers[Control1] &= 0xFC;
            }
        }

        private const int Status = 0x09;
        private const int Control1 = 0x0A;
        private const int Control2 = 0x0B;
    }

    /// <summary>
    /// Melexis MLX90393 magnetometer, I2C 0x0C (breakout boards; 0x0C-0x1B by its pins and type). Every answer begins with
    /// the status byte.
    /// <list type="bullet">
    /// <item>Commands: SB 1x burst, SM 3x single measurement, RM 4x read (x: Z, Y, X, T), RR 50 and WR 60 registers, EX 80
    /// exit, HR D0 and HS E0 recall and store, RT F0 reset. SW 2x measures like a burst.</item>
    /// <item>Registers: 00 GAIN_SEL, HALLCONF; 01 BURST_DATA_RATE, TCMP_EN; 02 OSR, DIG_FILT, RES, OSR2.</item>
    /// <item>Data: high byte first, in the order T, X, Y, Z; RES 0 and 1 signed, RES 2 around 0x8000, RES 3 around 0x4000,
    /// with TCMP_EN always around 0x8000. Temperature: 46244 at 25 °C, 45.2 digits/°C.</item>
    /// <item>Conversion time from OSR, DIG_FILT, OSR2 and the axes. Data ready is on the INT pin
    /// (<see cref="SensorChip.Interrupt"/>); a read without data answers with the error bit.</item>
    /// </list>
    /// The memory holds HALLCONF 0xC and gain 7 as the only settings from the factory, an assumption. Temperature
    /// compensation, offsets, wake-up on change and SPI are not modelled.
    /// </summary>
    [Chip("MLX90393", 0x0C)]
    public class MLX90393 : CommandChip
    {
        public MLX90393(IMachine machine) : base(machine, 1)
        {
            stored[0] = 0x007C;
            Reset();
        }

        [Measures("uT", -5000, 5000)] public double MagneticFieldX { get; set; } = 20;
        [Measures("uT", -5000, 5000)] public double MagneticFieldY { get; set; }
        [Measures("uT", -5000, 5000)] public double MagneticFieldZ { get; set; } = -40;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override bool InterruptUsed => Interrupt.IsConnected;

        protected override void PowerOn()
        {
            Array.Copy(stored, registers, stored.Length);
            mode = 0;
            data = null;
            wasReset = true;
            Interrupt.Unset();
        }

        protected override void Command(int command, byte[] arguments)
        {
            axes = (command & 0x0F) != 0 ? command & 0x0F : axes;
            switch(command & 0xF0)
            {
            case 0x10:
            case 0x20:
                mode = (command & 0xF0) == 0x10 ? 0x80 : 0x40;
                data = null;
                Continuous(ConversionTime + 0.02 * (registers[1] & 0x3F));
                Reply();
                break;
            case 0x30:
                mode = 0x20;
                data = null;
                Interrupt.Unset();
                Single(ConversionTime);
                Reply();
                break;
            case 0x40:
                if(data == null)
                {
                    Reply(0x10);
                    break;
                }
                var latched = data;
                data = null;
                Interrupt.Unset();
                Reply(0, latched);
                break;
            case 0x50:
                if(arguments.Length < 1)
                {
                    Reply(0x10);
                    break;
                }
                var value = registers[arguments[0] >> 2];
                Reply(0, (byte)(value >> 8), (byte)value);
                break;
            case 0x60:
                if(arguments.Length < 3)
                {
                    Reply(0x10);
                    break;
                }
                registers[arguments[2] >> 2] = arguments[0] << 8 | arguments[1];
                Reply();
                break;
            case 0x80:
                mode = 0;
                StopSampling();
                Reply();
                break;
            case 0xD0:
                Array.Copy(stored, registers, stored.Length);
                Reply();
                break;
            case 0xE0:
                Array.Copy(registers, stored, stored.Length);
                Reply();
                break;
            case 0xF0:
                StopSampling();
                PowerOn();
                Reply();
                break;
            default:
                Reply(command == 0 ? 0 : 0x10);
                break;
            }
        }

        protected override void Sample()
        {
            var hall = (registers[0] & 0x0F) == 0x0C;
            var gain = new[] { 5, 4, 3, 2.5, 2, 5 / 3.0, 4 / 3.0, 1 }[registers[0] >> 4 & 7];
            var field = new[] { MagneticFieldX, MagneticFieldY, MagneticFieldZ };
            var answer = new List<byte>();
            if((axes & 1) != 0)
            {
                Add(answer, Unsigned(46244 + 45.2 * (Temperature - 25), 16));
            }
            for(var i = 0; i < 3; i++)
            {
                if((axes & 2 << i) == 0)
                {
                    continue;
                }
                var resolution = registers[2] >> 5 + 2 * i & 3;
                var digit = (i == 2 ? hall ? 0.242 : 0.316 : hall ? 0.150 : 0.196) * gain * (1 << resolution);
                var zero = (registers[1] & 0x0400) != 0 || resolution == 2 ? 0x8000 : resolution == 3 ? 0x4000 : 0;
                Add(answer, zero != 0 ? Unsigned(field[i] / digit + zero, 16) : Signed(field[i] / digit, 16));
            }
            data = answer.ToArray();
            if(mode == 0x20)
            {
                mode = 0;
            }
            Interrupt.Set();
        }

        private static void Add(List<byte> answer, int word)
        {
            answer.Add((byte)(word >> 8));
            answer.Add((byte)word);
        }

        private void Reply(int status = 0, params byte[] bytes)
        {
            status |= mode | (wasReset ? 0x04 : 0) | (bytes.Length > 2 ? bytes.Length / 2 - 1 : 0);
            wasReset = false;
            var answer = new byte[bytes.Length + 1];
            answer[0] = (byte)status;
            bytes.CopyTo(answer, 1);
            Answer(0, answer);
        }

        /// <summary>Seconds; the numbers agree with the table Adafruit's driver has for three axes.</summary>
        private double ConversionTime
        {
            get
            {
                var magnetic = 0.067 + 0.064 * (1 << (registers[2] & 3)) * (2 + (1 << (registers[2] >> 2 & 7)));
                var count = (axes >> 1 & 1) + (axes >> 2 & 1) + (axes >> 3 & 1);
                var thermal = (axes & 1) != 0 ? 0.067 + 0.192 * (1 << (registers[2] >> 11 & 3)) : 0;
                return (0.499 + count * magnetic + thermal) / 1000;
            }
        }

        private readonly int[] registers = new int[64];
        private readonly int[] stored = new int[64];
        private byte[] data;
        private int axes = 0x0E, mode;
        private bool wasReset;
    }

    /// <summary>
    /// Infineon TLV493D-A1B6 magnetometer, I2C 0x5E (ADDR high at power-up; 0x1F low). It has no register address: a read
    /// gives its ten bytes from the first on, a write sets its four.
    /// <list type="bullet">
    /// <item>Read: X 00 and 04 high, Y 01 and 04 low, Z 02 and 05 low (12 bits, 0.098 mT), temperature 03 high and 06 (12 bits,
    /// 1.1 °C, 340 at 25 °C), frame counter and channel (0: the data belong together) 03, power-down 05 bit 4, factory
    /// bits 07-09.</item>
    /// <item>Write: FAST, LOW, INT and parity 01, TEMP_EN (set: off), LP period and parity test 03. The factory bits have to be
    /// written back; the model warns when they or the parity are wrong.</item>
    /// <item>Modes: powered down as after power-on, fast (0.3 ms), low power (10 ms), ultra-low power (100 ms), master
    /// controlled, where a read starts the next conversion.</item>
    /// <item>The INT pulse of 1 us after each conversion is on <see cref="SensorChip.Interrupt"/>, idle high.</item>
    /// </list>
    /// The reset through the general call (address 0) does not reach a model at its own address.
    /// </summary>
    [Chip("TLV493D", 0x5E)]
    public class TLV493D : SensorChip
    {
        public TLV493D(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("uT", -130000, 130000)] public double MagneticFieldX { get; set; } = 20;
        [Measures("uT", -130000, 130000)] public double MagneticFieldY { get; set; }
        [Measures("uT", -130000, 130000)] public double MagneticFieldZ { get; set; } = -40;
        [Measures("degC", -40, 125)] public double Temperature { get; set; } = 25;

        public override void Write(byte[] bytes)
        {
            Update();
            foreach(var value in bytes)
            {
                if(written < settings.Length)
                {
                    settings[written++] = value;
                }
            }
        }

        public override byte[] Read(int count = 1)
        {
            Update();
            EndWrite();
            var answer = new byte[count];
            for(var i = 0; i < count; i++)
            {
                answer[i] = position < registers.Length ? registers[position++] : (byte)0xFF;
            }
            reading = true;
            return answer;
        }

        public override void FinishTransmission()
        {
            EndWrite();
            if(reading && Mode == 3 && !Converting)
            {
                Convert();
            }
            reading = false;
            position = 0;
        }

        protected override bool InterruptUsed => (settings[1] & 0x04) != 0 && Interrupt.IsConnected;

        protected override void PowerOn()
        {
            Array.Clear(registers, 0, registers.Length);
            Array.Clear(settings, 0, settings.Length);
            registers[5] = 0x30;
            registers[7] = 0x08;
            registers[8] = 0x5A;
            registers[9] = 0x0D;
            written = position = 0;
            reading = false;
            Interrupt.Set();
        }

        protected override void Sample()
        {
            var x = Signed(MagneticFieldX / 98, 12);
            var y = Signed(MagneticFieldY / 98, 12);
            var z = Signed(MagneticFieldZ / 98, 12);
            registers[0] = (byte)(x >> 4);
            registers[1] = (byte)(y >> 4);
            registers[2] = (byte)(z >> 4);
            registers[4] = (byte)((x & 0x0F) << 4 | y & 0x0F);
            registers[5] = (byte)(registers[5] & 0xE0 | 0x10 | z & 0x0F);
            frame = frame + 1 & 3;
            var temperature = registers[3] >> 4 << 8 | registers[6];
            if((settings[3] & 0x80) == 0)
            {
                temperature = Signed((Temperature - 25) / 1.1 + 340, 12);
            }
            registers[3] = (byte)(temperature >> 8 << 4 | frame << 2);
            registers[6] = (byte)temperature;
            if((settings[1] & 0x04) != 0)
            {
                Interrupt.Unset();
                Interrupt.Set();
            }
        }

        private int Mode => settings[1] & 0x03;

        private void Convert()
        {
            registers[3] |= 0x03;                                       // the channel being measured
            registers[5] &= 0xEF;
            Single(0.000305);
        }

        private void EndWrite()
        {
            if(written == 0)
            {
                return;
            }
            written = 0;
            if(settings[0] != 0 || (settings[1] & 0x18) != (registers[7] & 0x18) || settings[2] != registers[8]
                || (settings[3] & 0x1F) != (registers[9] & 0x1F))
            {
                this.Log(LogLevel.Warning, "The factory bits were not written back as they were read");
            }
            var ones = 0;
            foreach(var value in settings)
            {
                for(var bit = 0; bit < 8; bit++)
                {
                    ones += value >> bit & 1;
                }
            }
            if((settings[3] & 0x20) != 0 && (ones & 1) == 0)
            {
                this.Log(LogLevel.Warning, "The parity of the settings is not odd");
            }
            switch(Mode)
            {
            case 0:
                StopSampling();
                break;
            case 1:
                Continuous((settings[3] & 0x40) != 0 ? 0.01 : 0.1);
                break;
            case 2:
                Continuous(0.000305);
                break;
            case 3:
                Convert();
                break;
            }
        }

        private readonly byte[] registers = new byte[10];
        private readonly byte[] settings = new byte[4];
        private int written, position, frame;
        private bool reading;
    }

    /// <summary>
    /// MEMSIC MMC5603 magnetometer, I2C 0x30: ±30 G in 20 bits around 2^19, 16384 digits/G.
    /// <list type="bullet">
    /// <item>PRODUCT_ID 39 = 0x10. OUT 00-08: the upper 16 bits of X, Y, Z, then four more bits of each. TOUT 09: 0.8 °C per digit
    /// from -75 °C.</item>
    /// <item>CTRL0 1B: take one field (TM_M) or temperature (TM_T) measurement, SET, RESET, Cmm_freq_en; STATUS1 18 tells
    /// them done in bits 6 and 7. CTRL1 1C: bandwidth (6.6/3.5/2/1.2 ms per measurement), software reset. ODR 1A and
    /// CTRL2 1D: continuous mode, hpower with ODR 255 gives 1000 Hz.</item>
    /// </list>
    /// The control registers read 0, as on the part, where they are write-only. The self-test, automatic SET and RESET and
    /// the offset they remove are not modelled; temperature is not measured in continuous mode.
    /// </summary>
    [Chip("MMC5603", 0x30)]
    public class MMC5603 : RegisterChip
    {
        public MMC5603(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("uT", -3000, 3000)] public double MagneticFieldX { get; set; } = 20;
        [Measures("uT", -3000, 3000)] public double MagneticFieldY { get; set; }
        [Measures("uT", -3000, 3000)] public double MagneticFieldZ { get; set; } = -40;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override void PowerOn()
        {
            Registers[0x39] = 0x10;
            thermal = frequencySet = false;
        }

        protected override byte ReadRegister(int register) => register >= Rate && register <= Control2 ? (byte)0 : Registers[register];

        protected override void WriteRegister(int register, byte value)
        {
            if(register < Rate || register > 0x1E && register < 0x27 || register > 0x29)
            {
                return;
            }
            if(register == Control1 && (value & 0x80) != 0)
            {
                StopSampling();
                Array.Clear(Registers, 0, Registers.Length);
                PowerOn();
                return;
            }
            Registers[register] = value;
            if(register == Control0)
            {
                frequencySet |= (value & 0x80) != 0;
                if((value & 0x03) != 0 && Period == 0)
                {
                    thermal = (value & 0x01) == 0;
                    Registers[Status] &= (byte)(thermal ? 0x7F : 0xBF);
                    Single(MeasurementTime);
                }
            }
            if(register == Control2)
            {
                if(Bit(Control2, 4) && frequencySet && Registers[Rate] != 0)
                {
                    thermal = false;
                    Continuous(1.0 / (Bit(Control2, 7) && Registers[Rate] == 255 ? 1000 : Registers[Rate]));
                }
                else if(Period > 0)
                {
                    StopSampling();
                }
            }
        }

        protected override void Sample()
        {
            if(thermal)
            {
                Registers[0x09] = (byte)Unsigned((Temperature + 75) / 0.8, 8);
                Registers[Status] |= 0x80;
                return;
            }
            var axes = new[] { MagneticFieldX, MagneticFieldY, MagneticFieldZ };
            for(var i = 0; i < 3; i++)
            {
                var value = Unsigned(axes[i] / 100 * 16384 + (1 << 19), 20);
                Big(2 * i, value >> 4);
                Registers[6 + i] = (byte)(value << 4);
            }
            Registers[Status] |= 0x40;
        }

        private double MeasurementTime => new[] { 0.0066, 0.0035, 0.002, 0.0012 }[Bits(Control1, 0, 2)];

        private bool thermal, frequencySet;

        private const int Status = 0x18;
        private const int Rate = 0x1A;
        private const int Control0 = 0x1B;
        private const int Control1 = 0x1C;
        private const int Control2 = 0x1D;
    }

    /// <summary>
    /// TI TMAG5273 3-axis Hall sensor, I2C 0x35 in the A versions: ±40/80 mT (A1) or ±133/266 mT (A2).
    /// <list type="bullet">
    /// <item>DEVICE_ID 0D (1 or 2), MANUFACTURER_ID 0E-0F = 0x5449. DEVICE_CONFIG_1 00 (averaging), DEVICE_CONFIG_2 01 (standby,
    /// sleep, continuous, wake-up and sleep), SENSOR_CONFIG_1 02 (axes, sleep time), SENSOR_CONFIG_2 03 (angle of two
    /// axes, ranges), T_CONFIG 07. Bit 7 of a register address starts a conversion in standby.</item>
    /// <item>Results, high byte first: temperature 10-11 (17508 at 25 °C, 60.1 digits/°C), X, Y, Z 12-17, CONV_STATUS 18
    /// (result, set counter, power-on), angle 19-1A (1/16 degree), magnitude 1B.</item>
    /// <item>A conversion takes 25 us for each axis and sample and 25 us more. INT (<see cref="SensorChip.Interrupt"/>, low
    /// while active) with INT_CONFIG_1 08; with INT_MODE 1 until CONV_STATUS is read.</item>
    /// </list>
    /// Assumed: reading CONV_STATUS clears the result bit, and the magnitude is that of the upper eight bits of the two axes.
    /// The read formats with CRC, gain and offset correction, thresholds and the programmable address are only storage.
    /// </summary>
    [Chip("TMAG5273A1", 0x35, "variant=A1")]
    [Chip("TMAG5273A2", 0x35, "variant=A2")]
    public class TMAG5273 : RegisterChip
    {
        public TMAG5273(IMachine machine, string variant = "A1") : base(machine)
        {
            wide = variant == "A2";
            Reset();
        }

        [Measures("uT", -266000, 266000)] public double MagneticFieldX { get; set; } = 20;
        [Measures("uT", -266000, 266000)] public double MagneticFieldY { get; set; }
        [Measures("uT", -266000, 266000)] public double MagneticFieldZ { get; set; } = -40;
        [Measures("degC", -40, 125)] public double Temperature { get; set; } = 25;

        protected override bool InterruptUsed => Bit(InterruptConfig, 7) && Interrupt.IsConnected;

        protected override void PowerOn()
        {
            Registers[0x0C] = 0x6A;
            Registers[0x0D] = (byte)(wide ? 2 : 1);
            Registers[0x0E] = 0x49;
            Registers[0x0F] = 0x54;
            Registers[Status] = 0x10;
            Interrupt.Set();
        }

        protected override int Address(byte first)
        {
            if((first & 0x80) != 0 && Bits(Config2, 0, 2) == 0 && !Converting)
            {
                Single(ConversionTime);
            }
            return first & 0x7F;
        }

        protected override int Next(int register) => register + 1 & 0x7F;

        protected override byte ReadRegister(int register)
        {
            var value = Registers[register];
            if(register == Status)
            {
                Registers[Status] &= 0xFE;
                Interrupt.Set();
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register == Status)
            {
                Registers[Status] &= (byte)~(value & 0x10);             // POR is cleared by writing it
                return;
            }
            if(register > 0x0C)
            {
                return;
            }
            Registers[register] = value;
            if(register > 0x03 && register != 0x07 && register != InterruptConfig)
            {
                return;
            }
            switch(Bits(Config2, 0, 2))
            {
            case 2:
                Continuous(ConversionTime);
                break;
            case 3:
                var sleep = new[] { 1, 5, 10, 15, 20, 30, 50, 100, 500, 1000, 2000, 5000, 20000 }[Math.Min(12, Bits(Sensor1, 0, 4))];
                Continuous(sleep / 1000.0 + ConversionTime);
                break;
            default:
                if(Period > 0)
                {
                    StopSampling();
                }
                break;
            }
        }

        protected override void Sample()
        {
            if(Bit(0x07, 0))
            {
                Big(0x10, Signed(17508 + 60.1 * (Temperature - 25), 16));
            }
            var field = new[] { MagneticFieldX, MagneticFieldY, MagneticFieldZ };
            var digits = new double[3];
            for(var i = 0; i < 3; i++)
            {
                var high = Bit(Sensor2, i == 2 ? 0 : 1);
                var range = wide ? high ? 266 : 133 : high ? 80 : 40;
                digits[i] = Math.Max(-32768, Math.Min(32767, field[i] / 1000 / range * 32768));
                if((Channels >> i & 1) != 0)
                {
                    Big(0x12 + 2 * i, Signed(digits[i], 16));
                }
            }
            var pair = Bits(Sensor2, 2, 2);
            if(pair != 0)
            {
                var first = digits[pair == 2 ? 1 : 0];
                var second = digits[pair == 1 ? 1 : 2];
                var angle = Math.Atan2(second, first) * 180 / Math.PI;
                Big(0x19, (int)Math.Round((angle < 0 ? angle + 360 : angle) * 16));
                Registers[0x1B] = (byte)Unsigned(Math.Sqrt(first * first + second * second) / 256, 8);
            }
            Registers[Status] = (byte)((Registers[Status] & 0xE0) + 0x20 & 0xE0 | Registers[Status] & 0x1E | 1);
            if(Bit(InterruptConfig, 7) && Bits(InterruptConfig, 2, 3) == 1)
            {
                Interrupt.Unset();
            }
        }

        // codes above 7 measure X or Y and Z twice, in another order
        private int Channels
        {
            get
            {
                var code = Bits(Sensor1, 4, 4);
                return code < 8 ? code : new[] { 3, 3, 6, 5, 0, 0, 0, 0 }[code - 8];
            }
        }

        private double ConversionTime
        {
            get
            {
                var code = Bits(Sensor1, 4, 4);
                var count = Bits(0x07, 0, 1) + (code >= 8 ? 3 : (code & 1) + (code >> 1 & 1) + (code >> 2 & 1));
                return 25e-6 * (count * (1 << Math.Min(5, Bits(0x00, 2, 3))) + 1);
            }
        }

        private readonly bool wide;

        private const int Config2 = 0x01;
        private const int Sensor1 = 0x02;
        private const int Sensor2 = 0x03;
        private const int InterruptConfig = 0x08;
        private const int Status = 0x18;
    }

    /// <summary>
    /// ams AS5600 angle sensor, I2C 0x36. It has no identity register.
    /// <list type="bullet">
    /// <item>RAW ANGLE 0C-0D and ANGLE 0E-0F: 12 bits, high byte first; ANGLE begins at ZPOS 01-02 and, with MPOS 03-04 or MANG
    /// 05-06 set, spreads that part over the 4096 steps. CONF 07-08 (only the power mode has an effect: up to 100 ms
    /// between samples), ZMCO 00.</item>
    /// <item>STATUS 0B: MD magnet detected, ML too weak, MH too strong. AGC 1A, MAGNITUDE 1B-1C.</item>
    /// <item>The angle pins and BURN FF: an angle or setting that is burnt stays over a reset.</item>
    /// </list>
    /// The data sheet gives no formula for AGC and MAGNITUDE. Here AGC falls evenly from 128 (its maximum at 3.3 V) at 30 mT to
    /// 0 at 90 mT, the field the part is made for, and the magnitude is 2000 in between. The analogue and PWM output,
    /// hysteresis, filters and the watchdog are not modelled.
    /// </summary>
    [Chip("AS5600", 0x36)]
    public class AS5600 : RegisterChip
    {
        public AS5600(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("deg", 0, 360)] public double Angle { get; set; } = 45;
        /// <summary>The magnet's field at the chip.</summary>
        [Measures("mT", 0, 150)] public double FieldStrength { get; set; } = 60;

        protected override void PowerOn()
        {
            Array.Copy(burnt, Registers, burnt.Length);
            Sample();
            Continuous(SampleTime);
        }

        protected override int Address(byte first)
        {
            start = first;
            return first;
        }

        // the angles and the magnitude can be read again and again without a new address
        protected override int Next(int register)
        {
            if((start == 0x0C || start == 0x0E || start == 0x1B) && register == start + 1)
            {
                return start;
            }
            return register + 1 & 0xFF;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register == 0xFF)
            {
                if(value == 0x80)
                {
                    Registers[0x00] = (byte)Math.Min(3, Registers[0x00] + 1);
                    Array.Copy(Registers, 0, burnt, 0, 5);
                }
                else if(value == 0x40)
                {
                    Array.Copy(Registers, 5, burnt, 5, 4);
                }
                return;
            }
            if(register < 0x01 || register > 0x08)
            {
                return;
            }
            Registers[register] = (byte)((register & 1) == 1 ? value & (register == 0x07 ? 0x3F : 0x0F) : value);
            if(register == 0x08)
            {
                Continuous(SampleTime);
            }
        }

        protected override void Sample()
        {
            var detected = FieldStrength > 8;                           // below this nothing is detected, a round number
            Registers[0x0B] = (byte)((detected ? 0x20 : 0) | (FieldStrength < 30 ? 0x10 : 0) | (FieldStrength > 90 ? 0x08 : 0));
            Registers[0x1A] = (byte)Unsigned(Math.Min(128, (90 - FieldStrength) / 60 * 128), 8);
            Big(0x1B, Unsigned(FieldStrength < 30 ? 2000 * FieldStrength / 30 : FieldStrength > 90 ? 2000 * FieldStrength / 90 : 2000, 12));
            var raw = (int)Math.Round(Angle / 360 * 4096) & 0xFFF;
            Big(0x0C, raw);
            int zero = Word(0x01), stop = Word(0x03), span = Word(0x05);
            if(stop != 0)
            {
                span = stop - zero & 0xFFF;
            }
            var angle = raw - zero & 0xFFF;
            if(span != 0)
            {
                // beyond the end the nearer end holds
                angle = angle <= span ? Math.Min(4095, angle * 4096 / span) : angle - span < (4096 - span) / 2 ? 4095 : 0;
            }
            Big(0x0E, angle);
        }

        private int Word(int register) => (Registers[register] << 8 | Registers[register + 1]) & 0xFFF;

        private double SampleTime => new[] { 0.00015, 0.005, 0.02, 0.1 }[Bits(0x08, 0, 2)];

        private readonly byte[] burnt = new byte[9];
        private int start;
    }
}
