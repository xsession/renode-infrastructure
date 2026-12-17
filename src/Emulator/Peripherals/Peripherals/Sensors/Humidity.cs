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
    /// What the HTU21D, the Si7021 and the humidity die of the MS8607 share: commands of one byte at I2C 0x40, E5/F5 measure
    /// humidity, E3/F3 temperature, E6/E7 the user register, FE resets; CRC-8 with polynomial 0x31 from 0. The two lowest
    /// bits of a result tell what it is. The commands that hold the clock answer at once: the bus cannot be held here.
    /// </summary>
    public abstract class HoldMasterHumidityChip : CommandChip
    {
        protected HoldMasterHumidityChip(IMachine machine) : base(machine, 1, 0x31, 0x00)
        {
        }

        protected override void PowerOn()
        {
            user = UserDefault;
        }

        protected override void Command(int command, byte[] arguments)
        {
            switch(command)
            {
            case 0xE5:
            case 0xF5:
                AnswerWords(command == 0xE5 ? 0 : HumidityTime, Result((RelativeHumidity + 6) / 125, HumidityBits) | 2);
                break;
            case 0xE3:
            case 0xF3:
                if(TemperatureBits > 0)
                {
                    AnswerWords(command == 0xE3 ? 0 : TemperatureTime, Result((Celsius + 46.85) / 175.72, TemperatureBits));
                }
                break;
            case 0xE6:
                if(arguments.Length > 0)
                {
                    user = user & ~UserWritable | arguments[0] & UserWritable;
                }
                break;
            case 0xE7:
                Answer(0, (byte)user);
                break;
            case 0xFE:
                var heater = user & 0x04;
                Reset();
                user |= KeepsHeater ? heater : 0;
                break;
            default:
                this.Log(LogLevel.Warning, "Unknown command 0x{0:X2}", command);
                Silence();
                break;
            }
        }

        protected static int Result(double share, int bits) => Unsigned(share * 65536, 16) & ~((1 << 16 - bits) - 1) & 0xFFFC;

        protected abstract double RelativeHumidity { get; }
        protected abstract double Celsius { get; }
        protected abstract int UserDefault { get; }
        protected abstract double HumidityTime { get; }
        protected abstract double TemperatureTime { get; }
        protected virtual bool KeepsHeater => true;
        protected virtual int UserWritable => 0x87;

        /// <summary>The user register's bits 7 and 0.</summary>
        protected int Resolution => user >> 6 & 2 | user & 1;
        protected virtual int HumidityBits => new[] { 12, 8, 10, 11 }[Resolution];
        protected virtual int TemperatureBits => new[] { 14, 12, 13, 11 }[Resolution];

        private int user;
    }

    /// <summary>
    /// TE Connectivity HTU21D humidity (0 to 100 %) and temperature (-40 to 125 °C) sensor, I2C 0x40.
    /// <para>Sleeps until a command; humidity takes 14 ms and temperature 44 ms at the highest resolution. User register
    /// 0x02 after a reset. No identity.</para>
    /// The temperature coefficient of the humidity (-0.15 %/°C), the heater's warmth and the battery bit are not modelled.
    /// </summary>
    [Chip("HTU21D", 0x40)]
    public class HTU21D : HoldMasterHumidityChip
    {
        public HTU21D(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("degC", -40, 125)] public double Temperature { get; set; } = 25;
        [Measures("%", 0, 100)] public double Humidity { get; set; } = 50;

        protected override double RelativeHumidity => Humidity;
        protected override double Celsius => Temperature;
        protected override int UserDefault => 0x02;
        protected override double HumidityTime => new[] { 0.014, 0.002, 0.004, 0.007 }[Resolution];
        protected override double TemperatureTime => new[] { 0.044, 0.011, 0.022, 0.006 }[Resolution];
    }

    /// <summary>
    /// Silicon Labs Si7021 humidity (0 to 100 %) and temperature (-40 to 125 °C) sensor, I2C 0x40.
    /// <list type="bullet">
    /// <item>As the HTU21D, and: a humidity measurement also measures the temperature, which E0 reads without measuring (no
    /// CRC); together 17 ms. User register 0x3A after a reset, heater current 51/11.</item>
    /// <item>Serial number FA 0F and FC C9, whose first byte is 0x15 for the Si7021; firmware 84 B8 = 0x20.</item>
    /// </list>
    /// The heater's warmth and the supply bit are not modelled.
    /// </summary>
    [Chip("SI7021", 0x40)]
    public class SI7021 : HoldMasterHumidityChip
    {
        public SI7021(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("degC", -40, 125)] public double Temperature { get; set; } = 25;
        [Measures("%", 0, 100)] public double Humidity { get; set; } = 50;

        protected override void PowerOn()
        {
            base.PowerOn();
            heater = last = 0;
        }

        protected override void Command(int command, byte[] arguments)
        {
            var argument = arguments.Length > 0 ? arguments[0] : -1;
            switch(command)
            {
            case 0xE5:
            case 0xF5:
            case 0xE3:
            case 0xF3:
                last = Result((Temperature + 46.85) / 175.72, TemperatureBits);
                base.Command(command, arguments);
                break;
            case 0xE0:
                Answer(0, (byte)(last >> 8), (byte)last);
                break;
            case 0x51:
                heater = argument < 0 ? heater : argument & 0x0F;
                break;
            case 0x11:
                Answer(0, (byte)heater);
                break;
            case 0xFA when argument == 0x0F:
                var bytes = new List<byte>();
                var sent = new List<byte>();
                foreach(var value in new byte[] { 0x1A, 0x2B, 0x3C, 0x4D })
                {
                    sent.Add(value);
                    bytes.Add(value);
                    bytes.Add(Crc8(sent, 0x31, 0x00));
                }
                Answer(0, bytes.ToArray());
                break;
            case 0xFC when argument == 0xC9:
                Answer(0, 0x15, 0xFF, Crc8(new byte[] { 0x15, 0xFF }, 0x31, 0x00), 0xFF, 0xFF, Crc8(new byte[] { 0x15, 0xFF, 0xFF, 0xFF }, 0x31, 0x00));
                break;
            case 0x84 when argument == 0xB8:
                Answer(0, 0x20);
                break;
            default:
                base.Command(command, arguments);
                break;
            }
        }

        protected override double RelativeHumidity => Humidity;
        protected override double Celsius => Temperature;
        protected override int UserDefault => 0x3A;
        protected override int UserWritable => 0xBF;
        protected override bool KeepsHeater => false;
        protected override double HumidityTime => new[] { 0.010, 0.0026, 0.0037, 0.0058 }[Resolution] + TemperatureTime;
        protected override double TemperatureTime => new[] { 0.007, 0.0024, 0.004, 0.0015 }[Resolution];

        private int heater, last;
    }

    /// <summary>
    /// TE Connectivity HTU31D humidity (0 to 100 %) and temperature (-40 to 125 °C) sensor, I2C 0x40 or 0x41 (ADD high).
    /// <para>Commands of one byte whose lowest bit does not matter: 0x40 with the two resolutions converts, 1.6 to 12.1 ms for
    /// the temperature and 1 to 7.8 ms more for the humidity; 00 reads both, 10 the humidity, 0A the serial number, 08 the
    /// diagnostic byte, 04 and 02 switch the heater, 1E resets. CRC-8 with polynomial 0x31 from 0.</para>
    /// The heater's warmth and the resolution's noise are not modelled.
    /// </summary>
    [Chip("HTU31", 0x40)]
    [Chip("HTU31D", 0x40)]
    public class HTU31 : CommandChip
    {
        public HTU31(IMachine machine) : base(machine, 1, 0x31, 0x00)
        {
            Reset();
        }

        [Measures("degC", -40, 125)] public double Temperature { get; set; } = 25;
        [Measures("%", 0, 100)] public double Humidity { get; set; } = 50;

        protected override void PowerOn()
        {
            temperature = humidity = 0;
            heater = false;
        }

        protected override void Command(int command, byte[] arguments)
        {
            command &= 0xFE;
            if((command & 0xE0) == 0x40)
            {
                Silence();
                Single(new[] { 0.0016, 0.0031, 0.0061, 0.0121 }[command >> 1 & 3] + new[] { 0.0010, 0.0020, 0.0039, 0.0078 }[command >> 3 & 3]);
                return;
            }
            switch(command)
            {
            case 0x00:
                AnswerWords(0, temperature, humidity);
                break;
            case 0x10:
                AnswerWords(0, humidity);
                break;
            case 0x0A:
                var serial = new byte[] { 0x01, 0x23, 0x45 };
                Answer(0, serial[0], serial[1], serial[2], Crc8(serial, 0x31, 0x00));
                break;
            case 0x08:
                var state = new[] { (byte)(heater ? 1 : 0) };
                Answer(0, state[0], Crc8(state, 0x31, 0x00));
                break;
            case 0x04:
            case 0x02:
                heater = command == 0x04;
                break;
            case 0x1E:
                Reset();
                break;
            default:
                Silence();
                break;
            }
        }

        protected override void Sample()
        {
            temperature = Unsigned((Temperature + 40) / 165 * 65535, 16);
            humidity = Unsigned(Humidity / 100 * 65535, 16);
        }

        private int temperature, humidity;
        private bool heater;
    }

    /// <summary>
    /// ASAIR AHT20 and its relatives DHT20, AM2301B and AM2315C: humidity (0 to 100 %) and temperature (-40 to 85 °C; 80 °C for
    /// some), I2C 0x38.
    /// <para>AC 33 00 measures in 80 ms; every read gives the status (bit 7 busy, bit 3 calibrated), 20 bits of humidity, 20 bits
    /// of temperature and a CRC-8 (polynomial 0x31 from 0xFF). 71 puts the status first as well, BE or E1 initialises, BA
    /// resets, 1B, 1C and 1E are accepted.</para>
    /// A new part is calibrated after power-on: the status is 0x18, as the DHT20's data sheet wants it. The data sheets only say
    /// to wait 80 ms for a measurement; here it is done after 75 ms.
    /// </summary>
    [Chip("AHT20", 0x38)]
    [Chip("DHT20", 0x38)]
    [Chip("AM2301B", 0x38)]
    [Chip("AM2315C", 0x38)]
    public class AHT20 : SensorChip
    {
        public AHT20(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;
        [Measures("%", 0, 100)] public double Humidity { get; set; } = 50;

        public override void Write(byte[] data)
        {
            written.AddRange(data);
        }

        public override byte[] Read(int count = 1)
        {
            Execute();
            Update();
            var frame = new byte[7];
            frame[0] = (byte)(0x18 | (Converting ? 0x80 : 0));
            result.CopyTo(frame, 1);
            frame[6] = Crc8(frame[..6], 0x31, 0xFF);
            var answer = new byte[count];
            for(var i = 0; i < count; i++)
            {
                answer[i] = position < frame.Length ? frame[position++] : (byte)0xFF;
            }
            return answer;
        }

        public override void FinishTransmission()
        {
            Execute();
            position = 0;
        }

        protected override void PowerOn()
        {
            written.Clear();
            result = new byte[5];
            position = 0;
        }

        protected override void Sample()
        {
            var humidity = Unsigned(Humidity / 100 * (1 << 20), 20);
            var temperature = Unsigned((Temperature + 50) / 200 * (1 << 20), 20);
            result = new[] { (byte)(humidity >> 12), (byte)(humidity >> 4), (byte)(humidity << 4 | temperature >> 16), (byte)(temperature >> 8), (byte)temperature };
        }

        private void Execute()
        {
            if(written.Count == 0)
            {
                return;
            }
            var command = written.ToArray();
            written.Clear();
            position = 0;
            Update();
            switch(command[0])
            {
            case 0xAC when command.Length >= 3 && command[1] == 0x33:
                Single(0.075);
                break;
            case 0xBA:
                Reset();
                break;
            case 0x71:
            case 0xBE:
            case 0xE1:
            case 0x1B:
            case 0x1C:
            case 0x1E:
                break;
            default:
                this.Log(LogLevel.Warning, "Unknown command 0x{0:X2}", command[0]);
                break;
            }
        }

        private readonly List<byte> written = new List<byte>();
        private byte[] result;
        private int position;
    }

    /// <summary>
    /// Aosong AM2320, AM2321 and AM2315: humidity (0 to 99.9 %) and temperature (-40 to 80 °C; the AM2315 to 125 °C) in steps of
    /// 0.1, I2C 0x5C, with frames like Modbus and their CRC-16.
    /// <para>03, first register, count asks for registers, 1.5 ms later the answer can be read: 03, count, the bytes, CRC low
    /// byte first. Registers 00-01 humidity, 02-03 temperature (bit 15 is the sign), 08 to 0E identity, 0F status, 10 to 13
    /// for the user, which 10 writes. Errors answer 0x80 to 0x84.</para>
    /// <para>The chip measures after power-on and then after each answer: an answer has the values of the time of the one before.
    /// </para>
    /// The chip sleeps and does not acknowledge the first access, which only wakes it. Here it is always awake, because a
    /// controller does not pass on an address without data. It may be read every 2 s at most, which is not enforced. The time
    /// of a measurement and the identity are not in the data sheet: 10 ms and zeros.
    /// </summary>
    [Chip("AM2320", 0x5C)]
    [Chip("AM2321", 0x5C)]
    [Chip("AM2315", 0x5C)]
    public class AM2320 : SensorChip
    {
        public AM2320(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("degC", -40, 80)] public double Temperature { get; set; } = 25;
        [Measures("%", 0, 99.9)] public double Humidity { get; set; } = 50;

        public override void Write(byte[] data)
        {
            written.AddRange(data);
        }

        public override byte[] Read(int count = 1)
        {
            Execute();
            Update();
            var answer = new byte[count];
            for(var i = 0; i < count; i++)
            {
                answer[i] = Now >= readyAt && position < reply.Length ? reply[position++] : (byte)0xFF;
            }
            if(reply.Length > 0 && position == reply.Length && !Converting)
            {
                reply = new byte[0];
                Single(MeasuringTime);
            }
            return answer;
        }

        public override void FinishTransmission()
        {
            Execute();
        }

        protected override void PowerOn()
        {
            written.Clear();
            Array.Clear(registers, 0, registers.Length);
            reply = new byte[0];
            Single(MeasuringTime);
        }

        protected override void Sample()
        {
            var humidity = Unsigned(Humidity * 10, 15);
            var temperature = Unsigned(Math.Abs(Temperature) * 10, 15) | (Temperature < 0 ? 0x8000 : 0);
            new[] { (byte)(humidity >> 8), (byte)humidity, (byte)(temperature >> 8), (byte)temperature }.CopyTo(registers, 0);
        }

        private void Execute()
        {
            if(written.Count == 0)
            {
                return;
            }
            var frame = written.ToArray();
            written.Clear();
            Update();
            if(frame.Length < 3)
            {
                return;                                                 // only to wake it
            }
            var (first, count) = (frame[1], frame[2]);
            if(frame[0] == 0x03)
            {
                if(first >= registers.Length)
                {
                    Reply(0x81);
                }
                else if(count > 10 || first + count > registers.Length)
                {
                    Reply(0x82);
                }
                else
                {
                    var answer = new byte[2 + count];
                    (answer[0], answer[1]) = (0x03, count);
                    Array.Copy(registers, first, answer, 2, count);
                    Reply(answer);
                }
            }
            else if(frame[0] == 0x10)
            {
                var crc = frame.Length == count + 5 ? Crc16(frame[..^2]) : -1;
                if(crc != (frame[^2] | frame[^1] << 8))
                {
                    Reply(0x83);
                }
                else if(first < 0x0F || first + count > 0x14 || first == 0x0F && count > 1)
                {
                    Reply(0x84);
                }
                else
                {
                    Array.Copy(frame, 3, registers, first, count);
                    Reply(0x10, first, count);
                }
            }
            else
            {
                Reply(0x80);
            }
        }

        private void Reply(params byte[] bytes)
        {
            var crc = Crc16(bytes);
            reply = new byte[bytes.Length + 2];
            bytes.CopyTo(reply, 0);
            reply[^2] = (byte)crc;
            reply[^1] = (byte)(crc >> 8);
            position = 0;
            readyAt = Now + 0.0015;
        }

        private static int Crc16(byte[] data)
        {
            var crc = 0xFFFF;
            foreach(var value in data)
            {
                crc ^= value;
                for(var bit = 0; bit < 8; bit++)
                {
                    crc = (crc & 1) != 0 ? crc >> 1 ^ 0xA001 : crc >> 1;
                }
            }
            return crc;
        }

        private readonly byte[] registers = new byte[0x20];
        private readonly List<byte> written = new List<byte>();
        private byte[] reply = new byte[0];
        private int position;
        private double readyAt;

        private const double MeasuringTime = 0.010;
    }

    /// <summary>
    /// TI HDC1008 and HDC1080: humidity (0 to 100 %) and temperature (-40 to 125 °C), I2C 0x40; the HDC1008 also 0x41 to 0x43.
    /// <list type="bullet">
    /// <item>Temperature 00, humidity 01 (14 bits on the left), configuration 02 = 0x1000, serial number FB to FD, identity
    /// FE = 0x5449 and FF = 0x1000 (HDC1008) or 0x1050 (HDC1080).</item>
    /// <item>Sleeps. Writing the pointer 00 or 01 starts the measurement: with MODE both, and the pointer goes from one result to
    /// the other, else the one. 6.35 ms (3.65 with 11 bits) and 6.5 ms (3.85 with 11, 2.5 with 8 bits). A result that is not ready
    /// is not acknowledged, here 0xFFFF.</item>
    /// <item><see cref="SensorChip.Interrupt"/> is the DRDYn pin of the HDC1008, low from a result until it is read.</item>
    /// </list>
    /// The heater's warmth and the battery bit are not modelled.
    /// </summary>
    [Chip("HDC1008", 0x40, "variant=HDC1008")]
    [Chip("HDC1080", 0x40)]
    public class HDC1080 : WordChip
    {
        public HDC1080(IMachine machine, string variant = "HDC1080") : base(machine)
        {
            identity = variant == "HDC1008" ? 0x1000 : 0x1050;
            Reset();
        }

        [Measures("degC", -40, 125)] public double Temperature { get; set; } = 25;
        [Measures("%", 0, 100)] public double Humidity { get; set; } = 50;

        protected override bool InterruptUsed => true;

        protected override void PowerOn()
        {
            Registers[Config] = 0x1000;
            Registers[0xFB] = 0x0123;
            Registers[0xFC] = 0x4567;
            Registers[0xFD] = 0x8980;
            Registers[0xFE] = 0x5449;
            Registers[0xFF] = identity;
            Interrupt.Set(true);
        }

        protected override int Address(byte first)
        {
            if(first <= 1)
            {
                var both = (Registers[Config] & 0x1000) != 0;
                measures = both ? 3 : 1 << first;
                Interrupt.Set(true);
                Single(((measures & 1) != 0 ? (Registers[Config] & 0x0400) != 0 ? 0.00365 : 0.00635 : 0)
                    + ((measures & 2) != 0 ? new[] { 0.0065, 0.00385, 0.0025, 0.0065 }[Registers[Config] >> 8 & 3] : 0));
            }
            return first;
        }

        protected override int Next(int register) => register == 0 ? 1 : register;

        protected override int ReadRegister(int register)
        {
            if(register > 1)
            {
                return Registers[register];
            }
            if(Converting)
            {
                return 0xFFFF;
            }
            Interrupt.Set(true);
            return Registers[register];
        }

        protected override void WriteRegister(int register, int value)
        {
            if(register != Config)
            {
                return;
            }
            if((value & 0x8000) != 0)
            {
                Reset();
                return;
            }
            Registers[Config] = value & 0x3700;
        }

        protected override void Sample()
        {
            if((measures & 1) != 0)
            {
                Registers[0] = Unsigned((Temperature + 40) / 165 * 65536, 16) & ((Registers[Config] & 0x0400) != 0 ? 0xFFE0 : 0xFFFC);
            }
            if((measures & 2) != 0)
            {
                Registers[1] = Unsigned(Humidity / 100 * 65536, 16) & new[] { 0xFFFC, 0xFFE0, 0xFF00, 0xFFFC }[Registers[Config] >> 8 & 3];
            }
            Interrupt.Set(false);
        }

        private readonly int identity;
        private int measures;

        private const int Config = 0x02;
    }

    /// <summary>
    /// TI HDC3020, HDC3021 and HDC3022: humidity (0 to 100 %) and temperature (-40 to 125 °C), I2C 0x44 to 0x47 (ADDR, ADDR1).
    /// <list type="bullet">
    /// <item>Commands of two bytes, words with CRC-8 (polynomial 0x31 from 0xFF). 2400, 240B, 2416, 24FF and 2C06, 2C0D, 2C10 measure once in 12.5, 7.5, 5 or
    /// 3.7 ms; 20xx to 27xx measure by themselves every 2 s to 10 times per second, E000 reads the last result (0xFFFF when it
    /// was read already), E001 the humidity, E002 to E005 the extremes, 3093 ends.</item>
    /// <item>Status F32D (0x8010 after a reset), 3041 clears it; limits 6100, 610B, 6116, 611D with their reads; offsets A004;
    /// heater 306D, 3066, 306E; manufacturer 3781 = 0x3000; serial number 3683 to 3685; 30A2 resets.</item>
    /// <item><see cref="SensorChip.Interrupt"/> is ALERT: high after power-on, until the status is cleared, and while a limit is
    /// passed.</item>
    /// </list>
    /// The non-volatile memory (offsets, limits, the state after power-on) and the heater's warmth are not modelled.
    /// </summary>
    [Chip("HDC3020", 0x44)]
    [Chip("HDC3021", 0x44)]
    [Chip("HDC3022", 0x44)]
    public class HDC3022 : CommandChip
    {
        public HDC3022(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("degC", -40, 125)] public double Temperature { get; set; } = 25;
        [Measures("%", 0, 100)] public double Humidity { get; set; } = 50;

        protected override bool InterruptUsed => true;

        protected override void PowerOn()
        {
            status = 0x0010;
            temperature = humidity = 0xFFFF;
            (least[0], least[1], most[0], most[1]) = (0xFFFF, 0xFFFF, 0, 0);
            new[] { 0x3266, 0x3869, 0xCB2D, 0xCD33 }.CopyTo(limits, 0);
            offsets = heater = 0;
            ShowAlert();
        }

        protected override void Command(int command, byte[] arguments)
        {
            var words = arguments.Length >= 3 ? Words(arguments) : new int[0];
            if(arguments.Length >= 3)
            {
                status = status & ~1 | (words == null ? 1 : 0);
                if(words == null)
                {
                    return;
                }
            }
            var rates = new Dictionary<int, double> { { 0x20, 2 }, { 0x21, 1 }, { 0x22, 0.5 }, { 0x23, 0.25 }, { 0x27, 0.1 } };
            var power = Array.IndexOf(Modes, command);
            if(power >= 0 && power < 8)
            {
                StopSampling();
                Sample();
                AnswerWords(new[] { 0.0125, 0.0075, 0.005, 0.0037 }[power % 4], temperature, humidity);
                temperature = humidity = 0xFFFF;
                return;
            }
            if(power >= 8)
            {
                Silence();
                Continuous(rates[command >> 8]);
                return;
            }
            var limit = Array.IndexOf(LimitWrites, command);
            if(limit >= 0)
            {
                limits[limit] = words.Length > 0 ? words[0] : limits[limit];
                return;
            }
            limit = Array.IndexOf(LimitReads, command);
            if(limit >= 0)
            {
                AnswerWords(0, limits[limit]);
                return;
            }
            switch(command)
            {
            case 0x3093:
                StopSampling();
                break;
            case 0xE000:
                AnswerWords(0, temperature, humidity);
                temperature = humidity = 0xFFFF;
                break;
            case 0xE001:
                AnswerWords(0, humidity);
                humidity = 0xFFFF;
                break;
            case 0xE002:
                AnswerWords(0, least[0]);
                break;
            case 0xE003:
                AnswerWords(0, most[0]);
                break;
            case 0xE004:
                AnswerWords(0, least[1]);
                break;
            case 0xE005:
                AnswerWords(0, most[1]);
                break;
            case 0xF32D:
                AnswerWords(0, Status);
                break;
            case 0x3041:
                status &= 0x2001;
                ShowAlert();
                break;
            case 0xA004:
                offsets = words.Length > 0 ? words[0] : offsets;
                if(words.Length == 0)
                {
                    AnswerWords(0, offsets);
                }
                break;
            case 0x306D:
                status |= 0x2000;
                break;
            case 0x3066:
                status &= ~0x2000;
                break;
            case 0x306E:
                heater = words.Length > 0 ? words[0] & 0x3FFF : heater;
                if(words.Length == 0)
                {
                    AnswerWords(0, heater);
                }
                break;
            case 0x3683:
            case 0x3684:
            case 0x3685:
                AnswerWords(0, new[] { 0x0123, 0x4567, 0x89AB }[command - 0x3683]);
                break;
            case 0x3781:
                AnswerWords(0, 0x3000);
                break;
            case 0x30A2:
                Reset();
                break;
            default:
                this.Log(LogLevel.Warning, "Unknown command 0x{0:X4}", command);
                Silence();
                break;
            }
        }

        protected override void Sample()
        {
            temperature = Unsigned((Temperature + Offset(offsets & 0xFF, 0.1708984375) + 45) / 175 * 65535, 16);
            humidity = Unsigned((Humidity + Offset(offsets >> 8, 0.1953125)) / 100 * 65535, 16);
            if(Period > 0)
            {
                (least[0], most[0]) = (Math.Min(least[0], temperature), Math.Max(most[0], temperature));
                (least[1], most[1]) = (Math.Min(least[1], humidity), Math.Max(most[1], humidity));
            }
            Compare(temperature >> 7, 0x1FF, 0, 0x0080, 0x0040);
            Compare(humidity >> 9, 0x7F, 9, 0x0200, 0x0100);
            ShowAlert();
        }

        private void Compare(int value, int mask, int shift, int highFlag, int lowFlag)
        {
            int Limit(int index) => limits[index] >> shift & mask;
            status = value < Limit(0) ? status | lowFlag : value > Limit(1) ? status & ~lowFlag : status;
            status = value > Limit(3) ? status | highFlag : value < Limit(2) ? status & ~highFlag : status;
        }

        private static double Offset(int value, double step) => (value & 0x7F) * step * ((value & 0x80) != 0 ? 1 : -1);

        private void ShowAlert()
        {
            Interrupt.Set((Status & 0x8000) != 0);
        }

        private int Status => status | ((status & 0x0300) != 0 ? 0x0800 : 0) | ((status & 0x00C0) != 0 ? 0x0400 : 0) | ((status & 0x03D0) != 0 ? 0x8000 : 0);

        private int status, temperature, humidity, offsets, heater;
        private readonly int[] least = new int[2], most = new int[2], limits = new int[4];

        private static readonly int[] Modes = {
            0x2400, 0x240B, 0x2416, 0x24FF, 0x2C06, 0x2C0D, 0x2C10, -1, 0x2032, 0x2024, 0x202F, 0x20FF, 0x2130, 0x2126, 0x212D, 0x21FF,
            0x2236, 0x2220, 0x222B, 0x22FF, 0x2334, 0x2322, 0x2329, 0x23FF, 0x2737, 0x2721, 0x272A, 0x27FF,
        };

        // set low, clear low, clear high, set high
        private static readonly int[] LimitWrites = { 0x6100, 0x610B, 0x6116, 0x611D };
        private static readonly int[] LimitReads = { 0xE102, 0xE109, 0xE114, 0xE11F };
    }

    /// <summary>
    /// Sensirion SHTC3 humidity (0 to 100 %) and temperature (-40 to 125 °C) sensor, I2C 0x70.
    /// <para>Commands of two bytes, words with CRC-8 (polynomial 0x31 from 0xFF): 3517 wakes, B098 sleeps, EFC8 identity
    /// (0x0887: bits 11 and 5 to 0 are the SHTC3's), 805D resets, eight commands measure: temperature or humidity first, with
    /// or without holding the clock, 10.8 ms or 0.7 ms with low power.</para>
    /// Awake after power-on; asleep it takes no other command than the one that wakes it. The commands that hold the clock answer
    /// at once: the bus cannot be held here.
    /// </summary>
    [Chip("SHTC3", 0x70)]
    public class SHTC3 : CommandChip
    {
        public SHTC3(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("degC", -40, 125)] public double Temperature { get; set; } = 25;
        [Measures("%", 0, 100)] public double Humidity { get; set; } = 50;

        protected override void PowerOn()
        {
            asleep = false;
        }

        protected override void Command(int command, byte[] arguments)
        {
            if(command == 0x3517)
            {
                asleep = false;
                return;
            }
            if(asleep)
            {
                this.Log(LogLevel.Warning, "Command 0x{0:X4} while asleep", command);
                Silence();
                return;
            }
            switch(command)
            {
            case 0xB098:
                asleep = true;
                Silence();
                break;
            case 0x805D:
                Reset();
                break;
            case 0xEFC8:
                AnswerWords(0, 0x0887);
                break;
            case 0x7CA2:
            case 0x6458:
                Measure(0, false);
                break;
            case 0x7866:
                Measure(0.0108, false);
                break;
            case 0x609C:
                Measure(0.0007, false);
                break;
            case 0x5C24:
            case 0x44DE:
                Measure(0, true);
                break;
            case 0x58E0:
                Measure(0.0108, true);
                break;
            case 0x401A:
                Measure(0.0007, true);
                break;
            default:
                this.Log(LogLevel.Warning, "Unknown command 0x{0:X4}", command);
                Silence();
                break;
            }
        }

        private void Measure(double time, bool humidityFirst)
        {
            var temperature = Unsigned((Temperature + 45) / 175 * 65536, 16);
            var humidity = Unsigned(Humidity / 100 * 65536, 16);
            AnswerWords(time, humidityFirst ? humidity : temperature, humidityFirst ? temperature : humidity);
        }

        private bool asleep;
    }

    /// <summary>
    /// Sensirion SHT40, SHT41 and SHT45 humidity (0 to 100 %) and temperature (-40 to 125 °C) sensors, I2C 0x44; other order
    /// codes have 0x45 and 0x46.
    /// <para>Commands of one byte, words with CRC-8 (polynomial 0x31 from 0xFF): FD, F6, E0 measure in 6.9, 3.7 and 1.3 ms, 89 reads
    /// the serial number, 94 resets, 39, 32, 2F, 24, 1E, 15 heat for 1 or 0.1 s and measure at the end.</para>
    /// No identity. The three parts only differ in accuracy, which is not modelled, nor is the heater's warmth.
    /// </summary>
    [Chip("SHT40", 0x44)]
    [Chip("SHT41", 0x44)]
    [Chip("SHT45", 0x44)]
    public class SHT4x : CommandChip
    {
        public SHT4x(IMachine machine) : base(machine, 1)
        {
            Reset();
        }

        [Measures("degC", -40, 125)] public double Temperature { get; set; } = 25;
        [Measures("%", 0, 100)] public double Humidity { get; set; } = 50;

        protected override void PowerOn()
        {
        }

        protected override void Command(int command, byte[] arguments)
        {
            switch(command)
            {
            case 0xFD:
                Measure(0.0069);
                break;
            case 0xF6:
                Measure(0.0037);
                break;
            case 0xE0:
                Measure(0.0013);
                break;
            case 0x39:
            case 0x2F:
            case 0x1E:
                Measure(1.0069);
                break;
            case 0x32:
            case 0x24:
            case 0x15:
                Measure(0.1069);
                break;
            case 0x89:
                AnswerWords(0, 0x0123, 0x4567);
                break;
            case 0x94:
                Reset();
                break;
            default:
                this.Log(LogLevel.Warning, "Unknown command 0x{0:X2}", command);
                Silence();
                break;
            }
        }

        private void Measure(double time)
        {
            AnswerWords(time, Unsigned((Temperature + 45) / 175 * 65535, 16), Unsigned((Humidity + 6) / 125 * 65535, 16));
        }
    }

    /// <summary>
    /// The pressure and temperature die of the TE Connectivity MS8607, I2C 0x76: 10 to 2000 hPa, -40 to 85 °C.
    /// <para>1E resets, A0 to AC read the calibration with its CRC-4, 40 to 4A convert the pressure and 50 to 5A the temperature with
    /// 256 to 8192 samples in 0.54 to 16.44 ms, 00 reads the 24 bits: 0 without a finished conversion, or a second time.</para>
    /// The raw values are found from the data sheet's compensation of the second order. The calibration is an invented one near
    /// the data sheet's typical values. The humidity is another chip on the same bus, <see cref="MS8607_RH"/>.
    /// </summary>
    [Chip("MS8607_PT", 0x76)]
    public class MS8607_PT : CommandChip
    {
        public MS8607_PT(IMachine machine) : base(machine, 1)
        {
            var remainder = 0;
            for(var i = 0; i < 16; i++)
            {
                remainder ^= i / 2 < calibration.Length ? calibration[i / 2] >> (i % 2 == 0 ? 8 : 0) & 0xFF : 0;
                for(var bit = 0; bit < 8; bit++)
                {
                    remainder = (remainder & 0x8000) != 0 ? remainder << 1 ^ 0x3000 : remainder << 1;
                }
                remainder &= 0xFFFF;
            }
            calibration[0] |= remainder & 0xF000;
            Reset();
        }

        [Measures("hPa", 10, 2000)] public double Pressure { get; set; } = 1013.25;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override void PowerOn()
        {
            result = 0;
        }

        protected override void Command(int command, byte[] arguments)
        {
            if((command & 0xE0) == 0x40 && (command & 0x0F) <= 0x0A && (command & 1) == 0)
            {
                Silence();
                result = 0;
                ofTemperature = (command & 0x10) != 0;
                Single(new[] { 0.00054, 0.00106, 0.00208, 0.00413, 0.00822, 0.01644 }[command >> 1 & 7]);
            }
            else if(command == 0x00)
            {
                if(Converting)
                {
                    this.Log(LogLevel.Warning, "Read during a conversion: the real chip spoils the result");
                }
                Answer(0, (byte)(result >> 16), (byte)(result >> 8), (byte)result);
                result = 0;
            }
            else if(command == 0x1E)
            {
                Reset();
            }
            else if(command >= 0xA0 && command <= 0xAC && (command & 1) == 0)
            {
                var word = calibration[command - 0xA0 >> 1];
                Answer(0, (byte)(word >> 8), (byte)word);
            }
            else
            {
                Silence();
            }
        }

        protected override void Sample()
        {
            var rawTemperature = Solve(raw => Compensate(0, raw).Temperature, Temperature * 100);
            result = ofTemperature ? rawTemperature : Solve(raw => Compensate(raw, rawTemperature).Pressure, Pressure * 100);
        }

        private static int Solve(Func<int, double> rising, double wanted)
        {
            var (low, high) = (1, 0xFFFFFF);
            while(low < high)
            {
                var middle = low + high >> 1;
                (low, high) = rising(middle) < wanted ? (middle + 1, high) : (low, middle);
            }
            return low;
        }

        /// <summary>In Pa and 0.01 °C.</summary>
        private (double Pressure, double Temperature) Compensate(int rawPressure, int rawTemperature)
        {
            var dt = rawTemperature - calibration[5] * 256.0;
            var temperature = 2000 + dt * calibration[6] / (1 << 23);
            var offset = calibration[2] * 131072.0 + calibration[4] * dt / 64;
            var sensitivity = calibration[1] * 65536.0 + calibration[3] * dt / 128;
            if(temperature < 2000)
            {
                var below = (temperature - 2000) * (temperature - 2000);
                offset -= 61 * below / 16;
                sensitivity -= 29 * below / 16;
                if(temperature < -1500)
                {
                    below = (temperature + 1500) * (temperature + 1500);
                    offset -= 17 * below;
                    sensitivity -= 9 * below;
                }
                temperature -= 3 * dt * dt / Math.Pow(2, 33);
            }
            else
            {
                temperature -= 5 * dt * dt / Math.Pow(2, 38);
            }
            return ((rawPressure * sensitivity / (1 << 21) - offset) / (1 << 15), temperature);
        }

        private readonly int[] calibration = { 0x0120, 46100, 43700, 29200, 27900, 31500, 28200 };
        private int result;
        private bool ofTemperature;
    }

    /// <summary>
    /// The humidity die of the TE Connectivity MS8607, I2C 0x40: 0 to 100 %.
    /// <para>E5 or F5 measure, 13.82 ms at the highest resolution; E6 and E7 the user register, 0 after a reset; FE resets; A0 to AC
    /// read the factory's words with their CRC-4.</para>
    /// The value is the one before the correction the data sheet gives for the temperature, (20 °C - T) with a coefficient. The
    /// data sheet's time of 13.82 ms stands beside 8192 samples, which the register cannot choose: it is used for the highest
    /// resolution, as drivers wait 16 ms.
    /// </summary>
    [Chip("MS8607_RH", 0x40)]
    public class MS8607_RH : HoldMasterHumidityChip
    {
        public MS8607_RH(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("%", 0, 100)] public double Humidity { get; set; } = 50;

        protected override void Command(int command, byte[] arguments)
        {
            if(command >= 0xA0 && command <= 0xAC && (command & 1) == 0)
            {
                Answer(0, 0x00, 0x00);                                  // zeros have the CRC 0
                return;
            }
            base.Command(command, arguments);
        }

        protected override double RelativeHumidity => Humidity;
        protected override double Celsius => 0;
        protected override int TemperatureBits => 0;
        protected override int UserDefault => 0x00;
        protected override double HumidityTime => new[] { 0.01382, 0.00698, 0.00355, 0.00184 }[Resolution];
        protected override double TemperatureTime => 0;
    }
}
