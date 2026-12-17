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
    /// ScioSense ENS160 and ENS161 (<c>variant: "ENS161"</c>) air quality sensors: TVOC, the CO2 equivalent and the air
    /// quality index. I2C 0x52 (ADDR low) or 0x53, or SPI (first byte: register * 2, plus 1 to read).
    /// <list type="bullet">
    /// <item>PART_ID 00 = 0x0160 or 0x0161, low byte first. OPMODE 10: deep sleep, idle, standard, 0xF0 reset; the ENS161
    /// also has two modes of lower power. COMMAND 12 works in idle mode: 0x0E puts the firmware's version into GPR_READ
    /// 4-6, 0xCC clears these registers.</item>
    /// <item>DEVICE_STATUS 20: running, validity, NEWDAT, which clears with the first read of a value. DATA_AQI 21,
    /// DATA_TVOC 22, DATA_ECO2 24, in the ENS161 DATA_AQI_S 26; TEMP_IN and RH_IN 13-16 come back in 30-33. DATA_MISR 38 is
    /// the checksum over all values read.</item>
    /// <item>CONFIG 11 puts new data on <see cref="SensorChip.Interrupt"/>, active low unless INTPOL is set.</item>
    /// </list>
    /// New data come every second in each mode: the data sheet at hand does not state the period. The warm-up of 3 minutes
    /// is not waited for; set <see cref="Validity"/> to 1 (warm-up), 2 (first start-up) or 3 (invalid) to see firmware
    /// handle it. The raw resistances in GPR_READ and the compensation with TEMP_IN and RH_IN are not modelled.
    /// </summary>
    [Chip("ENS160", 0x53)]
    [Chip("ENS161", 0x53, "variant=ENS161")]
    public class ENS160 : RegisterChip
    {
        public ENS160(IMachine machine, string variant = "ENS160") : base(machine)
        {
            newer = variant.ToUpperInvariant() == "ENS161";
            Reset();
        }

        [Measures("ppb", 0, 65000)] public double TVOC { get; set; } = 60;
        [Measures("ppm", 400, 65000)] public double ECO2 { get; set; } = 450;
        [Measures("index", 1, 5)] public double AQI { get; set; } = 1;
        /// <summary>The ENS161's index of 0 to 500.</summary>
        public double AQIS { get; set; } = 25;
        public int Validity { get; set; }

        protected override void PowerOn()
        {
            Little(0x00, newer ? 0x0161 : 0x0160);
            Registers[0x21] = 0x01;
            Little(0x13, 0x4A8A);
            Little(0x15, 0x6400);
            ShowReady();
        }

        protected override bool SpiRead(byte first) => (first & 1) != 0;
        protected override int SpiAddress(byte first) => first >> 1;

        protected override bool InterruptUsed => (Registers[Config] & 0x03) == 0x03;

        protected override byte ReadRegister(int register)
        {
            if(register == Status)
            {
                var running = Registers[Mode] >= 2;
                Registers[Status] = (byte)(Registers[Status] & 0x03 | (running ? 0x80 : 0) | (Validity & 3) << 2);
            }
            var value = Registers[register];
            if(register > Status && register < 0x30 && Bit(Status, 1))
            {
                Put(Status, 1, false);
                ShowReady();
            }
            if(register >= Status && register < 0x38)
            {
                Registers[Checksum] = (byte)(Registers[Checksum] << 1 ^ value ^ (Bit(Checksum, 7) ? 0x1D : 0));
            }
            else if(register >= 0x48 && register < 0x50)
            {
                Put(Status, 0, false);
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register == Mode)
            {
                if(value == 0xF0)
                {
                    Reset();
                }
                else if(value <= (newer ? 4 : 2))
                {
                    Registers[Mode] = value;
                    if(value >= 2)
                    {
                        Continuous(1);
                    }
                    else
                    {
                        StopSampling();
                    }
                }
                else
                {
                    this.Log(LogLevel.Warning, "Operating mode 0x{0:X2} does not exist", value);
                }
            }
            else if(register == 0x12)
            {
                if(Registers[Mode] != 1)
                {
                    this.Log(LogLevel.Warning, "Commands only work in idle mode");
                }
                else if(value == 0x0E || value == 0xCC)
                {
                    Array.Clear(Registers, 0x48, 8);
                    if(value == 0x0E)
                    {
                        Registers[0x4C] = 5;
                        Registers[0x4D] = 4;
                        Registers[0x4E] = 6;
                        Put(Status, 0, true);
                    }
                }
            }
            else if(register == Config || register >= 0x13 && register <= 0x16 || register >= 0x40 && register < 0x48)
            {
                Registers[register] = value;
                ShowReady();
            }
        }

        protected override void Sample()
        {
            Registers[0x21] = (byte)Clamp(AQI, 1, 5);
            Little(0x22, Clamp(TVOC, 0, 65000));
            Little(0x24, Clamp(ECO2, 400, 65000));
            if(newer)
            {
                Little(0x26, Clamp(AQIS, 0, 500));
            }
            Array.Copy(Registers, 0x13, Registers, 0x30, 4);
            Put(Status, 1, true);
            ShowReady();
        }

        private void ShowReady()
        {
            Interrupt.Set((InterruptUsed && Bit(Status, 1)) == Bit(Config, 6));
        }

        private readonly bool newer;

        private const int Mode = 0x10;
        private const int Config = 0x11;
        private const int Status = 0x20;
        private const int Checksum = 0x38;
    }

    /// <summary>
    /// Aosong AGS02MA TVOC sensor, I2C 0x1A, not faster than 30 kHz.
    /// <list type="bullet">
    /// <item>A register's number is written, and 30 ms later its five bytes can be read: four of data and a CRC-8 over
    /// them. 00: status and TVOC of 24 bits, high byte first; bit 0 of the status is set while there are no data. 11: the
    /// version, 20: the gas resistance in 100 ohm.</item>
    /// <item>New data every 1.5 s. Reading 00 sooner than that keeps the real chip from getting ready; the model only
    /// warns. 00 with 00 FF selects ppb, with 02 FD µg/m³; both give the same number here.</item>
    /// </list>
    /// The pre-heating of 120 s, the zero calibration (01) and a change of the address (21) are not modelled.
    /// </summary>
    [Chip("AGS02MA", 0x1A)]
    public class AGS02MA : CommandChip
    {
        public AGS02MA(IMachine machine) : base(machine, commandBytes: 1)
        {
            Reset();
        }

        [Measures("ppb", 0, 99999)] public double TVOC { get; set; } = 60;
        /// <summary>The resistance of the gas layer in ohm.</summary>
        public double GasResistance { get; set; } = 100000;

        protected override void PowerOn()
        {
            ready = false;
            value = 0;
            lastRead = double.MinValue;
            Continuous(Interval);
        }

        protected override void Command(int command, byte[] arguments)
        {
            if(arguments.Length > 0)
            {
                Silence();
                if(arguments.Length != 5 || Crc8(new[] { arguments[0], arguments[1], arguments[2], arguments[3] }, 0x31, 0xFF) != arguments[4])
                {
                    this.Log(LogLevel.Warning, "A write to register 0x{0:X2} needs four bytes and their CRC", command);
                }
                else if(command != 0x00)
                {
                    this.Log(LogLevel.Warning, "Writing register 0x{0:X2} is not modelled", command);
                }
                return;
            }
            switch(command)
            {
            case 0x00:
                if(Now - lastRead < 0.99 * Interval)
                {
                    this.Log(LogLevel.Warning, "The data were read again within {0} s: the real chip does not get ready then", Interval);
                }
                lastRead = Now;
                AnswerNumber(value | (ready ? 0 : 0x01000000));
                break;
            case 0x11:
                AnswerNumber(117);
                break;
            case 0x20:
                AnswerNumber(Clamp(GasResistance / 100, 0, int.MaxValue));
                break;
            default:
                Silence();
                this.Log(LogLevel.Warning, "Register 0x{0:X2} is not modelled", command);
                break;
            }
        }

        protected override void Sample()
        {
            ready = true;
            value = Unsigned(TVOC, 24);
        }

        private void AnswerNumber(int number)
        {
            var bytes = new byte[5];
            for(var i = 0; i < 4; i++)
            {
                bytes[i] = (byte)(number >> 8 * (3 - i));
            }
            bytes[4] = Crc8(new[] { bytes[0], bytes[1], bytes[2], bytes[3] }, 0x31, 0xFF);
            Answer(0.030, bytes);
        }

        private bool ready;
        private int value;
        private double lastRead;

        private const double Interval = 1.5;
    }

    /// <summary>
    /// Plantower PMSA003I particle sensor, I2C 0x12.
    /// <list type="bullet">
    /// <item>A read gives a frame of 32 bytes: 42 4D, the length 28, thirteen 16-bit words, high byte first, and the sum of
    /// the bytes before. It starts at the register written before, or at 0.</item>
    /// <item>Words: PM1.0, PM2.5, PM10 for standard particles, the same for the atmosphere, the number of particles in 0.1 l
    /// from 0.3, 0.5, 1.0, 2.5, 5.0 and 10 µm on, version and error.</item>
    /// </list>
    /// New values come every 0.8 s: the chip needs 0.2 to 0.8 s while the air changes and 2.3 s in calm air. Both kinds of
    /// concentration are the same here, as they are in clean air, and the SET and RESET pins are not modelled.
    /// </summary>
    [Chip("PMSA003I", 0x12)]
    public class PMSA003I : SensorChip
    {
        public PMSA003I(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("ug/m3", 0, 500)] public double PM1 { get; set; } = 4;
        [Measures("ug/m3", 0, 500)] public double PM25 { get; set; } = 6;
        [Measures("ug/m3", 0, 500)] public double PM10 { get; set; } = 8;
        [Measures("/0.1l", 0, 65535)] public double Particles03 { get; set; } = 900;
        [Measures("/0.1l", 0, 65535)] public double Particles05 { get; set; } = 260;
        [Measures("/0.1l", 0, 65535)] public double Particles10 { get; set; } = 45;
        [Measures("/0.1l", 0, 65535)] public double Particles25 { get; set; } = 6;
        [Measures("/0.1l", 0, 65535)] public double Particles50 { get; set; } = 2;
        [Measures("/0.1l", 0, 65535)] public double Particles100 { get; set; } = 1;

        public override void Write(byte[] data)
        {
            if(data.Length > 0)
            {
                position = data[0];
                reading = false;
            }
        }

        public override byte[] Read(int count = 1)
        {
            Update();
            reading = true;
            var answer = new byte[count];
            for(var i = 0; i < count; i++, position++)
            {
                answer[i] = position < frame.Length ? frame[position] : (byte)0;
            }
            return answer;
        }

        public override void FinishTransmission()
        {
            if(reading)
            {
                position = 0;
                reading = false;
            }
        }

        protected override void PowerOn()
        {
            position = 0;
            reading = false;
            Fill(new double[12]);
            Continuous(0.8);
        }

        protected override void Sample()
        {
            Fill(PM1, PM25, PM10, PM1, PM25, PM10, Particles03, Particles05, Particles10, Particles25, Particles50, Particles100);
        }

        private void Fill(params double[] values)
        {
            frame = new byte[32];
            frame[0] = 0x42;
            frame[1] = 0x4D;
            frame[3] = 28;
            for(var i = 0; i < values.Length; i++)
            {
                var word = Unsigned(values[i], 16);
                frame[4 + 2 * i] = (byte)(word >> 8);
                frame[5 + 2 * i] = (byte)word;
            }
            frame[28] = 0x97;                                           // version
            var sum = 0;
            for(var i = 0; i < 30; i++)
            {
                sum += frame[i];
            }
            frame[30] = (byte)(sum >> 8);
            frame[31] = (byte)sum;
        }

        private byte[] frame;
        private int position;
        private bool reading;
    }
}
