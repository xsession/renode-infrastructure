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
    /// ams TMF8801 and TMF8806 time-of-flight sensors (I2C 0x41) as the Adafruit and SparkFun libraries use them.
    /// <list type="bullet">
    /// <item>E0 bit 0 switches on, bit 6 tells 1.6 ms later that the processor is ready; E3 is the identity (07, 09).</item>
    /// <item>00 is the program: 80 the boot loader, C0 the measurement from the ROM after C0 was written to 02. The boot loader takes a
    /// patch too (commands 14, 43, 41 and 11 at 08, each with its length and checksum); what is in it does not matter.</item>
    /// <item>A command goes to 10, with its data before it at 06 to 0F: 02 and 0B measure, every 0D ms or once with 0, with the
    /// thousands of light pulses of 0E and 0F; 0A calibrates, 47 reads the serial number, FF stops. 10 reads 0 and 11 the command when
    /// it is done.</item>
    /// <item>The result at 1C to 3D: 1E says what it is (55 a distance), 20 its number, 21 the reliability (0: no target), 22 the
    /// distance in mm, 24 the chip's clock in 0.2 us, 33 the temperature. E1 bit 0 and the INT pin (low) tell a new one.</item>
    /// </list>
    /// No target is seen beyond 2.5 m, on the TMF8806 beyond 5 or 10 m with bits 2 and 3 or 6 of 09. Not modelled: histograms, the GPIO pins,
    /// what the calibration and the threshold are for, the drift of the chip's clock, a changed I2C address.
    /// </summary>
    [Chip("TMF8801", 0x41)]
    [Chip("TMF8806", 0x41, "variant=TMF8806")]
    public class TMF8801 : RegisterChip
    {
        public TMF8801(IMachine machine, string variant = "TMF8801") : base(machine)
        {
            if(variant != "TMF8801" && variant != "TMF8806")
            {
                throw new Antmicro.Renode.Exceptions.ConstructionException($"No such variant: {variant}");
            }
            tmf8806 = variant == "TMF8806";
            Reset();
        }

        [Measures("mm", 20, 2500)] public double Distance { get; set; } = 250;
        [Measures("degC", -30, 70)] public double Temperature { get; set; } = 30;
        /// <summary>Bytes of a patch the boot loader took.</summary>
        public int PatchBytes { get; private set; }

        protected override bool InterruptUsed => true;

        protected override void PowerOn()
        {
            Array.Clear(Registers, 0, Registers.Length);
            Registers[0xE3] = (byte)(tmf8806 ? 0x09 : 0x07);
            Registers[0xE4] = 0x01;
            loader.Clear();
            readyAt = appAt = calibratedAt = double.MaxValue;
            PatchBytes = 0;
            number = 0;
            SetPin();
        }

        protected override void Sample()
        {
            number = number + 1 & 0xFF;
            var mode = tmf8806 ? Registers[0x09] : 0;
            var farthest = (mode & 0x40) != 0 ? 10000 : (mode & 0x0C) != 0 ? 5000 : 2500;
            var seen = Distance >= 0 && Distance <= farthest;
            var clock = (uint)(long)(Now * 5e6) | 1;
            Show(0x55);
            Registers[0x20] = (byte)number;
            Registers[0x21] = (byte)(seen ? 0x3F : 0);
            Little(0x22, seen ? Unsigned(Distance, 16) : 0);
            Little(0x24, (int)clock, 4);
            Registers[0x33] = (byte)(sbyte)Clamp(Temperature, -128, 127);
            Little(0x34, 100000, 4);
            Little(0x38, seen ? Unsigned(2e8 / Math.Max(20, Distance), 24) : 0, 4);
            Registers[0xE1] |= 1;
            SetPin();
        }

        private void Show(byte content)
        {
            Array.Clear(Registers, 0x20, 0x1E);
            Registers[0x1E] = content;
            Registers[0x1F]++;
        }

        protected override byte ReadRegister(int register)
        {
            var now = Now;
            if(now >= calibratedAt)
            {
                calibratedAt = double.MaxValue;
                Show(0x0A);
                for(var i = 0; i < 14; i++)
                {
                    Registers[0x20 + i] = (byte)(0x11 + 7 * i);
                }
                Registers[0x11] = 0x0A;
                Registers[0x10] = 0;
                Registers[0xE1] |= 1;
                SetPin();
            }
            switch(register)
            {
            case 0xE0: return (byte)(Registers[0xE0] | (now >= readyAt ? 0x40 : 0));
            case 0x00: return (byte)(now < readyAt ? 0 : now >= appAt ? 0xC0 : 0x80);
            case 0x01: return (byte)(now >= appAt ? 0x04 : 0x13);
            default: return now >= readyAt || register >= 0xE0 ? Registers[register] : (byte)0;
            }
        }

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case 0xE0:
                if((value & 0x80) != 0)
                {
                    StopSampling();
                    PowerOn();
                    value = 1;
                }
                if((value & 1) == 0)
                {
                    StopSampling();
                    PowerOn();
                    return;
                }
                if((Registers[0xE0] & 1) == 0)
                {
                    readyAt = Now + 0.0016;
                }
                Registers[0xE0] = 1;
                return;
            case 0xE1:
                Registers[0xE1] &= (byte)~value;
                SetPin();
                return;
            case 0xE2:
                Registers[0xE2] = value;
                SetPin();
                return;
            case 0xE3:
            case 0xE4:
                return;
            }
            var now = Now;
            if(now < readyAt)
            {
                return;
            }
            if(now < appAt)
            {
                if(register == 0x02 && value == 0xC0)
                {
                    StartProgram();
                }
                else if(register >= 0x08)
                {
                    Load(register, value);
                }
                return;
            }
            if(register == 0x10)
            {
                Command(value);
            }
            else if(register == 0x02 && value == 0x80)
            {
                StopSampling();
                appAt = double.MaxValue;
            }
            else if(register > 0x02 && register < 0x1C || register >= 0x20)
            {
                Registers[register] = value;
            }
        }

        private void StartProgram()
        {
            Array.Clear(Registers, 0, 0x40);
            Registers[0x02] = 0xC0;
            Registers[0x1C] = 0;
            appAt = Now + 0.002;
        }

        /// <summary>The boot loader: command, length, data, checksum; then 00 00 FF is read in their place.</summary>
        private void Load(int register, byte value)
        {
            if(register == 0x08)
            {
                loader.Clear();
            }
            loader.Add(value);
            if(loader.Count < 3 || loader.Count < loader[1] + 3)
            {
                return;
            }
            var sum = 0;
            for(var i = 0; i < loader.Count - 1; i++)
            {
                sum += loader[i];
            }
            var right = (byte)~sum == loader[loader.Count - 1];
            Registers[0x08] = (byte)(right ? 0x00 : 0x02);
            Registers[0x09] = 0x00;
            Registers[0x0A] = 0xFF;
            if(!right)
            {
                this.Log(LogLevel.Warning, "Wrong checksum of a boot loader command");
            }
            else if(loader[0] == 0x41)
            {
                PatchBytes += loader[1];
            }
            else if(loader[0] == 0x11)
            {
                StartProgram();
            }
            loader.Clear();
        }

        private void Command(byte command)
        {
            Registers[0x10] = 0;
            Registers[0x11] = command;
            switch(command)
            {
            case 0x02:
            case 0x0B:
                var time = Math.Max(1, Registers[0x0E] | Registers[0x0F] << 8) * 36e-6 + 0.001;
                if(Registers[0x0D] == 0)
                {
                    Single(time);
                }
                else
                {
                    Continuous(Math.Max(time, Registers[0x0D] / 1000.0));
                }
                break;
            case 0x0A:
                StopSampling();
                Registers[0x10] = command;
                Registers[0x11] = 0;
                calibratedAt = Now + 0.6;
                break;
            case 0x47:
                Show(0x47);
                Little(0x28, 0x00012345, 4);
                Registers[0xE1] |= 1;
                SetPin();
                break;
            case 0xFF:
                StopSampling();
                calibratedAt = double.MaxValue;
                break;
            }
        }

        private void SetPin()
        {
            Interrupt.Set((Registers[0xE1] & Registers[0xE2] & 3) == 0);
        }

        private readonly bool tmf8806;
        private readonly List<byte> loader = new List<byte>();
        private double readyAt, appAt, calibratedAt;
        private int number;
    }

    /// <summary>
    /// Garmin LIDAR-Lite v3 laser range finder (I2C 0x62) as Garmin's library uses it.
    /// <list type="bullet">
    /// <item>03 or 04 written to 00 measures, 00 resets. 01 bit 0 is set until it is done, bit 3 tells that no target was found, bit 5 that the
    /// chip is healthy.</item>
    /// <item>The distance is in cm, high byte first, at 0F; 14 has the one before, 09 the difference. The address counts up only with its
    /// bit 7 set (8F).</item>
    /// <item>11 repeats the measurement (FF: for ever) with a rest between, in half milliseconds in 45 if bit 5 of 04 is set.</item>
    /// </list>
    /// The targets can be from 5 cm to 40 m away. Without a target it reads 1 cm. Not modelled: the
    /// correlation record, the mode pin, a changed I2C address, the effect of the acquisition settings.
    /// </summary>
    [Chip("LIDARLITE_V3", 0x62)]
    public class LidarLiteV3 : RegisterChip
    {
        public LidarLiteV3(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("cm", 5, 4000)] public double Distance { get; set; } = 100;

        protected override void PowerOn()
        {
            Array.Clear(Registers, 0, Registers.Length);
            Registers[0x01] = 0x20;
            Registers[0x02] = 0x80;
            Registers[0x04] = 0x08;
            Registers[0x11] = 0x01;
            Registers[0x12] = 0x05;
            Registers[0x16] = 0x12;
            Registers[0x17] = 0x34;
            Registers[0x45] = 0x14;
            Registers[0x65] = 0x80;
            left = 0;
        }

        protected override int Address(byte first)
        {
            counting = (first & 0x80) != 0;
            return first & 0x7F;
        }

        protected override int Next(int register) => counting ? register + 1 & 0x7F : register;

        protected override void Sample()
        {
            var seen = Distance >= 0 && Distance <= 4000;
            int before = Registers[0x0F] << 8 | Registers[0x10], now = seen ? Unsigned(Distance, 16) : 1;
            Big(0x14, before);
            Big(0x0F, now);
            Registers[0x09] = (byte)(sbyte)Clamp(now - before, -128, 127);
            Registers[0x0C] = (byte)(seen ? 0xC0 : 0x10);
            Registers[0x0D] = 0x10;
            Registers[0x0E] = (byte)(seen ? Clamp(200 - Distance / 25, 20, 200) : 0);
            Registers[0x01] = (byte)(seen ? 0x20 : 0x28);
            if(left != Forever && --left <= 0)
            {
                StopSampling();
            }
            else
            {
                doneAt = Now + Repeat;
                Single(Repeat);
            }
        }

        protected override byte ReadRegister(int register)
        {
            return (byte)(register == 0x01 && Converting && Now >= doneAt - MeasuringTime ? Registers[0x01] | 0x01 : Registers[register]);
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register == 0x00)
            {
                if(value == 0x00)
                {
                    StopSampling();
                    PowerOn();
                }
                else if(value == 0x03 || value == 0x04)
                {
                    left = Registers[0x11] == 0xFF ? Forever : Math.Max(1, (int)Registers[0x11]);
                    doneAt = Now + MeasuringTime;
                    Single(MeasuringTime);
                }
                return;
            }
            if(register == 0x01 || register >= 0x09 && register <= 0x10 || register >= 0x14 && register <= 0x17)
            {
                return;
            }
            Registers[register] = value;
            if(register == 0x11 && value <= 1)
            {
                left = Math.Min(left, 1);
            }
        }

        private double Repeat => MeasuringTime + ((Registers[0x04] & 0x20) != 0 ? Registers[0x45] : 0xC8) * 0.0005;

        private int left;
        private bool counting;
        private double doneAt;

        private const int Forever = int.MaxValue;
        private const double MeasuringTime = 0.01;
    }

    /// <summary>
    /// Garmin LIDAR-Lite v4 LED range finder (I2C 0x62) as Garmin's and SparkFun's libraries use it.
    /// <list type="bullet">
    /// <item>03 or 04 written to 00 measures; 01 bit 0 is set until it is done.</item>
    /// <item>The distance is in cm, low byte first, at 10; E0 and EC are the temperatures of the board and of the processor in degC.</item>
    /// <item>16 to 19 the unit's number, 30 the 11 letters of the library's version, 72 and E1 versions; E4 sets the defaults again.</item>
    /// </list>
    /// The targets can be from 5 cm to 10 m away. Without a target it reads 1 cm. Not modelled: the radio (ANT),
    /// the power modes' delays, the correlation record, the pins, a changed I2C address, the effect of the acquisition settings.
    /// </summary>
    [Chip("LIDARLITE_V4", 0x62)]
    public class LidarLiteV4 : RegisterChip
    {
        public LidarLiteV4(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("cm", 5, 1000)] public double Distance { get; set; } = 100;
        [Measures("degC", -20, 60)] public double Temperature { get; set; } = 25;

        protected override void PowerOn()
        {
            Array.Clear(Registers, 0, Registers.Length);
            Registers[0x01] = 0x10;
            Registers[0x05] = 0xFF;
            Registers[0x16] = 0x04;
            Registers[0x17] = 0x03;
            Registers[0x18] = 0x02;
            Registers[0x19] = 0x01;
            var version = "v0.0.0.00  ";
            for(var i = 0; i < version.Length; i++)
            {
                Registers[0x30 + i] = (byte)version[i];
            }
            Little(0x72, 211);
            Registers[0xE1] = 0x10;
            Registers[0xE2] = 0xFF;
            Registers[0xE3] = 0xFF;
            Registers[0xE5] = 0x08;
            Registers[0xEB] = 0x14;
        }

        protected override void Sample()
        {
            Little(0x10, Distance >= 0 && Distance <= 1000 ? Unsigned(Distance, 16) : 1);
        }

        protected override byte ReadRegister(int register)
        {
            switch(register)
            {
            case 0x01: return (byte)(Registers[0x01] | (Converting ? 0x01 : 0));
            case 0xE0: return (byte)(sbyte)Clamp(Temperature, -128, 127);
            case 0xEC: return (byte)(sbyte)Clamp(Temperature + 3, -128, 127);
            default: return Registers[register];
            }
        }

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case 0x00:
                if(value == 0x03 || value == 0x04)
                {
                    Single(0.01);
                }
                break;
            case 0xE4:
                StopSampling();
                PowerOn();
                break;
            case 0x05:
            case 0x1A:
            case 0x1B:
            case 0x1C:
            case 0x52:
            case 0xE2:
            case 0xE3:
            case 0xE5:
            case 0xEA:
            case 0xEB:
                Registers[register] = value;
                break;
            }
        }
    }

    /// <summary>
    /// RCWL-1601 (and RCWL-9620) ultrasonic distance sensor in its I2C mode (0x57), Adafruit 4742.
    /// <list type="bullet">
    /// <item>The single byte 01 sends a burst; its echo is there after the way of the sound, at most 120 ms later.</item>
    /// <item>Three bytes are read then, the high one first: the distance in um.</item>
    /// </list>
    /// Targets from 2 to 450 cm are heard, without one the chip gives 4500 mm; before the first burst it gives 0 (both are not documented).
    /// The chip has no identity. Not modelled: its other interfaces (trigger and echo, serial), chosen by a resistor.
    /// </summary>
    [Chip("RCWL1601", 0x57)]
    public class RCWL1601 : SensorChip
    {
        public RCWL1601(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("mm", 20, 4500)] public double Distance { get; set; } = 250;

        public override void Write(byte[] data)
        {
            Update();
            foreach(var value in data)
            {
                if(value == 0x01)
                {
                    Single(Math.Min(4500, Math.Max(20, Distance)) * 2 / 343e3 + 0.002);
                }
            }
        }

        public override byte[] Read(int count = 1)
        {
            Update();
            var answer = new byte[count];
            for(var i = 0; i < count; i++)
            {
                answer[i] = i < 3 ? (byte)(echo >> 16 - 8 * i) : (byte)0xFF;
            }
            return answer;
        }

        protected override void PowerOn()
        {
            echo = 0;
        }

        protected override void Sample()
        {
            echo = Clamp(Distance * 1000, 20000, 4500000);
        }

        private int echo;
    }
}
