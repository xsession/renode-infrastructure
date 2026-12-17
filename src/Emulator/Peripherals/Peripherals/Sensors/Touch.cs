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
    /// NXP MPR121 touch sensor for 12 electrodes (I2C 0x5A).
    /// <list type="bullet">
    /// <item>5E starts it with 1 to 12 electrodes (bits 3 to 0) and the proximity electrode made of them (bits 5, 4). Then only 5E and the
    /// pins' registers can be written.</item>
    /// <item>Each electrode has its data (04, 10 bits), its baseline (1E, the upper 8) and a pair of thresholds (41, 42): touched when the data
    /// are farther than the first one below the baseline, released when they are nearer than the second, after the counts of 5B.</item>
    /// <item>00 and 01 have the touched electrodes; IRQ falls when they change and rises when they are read. 80 = 63 resets.</item>
    /// </list>
    /// <see cref="Touched"/> has a bit for each electrode. An electrode's data are <see cref="Idle"/>, by <see cref="Depth"/> less under a
    /// finger; with the automatic configuration (7B) the first one is the target of 7F. The baseline starts as bits 7 and 6 of 5E say and then
    /// follows the data of a free electrode by 4 counts a sample: the filters of 2B to 40 are not modelled, nor are charge currents and times,
    /// the out-of-range flags, the LED outputs of the pins and over-current.
    /// </summary>
    [Chip("MPR121", 0x5A)]
    public class MPR121 : RegisterChip
    {
        public MPR121(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("", 0, 4095)] public int Touched { get; set; } = 0;
        public bool Proximity { get; set; } = false;
        public double Idle { get; set; } = 680;
        public double Depth { get; set; } = 80;

        protected override bool InterruptUsed => true;

        protected override void PowerOn()
        {
            Array.Clear(Registers, 0, Registers.Length);
            Registers[0x5C] = 0x10;
            Registers[0x5D] = 0x24;
            Array.Clear(counts, 0, counts.Length);
            first = true;
            Interrupt.Set(true);
        }

        protected override void Sample()
        {
            var electrodes = Math.Min(12, Bits(0x5E, 0, 4));
            int before = Registers[0x00] | Registers[0x01] << 8, touched = before;
            var free = (Registers[0x7B] & 1) != 0 ? Registers[0x7F] * 4 : Idle;
            for(var i = 0; i < 13; i++)
            {
                var finger = i < 12 ? (Touched >> i & 1) != 0 : Proximity;
                if(i < 12 ? i >= electrodes : Bits(0x5E, 4, 2) == 0)
                {
                    touched &= ~(1 << i);
                    continue;
                }
                var data = Clamp(free - (finger ? Depth : 0), 0, 1023);
                Little(0x04 + 2 * i, data);
                Follow(i, data, (touched >> i & 1) != 0);
                var below = Registers[0x1E + i] * 4 - data;
                var now = (touched >> i & 1) != 0 ? below >= Registers[0x42 + 2 * i] : below > Registers[0x41 + 2 * i];
                if(now == ((touched >> i & 1) != 0))
                {
                    counts[i] = 0;
                }
                else if(++counts[i] > Bits(0x5B, now ? 0 : 4, 3))
                {
                    counts[i] = 0;
                    touched ^= 1 << i;
                }
            }
            first = false;
            Little(0x00, touched);
            if(touched != before)
            {
                Interrupt.Set(false);
            }
        }

        private void Follow(int electrode, int data, bool touched)
        {
            var mode = Bits(0x5E, 6, 2);
            var at = 0x1E + electrode;
            if(first && mode >= 2)
            {
                Registers[at] = (byte)((mode == 2 ? data & 0x3E0 : data) >> 2);
            }
            else if(!touched && mode != 1)
            {
                int target = data >> 2, below = Registers[at] * 4 - data;
                if(below <= Registers[0x41 + 2 * electrode])
                {
                    Registers[at] = (byte)(Registers[at] + Math.Sign(target - Registers[at]));
                }
            }
        }

        protected override byte ReadRegister(int register)
        {
            if(register <= 0x01)
            {
                Interrupt.Set(true);
            }
            return Registers[register];
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register == 0x80)
            {
                if(value == 0x63)
                {
                    StopSampling();
                    PowerOn();
                }
                return;
            }
            if(register == 0x5E)
            {
                var ran = Running;
                Registers[register] = value;
                if(Running && !ran)
                {
                    first = true;
                    Array.Clear(counts, 0, counts.Length);
                }
                if(Running)
                {
                    Continuous(new[] { 4, 6, 10, 18 }[Bits(0x5D, 3, 2)] * (1 << Bits(0x5D, 0, 3)) / 1000.0);
                }
                else
                {
                    StopSampling();
                }
                return;
            }
            if(register >= 0x73 && register <= 0x7A)
            {
                switch(register)
                {
                case 0x78: Registers[0x75] |= value; break;
                case 0x79: Registers[0x75] &= (byte)~value; break;
                case 0x7A: Registers[0x75] ^= value; break;
                default: Registers[register] = value; break;
                }
                return;
            }
            if(register < 0x1E || register > 0x80 || Running)
            {
                return;
            }
            Registers[register] = value;
        }

        private bool Running => (Registers[0x5E] & 0x3F) != 0;

        private readonly int[] counts = new int[13];
        private bool first;
    }

    /// <summary>
    /// Microchip (SMSC) CAP1188 touch sensor for 8 electrodes (I2C 0x29, or SPI).
    /// <list type="bullet">
    /// <item>Identity: FD = 50, FE = 5D, FF = 83.</item>
    /// <item>Every 35 to 140 ms (24) it compares the counts (10 to 17) with the thresholds (30 to 37). The touched inputs are latched in 03
    /// and, with 27, set bit 0 of 00 and the ALERT pin; writing 0 to that bit clears what is no longer touched.</item>
    /// <item>2A lets only 1 (after power-up) to 4 inputs be touched at a time; 1F scales the counts. 00 bits 5 and 4 stop it.</item>
    /// <item>SPI: 7D sets the address, 7E writes, 7F reads the next byte, 7A 7A resets.</item>
    /// </list>
    /// <see cref="Touched"/> has a bit for each input, <see cref="Strength"/> is the count of a touch at the 32x sensitivity. Not modelled:
    /// the repeated interrupt of a long touch, recalibration, noise, the pattern detection, what the standby registers do, and the LED
    /// outputs, whose registers keep what is written.
    /// </summary>
    [Chip("CAP1188", 0x29)]
    public class CAP1188 : RegisterChip
    {
        public CAP1188(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("", 0, 255)] public int Touched { get; set; } = 0;
        public double Strength { get; set; } = 96;

        protected override bool InterruptUsed => true;

        protected override void PowerOn()
        {
            Array.Clear(Registers, 0, Registers.Length);
            foreach(var (register, value) in Defaults)
            {
                Registers[register] = value;
            }
            for(var i = 0; i < 8; i++)
            {
                Registers[0x30 + i] = 0x40;
                Registers[0x50 + i] = 0xC8;
            }
            valid = 0;
            FinishTransmission();
            SetPin();
            Continuous(Cycle);
        }

        protected override void Sample()
        {
            var over = 0;
            for(var i = 0; i < 8; i++)
            {
                var enabled = (Registers[0x21] >> i & 1) != 0;
                var count = enabled && (Touched >> i & 1) != 0 ? Clamp(Strength * (128 >> Bits(0x1F, 4, 3)) / 32, 0, 127) : 0;
                Registers[0x10 + i] = (byte)count;
                if(count >= Registers[0x30 + i] && enabled)
                {
                    over |= 1 << i;
                }
            }
            var before = valid;
            valid &= over;
            var most = Bit(0x2A, 7) ? Bits(0x2A, 2, 2) + 1 : 8;
            for(var i = 0; i < 8; i++)
            {
                if((over >> i & 1) != 0 && Count(valid) < most)
                {
                    valid |= 1 << i;
                }
            }
            int pressed = valid & ~before, released = before & ~valid;
            Registers[0x03] |= (byte)valid;
            Put(0x02, 2, over != valid);
            Put(0x02, 0, Registers[0x03] != 0);
            if(((pressed | (Bit(0x44, 0) ? 0 : released)) & Registers[0x27]) != 0)
            {
                Put(0x00, 0, true);
            }
            SetPin();
        }

        public override void FinishTransmission()
        {
            base.FinishTransmission();
            spiCommand = 0;
            spiOut = 0xFF;
        }

        public override byte Transmit(byte data)
        {
            var answer = spiOut;
            spiOut = 0xFF;
            Update();
            switch(spiCommand)
            {
            case 0x7D:
                spiPointer = data;
                spiCommand = 0;
                break;
            case 0x7E:
                WriteRegister(spiPointer, data);
                spiPointer = spiPointer + 1 & 0xFF;
                spiCommand = 0;
                break;
            default:
                if(data == 0x7F)
                {
                    spiOut = ReadRegister(spiPointer);
                    spiPointer = spiPointer + 1 & 0xFF;
                }
                else
                {
                    spiCommand = data;
                }
                break;
            }
            return answer;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register == 0x00)
            {
                var off = (value & 0x30) != 0;
                if(off != ((Registers[0x00] & 0x30) != 0))
                {
                    if(off)
                    {
                        StopSampling();
                        valid = 0;
                    }
                    else
                    {
                        Continuous(Cycle);
                    }
                }
                var attention = Bit(0x00, 0);
                Registers[0x00] = (byte)(value & 0xF0 | (attention ? value & 1 : 0));
                if((value & 1) == 0 || (value & 0x10) != 0)
                {
                    Put(0x00, 0, false);
                    Registers[0x03] = (byte)valid;
                    Put(0x02, 0, valid != 0);
                }
                SetPin();
                return;
            }
            if(register < 0x1F || register >= 0x50 && register < 0x60 || register > 0x95)
            {
                return;
            }
            Registers[register] = value;
            if(register == 0x24 && Converting)
            {
                Continuous(Cycle);
            }
            if(register == 0x26)
            {
                Registers[0x26] = 0;                                    // the calibration is done at once
            }
            SetPin();
        }

        private static int Count(int bits)
        {
            var count = 0;
            for(; bits != 0; bits &= bits - 1)
            {
                count++;
            }
            return count;
        }

        private double Cycle => 0.035 * (Bits(0x24, 0, 2) + 1);

        private void SetPin()
        {
            Interrupt.Set(Bit(0x00, 0) != Bit(0x44, 6));
        }

        private int valid, spiPointer;
        private byte spiCommand, spiOut;

        private static readonly (int, byte)[] Defaults =
        {
            (0x1F, 0x2F), (0x20, 0x20), (0x21, 0xFF), (0x22, 0xA4), (0x23, 0x07), (0x24, 0x39), (0x27, 0xFF), (0x28, 0xFF), (0x2A, 0x80),
            (0x2D, 0xFF), (0x2F, 0x8A), (0x38, 0x01), (0x41, 0x39), (0x42, 0x02), (0x43, 0x40), (0x44, 0x40), (0x84, 0x20), (0x85, 0x14),
            (0x86, 0x5D), (0x88, 0x04), (0x90, 0xF0), (0x91, 0xF0), (0x92, 0xF0), (0x93, 0xF0), (0xFD, 0x50), (0xFE, 0x5D), (0xFF, 0x83),
        };
    }

    /// <summary>
    /// Microchip (Atmel) AT42QT1070 touch sensor for 7 keys in its I2C mode (0x1B).
    /// <list type="bullet">
    /// <item>Identity 00 = 2E, firmware 01 = 15. 02 tells a touch (bit 0) and a calibration (bit 7), 03 the touched keys.</item>
    /// <item>Every 8 ms times the value of 36 the signals (04) are compared with the references (12) less the thresholds (20); a key counts after
    /// as many samples as its integrator (2E) says.</item>
    /// <item>27 bits 1 and 0 put a key into a group in which only the strongest is touched; after power-up all are in group 1.</item>
    /// <item>CHANGE falls when a key changes and rises when 02 or 03 is read. Writing to 38 calibrates, to 39 resets.</item>
    /// </list>
    /// <see cref="Touched"/> has a bit for each key, all equally strong: of a group the one that was touched before or the lowest counts.
    /// Not modelled: the mode without a bus, the guard key, the recalibration of a key that is held too long (37), drift.
    /// </summary>
    [Chip("AT42QT1070", 0x1B)]
    public class AT42QT1070 : RegisterChip
    {
        public AT42QT1070(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("", 0, 127)] public int Touched { get; set; } = 0;

        protected override bool InterruptUsed => true;

        protected override void PowerOn()
        {
            Array.Clear(Registers, 0, Registers.Length);
            Array.Clear(counts, 0, counts.Length);
            Registers[0x00] = 0x2E;
            Registers[0x01] = 0x15;
            for(var i = 0; i < 7; i++)
            {
                Registers[0x20 + i] = 20;
                Registers[0x27 + i] = 0x21;
                Registers[0x2E + i] = 4;
            }
            Registers[0x36] = 2;
            Registers[0x37] = 180;
            Calibrate();
        }

        private void Calibrate()
        {
            Put(0x02, 7, true);
            calibratedAt = Now + 0.15;
            Interrupt.Set(false);
            Continuous(Interval);
        }

        protected override void Sample()
        {
            if(Bit(0x02, 7))
            {
                if(Now < calibratedAt)
                {
                    return;
                }
                Put(0x02, 7, false);
                for(var i = 0; i < 7; i++)
                {
                    Big(0x12 + 2 * i, Free);
                }
                Interrupt.Set(false);
            }
            int before = Registers[0x03], keys = before;
            for(var i = 0; i < 7; i++)
            {
                Big(0x04 + 2 * i, Free - ((Touched >> i & 1) != 0 ? Depth : 0));
                var reference = Registers[0x12 + 2 * i] << 8 | Registers[0x13 + 2 * i];
                var over = reference - (Registers[0x04 + 2 * i] << 8 | Registers[0x05 + 2 * i]) >= Registers[0x20 + i];
                var on = (keys >> i & 1) != 0;
                if(over && !on && Blocked(i, keys))
                {
                    over = false;
                }
                counts[i] = over == on ? 0 : counts[i] + 1;
                if(counts[i] >= Math.Max(2, (int)Registers[0x2E + i]))
                {
                    counts[i] = 0;
                    keys ^= 1 << i;
                }
            }
            Registers[0x03] = (byte)keys;
            Put(0x02, 0, keys != 0);
            if(keys != before)
            {
                Interrupt.Set(false);
            }
        }

        private bool Blocked(int key, int keys)
        {
            var group = Registers[0x27 + key] & 3;
            for(var i = 0; i < 7 && group != 0; i++)
            {
                if(i != key && (Registers[0x27 + i] & 3) == group && ((keys >> i & 1) != 0 || i < key && (Touched >> i & 1) != 0))
                {
                    return true;
                }
            }
            return false;
        }

        protected override byte ReadRegister(int register)
        {
            if(register == 0x02 || register == 0x03)
            {
                Interrupt.Set(true);
            }
            return Registers[register];
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register < 0x20 || register > 0x39)
            {
                return;
            }
            if(register == 0x39 && value != 0)
            {
                StopSampling();
                PowerOn();
            }
            else if(register == 0x38 && value != 0)
            {
                Calibrate();
            }
            else if(register < 0x38)
            {
                Registers[register] = value;
                if(register == 0x36)
                {
                    Continuous(Interval);
                }
            }
        }

        private double Interval => Math.Max(1, (int)Registers[0x36]) * 0.008;

        private readonly int[] counts = new int[7];
        private double calibratedAt;

        private const int Free = 800, Depth = 60;
    }

    /// <summary>
    /// TI TSC2046 (ADS7846, XPT2046) controller of a resistive touch screen with two more inputs and a thermometer (SPI).
    /// <list type="bullet">
    /// <item>The control byte: start bit 7, channel 6 to 4 (1 Y, 5 X, 3 Z1, 4 Z2, 2 battery through 1/4, 6 AUX, 0 and 7 temperature), bit 3 for
    /// 8 bits, bit 2 against the reference instead of the plates, bits 1 and 0 reference and converter stay on.</item>
    /// <item>The result comes in the next 12 clocks after one clock of BUSY, high bit first; the second of its bytes may be the next
    /// control byte.</item>
    /// <item>PENIRQ is low while <see cref="Touched"/> and bit 0 of the last control byte is 0.</item>
    /// </list>
    /// X and Y are places on the plates in percent, <see cref="TouchResistance"/> is between them where they are pressed. The plates have
    /// <see cref="PlateX"/> and <see cref="PlateY"/> ohms and the <see cref="Supply"/>. With the internal reference off, the one at the
    /// pin is used, <see cref="Reference"/>. Not modelled: noise, the time the plates and the reference take to settle.
    /// </summary>
    [Chip("TSC2046", 0)]
    public class TSC2046 : SensorChip
    {
        public TSC2046(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("%", 5, 95)] public double X { get; set; } = 50;
        [Measures("%", 5, 95)] public double Y { get; set; } = 50;
        [Measures("ohm", 100, 1000)] public double TouchResistance { get; set; } = 300;
        [Measures("V", 0.5, 5.5)] public double Battery { get; set; } = 3.7;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;
        public double Auxiliary { get; set; } = 1;
        public double PlateX { get; set; } = 400;
        public double PlateY { get; set; } = 300;
        public double Supply { get; set; } = 3.3;
        public double Reference { get; set; } = 2.5;

        public bool Touched
        {
            get => touched;
            set
            {
                touched = value;
                SetPin();
            }
        }

        public override void Write(byte[] data)
        {
            this.Log(LogLevel.Warning, "This chip has no I2C port");
        }

        public override byte[] Read(int count = 1) => new byte[count];

        public override void FinishTransmission()
        {
            left = 0;
            output = 0;
        }

        public override byte Transmit(byte data)
        {
            var answer = left > 0 ? (byte)(output >> 8) : (byte)0;
            if(left > 0)
            {
                output = output << 8 & 0xFF00;
                left--;
            }
            if((data & 0x80) != 0 && left == 0)
            {
                power = data & 3;
                var code = Convert(data >> 4 & 7, (data & 4) != 0);
                output = (data & 8) != 0 ? code >> 4 << 7 : code << 3;
                left = 2;
                SetPin();
            }
            return answer;
        }

        protected override void PowerOn()
        {
            power = 0;
            FinishTransmission();
            SetPin();
        }

        protected override void Sample()
        {
        }

        private int Convert(int channel, bool againstReference)
        {
            double volts;
            double x = PlateX * X / 100, y = PlateY * (1 - Y / 100);
            switch(channel)
            {
            case 0: volts = LowDiode; break;
            case 1: volts = touched ? Supply * Y / 100 : 0; break;
            case 2: volts = Battery / 4; break;
            case 3: volts = touched ? Supply * x / (x + TouchResistance + y) : 0; break;
            case 4: volts = touched ? Supply * (x + TouchResistance) / (x + TouchResistance + y) : Supply; break;
            case 5: volts = touched ? Supply * X / 100 : 0; break;
            case 6: volts = Auxiliary; break;
            default: volts = LowDiode + (Temperature + 273) / 2.573 / 1000; break;
            }
            var full = !againstReference ? Supply : (power & 2) != 0 ? 2.5 : Reference;
            return full <= 0 ? 4095 : Clamp(volts / full * 4096, 0, 4095);
        }

        private double LowDiode => 0.6 - 0.0021 * (Temperature - 25);

        private void SetPin()
        {
            Interrupt.Set(!(touched && (power & 1) == 0));
        }

        private bool touched = true;
        private int power, output, left;
    }

    /// <summary>
    /// Adafruit 4026, a soil moisture sensor with the seesaw firmware (I2C 0x36).
    /// <list type="bullet">
    /// <item>Two bytes say the module and the function; the answer can be read after a pause, 3 ms for the moisture and 1 ms for others.</item>
    /// <item>Module 00: 01 the processor (55), 02 the version with the product's number 4026 in its upper half, 03 the modules,
    /// 04 the temperature in 1/65536 degC, 7F = FF resets. Module 0F: 10 the moisture.</item>
    /// </list>
    /// <see cref="Moisture"/> is the number the chip gives: about 200 in dry air, 2000 in water. Numbers have their high byte first.
    /// Not modelled: the other modules of the seesaw firmware and the change of the address.
    /// </summary>
    [Chip("SEESAW_SOIL", 0x36)]
    public class SeesawSoil : SensorChip
    {
        public SeesawSoil(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("", 200, 2000)] public double Moisture { get; set; } = 500;
        [Measures("degC", -10, 60)] public double Temperature { get; set; } = 22;

        public override void Write(byte[] data)
        {
            foreach(var value in data)
            {
                written.Add(value);
                if(written.Count == 2)
                {
                    Ask(written[0] << 8 | written[1]);
                }
                else if(written.Count == 3 && written[0] == 0x00 && written[1] == 0x7F && value == 0xFF)
                {
                    awakeAt = Now + 0.01;
                }
            }
        }

        public override byte[] Read(int count = 1)
        {
            written.Clear();
            var bytes = new byte[count];
            var ready = Now >= readyAt;
            for(var i = 0; i < count; i++)
            {
                bytes[i] = ready && i < answer.Length ? answer[i] : (byte)0xFF;
            }
            return bytes;
        }

        public override void FinishTransmission()
        {
            written.Clear();
        }

        protected override void PowerOn()
        {
            written.Clear();
            answer = new byte[0];
            readyAt = awakeAt = 0;
        }

        protected override void Sample()
        {
        }

        private void Ask(int function)
        {
            answer = new byte[0];
            if(Now < awakeAt)
            {
                return;
            }
            readyAt = Now + 0.0001;
            switch(function)
            {
            case 0x0001: answer = new byte[] { 0x55 }; break;
            case 0x0002: answer = Number(4026 << 16 | 1234); break;
            case 0x0003: answer = Number(1 << 0x0F | 1); break;
            case 0x0004:
                answer = Number((int)Math.Round(Temperature * 65536));
                readyAt = Now + 0.0008;
                break;
            case 0x0F10:
                var moisture = Unsigned(Moisture, 16);
                answer = new[] { (byte)(moisture >> 8), (byte)moisture };
                readyAt = Now + 0.0025;
                break;
            }
        }

        private static byte[] Number(int value)
        {
            return new[] { (byte)(value >> 24), (byte)(value >> 16), (byte)(value >> 8), (byte)value };
        }

        private readonly List<byte> written = new List<byte>();
        private byte[] answer;
        private double readyAt, awakeAt;
    }
}
