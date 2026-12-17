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
    /// <summary>A chip with 8-bit registers behind 16-bit addresses, the high byte first, that count up by themselves.</summary>
    public abstract class WideRegisterChip : SensorChip
    {
        protected WideRegisterChip(IMachine machine) : base(machine)
        {
        }

        public override void Reset()
        {
            pointer = 0;
            addressBytes = 0;
            base.Reset();
        }

        public override void Write(byte[] data)
        {
            Update();
            foreach(var value in data)
            {
                if(addressBytes < 2)
                {
                    pointer = addressBytes == 0 ? value << 8 : pointer | value;
                    if(++addressBytes == 2)
                    {
                        Addressed(pointer);
                    }
                    continue;
                }
                var at = pointer;
                pointer = at + 1 & 0xFFFF;
                WriteRegister(at, value);
            }
        }

        public override byte[] Read(int count = 1)
        {
            Update();
            addressBytes = 0;
            var answer = new byte[count];
            for(var i = 0; i < count; i++)
            {
                answer[i] = ReadRegister(pointer);
                pointer = pointer + 1 & 0xFFFF;
            }
            return answer;
        }

        public override void FinishTransmission()
        {
            addressBytes = 0;
        }

        /// <summary>A write or read begins at this address.</summary>
        protected virtual void Addressed(int register)
        {
        }

        protected abstract byte ReadRegister(int register);
        protected abstract void WriteRegister(int register, byte value);

        private int pointer, addressBytes;
    }

    /// <summary>
    /// ST VL53L1X, VL53L4CD and VL53L4CX laser distance sensors (I2C 0x29) as ST's ultra light drivers and the Pololu
    /// library use them.
    /// <list type="bullet">
    /// <item>Identity at 010F: EA CC (VL53L1X), EB AA (VL53L4CD), EB 10 (VL53L4CX); 00E5 bit 0 is set 1.2 ms after the start or
    /// the release of the software reset 0000.</item>
    /// <item>0087 starts (10 one shot, 20 and 21 back to back, 40 every inter-measurement time of 006C) and stops (00, 80). A
    /// measurement takes what the timeouts 005E and 0061 and the laser periods 0060 and 0063 say.</item>
    /// <item>Result at 0089: status (9 right, 4 no target), stream count, SPADs, signal, ambient light, sigma and the distance in mm
    /// at 0096.</item>
    /// <item>Interrupt: 0031 bit 0 and the pin with the polarity of 0030 bit 4, 0086 clears it; 0046 chooses every measurement or
    /// the window 0072 (high) and 0074 (low).</item>
    /// </list>
    /// <see cref="Distance"/> beyond the part's range is no target. Not modelled: the region of interest and the calibrations (offset,
    /// crosstalk) change nothing; a changed I2C address; the histogram mode of ST's full driver for the VL53L4CX.
    /// </summary>
    [Chip("VL53L1X", 0x29)]
    [Chip("VL53L4CD", 0x29, "variant=VL53L4CD")]
    [Chip("VL53L4CX", 0x29, "variant=VL53L4CX")]
    public class VL53L1X : WideRegisterChip
    {
        public VL53L1X(IMachine machine, string variant = "VL53L1X") : base(machine)
        {
            switch(variant)
            {
            case "VL53L1X": identity = 0xEACC; farthest = 4000; break;
            case "VL53L4CD": identity = 0xEBAA; farthest = 1300; break;
            case "VL53L4CX": identity = 0xEB10; farthest = 6000; break;
            default: throw new Antmicro.Renode.Exceptions.ConstructionException($"No such variant: {variant}");
            }
            Reset();
        }

        [Measures("mm", 0, 1300)] public double Distance { get; set; } = 250;
        /// <summary>Light of the target and of the room, in kcps for the whole receiver.</summary>
        public double Signal { get; set; } = 20000;
        public double Ambient { get; set; } = 200;

        protected override bool InterruptUsed => true;

        protected override void PowerOn()
        {
            Array.Clear(registers, 0, registers.Length);
            Big(0x0006, 0xBCCD);                                        // oscillator, 4.12 bits: 11.8 MHz
            Big(0x00DE, 500);                                           // inter-measurement clocks in a ms
            registers[0x0030] = 0x11;
            registers[0x0046] = 0x20;
            registers[0x0060] = 0x0B;
            registers[0x0063] = 0x09;
            registers[0x0001] = 0x29;
            Big(0x010F, identity);
            stream = 0;
            pending = false;
            held = false;
            bootedAt = Now + 0.0012;
            SetPin();
        }

        protected override void Sample()
        {
            var seen = Distance >= 0 && Distance <= farthest;
            var distance = seen ? Unsigned(Distance, 16) : 0;
            registers[0x0089] = (byte)(seen ? 9 : 4);
            registers[0x008B] = (byte)stream;
            stream = stream == 255 ? 128 : stream + 1;
            Big(0x008C, 64 << 8);                                       // SPADs, 8.8 bits
            Big(0x008E, seen ? Unsigned(Signal / 8, 16) : 0);
            Big(0x0090, Unsigned(Ambient / 8, 16));
            Big(0x0092, seen ? 2 * 4 : 0);                              // 2 mm
            Big(0x0096, distance);
            Big(0x0098, seen ? Unsigned(Signal / 8, 16) : 0);
            if(Wanted(distance, seen))
            {
                pending = true;
                SetPin();
            }
        }

        protected override byte ReadRegister(int register)
        {
            switch(register)
            {
            case 0x0031: return (byte)(pending == ActiveHigh ? 0x03 : 0x02);
            case 0x0088: return (byte)(pending ? 0x20 : 0x00);
            case 0x00E5: return (byte)(!held && Now >= bootedAt ? 0x03 : 0x02);
            default: return register < registers.Length ? registers[register] : (byte)0;
            }
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register >= 0x0088 && register <= 0x00D7 || register >= 0x010F || register == 0x0031 || register == 0x00E5)
            {
                return;
            }
            if(register == 0x0000)
            {
                if(value == 0)
                {
                    StopSampling();
                    held = true;
                }
                else if(held)
                {
                    StopSampling();
                    PowerOn();
                }
                return;
            }
            registers[register] = value;
            switch(register)
            {
            case 0x0030:
                SetPin();
                break;
            case 0x0086:
                if((value & 1) != 0)
                {
                    pending = false;
                    SetPin();
                }
                break;
            case 0x0087:
                Start(value);
                break;
            }
        }

        private void Start(byte mode)
        {
            StopSampling();
            if((mode & 0x70) == 0 || (mode & 0x80) != 0)
            {
                return;
            }
            stream = 0;
            var once = Timeout(0x005E, 0x0060) + 0.0025;
            if((mode & 0x01) == 0)
            {
                once += Timeout(0x0061, 0x0063) + 0.0018;
            }
            if((mode & 0x10) != 0)
            {
                Single(once);
                return;
            }
            var clocks = (double)((uint)Word(0x006C) << 16 | (uint)Word(0x006E));
            Continuous((mode & 0x40) != 0 ? Math.Max(once, clocks / (Word(0x00DE) & 0x3FF) / 1000) : once);
        }

        /// <summary>Seconds of a timeout, (mantissa * 2^exponent + 1) turns of 2304 laser periods.</summary>
        private double Timeout(int register, int laser)
        {
            var turns = (registers[register + 1] << registers[register]) + 1.0;
            var clock = Word(0x0006) / 4096.0 * 1e6 * 64;               // the PLL's
            return turns * 2304 * 2 * (registers[laser] + 1) / clock;
        }

        private bool Wanted(int distance, bool seen)
        {
            var how = registers[0x0046];
            if((how & 0x20) != 0)
            {
                return true;
            }
            if(!seen)
            {
                return (how & 0x40) != 0;
            }
            int high = Word(0x0072), low = Word(0x0074);
            switch(how & 3)
            {
            case 0: return distance < low;
            case 1: return distance > high;
            case 2: return distance < low || distance > high;
            default: return distance >= low && distance <= high;
            }
        }

        private bool ActiveHigh => (registers[0x0030] & 0x10) == 0;

        private void SetPin()
        {
            Interrupt.Set(pending == ActiveHigh);
        }

        private int Word(int register) => registers[register] << 8 | registers[register + 1];

        private void Big(int register, int value)
        {
            registers[register] = (byte)(value >> 8);
            registers[register + 1] = (byte)value;
        }

        private readonly int identity;
        private readonly double farthest;
        private readonly byte[] registers = new byte[0x400];
        private int stream;
        private bool pending, held;
        private double bootedAt;
    }

    /// <summary>
    /// ST VL6180X distance (to about 10, at most 20 cm) and ambient light sensor (I2C 0x29) as the Adafruit and Pololu libraries
    /// use it.
    /// <list type="bullet">
    /// <item>Identity 000 = B4; 016 = 01 after a reset until the firmware clears it.</item>
    /// <item>018 starts a distance, 038 a light measurement: 01 once, 03 again and again with the periods 01B and 03E (10 ms units)
    /// until the next 01. 04D and 04E tell ready and the error, 04F what is new (4: a sample), 015 clears it.</item>
    /// <item>Distance in mm at 062 with the scale of 096 (253, 127, 84 for 1, 2 and 3 mm), 7 in the high half of 04D and 255 without a target;
    /// light at 050, 0.32 lx a count at gain 1 and 100 ms (gain 03F, time 040).</item>
    /// <item>GPIO1 (011: 10 for the interrupt, 20 in bit 5 for active high) follows 04F for the sources chosen in 014.</item>
    /// </list>
    /// Not modelled: the windows of 014 (a threshold mode acts as a new sample does), the averaging, the calibrations, history and
    /// interleaved mode, a changed I2C address.
    /// </summary>
    [Chip("VL6180X", 0x29)]
    public class VL6180X : WideRegisterChip
    {
        public VL6180X(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("mm", 0, 100)] public double Distance { get; set; } = 50;
        [Measures("lx", 0, 20000)] public double Light { get; set; } = 300;

        protected override bool InterruptUsed => (registers[0x011] & 0x10) != 0;

        protected override void PowerOn()
        {
            Array.Clear(registers, 0, registers.Length);
            registers[0x000] = 0xB4;
            registers[0x001] = 0x01;
            registers[0x002] = 0x03;
            registers[0x003] = 0x01;
            registers[0x004] = 0x02;
            registers[0x010] = 0x60;
            registers[0x011] = 0x20;
            registers[0x016] = 0x01;
            registers[0x01B] = 0xFF;
            registers[0x01C] = 0x31;
            registers[0x03E] = 0xFF;
            registers[0x03F] = 0x06;
            registers[0x04D] = 0x01;
            registers[0x04E] = 0x01;
            registers[0x097] = 253;
            registers[0x212] = 0x29;
            distanceDue = lightDue = double.MaxValue;
            SetPin();
        }

        protected override void Sample()
        {
            var now = Now;
            if(now >= distanceDue - 1e-7)
            {
                TakeDistance();
                distanceDue = Again(0x018, now, 0x01B, DistanceTime);
            }
            if(now >= lightDue - 1e-7)
            {
                TakeLight();
                lightDue = Again(0x038, now, 0x03E, LightTime);
            }
            SetPin();
            Plan();
        }

        protected override byte ReadRegister(int register)
        {
            return register < registers.Length ? registers[register] : (byte)0;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register < 0x005 || register >= 0x04D && register <= 0x068 || register >= registers.Length)
            {
                return;
            }
            switch(register)
            {
            case 0x015:
                if((value & 1) != 0)
                {
                    registers[0x04F] &= 0xF8;
                }
                if((value & 2) != 0)
                {
                    registers[0x04F] &= 0xC7;
                }
                if((value & 4) != 0)
                {
                    registers[0x04F] &= 0x3F;
                }
                break;
            case 0x018:
                distanceDue = Command(register, value, distanceDue, DistanceTime);
                registers[0x04D] = (byte)(distanceDue == double.MaxValue ? registers[0x04D] | 1 : 0);
                Plan();
                return;
            case 0x038:
                lightDue = Command(register, value, lightDue, LightTime);
                registers[0x04E] = (byte)(lightDue == double.MaxValue ? registers[0x04E] | 1 : 0);
                Plan();
                return;
            default:
                registers[register] = value;
                break;
            }
            SetPin();
            Plan();
        }

        /// <summary>Bit 0 starts or, in a running series, stops; it clears by itself. Bit 1 chooses the series.</summary>
        private double Command(int register, byte value, double due, double time)
        {
            var series = (registers[register] & 2) != 0 && due != double.MaxValue;
            registers[register] = (byte)(value & 2);
            return (value & 1) == 0 ? due : series ? double.MaxValue : Now + time;
        }

        private double Again(int command, double now, int period, double time)
        {
            return (registers[command] & 2) == 0 ? double.MaxValue : now + Math.Max(time, (registers[period] + 1) * 0.01);
        }

        private void Plan()
        {
            var due = Math.Min(distanceDue, lightDue);
            if(due == double.MaxValue)
            {
                StopSampling();
            }
            else
            {
                Single(Math.Max(0, due - Now));
            }
        }

        private void TakeDistance()
        {
            var scale = Math.Max(1, (int)Math.Round(253.0 / Math.Max(1, registers[0x096] << 8 | registers[0x097])));
            var seen = Distance <= 200 * scale && Distance / scale < 255;
            registers[0x062] = (byte)(seen ? Clamp(Distance / scale, 0, 254) : 255);
            registers[0x064] = registers[0x062];
            registers[0x04D] = (byte)(seen ? 0x01 : 0x71);
            registers[0x04F] = (byte)(registers[0x04F] & 0x38 | ((registers[0x014] & 7) != 0 ? 4 : 0));
        }

        private void TakeLight()
        {
            var counts = Light / 0.32 * Gains[registers[0x03F] & 7] * Integration / 100;
            registers[0x04E] = (byte)(counts > 65535 ? 0x11 : 0x01);
            registers[0x050] = (byte)(Unsigned(counts, 16) >> 8);
            registers[0x051] = (byte)Unsigned(counts, 16);
            registers[0x04F] = (byte)(registers[0x04F] & 0xC7 | ((registers[0x014] & 0x38) != 0 ? 0x20 : 0));
        }

        private void SetPin()
        {
            var active = (registers[0x04F] & 0x3F) != 0 && (registers[0x011] & 0x10) != 0;
            Interrupt.Set(active == ((registers[0x011] & 0x20) != 0));
        }

        private double Integration => ((registers[0x040] & 1) << 8 | registers[0x041]) + 1;             // ms
        private double LightTime => Integration / 1000;

        private readonly byte[] registers = new byte[0x300];
        private double distanceDue, lightDue;

        private const double DistanceTime = 0.015;
        private static readonly double[] Gains = { 20, 10, 5, 2.5, 1.67, 1.25, 1, 40 };
    }
}
