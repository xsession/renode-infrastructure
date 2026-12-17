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
    /// ST VL53L5CX and VL53L7CX distance sensors with 4x4 or 8x8 zones (I2C 0x29), as ST's ultra light driver uses them.
    /// <list type="bullet">
    /// <item>7FFF selects a page. Page 0 has the identity (F0, 02), the start and the sleep of the processor and its status 06; the
    /// firmware's 84 KB go to pages 9, A and B. They are counted, not looked at. Without them the processor does not start.</item>
    /// <item>Page 2: a command ends at 2FFF, its status is at 2C00 and its answer at 2C04. Blocks of data are written and read by
    /// their index; the firmware's settings are such blocks (5450 zones, 5458 frequency, AD30 mode, CD60 to CD78 the output).</item>
    /// <item>In ranging, the frame with the chosen blocks is at address 0 of page 2. Distances have 1/4 mm, zones count along a row, then
    /// row by row. All is in 32-bit words, the high byte first.</item>
    /// </list>
    /// A flat target: <see cref="Distance"/> is its middle, <see cref="SlopeX"/> and <see cref="SlopeY"/> how much farther the last zone of
    /// a row or column is than its first; <see cref="SetZone"/> puts something else in front of a zone. Nothing beyond 4 m (VL53L7CX:
    /// 3.5 m) is seen. With <c>loaded: true</c> (the _PRELOADED names) the chip starts as ST's initialization leaves it, for a firmware
    /// that does not carry ST's. Not modelled: more than one target for a zone, motion (its block is empty), crosstalk and the sharpener,
    /// detection thresholds, a changed I2C address. What the real processor answers to wrong commands is not known.
    /// </summary>
    [Chip("VL53L5CX", 0x29)]
    [Chip("VL53L7CX", 0x29, "variant=VL53L7CX")]
    [Chip("VL53L5CX_PRELOADED", 0x29, "loaded=true")]
    [Chip("VL53L7CX_PRELOADED", 0x29, "variant=VL53L7CX,loaded=true")]
    public class VL53L5CX : WideRegisterChip
    {
        public VL53L5CX(IMachine machine, string variant = "VL53L5CX", bool loaded = false) : base(machine)
        {
            if(variant != "VL53L5CX" && variant != "VL53L7CX")
            {
                throw new Antmicro.Renode.Exceptions.ConstructionException($"No such variant: {variant}");
            }
            farthest = variant == "VL53L5CX" ? 4000 : 3500;
            this.loaded = loaded;
            Reset();
        }

        [Measures("mm", 300, 3000)] public double Distance { get; set; } = 500;
        [Measures("mm", -200, 200)] public double SlopeX { get; set; } = 0;
        [Measures("mm", -200, 200)] public double SlopeY { get; set; } = 0;
        public double Temperature { get; set; } = 30;

        /// <summary>The distance one zone sees, in mm; negative: the flat target again.</summary>
        public void SetZone(int zone, double distance)
        {
            if(distance < 0)
            {
                zones.Remove(zone);
            }
            else
            {
                zones[zone] = distance;
            }
        }

        public void ClearZones()
        {
            zones.Clear();
        }

        /// <summary>The bytes of the firmware that came so far, and whether the processor runs it.</summary>
        public int FirmwareBytes { get; private set; }
        public bool Running { get; private set; }

        protected override bool InterruptUsed => true;

        protected override void PowerOn()
        {
            pages.Clear();
            Array.Clear(data, 0, data.Length);
            page = loaded ? 2 : 0;
            FirmwareBytes = 0;
            stream = 0;
            frameSize = 0;
            stopped = false;
            answerAt = bootAt = 0;
            Running = loaded;
            Page(0)[0x00] = 0xF0;
            Page(0)[0x01] = 0x02;
            Page(0)[0x09] = 0x04;
            Defaults();
            Interrupt.Set(true);
        }

        /// <summary>The settings ST's initialization leaves: 4x4 zones once a second.</summary>
        private void Defaults()
        {
            Host(0x5450, 4);
            Host(0x5451, 4);
            Host(0x5454, 8);
            Host(0x5455, 8);
            Host(0x5459, 1);
            Host(0xAD31, 3);
            Host(0xAD33, 2);
        }

        protected override void Addressed(int register)
        {
            selecting = register == 0x7FFF;
        }

        protected override byte ReadRegister(int register)
        {
            if(register >= 0x8000)
            {
                return 0;
            }
            if(page == 0 && register == 0x06)
            {
                if(stopped)
                {
                    return 0x80;
                }
                // 0 for a moment while the firmware starts: ST's drivers before and after version 2 wait for different values
                return (byte)((Page(0)[0x09] & 0x06) != 0x02 && Now >= bootAt ? 0x01 : 0x00);
            }
            if(page == 0 && register == 0x07)
            {
                return (byte)(stopped ? 0x84 : 0);
            }
            if(page == 2 && register >= 0x2C00 && register < 0x2C04 && Now < answerAt)
            {
                return 0;
            }
            return Page(page)[register];
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(selecting)
            {
                page = value;
                selecting = false;
                return;
            }
            if(register >= 0x8000)
            {
                return;
            }
            switch(page)
            {
            case 0:
                if(register > 0x01 && register != 0x06 && register != 0x07)
                {
                    Control(register, value);
                }
                return;
            case 1:
                return;
            case 2:
                Page(2)[register] = value;
                if(register == 0x0003 && value == 0x0D)
                {
                    Page(1)[0x21] |= 0x10;                              // the memories can be written, or were written
                }
                else if(register == CommandEnd && Running)
                {
                    Command();
                }
                return;
            case 9:
            case 0x0A:
            case 0x0B:
                FirmwareBytes++;
                return;
            }
        }

        private void Control(int register, byte value)
        {
            var registers = Page(0);
            var before = registers[register];
            registers[register] = value;
            switch(register)
            {
            case 0x0B:
                if(value == 1 && before == 0 && FirmwareBytes >= FirmwareSize)
                {
                    Running = true;
                    bootAt = Now + 0.02;
                }
                else if(value == 1 && before == 0)
                {
                    this.Log(LogLevel.Warning, "The processor is started with {0} of {1} bytes of firmware", FirmwareBytes, FirmwareSize);
                }
                break;
            case 0x0F:
                if(value == 0x40)                                       // a software reset
                {
                    Running = false;
                    FirmwareBytes = 0;
                    StopSampling();
                }
                break;
            case 0x14:
                stopped = value != 0;
                if(stopped)
                {
                    StopSampling();
                }
                break;
            }
        }

        /// <summary>A command ends with what it is (tag, kind) and the size of what came before, the end mark 0F included.</summary>
        private void Command()
        {
            var ui = Page(2);
            int tag = ui[CommandEnd - 3], kind = ui[CommandEnd - 2], size = ui[CommandEnd - 1] << 8 | ui[CommandEnd];
            var at = CommandEnd - 3 - size;
            ui[Status] = (byte)tag;
            ui[Status + 1] = 0x03;
            ui[Status + 2] = ui[Status + 3] = 0;
            answerAt = Now + 0.0005;
            switch(kind)
            {
            case 0x01:
                for(; at > Status && at < CommandEnd - 3;)
                {
                    int index = ui[at] << 8 | ui[at + 1], length = Length(ui[at + 2] << 8 | ui[at + 3]);
                    at += 4;
                    if(index == 0)
                    {
                        break;
                    }
                    for(var i = 0; i < length && at + i <= CommandEnd && index + i < data.Length; i++)
                    {
                        data[index + i] = ui[at + i];
                    }
                    at += length;
                }
                break;
            case 0x02:
                var answer = new List<byte>();
                for(; at > Status && at < CommandEnd - 3; at += 4)
                {
                    int index = ui[at] << 8 | ui[at + 1], length = Length(ui[at + 2] << 8 | ui[at + 3]);
                    if(index == 0)
                    {
                        break;
                    }
                    answer.AddRange(new[] { ui[at], ui[at + 1], ui[at + 2], ui[at + 3] });
                    for(var i = 0; i < length; i++)
                    {
                        answer.Add(index + i < data.Length ? data[index + i] : (byte)0);
                    }
                }
                answer.AddRange(new byte[] { 0, 0, 0, 0x0F, (byte)tag, 0x02, (byte)(size >> 8), (byte)size });
                for(var i = 0; i < answer.Count && Status + 4 + i <= CommandEnd; i++)
                {
                    ui[Status + 4 + i] = answer[i];
                }
                break;
            case 0x03:
                Begin();
                break;
            }
        }

        private void Begin()
        {
            frameSize = 20;
            foreach(var block in Blocks())
            {
                frameSize += 4 + Length((int)(block & 0xFFFF));
            }
            for(var i = 0; i < 4; i++)
            {
                data[0x5448 + i] = (byte)(frameSize >> 24 - 8 * i);     // ST's newer drivers compare it with their own sum
            }
            stream = 0;
            Array.Clear(Page(2), 0, 4);
            Continuous(1.0 / Math.Max(1, Math.Min(60, (int)Host(0x5459))));
        }

        /// <summary>The headers of the blocks chosen for the frame.</summary>
        private IEnumerable<uint> Blocks()
        {
            var count = Math.Min(128, Math.Max(0, (int)Word(0xCD64) - 1));
            for(var i = 0; i < count; i++)
            {
                var header = Word(0xCD78 + 4 * i);
                if(header != 0 && (Word(0xCD68 + 4 * (i / 32)) >> i % 32 & 1) != 0)
                {
                    yield return header;
                }
            }
        }

        /// <summary>The bytes of a block: the size in bits 15 to 4, in elements of as many bytes as bits 3 to 0 say if that is 2 to 12.</summary>
        private static int Length(int header)
        {
            int type = header & 0x0F, size = header >> 4 & 0xFFF;
            return type > 1 && type < 0x0D ? type * size : size;
        }

        protected override void Sample()
        {
            stream = stream >= 254 ? 0 : stream + 1;
            var id = (byte)(stream * 37 + 1);
            // in the order of a host with the low byte first; turned word by word at the end
            var frame = new List<byte> { 0x10, 0x05, 0x05, (byte)stream, 0, 0, 0, 0, id, 0x5A, 0x5A, id, 0x0D, 0, 0, 0 };
            foreach(var header in Blocks())
            {
                if((header & 0x0F) == 0x0D)
                {
                    continue;
                }
                frame.AddRange(BitConverter.GetBytes(header));
                frame.AddRange(Block((int)(header >> 16), (int)(header & 0x0F), (int)(header >> 4 & 0xFFF)));
            }
            frame.AddRange(new byte[] { 0x0F, 0, 0, 0, id, 0x5A, 0x5A, id });
            var memory = Page(2);
            for(var i = 0; i < frame.Count && i < Status; i++)
            {
                memory[i & ~3 | 3 - (i & 3)] = frame[i];
            }
            // it falls when a frame is there; the real pulse is short, its length is not known
            Interrupt.Set(false);
            Interrupt.Set(true);
        }

        private byte[] Block(int index, int type, int size)
        {
            var bytes = new byte[Length(size << 4 | type) + 3 & ~3];
            if(index == 0x54B4)
            {
                bytes[8] = (byte)(sbyte)Clamp(Temperature, -128, 127);
                return bytes;
            }
            if(type < 1 || type > 4 || index < 0x54D0 || index == 0xCC50)
            {
                return bytes;
            }
            for(var zone = 0; zone < size; zone++)
            {
                var distance = Seen(zone, size);
                var seen = distance >= 20 && distance <= farthest;
                uint value;
                switch(index)
                {
                case 0x54D0: value = 2 * 2048; break;                                               // ambient light, kcps for a SPAD
                case 0x55D0: value = 16 * 256; break;                                               // SPADs
                case 0xCF7C: value = seen ? 1u : 0; break;                                          // targets
                case 0xCFBC: value = seen ? (uint)(2048 * Math.Min(5000, 2.5e7 / (distance * distance))) : 0; break;   // signal
                case 0xD2BC: value = seen ? (uint)Unsigned(128 * (2 + distance / 500), 16) : 0; break;                 // sigma
                case 0xD33C: value = seen ? (uint)Unsigned(4 * distance, 15) : 0; break;
                case 0xD43C: value = seen ? 50u : 0; break;                                         // reflectance, half percents
                case 0xD47C: value = seen ? 5u : 255; break;                                        // 5: right
                default: value = 0; break;
                }
                for(var i = 0; i < type; i++)
                {
                    bytes[zone * type + i] = (byte)(value >> 8 * i);
                }
            }
            return bytes;
        }

        private double Seen(int zone, int count)
        {
            if(zones.TryGetValue(zone, out var other))
            {
                return other;
            }
            var side = count >= 64 ? 8 : 4;
            return Distance + SlopeX * (zone % side / (side - 1.0) - 0.5) + SlopeY * (zone / side / (side - 1.0) - 0.5);
        }

        private byte[] Page(int number)
        {
            if(!pages.TryGetValue(number, out var bytes))
            {
                pages[number] = bytes = new byte[0x8000];
            }
            return bytes;
        }

        private uint Word(int index) => (uint)data[index] << 24 | (uint)data[index + 1] << 16 | (uint)data[index + 2] << 8 | data[index + 3];

        /// <summary>A byte of the settings as ST's driver counts them, after it has turned the words.</summary>
        private byte Host(int index) => data[index & ~3 | 3 - (index & 3)];

        private void Host(int index, byte value)
        {
            data[index & ~3 | 3 - (index & 3)] = value;
        }

        private readonly double farthest;
        private readonly bool loaded;
        private readonly Dictionary<int, byte[]> pages = new Dictionary<int, byte[]>();
        private readonly Dictionary<int, double> zones = new Dictionary<int, double>();
        private readonly byte[] data = new byte[0x10000];
        private int page, stream, frameSize;
        private bool selecting, stopped;
        private double answerAt, bootAt;

        private const int Status = 0x2C00, CommandEnd = 0x2FFF, FirmwareSize = 0x8000 + 0x8000 + 0x5000;
    }
}
