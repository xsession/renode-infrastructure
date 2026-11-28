//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Goodix GT911 capacitive touch controller (I2C 0x5D or 0x14, 16-bit big-endian register addresses, reads and
    /// writes auto-increment). Product ID 0x8140 "911", firmware 0x8144, X/Y resolution 0x8146/0x8148, the
    /// configuration block 0x8047-0x8100 (version, output size, touch count, INT trigger), the status 0x814E (buffer
    /// ready bit 7, touch count in bits 3-0) and five 8-byte points from 0x814F (track id, X, Y, size, all little
    /// endian). <see cref="Touch"/>, <see cref="TouchPoints"/> and <see cref="Release"/> drive it: each change sets the
    /// buffer ready flag and pulses INT (connect it to the host's interrupt pin). The host clears the status by writing
    /// 0 to 0x814E; while a finger stays down the next scan reports it again.
    /// </summary>
    public class GT911 : II2CPeripheral
    {
        public GT911(int width = 480, int height = 800)
        {
            IRQ = new GPIO();
            this.width = width;
            this.height = height;
            Reset();
        }

        public GPIO IRQ { get; }

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            Set(0x8140, (byte)'9', (byte)'1', (byte)'1', 0);
            Set(0x8144, 0x60, 0x10);
            Set(0x8146, (byte)width, (byte)(width >> 8), (byte)height, (byte)(height >> 8));
            // configuration: version 'A', output size, 5 touches, INT on the rising edge
            Set(0x8047, 0x41, (byte)width, (byte)(width >> 8), (byte)height, (byte)(height >> 8), 5, 0x0C);
            points.Clear();
            pointer = 0;
            IRQ.Unset();
        }

        public void Write(byte[] data)
        {
            if(data.Length < 2)
            {
                return;
            }
            pointer = data[0] << 8 | data[1];
            for(var i = 2; i < data.Length; i++)
            {
                WriteRegister(pointer++, data[i]);
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = ReadRegister(pointer++);
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        /// <summary>One finger down (or moved) at (<paramref name="x"/>, <paramref name="y"/>).</summary>
        public void Touch(int x, int y)
        {
            TouchPoints($"{x},{y}");
        }

        /// <summary>Up to five fingers: "x,y;x,y;...". An empty string lifts them all.</summary>
        public void TouchPoints(string list)
        {
            points.Clear();
            foreach(var p in (list ?? "").Split(new[] { ';' }, StringSplitOptions.RemoveEmptyEntries).Take(5))
            {
                var xy = p.Split(',');
                points.Add(Tuple.Create(int.Parse(xy[0].Trim()), int.Parse(xy[1].Trim())));
            }
            Update();
        }

        public void Release()
        {
            TouchPoints("");
        }

        /// <summary>How many times the host cleared the buffer status (reports read).</summary>
        public int Reports { get; private set; }

        private void Update()
        {
            ready = true;
            IRQ.Blink();
            this.Log(LogLevel.Debug, "touch {0}", string.Join(";", points.Select(p => $"{p.Item1},{p.Item2}")));
        }

        private byte ReadRegister(int address)
        {
            if(address == 0x814E)
            {
                return (byte)((ready ? 0x80 : 0) | points.Count);
            }
            if(address >= 0x814F && address < 0x814F + 5 * 8)
            {
                var n = (address - 0x814F) / 8;
                var field = (address - 0x814F) % 8;
                if(n >= points.Count)
                {
                    return 0;
                }
                var (x, y) = (points[n].Item1, points[n].Item2);
                switch(field)
                {
                case 0: return (byte)n;
                case 1: return (byte)x;
                case 2: return (byte)(x >> 8);
                case 3: return (byte)y;
                case 4: return (byte)(y >> 8);
                case 5: return 0x20; // size
                default: return 0;
                }
            }
            return address >= Base && address < Base + regs.Length ? regs[address - Base] : (byte)0;
        }

        private void WriteRegister(int address, byte value)
        {
            if(address == 0x814E)
            {
                // the host finished reading; a finger still down is reported again at the next scan
                Reports++;
                ready = points.Count > 0;
                return;
            }
            if(address >= 0x8140 && address < 0x8150 || address < Base || address >= Base + regs.Length)
            {
                return;
            }
            regs[address - Base] = value;
        }

        private void Set(int address, params byte[] values)
        {
            for(var i = 0; i < values.Length; i++)
            {
                regs[address - Base + i] = values[i];
            }
        }

        private bool ready;
        private int pointer;
        private readonly int width;
        private readonly int height;
        private readonly byte[] regs = new byte[0x200];
        private readonly List<Tuple<int, int>> points = new List<Tuple<int, int>>();

        private const int Base = 0x8000;
    }
}
