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
    /// Relatives with the same coordinate registers derive from it (<see cref="GT9271"/>, <see cref="GT1151"/>): their
    /// product ID, number of points (records of 8 bytes from 0x814F up to 0x814F + 8 x points; the Linux goodix driver
    /// reads a status byte, 8 bytes a contact and a key byte), and where the configuration block starts.
    /// </summary>
    public class GT911 : II2CPeripheral
    {
        public GT911(int width = 480, int height = 800) : this(width, height, "911", 5, 0x8047)
        {
        }

        protected GT911(int width, int height, string product, int maxPoints, int configAddress)
        {
            IRQ = new GPIO();
            this.width = width;
            this.height = height;
            this.product = product;
            this.maxPoints = maxPoints;
            this.configAddress = configAddress;
            Reset();
        }

        /// <summary>The product ID as the chip reports it at 0x8140 (ASCII).</summary>
        public string Product => product;

        public GPIO IRQ { get; }

        public virtual void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            for(var i = 0; i < 4 && i < product.Length; i++)
            {
                regs[0x140 + i] = (byte)product[i];
            }
            SetIdentity();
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

        /// <summary>Up to five fingers (ten on the relatives): "x,y;x,y;...". An empty string lifts them all.</summary>
        public void TouchPoints(string list)
        {
            points.Clear();
            foreach(var p in (list ?? "").Split(new[] { ';' }, StringSplitOptions.RemoveEmptyEntries).Take(maxPoints))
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

        /// <summary>Firmware and resolution registers after the product ID, and the configuration block.</summary>
        protected virtual void SetIdentity()
        {
            Set(0x8144, 0x60, 0x10);
            Set(0x8146, (byte)width, (byte)(width >> 8), (byte)height, (byte)(height >> 8));
            // configuration: version 'A', output size, touches, INT on the rising edge
            Set(configAddress, 0x41, (byte)width, (byte)(width >> 8), (byte)height, (byte)(height >> 8), (byte)maxPoints, 0x0C);
        }

        /// <summary>A byte of the coordinate area after the point records (key value, checksum ...); 0 here.</summary>
        protected virtual byte AfterPoints(int offset, int count) => 0;

        protected int PointCount => points.Count;

        protected int Width => width;

        protected int Height => height;

        protected int ConfigAddress => configAddress;

        private void Update()
        {
            ready = true;
            IRQ.Blink();
            this.Log(LogLevel.Debug, "touch {0}", string.Join(";", points.Select(p => $"{p.Item1},{p.Item2}")));
        }

        protected byte ReadRegister(int address)
        {
            if(address == 0x814E)
            {
                return (byte)((ready ? 0x80 : 0) | points.Count);
            }
            if(address >= 0x814F && address < 0x814F + maxPoints * 8 + 2)
            {
                var n = (address - 0x814F) / 8;
                var field = (address - 0x814F) % 8;
                if(n >= points.Count)
                {
                    return AfterPoints(address - 0x814F - points.Count * 8, points.Count);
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

        protected void Set(int address, params byte[] values)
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
        private readonly string product;
        private readonly int maxPoints;
        private readonly int configAddress;
        private readonly byte[] regs = new byte[0x200];
        private readonly List<Tuple<int, int>> points = new List<Tuple<int, int>>();

        private const int Base = 0x8000;
    }
}
