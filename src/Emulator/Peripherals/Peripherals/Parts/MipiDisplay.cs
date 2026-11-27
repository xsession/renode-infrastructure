//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// SPI colour TFT controller with the MIPI DCS command set: ILI9341 (240x320), ST7735 (128x160),
    /// ST7789 (240x240 or 240x320), ILI9488 in 16-bit mode. GPIO input 0 is D/C (low: command byte, high:
    /// parameters or pixel data). Commands: SWRESET 01, SLPIN/SLPOUT 10/11, INVOFF/INVON 20/21, DISPOFF/DISPON
    /// 28/29, CASET 2A, RASET 2B, RAMWR 2C (RGB565 big-endian pixels into the window, wrapping), RAMWRC 3C,
    /// MADCTL 36 (MY, MX, MV, BGR), COLMOD 3A, read ID 04/DA-DC; the vendor initialisation commands are
    /// accepted. <see cref="Pixel"/> reads a pixel as RRGGBB, <see cref="CountColor"/> counts pixels of a
    /// colour, <see cref="SavePpm"/> writes the panel image.
    /// </summary>
    public class MipiDisplay : ISPIPeripheral, IGPIOReceiver
    {
        public MipiDisplay(IMachine machine, int width = 240, int height = 320, uint id = 0x009341)
        {
            Width = width;
            Height = height;
            this.id = id;
            ram = new ushort[width * height];
            Reset();
        }

        public int Width { get; }
        public int Height { get; }
        public bool DisplayOn { get; private set; }
        public bool Sleeping { get; private set; }
        public bool Inverted { get; private set; }
        public byte Madctl { get; private set; }
        public long PixelsWritten { get; private set; }

        public void Reset()
        {
            Array.Clear(ram, 0, ram.Length);
            DisplayOn = false;
            Sleeping = true;
            Inverted = false;
            Madctl = 0;
            dc = true;
            command = -1;
            parameters.Clear();
            xs = ys = 0;
            xe = Width - 1;
            ye = Height - 1;
            PixelsWritten = 0;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                dc = value;
            }
        }

        public byte Transmit(byte data)
        {
            if(!dc)
            {
                Command(data);
                return 0;
            }
            if(command == 0x2C || command == 0x3C)
            {
                PixelByte(data);
                return 0;
            }
            parameters.Add(data);
            Parameter();
            return ReadByte();
        }

        public void FinishTransmission()
        {
        }

        public string Pixel(int x, int y)
        {
            if(x < 0 || x >= Width || y < 0 || y >= Height)
            {
                return "";
            }
            return string.Format("{0:X6}", Rgb(ram[y * Width + x]));
        }

        public int CountColor(string rrggbb)
        {
            var target = Convert.ToUInt32(rrggbb, 16);
            return ram.Count(p => Rgb(p) == target);
        }

        /// <summary>The most frequent colours as "RRGGBB:count".</summary>
        public string Colors(int top = 5)
        {
            return string.Join(" ", ram.GroupBy(Rgb).OrderByDescending(g => g.Count()).Take(top).Select(g => string.Format("{0:X6}:{1}", g.Key, g.Count())));
        }

        public void SavePpm(string path)
        {
            using(var f = File.Create(path))
            {
                var header = System.Text.Encoding.ASCII.GetBytes(string.Format("P6\n{0} {1}\n255\n", Width, Height));
                f.Write(header, 0, header.Length);
                foreach(var p in ram)
                {
                    var c = Rgb(p);
                    f.WriteByte((byte)(c >> 16));
                    f.WriteByte((byte)(c >> 8));
                    f.WriteByte((byte)c);
                }
            }
        }

        private uint Rgb(ushort p)
        {
            uint r = (uint)(p >> 11) & 0x1F, g = (uint)(p >> 5) & 0x3F, b = (uint)p & 0x1F;
            if((Madctl & 0x08) != 0)
            {
                var t = r;
                r = b;
                b = t;
            }
            var c = ((r * 255 / 31) << 16) | ((g * 255 / 63) << 8) | (b * 255 / 31);
            return Inverted ? ~c & 0xFFFFFF : c;
        }

        private void Command(byte c)
        {
            command = c;
            parameters.Clear();
            readIndex = 0;
            switch(c)
            {
            case 0x01: Reset(); command = 0x01; break;
            case 0x10: Sleeping = true; break;
            case 0x11: Sleeping = false; break;
            case 0x20: Inverted = false; break;
            case 0x21: Inverted = true; break;
            case 0x28: DisplayOn = false; break;
            case 0x29: DisplayOn = true; break;
            case 0x2C:
            case 0x3C:
                if(c == 0x2C)
                {
                    col = xs;
                    row = ys;
                }
                half = -1;
                break;
            default: break;
            }
        }

        private void Parameter()
        {
            var p = parameters;
            switch(command)
            {
            case 0x2A:
                if(p.Count == 4)
                {
                    xs = (p[0] << 8) | p[1];
                    xe = (p[2] << 8) | p[3];
                }
                break;
            case 0x2B:
                if(p.Count == 4)
                {
                    ys = (p[0] << 8) | p[1];
                    ye = (p[2] << 8) | p[3];
                }
                break;
            case 0x36:
                if(p.Count == 1)
                {
                    Madctl = p[0];
                }
                break;
            default: break;
            }
        }

        // a byte clocked back while parameters are sent (reads of ID and status registers)
        private byte ReadByte()
        {
            var i = readIndex++;
            switch(command)
            {
            case 0x04: return i == 1 ? (byte)(id >> 16) : i == 2 ? (byte)(id >> 8) : i == 3 ? (byte)id : (byte)0;
            case 0xDA: return (byte)(id >> 16);
            case 0xDB: return (byte)(id >> 8);
            case 0xDC: return (byte)id;
            case 0x0A: return (byte)((Sleeping ? 0 : 0x10) | (DisplayOn ? 0x04 : 0) | 0x88);
            case 0x0B: return Madctl;
            case 0x0C: return 0x05;
            case 0xD3: return i == 2 ? (byte)0x93 : i == 3 ? (byte)0x41 : (byte)0;
            default: return 0;
            }
        }

        private void PixelByte(byte b)
        {
            if(half < 0)
            {
                half = b;
                return;
            }
            var pixel = (ushort)((half << 8) | b);
            half = -1;
            Store(pixel);
        }

        private void Store(ushort pixel)
        {
            // logical (col, row) in the MADCTL orientation to physical memory
            var mv = (Madctl & 0x20) != 0;
            var mx = (Madctl & 0x40) != 0;
            var my = (Madctl & 0x80) != 0;
            int x = mv ? row : col;
            int y = mv ? col : row;
            if(mx)
            {
                x = Width - 1 - x;
            }
            if(my)
            {
                y = Height - 1 - y;
            }
            if(x >= 0 && x < Width && y >= 0 && y < Height)
            {
                ram[y * Width + x] = pixel;
            }
            PixelsWritten++;
            if(++col > xe)
            {
                col = xs;
                if(++row > ye)
                {
                    row = ys;
                }
            }
        }

        private readonly ushort[] ram;
        private readonly uint id;
        private readonly List<byte> parameters = new List<byte>();
        private bool dc;
        private int command, xs, xe, ys, ye, col, row, half, readIndex;
    }
}
