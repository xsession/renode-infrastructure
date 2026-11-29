//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Linq;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// SSD1306 monochrome OLED controller (128x64 or 128x32 panels). I2C (address 0x3C/0x3D): each transfer
    /// starts with a control byte, 0x00 for commands and 0x40 for display data (Co = bit 7 for single
    /// command/data pairs). 4-wire SPI: bytes are commands while the D/C input (GPIO input 0) is low and data
    /// while it is high. Commands with their parameters: addressing mode 20 (horizontal, vertical, page),
    /// column range 21, page range 22, page start B0-B7, column nibbles 00-1F, display start line 40-7F,
    /// contrast 81, charge pump 8D, segment remap A0/A1, COM scan C0/C8, entire display on A4/A5, inverse
    /// A6/A7, multiplex A8, display off/on AE/AF, offset D3, clock D5, precharge D9, COM pins DA, VCOMH DB,
    /// scrolling 26-2F/A3 (state only). GDDRAM is 8 pages of 128 bytes (bit 0 = top row of the page).
    /// <see cref="Pixel"/>, <see cref="LitPixels"/>, <see cref="Render"/> (text art with the panel's remapping)
    /// show what is on the panel.
    /// </summary>
    public class SSD1306 : II2CPeripheral, ISPIPeripheral, IGPIOReceiver, Video.IDisplayFrameSource
    {
        public SSD1306(IMachine machine, int width = 128, int height = 64)
        {
            Width = width;
            Height = height;
            Reset();
        }

        public int Width { get; }
        public int Height { get; }
        public bool DisplayOn { get; private set; }
        public bool Inverted { get; private set; }
        public int Contrast { get; private set; }
        public int Frames { get; private set; }

        public void Reset()
        {
            Array.Clear(gddram, 0, gddram.Length);
            DisplayOn = false;
            Inverted = false;
            Contrast = 0x7F;
            mode = 2;
            colStart = 0;
            colEnd = 127;
            pageStart = 0;
            pageEnd = 7;
            column = 0;
            page = 0;
            startLine = 0;
            segRemap = false;
            comReverse = false;
            entireOn = false;
            pending.Clear();
            dc = false;
            Frames = 0;
        }

        // ---- I2C ----

        public void Write(byte[] data)
        {
            var i = 0;
            while(i < data.Length)
            {
                var control = data[i++];
                var co = (control & 0x80) != 0;
                var isData = (control & 0x40) != 0;
                if(co)
                {
                    if(i < data.Length)
                    {
                        Byte(isData, data[i++]);
                    }
                    continue;
                }
                for(; i < data.Length; i++)
                {
                    Byte(isData, data[i]);
                }
            }
        }

        public byte[] Read(int count = 1)
        {
            return Enumerable.Repeat((byte)(DisplayOn ? 0x03 : 0x43), count).ToArray();     // status register
        }

        public void FinishTransmission()
        {
        }

        // ---- SPI ----

        public byte Transmit(byte data)
        {
            Byte(dc, data);
            return 0;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                dc = value;
            }
        }

        // ---- display contents ----

        public int FrameWidth => Width;

        public int FrameHeight => Height;

        public bool FrameIsGrey => true;

        /// <summary>The panel as grey bytes (0 or 255), for <see cref="Video.DisplayFrame"/>.</summary>
        public byte[] RenderFrame()
        {
            var frame = new byte[Width * Height];
            for(var y = 0; y < Height; y++)
            {
                for(var x = 0; x < Width; x++)
                {
                    frame[y * Width + x] = Pixel(x, y) ? (byte)255 : (byte)0;
                }
            }
            return frame;
        }

        /// <summary>The glass is mounted turned 180 degrees, as on the common modules (see <see cref="Pixel"/>).</summary>
        public bool GlassRotated { get; set; } = true;

        public bool Pixel(int x, int y)
        {
            if(x < 0 || x >= Width || y < 0 || y >= Height)
            {
                return false;
            }
            // The usual 128x64 modules mount the glass turned 180 degrees: drivers send A1/C8 to see RAM column 0
            // and page 0 at the top left. GlassRotated (the default) shows the picture that way up.
            var col = segRemap != GlassRotated ? 127 - x : x;
            var row = comReverse != GlassRotated ? (Height - 1 - y) : y;
            row = (row + startLine) % 64;
            var on = (gddram[(row / 8) * 128 + col] >> (row % 8) & 1) != 0;
            if(entireOn)
            {
                on = true;
            }
            return on != Inverted && DisplayOn;
        }

        public int LitPixels
        {
            get
            {
                var n = 0;
                for(var y = 0; y < Height; y++)
                {
                    for(var x = 0; x < Width; x++)
                    {
                        if(Pixel(x, y))
                        {
                            n++;
                        }
                    }
                }
                return n;
            }
        }

        /// <summary>The panel as text, two rows per line ('▀', '▄', '█', ' ').</summary>
        public string Render()
        {
            var sb = new StringBuilder();
            for(var y = 0; y < Height; y += 2)
            {
                for(var x = 0; x < Width; x++)
                {
                    var top = Pixel(x, y);
                    var bottom = Pixel(x, y + 1);
                    sb.Append(top ? (bottom ? '█' : '▀') : (bottom ? '▄' : ' '));
                }
                sb.Append('\n');
            }
            return sb.ToString();
        }

        public void SaveRender(string path)
        {
            System.IO.File.WriteAllText(path, Render());
        }

        /// <summary>GDDRAM bytes of a page as hex.</summary>
        public string PageHex(int p)
        {
            return BitConverter.ToString(gddram, (p & 7) * 128, 128).Replace("-", "");
        }

        private void Byte(bool isData, byte b)
        {
            if(isData)
            {
                Data(b);
            }
            else
            {
                Command(b);
            }
        }

        private void Data(byte b)
        {
            gddram[(page & 7) * 128 + (column & 127)] = b;
            switch(mode)
            {
            case 0:     // horizontal
                if(++column > colEnd)
                {
                    column = colStart;
                    if(++page > pageEnd)
                    {
                        page = pageStart;
                        Frames++;
                    }
                }
                break;
            case 1:     // vertical
                if(++page > pageEnd)
                {
                    page = pageStart;
                    if(++column > colEnd)
                    {
                        column = colStart;
                        Frames++;
                    }
                }
                break;
            default:    // page
                if(++column > 127)
                {
                    column = 0;
                }
                break;
            }
        }

        private static int Parameters(byte c)
        {
            switch(c)
            {
            case 0x20: case 0x81: case 0x8D: case 0xA8: case 0xD3: case 0xD5: case 0xD9: case 0xDA: case 0xDB:
                return 1;
            case 0x21: case 0x22: case 0xA3:
                return 2;
            case 0x26: case 0x27:
                return 6;
            case 0x29: case 0x2A:
                return 5;
            default:
                return 0;
            }
        }

        private void Command(byte b)
        {
            if(pending.Count > 0)
            {
                pending.Add(b);
                if(pending.Count - 1 < Parameters(pending[0]))
                {
                    return;
                }
                Execute(pending.ToArray());
                pending.Clear();
                return;
            }
            if(Parameters(b) > 0)
            {
                pending.Add(b);
                return;
            }
            Execute(new[] { b });
        }

        private void Execute(byte[] c)
        {
            var b = c[0];
            if(b <= 0x0F)
            {
                column = (column & 0xF0) | b;
            }
            else if(b <= 0x1F)
            {
                column = (column & 0x0F) | ((b & 0x0F) << 4);
            }
            else if(b >= 0x40 && b <= 0x7F)
            {
                startLine = b & 0x3F;
            }
            else if(b >= 0xB0 && b <= 0xB7)
            {
                page = b & 7;
            }
            else
            {
                switch(b)
                {
                case 0x20: mode = c[1] & 3; break;
                case 0x21: colStart = c[1] & 127; colEnd = c[2] & 127; column = colStart; break;
                case 0x22: pageStart = c[1] & 7; pageEnd = c[2] & 7; page = pageStart; break;
                case 0x81: Contrast = c[1]; break;
                case 0xA0: segRemap = false; break;
                case 0xA1: segRemap = true; break;
                case 0xA4: entireOn = false; break;
                case 0xA5: entireOn = true; break;
                case 0xA6: Inverted = false; break;
                case 0xA7: Inverted = true; break;
                case 0xAE: DisplayOn = false; break;
                case 0xAF: DisplayOn = true; break;
                case 0xC0: comReverse = false; break;
                case 0xC8: comReverse = true; break;
                default: break;     // timing, charge pump, scrolling: no visible effect here
                }
            }
        }

        private readonly byte[] gddram = new byte[1024];
        private readonly System.Collections.Generic.List<byte> pending = new System.Collections.Generic.List<byte>();
        private int mode, colStart, colEnd, pageStart, pageEnd, column, page, startLine;
        private bool segRemap, comReverse, entireOn, dc;
    }
}
