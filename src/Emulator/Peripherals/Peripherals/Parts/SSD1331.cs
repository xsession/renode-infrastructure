//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Solomon Systech SSD1331, 96x64 colour OLED controller (the 0.95 inch RGB modules), 4-wire SPI: GPIO input 0
    /// is D/C. Every command byte and every parameter is sent with D/C low; with D/C high the bytes are pixel data,
    /// written straight into the GDDRAM window (there is no "write RAM" command).
    /// <list type="bullet">
    /// <item>GDDRAM 96 x 64 pixels of 16 bits: colour A 5 bits, B 6 bits, C 5 bits. Column address 15 (start, end,
    /// 0-95) and row address 75 (start, end, 0-63) set the window and move the pointer to its start; data goes
    /// along the row and wraps to the next one (A0 bit 0 = 0), or down the column (bit 0 = 1).</item>
    /// <item>Re-map and data format A0: bit 1 column 0 to SEG95, bit 2 sub-pixel order C-B-A, bit 3 COM left/right
    /// swap, bit 4 COM scan COM[N-1] to COM0, bit 5 odd/even COM split, bits 7-6 colour depth: 00 = 256 colours
    /// (one byte C4-2 B5-3 A4-3, filled up to 65k as the data sheet's figure 11), 01 = 65k (two bytes C4-0 B5-0 A4-0),
    /// 10 = 65k format 2 (three bytes: C in bits 5-1, B in bits 5-0, A in bits 5-1). Start line A1, display offset
    /// A2, multiplex A8 (15-63), display modes A4 normal, A5 all on, A6 all off, A7 inverse; display on AF, on in dim
    /// mode AC, off AE.</item>
    /// <item>Contrast per colour 81 / 82 / 83 (reset 0x80), master current 87 (reset 0x0F), dim mode setting AB (the
    /// contrasts used in dim mode), second pre-charge 8A-8C, master configuration AD, power save B0, phase B1,
    /// clock B3, grey table B8 (32 bytes) / B9, pre-charge BB, VCOMH BE, NOP BC/BD/E3, command lock FD (0x16 locks,
    /// 0x12 unlocks; locked, only FD is taken and pixel data is ignored). <see cref="Intensity"/> gives the segment
    /// current of each colour relative to full scale (contrast/255 x (master+1)/16); the frame shows the grey
    /// levels as written (the currents do not dim it).</item>
    /// <item>Graphic acceleration, on RAM coordinates: draw line 21 (column 1, row 1, column 2, row 2, colour C in
    /// bits 5-1, B in bits 5-0, A in bits 5-1), draw rectangle 22 (corners, outline colour, fill colour; the inside
    /// is filled when fill is on), copy 23 (corners, new top-left; with reverse copy each colour becomes
    /// GS63 - GS), dim window 24 (grey levels 16-63 become level / 4, as the data sheet's table 15), clear window 25
    /// (set to zero), fill / reverse copy 26 (bit 0 fill, bit 4 reverse), scrolling 27 (5 bytes) / 2E / 2F
    /// (state only). The data sheet gives no line algorithm; this model draws Bresenham lines, both ends
    /// included.</item>
    /// <item>The glass is wired for remap 0x72 (65k, split, scan COM[N-1] to COM0, column 0 to SEG95), what
    /// Adafruit's driver sends for rotation 0: RAM column x, row y then show at (x, y). Which colour field lights
    /// the red sub-pixel is the module's wiring: <c>redOnC</c> (the default) has colour C on red with A0 bit 2 = 0,
    /// as on the modules Adafruit's default (RGB565 sent high byte first, bit 2 = 0) draws right; the data sheet's
    /// own examples (C = 35 "blue", A = 40 "red") describe the other wiring, <c>redOnC: false</c>.</item>
    /// </list>
    /// <see cref="Color565"/> gives a glass pixel as R5G6B5, <see cref="Color"/> as RRGGBB, <see cref="RamWord"/>
    /// the RAM word C-B-A of a RAM cell.
    /// </summary>
    public class SSD1331 : ISPIPeripheral, IGPIOReceiver, Video.IDisplayFrameSource
    {
        public SSD1331(IMachine machine, bool redOnC = true)
        {
            this.redOnC = redOnC;
            Reset();
        }

        public int Width => 96;
        public int Height => 64;
        public bool DisplayOn { get; private set; }
        public bool DimMode { get; private set; }
        public byte Remap => remap;
        public int ContrastA => contrast[0];
        public int ContrastB => contrast[1];
        public int ContrastC => contrast[2];
        public int MasterCurrent => master;
        public bool FillEnabled => (fillMode & 1) != 0;
        public bool ReverseCopy => (fillMode & 0x10) != 0;
        public bool Scrolling { get; private set; }
        public bool Locked => locked;
        /// <summary>Pixels written with D/C high.</summary>
        public int PixelsWritten { get; private set; }

        public void Reset()
        {
            Array.Clear(ram, 0, ram.Length);
            DisplayOn = false;
            DimMode = false;
            remap = 0x40;
            startLine = 0;
            displayOffset = 0;
            mux = 63;
            displayMode = 0xA4;
            columnStart = column = 0;
            columnEnd = 95;
            rowStart = row = 0;
            rowEnd = 63;
            contrast = new[] { 0x80, 0x80, 0x80 };
            dimContrast = new[] { 0, 0, 0 };
            master = 0x0F;
            fillMode = 0;
            Scrolling = false;
            locked = false;
            command = -1;
            parameters.Clear();
            pixel.Clear();
            dc = false;
            PixelsWritten = 0;
        }

        public byte Transmit(byte data)
        {
            if(dc)
            {
                if(!locked)
                {
                    PixelByte(data);
                }
                return 0;
            }
            pixel.Clear();
            if(command < 0)
            {
                if(locked && data != 0xFD)
                {
                    return 0;
                }
                command = data;
                parameters.Clear();
            }
            else
            {
                parameters.Add(data);
            }
            if(parameters.Count >= ParameterCount(command))
            {
                Execute(command, parameters.ToArray());
                command = -1;
                parameters.Clear();
            }
            return 0;
        }

        public void FinishTransmission()
        {
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                dc = value;
            }
        }

        // ---- the glass ----

        public int FrameWidth => Width;
        public int FrameHeight => Height;
        public bool FrameIsGrey => false;

        /// <summary>The RAM cell (column, row) glass pixel (x, y) shows, or row -1 when its COM line is dark.</summary>
        public (int, int) RamCell(int x, int y)
        {
            var r = OledScan.RamRow(y, 64, 64, true, true, false, mux + 1, (remap & 0x20) != 0, (remap & 0x10) != 0,
                (remap & 0x08) != 0, displayOffset, startLine, 64);
            var c = (remap & 0x02) != 0 ? x : 95 - x;
            return (c, r);
        }

        /// <summary>Glass pixel (x, y) as R5G6B5 (0 when the display is off).</summary>
        public int Color565(int x, int y)
        {
            if(x < 0 || x >= Width || y < 0 || y >= Height || !DisplayOn || displayMode == 0xA6)
            {
                return 0;
            }
            if(displayMode == 0xA5)
            {
                return 0xFFFF;
            }
            var (c, r) = RamCell(x, y);
            if(r < 0)
            {
                return 0;
            }
            var w = ram[r * 96 + c];
            if(displayMode == 0xA7)
            {
                w = (ushort)~w;
            }
            int fa = w & 0x1F, fb = (w >> 5) & 0x3F, fc = w >> 11;
            // which field the red sub-pixel shows: the module's wiring and the C-B-A order bit
            var redIsC = redOnC != ((remap & 0x04) != 0);
            return redIsC ? (fc << 11) | (fb << 5) | fa : (fa << 11) | (fb << 5) | fc;
        }

        public string Color(int x, int y)
        {
            var v = Color565(x, y);
            int r = v >> 11, g = (v >> 5) & 0x3F, b = v & 0x1F;
            return string.Format("{0:X2}{1:X2}{2:X2}", (r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2));
        }

        /// <summary>The 16-bit RAM word (C4-0, B5-0, A4-0) at RAM column c, row r.</summary>
        public int RamWord(int c, int r)
        {
            return c < 0 || c > 95 || r < 0 || r > 63 ? -1 : ram[r * 96 + c];
        }

        /// <summary>Glass pixels of colour <paramref name="rgb565"/> inside a rectangle.</summary>
        public int CountColor(int x0, int y0, int w, int h, int rgb565)
        {
            var n = 0;
            for(var y = y0; y < y0 + h; y++)
            {
                for(var x = x0; x < x0 + w; x++)
                {
                    if(Color565(x, y) == rgb565)
                    {
                        n++;
                    }
                }
            }
            return n;
        }

        /// <summary>Glass pixels that are not black.</summary>
        public int LitPixels => Enumerable.Range(0, Width * Height).Count(i => Color565(i % Width, i / Width) != 0);

        /// <summary>Segment current of colour 0 (A), 1 (B) or 2 (C) relative to full scale.</summary>
        public double Intensity(int colour)
        {
            var k = DimMode ? dimContrast : contrast;
            return colour < 0 || colour > 2 ? 0 : k[colour] / 255.0 * (master + 1) / 16.0;
        }

        public byte[] RenderFrame()
        {
            var frame = new byte[Width * Height * 3];
            for(var y = 0; y < Height; y++)
            {
                for(var x = 0; x < Width; x++)
                {
                    var v = Color565(x, y);
                    int r = v >> 11, g = (v >> 5) & 0x3F, b = v & 0x1F;
                    var o = (y * Width + x) * 3;
                    frame[o] = (byte)((r << 3) | (r >> 2));
                    frame[o + 1] = (byte)((g << 2) | (g >> 4));
                    frame[o + 2] = (byte)((b << 3) | (b >> 2));
                }
            }
            return frame;
        }

        // ---- commands ----

        private static int ParameterCount(int c)
        {
            switch(c)
            {
            case 0x15: case 0x75: return 2;
            case 0x81: case 0x82: case 0x83: case 0x87: case 0x8A: case 0x8B: case 0x8C:
            case 0xA0: case 0xA1: case 0xA2: case 0xA8: case 0xAD: case 0xB0: case 0xB1: case 0xB3:
            case 0xBB: case 0xBE: case 0xFD: case 0x26:
                return 1;
            case 0xAB: return 5;
            case 0xB8: return 32;
            case 0x21: return 7;
            case 0x22: return 10;
            case 0x23: return 6;
            case 0x24: case 0x25: return 4;
            case 0x27: return 5;
            default: return 0;
            }
        }

        private void Execute(int c, byte[] p)
        {
            switch(c)
            {
            case 0x15:
                columnStart = column = Math.Min(95, p[0] & 0x7F);
                columnEnd = Math.Min(95, p[1] & 0x7F);
                break;
            case 0x75:
                rowStart = row = p[0] & 0x3F;
                rowEnd = p[1] & 0x3F;
                break;
            case 0x81: contrast[0] = p[0]; break;
            case 0x82: contrast[1] = p[0]; break;
            case 0x83: contrast[2] = p[0]; break;
            case 0x87: master = p[0] & 0x0F; break;
            case 0xA0: remap = p[0]; break;
            case 0xA1: startLine = p[0] & 0x3F; break;
            case 0xA2: displayOffset = p[0] & 0x3F; break;
            case 0xA8: mux = Math.Max(15, p[0] & 0x3F); break;
            case 0xA4: case 0xA5: case 0xA6: case 0xA7: displayMode = (byte)c; break;
            case 0xAB: dimContrast = new int[] { p[1], p[2], p[3] }; break;
            case 0xAC: DisplayOn = true; DimMode = true; break;
            case 0xAE: DisplayOn = false; DimMode = false; break;
            case 0xAF: DisplayOn = true; DimMode = false; break;
            case 0xFD:
                if(p[0] == 0x16)
                {
                    locked = true;
                }
                else if(p[0] == 0x12)
                {
                    locked = false;
                }
                break;
            case 0x21:
                Line(p[0], p[1], p[2], p[3], Word(p[4], p[5], p[6]));
                break;
            case 0x22:
                Rectangle(p[0], p[1], p[2], p[3], Word(p[4], p[5], p[6]), Word(p[7], p[8], p[9]));
                break;
            case 0x23:
                Copy(p[0], p[1], p[2], p[3], p[4], p[5]);
                break;
            case 0x24:
                Window(p[0], p[1], p[2], p[3], Dim);
                break;
            case 0x25:
                Window(p[0], p[1], p[2], p[3], w => 0);
                break;
            case 0x26: fillMode = p[0]; break;
            case 0x2E: Scrolling = false; break;
            case 0x2F: Scrolling = true; break;
            default: break;     // pre-charge, clocks, grey table, VCOMH, NOP, scrolling setup: no visible effect
            }
        }

        /// <summary>A RAM word from the acceleration colour bytes (C in bits 5-1, B in 5-0, A in 5-1).</summary>
        private static ushort Word(byte cc, byte b, byte a)
        {
            return (ushort)((((cc >> 1) & 0x1F) << 11) | ((b & 0x3F) << 5) | ((a >> 1) & 0x1F));
        }

        private void Set(int c, int r, ushort w)
        {
            if(c >= 0 && c < 96 && r >= 0 && r < 64)
            {
                ram[r * 96 + c] = w;
            }
        }

        private void Line(int c0, int r0, int c1, int r1, ushort w)
        {
            c0 &= 0x7F; c1 &= 0x7F; r0 &= 0x3F; r1 &= 0x3F;
            int dx = Math.Abs(c1 - c0), sx = c0 < c1 ? 1 : -1;
            int dy = -Math.Abs(r1 - r0), sy = r0 < r1 ? 1 : -1;
            var err = dx + dy;
            while(true)
            {
                Set(c0, r0, w);
                if(c0 == c1 && r0 == r1)
                {
                    break;
                }
                var e2 = 2 * err;
                if(e2 >= dy)
                {
                    err += dy;
                    c0 += sx;
                }
                if(e2 <= dx)
                {
                    err += dx;
                    r0 += sy;
                }
            }
        }

        private void Rectangle(int c0, int r0, int c1, int r1, ushort outline, ushort fill)
        {
            Order(ref c0, ref c1, 0x7F);
            Order(ref r0, ref r1, 0x3F);
            for(var r = r0; r <= r1; r++)
            {
                for(var c = c0; c <= c1; c++)
                {
                    var edge = r == r0 || r == r1 || c == c0 || c == c1;
                    if(edge)
                    {
                        Set(c, r, outline);
                    }
                    else if(FillEnabled)
                    {
                        Set(c, r, fill);
                    }
                }
            }
        }

        private void Copy(int c0, int r0, int c1, int r1, int nc, int nr)
        {
            Order(ref c0, ref c1, 0x7F);
            Order(ref r0, ref r1, 0x3F);
            nc &= 0x7F;
            nr &= 0x3F;
            var snapshot = (ushort[])ram.Clone();
            for(var r = r0; r <= r1 && r < 64; r++)
            {
                for(var c = c0; c <= c1 && c < 96; c++)
                {
                    var w = snapshot[r * 96 + c];
                    if(ReverseCopy)
                    {
                        w = (ushort)(w ^ 0xFFFF);       // GS0 <-> GS63 for every colour
                    }
                    Set(nc + c - c0, nr + r - r0, w);
                }
            }
        }

        private void Window(int c0, int r0, int c1, int r1, Func<ushort, ushort> f)
        {
            Order(ref c0, ref c1, 0x7F);
            Order(ref r0, ref r1, 0x3F);
            for(var r = r0; r <= r1 && r < 64; r++)
            {
                for(var c = c0; c <= c1 && c < 96; c++)
                {
                    ram[r * 96 + c] = f(ram[r * 96 + c]);
                }
            }
        }

        /// <summary>Dim window: grey levels 16-63 become 4-15 (level / 4), 0-15 stay; 5-bit colours as levels 2v.</summary>
        private static ushort Dim(ushort w)
        {
            Func<int, int> g = v => v >= 16 ? v / 4 : v;
            var a = g((w & 0x1F) << 1) >> 1;
            var b = g((w >> 5) & 0x3F);
            var cc = g((w >> 11) << 1) >> 1;
            return (ushort)((cc << 11) | (b << 5) | a);
        }

        private static void Order(ref int a, ref int b, int mask)
        {
            a &= mask;
            b &= mask;
            if(a > b)
            {
                var t = a; a = b; b = t;
            }
        }

        private void PixelByte(byte data)
        {
            pixel.Add(data);
            var depth = remap >> 6;
            var size = depth == 0 ? 1 : depth == 2 ? 3 : 2;
            if(pixel.Count < size)
            {
                return;
            }
            int a, b, cc;
            if(size == 1)
            {
                // 256 colours: C4 C3 C2 B5 B4 B3 A4 A3, filled up to 65k as the data sheet's figure 11
                var c3 = (data >> 5) & 7;
                var b3 = (data >> 2) & 7;
                var a2 = data & 3;
                var c4 = (c3 >> 2) & 1;
                var b5 = (b3 >> 2) & 1;
                var a4 = (a2 >> 1) & 1;
                cc = (c3 << 2) | (c4 << 1) | c4;
                b = (b3 << 3) | (b5 << 2) | (b5 << 1) | b5;
                a = (a2 << 3) | (a4 << 2) | (a4 << 1) | a4;
            }
            else if(size == 3)
            {
                cc = (pixel[0] >> 1) & 0x1F;
                b = pixel[1] & 0x3F;
                a = (pixel[2] >> 1) & 0x1F;
            }
            else
            {
                var v = (pixel[0] << 8) | pixel[1];
                cc = v >> 11;
                b = (v >> 5) & 0x3F;
                a = v & 0x1F;
            }
            pixel.Clear();
            ram[row * 96 + column] = (ushort)((cc << 11) | (b << 5) | a);
            PixelsWritten++;
            if((remap & 0x01) != 0)
            {
                if(row++ >= rowEnd)
                {
                    row = rowStart;
                    if(column++ >= columnEnd)
                    {
                        column = columnStart;
                    }
                }
            }
            else if(column++ >= columnEnd)
            {
                column = columnStart;
                if(row++ >= rowEnd)
                {
                    row = rowStart;
                }
            }
            row &= 0x3F;
            column = Math.Min(column, 95);
        }

        private readonly ushort[] ram = new ushort[96 * 64];
        private readonly List<byte> parameters = new List<byte>();
        private readonly List<byte> pixel = new List<byte>();
        private readonly bool redOnC;
        private int[] contrast, dimContrast;
        private int command, columnStart, columnEnd, rowStart, rowEnd, column, row, startLine, displayOffset, mux, master, fillMode;
        private byte remap, displayMode;
        private bool locked, dc;
    }
}
