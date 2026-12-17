//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// RAiO RA8875, character / graphic TFT controller for panels up to 800 x 480 (the 4.3 - 7 inch modules and
    /// Adafruit's RA8875 driver board), on its serial MCU interface. Facts from the RA8875 specification V1.2 (register
    /// chapter 5, serial interface 6-1-2, colour formats 6-1-7, font 7-4, drawing engine 7-5) and the Adafruit RA8875
    /// library (ID check, cycle bytes).
    /// <list type="bullet">
    /// <item>4-wire SPI: each CS frame starts with a byte whose bits 7-6 are RS, RW (0x80 command write = register
    /// number, 0x00 data write, 0x40 data read, 0xC0 status read); the following bytes of the frame are all of that
    /// cycle, so pixel and text bursts follow one 0x00. A data read returns the register (MRWC 02h: the frame buffer,
    /// first read a dummy); register 00h reads 75h (the value the Adafruit driver checks). Status: bit 5 touch
    /// detected, bit 4 sleep; the engines finish at once, so the busy bits read 0. RES# on GPIO input 4. The INT#
    /// output (default GPIO, low active) is low while an enabled interrupt (INTC1 F0h) is pending in INTC2 (F1h,
    /// write 1 to clear).</item>
    /// <item>Display: width (HDWR 14h + 1) x 8, height VDHR (19h/1Ah) + 1, up to 800 x 480; 16 bpp (SYSR 10h bits 3-2
    /// = 1x, R5G6B5, two bytes per pixel on an 8-bit interface, high byte first) or 8 bpp (R3G3B2, expanded as figure
    /// 6-26). PWRR 01h: bit 7 display on, bit 1 sleep, bit 0 software reset (registers back to their defaults, the
    /// frame buffer kept). PLL 88h/89h: <see cref="SystemClockHz"/> = FIN (N + 1) / ((M + 1) 2^K), pixel clock
    /// PCSR 04h; PWM1 8Ah/8Bh gives <see cref="Backlight"/> (duty (P1DCR + 1) / 256), GPIOX C7h <see cref="GpioX"/>.
    /// The horizontal / vertical timing registers are stored.</item>
    /// <item>Frame buffer writes (MRWC 02h in graphic mode) at the memory write cursor CURH/CURV (46h-49h), moving
    /// inside the active window (30h-37h) as MWCR0 40h bits 3-2 say (left-right then top-down, right-left, top-down
    /// then left-right, down-top), unless bit 1 stops it. Two layers (DPCR 20h bit 7) when the canvas is at most
    /// 480 x 400 or 8 bpp: MWCR1 41h bit 0 picks the layer written, LTPR0 52h bits 2-0 = 000 / 001 show layer 1 / 2
    /// (the mixing modes 010-110 show layer 1). Memory clear 8Eh (bit 7 start, bit 6 active window only) fills with
    /// the background colour BGCR 60h-62h (the colour is not stated in the specification; this model's choice).</item>
    /// <item>Text mode (MWCR0 bit 7, internal CGROM 21h bits 7 / 5 = 0): each byte written to MRWC is a character in an
    /// 8 x 16 cell at the font cursor (2Ah-2Dh), enlarged by FNCR1 22h bits 3-2 (x) and 1-0 (y), in the foreground
    /// colour FGCR 63h-65h on the background colour (or transparent, 22h bit 6); the cursor then moves right by the
    /// cell width plus the font-to-font width (2Eh bits 5-0) and starts a new line (plus the line distance 29h) when
    /// the next cell would leave the active window, back to the top of the window after its bottom (7-4-6). The
    /// chip's own ISO 8859 glyphs are not reproduced: characters 20h-7Fh are drawn with the 5 x 7 glyphs of the
    /// HD44780 A00 ROM doubled in height (as the ST7920 model does), other codes as blank cells.</item>
    /// <item>Drawing engine (foreground colour): line / rectangle / triangle (DCR 90h bit 7, bit 4 square, bit 0
    /// triangle, bit 5 fill; points 91h-98h and A9h-ACh), circle (90h bit 6, centre 99h-9Ch, radius 9Dh), ellipse,
    /// ellipse curve and circle square (rounded rectangle) (A0h bit 7, bit 6 fill, bit 5 circle square, bit 4 curve,
    /// bits 1-0 the curve part: 00 lower left, 01 upper left, 10 upper right, 11 lower right as figure 7-28 places
    /// them; axes A1h-A4h, centre A5h-A8h). The specification gives no rasterisation: lines are Bresenham with both
    /// ends, circles and ellipses the midpoint algorithm, fills cover the outline. The start bits read back as 0.</item>
    /// <item>Touch panel (70h-74h): <see cref="Touch"/> (screen coordinates, mapped linearly onto the 10-bit ADC) or
    /// <see cref="TouchAdc"/> press the panel, <see cref="Release"/> lifts it. While the controller is enabled (TPCR0
    /// bit 7) a press latches X (TPXH 72h bits 9-2, TPXYL 74h bits 1-0) and Y (73h, 74h bits 3-2), clears ADET (74h
    /// bit 7) and sets the touch interrupt status (F1h bit 2).</item>
    /// <item>Not modelled: BTE (the specification lists it for the parallel interface), DMA, key scan, graphic cursor,
    /// pattern / CGRAM fonts, external font ROM, scrolling (offsets stored), floating windows, 90 degree fonts.</item>
    /// </list>
    /// <see cref="Pixel"/> (RRGGBB), <see cref="Color565"/>, <see cref="CountColor"/>, <see cref="Register"/>,
    /// <see cref="RenderFrame"/>.
    /// </summary>
    public class RA8875 : ISPIPeripheral, IGPIOReceiver, Video.IDisplayFrameSource
    {
        public RA8875(IMachine machine, long oscillatorHz = 20000000)
        {
            this.oscillatorHz = oscillatorHz;
            IRQ = new GPIO();
            Reset();
        }

        public const int MaxWidth = 800, MaxHeight = 480;

        public GPIO IRQ { get; }

        public void Reset()
        {
            Array.Clear(layer1, 0, layer1.Length);
            Array.Clear(layer2, 0, layer2.Length);
            ResetRegisters();
            touched = false;
            xAdc = yAdc = 0;
            frameCycle = -1;
            PixelsWritten = 0;
            CharactersWritten = 0;
            Drawings = 0;
            UpdateIrq();
        }

        public long PixelsWritten { get; private set; }
        public int CharactersWritten { get; private set; }
        public int Drawings { get; private set; }

        public int Width => Math.Min(MaxWidth, ((regs[0x14] & 0x7F) + 1) * 8);
        public int Height => Math.Min(MaxHeight, (((regs[0x1A] & 1) << 8) | regs[0x19]) + 1);
        public bool DisplayOn => (regs[0x01] & 0x80) != 0;
        public bool Sleeping => (regs[0x01] & 0x02) != 0;
        public bool TextMode => (regs[0x40] & 0x80) != 0;
        public bool SixteenBpp => (regs[0x10] & 0x08) != 0;
        public bool GpioX => (regs[0xC7] & 1) != 0;
        public bool TouchEnabled => (regs[0x70] & 0x80) != 0;
        public int FontCursorX => Get10(0x2A);
        public int FontCursorY => Get9(0x2C);
        public int CursorX => Get10(0x46);
        public int CursorY => Get9(0x48);

        /// <summary>FIN (N + 1) / ((M + 1) 2^K) from PLLC1 / PLLC2.</summary>
        public long SystemClockHz => oscillatorHz * ((regs[0x88] & 0x1F) + 1) / (((regs[0x88] >> 7) + 1) << (regs[0x89] & 7));

        public long PixelClockHz => SystemClockHz >> (regs[0x04] & 3);

        /// <summary>PWM1 duty 0..1 (the backlight on Adafruit's boards): (P1DCR + 1) / 256 when enabled.</summary>
        public double Backlight => (regs[0x8A] & 0x80) != 0 ? (regs[0x8B] + 1) / 256.0 : (regs[0x8A] & 0x40) != 0 ? 1.0 : 0.0;

        public int Register(int r) => r < 0 || r > 0xFF ? -1 : r == 0 ? 0x75 : regs[r];

        // ---- touch ----

        /// <summary>Presses the panel at screen (x, y): the ADC reads x * 1024 / width, y * 1024 / height.</summary>
        public void Touch(int x, int y)
        {
            TouchAdc(Math.Max(0, Math.Min(1023, x * 1024 / Math.Max(1, Width))), Math.Max(0, Math.Min(1023, y * 1024 / Math.Max(1, Height))));
        }

        /// <summary>Presses the panel with these 10-bit ADC readings.</summary>
        public void TouchAdc(int x, int y)
        {
            touched = true;
            xAdc = x & 0x3FF;
            yAdc = y & 0x3FF;
            if(TouchEnabled)
            {
                regs[0x72] = (byte)(xAdc >> 2);
                regs[0x73] = (byte)(yAdc >> 2);
                regs[0x74] = (byte)(((yAdc & 3) << 2) | (xAdc & 3));
                regs[0xF1] |= 0x04;
            }
            UpdateIrq();
        }

        public void Release()
        {
            touched = false;
            regs[0x74] |= 0x80;
            UpdateIrq();
        }

        // ---- interface ----

        public byte Transmit(byte data)
        {
            if(frameCycle < 0)
            {
                frameCycle = data >> 6;
                readDummy = true;
                return 0;
            }
            switch(frameCycle)
            {
            case 2:             // command write
                current = data;
                memoryReadDummy = true;
                return 0;
            case 0:             // data write
                WriteData(data);
                return 0;
            case 1:             // data read
                return ReadData();
            default:            // status read
                return Status();
            }
        }

        public void FinishTransmission()
        {
            frameCycle = -1;
            half = -1;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 4)
            {
                if(!value && res)
                {
                    Reset();
                }
                res = value;
            }
        }

        // ---- the glass ----

        public int FrameWidth => Width;
        public int FrameHeight => Height;
        public bool FrameIsGrey => false;

        /// <summary>The pixel (x, y) shown as R5G6B5 (0 when the display is off or asleep).</summary>
        public int Color565(int x, int y)
        {
            if(x < 0 || x >= Width || y < 0 || y >= Height || !DisplayOn || Sleeping)
            {
                return 0;
            }
            var showLayer2 = TwoLayers && (regs[0x52] & 7) == 1;
            return (showLayer2 ? layer2 : layer1)[y * MaxWidth + x];
        }

        public string Pixel(int x, int y)
        {
            var v = Color565(x, y);
            int r = v >> 11, g = (v >> 5) & 0x3F, b = v & 0x1F;
            return string.Format("{0:X2}{1:X2}{2:X2}", (r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2));
        }

        public int CountColor(int x0, int y0, int w, int h, int rgb565)
        {
            var n = 0;
            for(var y = Math.Max(0, y0); y < Math.Min(Height, y0 + h); y++)
            {
                for(var x = Math.Max(0, x0); x < Math.Min(Width, x0 + w); x++)
                {
                    if(Color565(x, y) == rgb565)
                    {
                        n++;
                    }
                }
            }
            return n;
        }

        /// <summary>The most frequent colours as "RRGGBB:count".</summary>
        public string Colors(int top = 5)
        {
            return string.Join(" ", Enumerable.Range(0, Width * Height).Select(i => Color565(i % Width, i / Width))
                .GroupBy(c => c).OrderByDescending(g => g.Count()).Take(top).Select(g => string.Format("{0:X4}:{1}", g.Key, g.Count())));
        }

        public byte[] RenderFrame()
        {
            int w = Width, h = Height;
            var frame = new byte[w * h * 3];
            for(var y = 0; y < h; y++)
            {
                for(var x = 0; x < w; x++)
                {
                    var v = Color565(x, y);
                    int r = v >> 11, g = (v >> 5) & 0x3F, b = v & 0x1F;
                    var o = (y * w + x) * 3;
                    frame[o] = (byte)((r << 3) | (r >> 2));
                    frame[o + 1] = (byte)((g << 2) | (g >> 4));
                    frame[o + 2] = (byte)((b << 3) | (b >> 2));
                }
            }
            return frame;
        }

        // ---- registers ----

        private void ResetRegisters()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[0x63] = 0x1F;
            regs[0x64] = 0x3F;
            regs[0x65] = 0x1F;
            regs[0x4E] = 0x07;
            regs[0x71] = 0x80;
            regs[0x74] = 0x80;
            regs[0x88] = 0x07;
            regs[0x89] = 0x03;
            current = 0;
            half = -1;
        }

        private bool TwoLayers => (regs[0x20] & 0x80) != 0 && (!SixteenBpp || Width * Height <= 480 * 400);

        private ushort[] WriteLayer => TwoLayers && (regs[0x41] & 1) != 0 ? layer2 : layer1;

        private int Get10(int r) => regs[r] | ((regs[r + 1] & 3) << 8);
        private int Get9(int r) => regs[r] | ((regs[r + 1] & 1) << 8);

        private void Set10(int r, int v)
        {
            regs[r] = (byte)v;
            regs[r + 1] = (byte)((v >> 8) & 3);
        }

        private void Set9(int r, int v)
        {
            regs[r] = (byte)v;
            regs[r + 1] = (byte)((v >> 8) & 1);
        }

        private int ActiveX0 => Get10(0x30);
        private int ActiveY0 => Get9(0x32);
        private int ActiveX1 => Get10(0x34);
        private int ActiveY1 => Get9(0x36);

        private int ForegroundColor => ((regs[0x63] & 0x1F) << 11) | ((regs[0x64] & 0x3F) << 5) | (regs[0x65] & 0x1F);
        private int BackgroundColor => ((regs[0x60] & 0x1F) << 11) | ((regs[0x61] & 0x3F) << 5) | (regs[0x62] & 0x1F);

        private byte Status()
        {
            return (byte)((touched ? 0x20 : 0) | (Sleeping ? 0x10 : 0));
        }

        private byte ReadData()
        {
            if(current == 0x02)
            {
                if(memoryReadDummy)
                {
                    memoryReadDummy = false;
                    return 0;
                }
                return MemoryReadByte();
            }
            return (byte)Register(current);
        }

        private void WriteData(byte v)
        {
            if(current == 0x02)
            {
                MemoryWrite(v);
                return;
            }
            switch(current)
            {
            case 0x01:
                if((v & 1) != 0)
                {
                    ResetRegisters();       // software reset: registers to their defaults, the frame buffer kept
                    return;
                }
                regs[0x01] = (byte)(v & 0x82);
                return;
            case 0x8E:
                regs[0x8E] = (byte)(v & 0x40);
                if((v & 0x80) != 0)
                {
                    MemoryClear((v & 0x40) != 0);
                }
                return;
            case 0x90:
                regs[0x90] = (byte)(v & 0x3F);
                if((v & 0x80) != 0)
                {
                    LineSquareTriangle(v);
                }
                else if((v & 0x40) != 0)
                {
                    Circle((v & 0x20) != 0);
                }
                return;
            case 0xA0:
                regs[0xA0] = (byte)(v & 0x7F);
                if((v & 0x80) != 0)
                {
                    EllipseEngine(v);
                }
                return;
            case 0x50:
                regs[0x50] = (byte)(v & 0x7F);      // BTE is not modelled: never busy
                return;
            case 0xF1:
                regs[0xF1] = (byte)(regs[0xF1] & ~v & 0x1F);
                UpdateIrq();
                return;
            case 0xF0:
                regs[0xF0] = (byte)(v & 0x1F);
                UpdateIrq();
                return;
            case 0x70:
                regs[0x70] = v;
                if(touched && (v & 0x80) != 0)
                {
                    TouchAdc(xAdc, yAdc);
                }
                return;
            case 0x74:
                regs[0x74] = (byte)((regs[0x74] & 0x80) | (v & 0x0F));
                return;
            case 0x46: case 0x47: case 0x48: case 0x49:
                regs[current] = v;
                half = -1;
                return;
            default:
                regs[current] = v;
                return;
            }
        }

        private void UpdateIrq()
        {
            var pending = (regs[0xF0] & regs[0xF1] & 0x1F) != 0;
            IRQ.Set(!pending);
        }

        // ---- frame buffer ----

        private void MemoryWrite(byte v)
        {
            if(TextMode)
            {
                Character(v);
                return;
            }
            int color;
            if(SixteenBpp)
            {
                if(half < 0)
                {
                    half = v;
                    return;
                }
                color = (half << 8) | v;
                half = -1;
            }
            else
            {
                int r = v >> 5, g = (v >> 2) & 7, b = v & 3;
                color = (((r << 2) | (r >> 1)) << 11) | (((g << 3) | g) << 5) | ((b << 3) | (b << 1) | (b >> 1));
            }
            int x = CursorX, y = CursorY;
            if(x < Width && y < Height)
            {
                WriteLayer[y * MaxWidth + x] = (ushort)color;
            }
            PixelsWritten++;
            if((regs[0x40] & 0x02) == 0)
            {
                Advance(ref x, ref y, (regs[0x40] >> 2) & 3);
                Set10(0x46, x);
                Set9(0x48, y);
            }
        }

        private void Advance(ref int x, ref int y, int direction)
        {
            int x0 = ActiveX0, x1 = ActiveX1, y0 = ActiveY0, y1 = ActiveY1;
            switch(direction)
            {
            case 0:     // left to right, then top down
                if(++x > x1) { x = x0; if(++y > y1) { y = y0; } }
                break;
            case 1:     // right to left, then top down
                if(--x < x0) { x = x1; if(++y > y1) { y = y0; } }
                break;
            case 2:     // top down, then left to right
                if(++y > y1) { y = y0; if(++x > x1) { x = x0; } }
                break;
            default:    // down to top, then left to right
                if(--y < y0) { y = y1; if(++x > x1) { x = x0; } }
                break;
            }
        }

        private byte MemoryReadByte()
        {
            int x = Get10(0x4A), y = Get9(0x4C);
            var p = x < Width && y < Height ? layer1[y * MaxWidth + x] : 0;
            if(!SixteenBpp)
            {
                return (byte)(((p >> 13) << 5) | (((p >> 8) & 7) << 2) | ((p >> 3) & 3));
            }
            if(!readHigh)
            {
                readHigh = true;
                return (byte)(p >> 8);
            }
            readHigh = false;
            if((regs[0x40] & 0x01) == 0)
            {
                Advance(ref x, ref y, regs[0x45] & 3);
                Set10(0x4A, x);
                Set9(0x4C, y);
            }
            return (byte)p;
        }

        private void MemoryClear(bool activeOnly)
        {
            int x0 = 0, y0 = 0, x1 = Width - 1, y1 = Height - 1;
            if(activeOnly)
            {
                x0 = ActiveX0; y0 = ActiveY0; x1 = Math.Min(x1, ActiveX1); y1 = Math.Min(y1, ActiveY1);
            }
            var layer = activeOnly ? WriteLayer : layer1;
            var c = (ushort)BackgroundColor;
            for(var y = y0; y <= y1; y++)
            {
                for(var x = x0; x <= x1; x++)
                {
                    layer[y * MaxWidth + x] = c;
                }
            }
        }

        // ---- text ----

        private void Character(byte code)
        {
            var hs = ((regs[0x22] >> 2) & 3) + 1;
            var vs = (regs[0x22] & 3) + 1;
            var transparent = (regs[0x22] & 0x40) != 0;
            int cw = 8 * hs, ch = 16 * vs;
            int x = FontCursorX, y = FontCursorY;
            var fg = ForegroundColor;
            var bg = BackgroundColor;
            for(var cy = 0; cy < 16; cy++)
            {
                for(var cx = 0; cx < 8; cx++)
                {
                    var on = false;
                    if(cx >= 1 && cx <= 5 && cy >= 1 && cy <= 14)
                    {
                        on = (HD44780Controller.GlyphColumn(code, cx - 1) >> ((cy - 1) / 2) & 1) != 0;
                    }
                    if(!on && transparent)
                    {
                        continue;
                    }
                    for(var dy = 0; dy < vs; dy++)
                    {
                        for(var dx = 0; dx < hs; dx++)
                        {
                            Plot(x + cx * hs + dx, y + cy * vs + dy, on ? fg : bg);
                        }
                    }
                }
            }
            CharactersWritten++;
            if((regs[0x40] & 0x02) != 0)
            {
                return;
            }
            x += cw + (regs[0x2E] & 0x3F);
            if(x + cw - 1 > ActiveX1)
            {
                x = ActiveX0;
                y += ch + (regs[0x29] & 0x1F);
                if(y + ch - 1 > ActiveY1)
                {
                    y = ActiveY0;
                }
            }
            Set10(0x2A, x);
            Set9(0x2C, y);
        }

        // ---- drawing engine ----

        private void Plot(int x, int y, int color)
        {
            if(x >= 0 && y >= 0 && x < Width && y < Height)
            {
                WriteLayer[y * MaxWidth + x] = (ushort)color;
            }
        }

        private void Span(int x0, int x1, int y, int color)
        {
            if(x0 > x1)
            {
                var t = x0; x0 = x1; x1 = t;
            }
            for(var x = x0; x <= x1; x++)
            {
                Plot(x, y, color);
            }
        }

        private void Line(int x0, int y0, int x1, int y1, int color)
        {
            int dx = Math.Abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
            int dy = -Math.Abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
            var err = dx + dy;
            while(true)
            {
                Plot(x0, y0, color);
                if(x0 == x1 && y0 == y1)
                {
                    break;
                }
                var e2 = 2 * err;
                if(e2 >= dy)
                {
                    err += dy;
                    x0 += sx;
                }
                if(e2 <= dx)
                {
                    err += dx;
                    y0 += sy;
                }
            }
        }

        private void LineSquareTriangle(byte dcr)
        {
            Drawings++;
            int x0 = Get10(0x91), y0 = Get9(0x93), x1 = Get10(0x95), y1 = Get9(0x97);
            var c = ForegroundColor;
            var fill = (dcr & 0x20) != 0;
            if((dcr & 0x01) != 0)
            {
                int x2 = Get10(0xA9), y2 = Get9(0xAB);
                if(fill)
                {
                    FillTriangle(x0, y0, x1, y1, x2, y2, c);
                }
                Line(x0, y0, x1, y1, c);
                Line(x1, y1, x2, y2, c);
                Line(x2, y2, x0, y0, c);
            }
            else if((dcr & 0x10) != 0)
            {
                int ya = Math.Min(y0, y1), yb = Math.Max(y0, y1);
                for(var y = ya; y <= yb; y++)
                {
                    if(fill || y == ya || y == yb)
                    {
                        Span(x0, x1, y, c);
                    }
                    else
                    {
                        Plot(x0, y, c);
                        Plot(x1, y, c);
                    }
                }
            }
            else
            {
                Line(x0, y0, x1, y1, c);
            }
        }

        private void FillTriangle(int x0, int y0, int x1, int y1, int x2, int y2, int c)
        {
            int ya = Math.Min(y0, Math.Min(y1, y2)), yb = Math.Max(y0, Math.Max(y1, y2));
            var pts = new[] { (x0, y0), (x1, y1), (x2, y2) };
            for(var y = ya; y <= yb; y++)
            {
                double lo = double.MaxValue, hi = double.MinValue;
                for(var i = 0; i < 3; i++)
                {
                    var (ax, ay) = pts[i];
                    var (bx, by) = pts[(i + 1) % 3];
                    if((y < ay && y < by) || (y > ay && y > by))
                    {
                        continue;
                    }
                    if(ay == by)
                    {
                        lo = Math.Min(lo, Math.Min(ax, bx));
                        hi = Math.Max(hi, Math.Max(ax, bx));
                        continue;
                    }
                    var x = ax + (double)(y - ay) * (bx - ax) / (by - ay);
                    lo = Math.Min(lo, x);
                    hi = Math.Max(hi, x);
                }
                if(lo <= hi)
                {
                    Span((int)Math.Ceiling(lo), (int)Math.Floor(hi), y, c);
                }
            }
        }

        private void Circle(bool fill)
        {
            Drawings++;
            int cx = Get10(0x99), cy = Get9(0x9B), r = regs[0x9D];
            Ellipse(cx, cy, r, r, fill, 0x0F, ForegroundColor);
        }

        private void EllipseEngine(byte a0)
        {
            Drawings++;
            int a = Get10(0xA1), b = Get9(0xA3);
            var fill = (a0 & 0x40) != 0;
            var c = ForegroundColor;
            if((a0 & 0x20) != 0)
            {
                RoundRect(Get10(0x91), Get9(0x93), Get10(0x95), Get9(0x97), a, b, fill, c);
                return;
            }
            int cx = Get10(0xA5), cy = Get9(0xA7);
            if((a0 & 0x10) == 0)
            {
                Ellipse(cx, cy, a, b, fill, 0x0F, c);
                return;
            }
            // curve part: 00 lower left, 01 upper left, 10 upper right, 11 lower right
            var quadrant = new[] { Q.LowerLeft, Q.UpperLeft, Q.UpperRight, Q.LowerRight }[a0 & 3];
            Ellipse(cx, cy, a, b, fill, quadrant, c);
        }

        private static class Q
        {
            public const int UpperRight = 1, UpperLeft = 2, LowerLeft = 4, LowerRight = 8;
        }

        /// <summary>Midpoint ellipse with half axes a (x) and b (y); <paramref name="quadrants"/> selects the quarters.</summary>
        private void Ellipse(int cx, int cy, int a, int b, bool fill, int quadrants, int c)
        {
            Action<int, int> four = (dx, dy) =>
            {
                if(fill)
                {
                    if((quadrants & Q.UpperRight) != 0) Span(cx, cx + dx, cy - dy, c);
                    if((quadrants & Q.UpperLeft) != 0) Span(cx - dx, cx, cy - dy, c);
                    if((quadrants & Q.LowerLeft) != 0) Span(cx - dx, cx, cy + dy, c);
                    if((quadrants & Q.LowerRight) != 0) Span(cx, cx + dx, cy + dy, c);
                }
                else
                {
                    if((quadrants & Q.UpperRight) != 0) Plot(cx + dx, cy - dy, c);
                    if((quadrants & Q.UpperLeft) != 0) Plot(cx - dx, cy - dy, c);
                    if((quadrants & Q.LowerLeft) != 0) Plot(cx - dx, cy + dy, c);
                    if((quadrants & Q.LowerRight) != 0) Plot(cx + dx, cy + dy, c);
                }
            };
            if(a == 0 || b == 0)
            {
                if(a == 0)
                {
                    for(var dy = 0; dy <= b; dy++) four(0, dy);
                }
                else
                {
                    for(var dx = 0; dx <= a; dx++) four(dx, 0);
                }
                return;
            }
            long a2 = (long)a * a, b2 = (long)b * b;
            long x = 0, y = b;
            long px = 0, py = 2 * a2 * y;
            double p = b2 - a2 * b + 0.25 * a2;
            while(px < py)
            {
                four((int)x, (int)y);
                x++;
                px += 2 * b2;
                if(p < 0)
                {
                    p += b2 + px;
                }
                else
                {
                    y--;
                    py -= 2 * a2;
                    p += b2 + px - py;
                }
            }
            p = b2 * (x + 0.5) * (x + 0.5) + a2 * (y - 1) * (y - 1) - a2 * b2;
            while(y >= 0)
            {
                four((int)x, (int)y);
                y--;
                py -= 2 * a2;
                if(p > 0)
                {
                    p += a2 - py;
                }
                else
                {
                    x++;
                    px += 2 * b2;
                    p += a2 - py + px;
                }
            }
        }

        private void RoundRect(int x0, int y0, int x1, int y1, int rx, int ry, bool fill, int c)
        {
            if(x0 > x1) { var t = x0; x0 = x1; x1 = t; }
            if(y0 > y1) { var t = y0; y0 = y1; y1 = t; }
            rx = Math.Min(rx, (x1 - x0) / 2);
            ry = Math.Min(ry, (y1 - y0) / 2);
            if(fill)
            {
                for(var y = y0 + ry; y <= y1 - ry; y++)
                {
                    Span(x0, x1, y, c);
                }
                for(var y = y0; y < y0 + ry; y++)
                {
                    Span(x0 + rx, x1 - rx, y, c);
                    Span(x0 + rx, x1 - rx, y1 - (y - y0), c);
                }
            }
            else
            {
                Span(x0 + rx, x1 - rx, y0, c);
                Span(x0 + rx, x1 - rx, y1, c);
                for(var y = y0 + ry; y <= y1 - ry; y++)
                {
                    Plot(x0, y, c);
                    Plot(x1, y, c);
                }
            }
            Ellipse(x0 + rx, y0 + ry, rx, ry, fill, Q.UpperLeft, c);
            Ellipse(x1 - rx, y0 + ry, rx, ry, fill, Q.UpperRight, c);
            Ellipse(x0 + rx, y1 - ry, rx, ry, fill, Q.LowerLeft, c);
            Ellipse(x1 - rx, y1 - ry, rx, ry, fill, Q.LowerRight, c);
        }

        private readonly byte[] regs = new byte[256];
        private readonly ushort[] layer1 = new ushort[MaxWidth * MaxHeight];
        private readonly ushort[] layer2 = new ushort[MaxWidth * MaxHeight];
        private readonly long oscillatorHz;
        private int frameCycle, current, half, xAdc, yAdc;
        private bool res = true, touched, readDummy, memoryReadDummy, readHigh;
    }
}
