//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Solomon Systech SSD1963, display controller with a 1215 KB frame buffer for RAM-less TFT panels up to 864 x 480
    /// (the 4.3 - 7 inch "SSD1963" modules), on its 8080 parallel MCU interface driven from GPIO pins
    /// (<see cref="Parallel8080"/>: 0 D/C#, 1 WR#, 2 RD#, 3 CS#, 4 RESET#, 8-31 D0-D23). Facts from the SSD1963 data
    /// sheet Rev 1.6 (8080 mode 7.1.2, register pin mapping 7.1.3, pixel data format table 7-1, command table 8,
    /// commands chapter 9).
    /// <list type="bullet">
    /// <item>Commands and parameters use D[7:0] only (7.1.3); a write with D/C# low is a command, with D/C# high a
    /// parameter or, after write_memory_start (2Ch) / write_memory_continue (3Ch), pixel data.</item>
    /// <item>Pixel data in the format of set_pixel_data_interface (F0h, POR 101 = 24-bit), table 7-1: 000 8-bit (R, G,
    /// B in three cycles), 001 12-bit (two cycles), 010 16-bit packed (two pixels in three cycles), 011 16-bit 565,
    /// 100 18-bit, 101 24-bit, 110 9-bit (two cycles). Stored as 8 bits per colour (shorter fields are widened by
    /// repeating their top bits, which the data sheet does not specify).</item>
    /// <item>Frame buffer 864 x 480 dots: set_column_address (2Ah) SC/EC and set_page_address (2Bh) SP/EP (POR 0);
    /// 2Ch starts at (SC, SP), 3Ch goes on after the last pixel written; the address moves column first (or page
    /// first with set_address_mode A[5]), columns from EC to SC with A[6], pages from EP to SP with A[7]; pixels beyond
    /// the window are ignored (9.18, 9.28: no wrap).</item>
    /// <item>The panel: set_lcd_mode (B0h) HDP / VDP give (HDP + 1) x (VDP + 1) dots (POR 640 x 480), shown from the
    /// frame buffer's top left. set_address_mode A[3] BGR, A[1] flip horizontal, A[0] flip vertical change only what the
    /// panel shows (A[4] / A[2] only the refresh order). set_display_on / off (29h / 28h, POR off),
    /// enter / exit_invert_mode (21h / 20h). enter / exit_sleep_mode (10h / 11h) are kept as state (POR: sleep, 9.3);
    /// the data sheet ties them to the panel power on GPIO0 only (9.7, 9.8), so the picture is not blanked by them.
    /// soft_reset (01h) restores all settings except E0h-E5h (9.2); the frame buffer is kept (not stated).</item>
    /// <item>Clocks: set_pll_mn (E2h) M, N (POR 45, 3), applied when C[2] = 1; set_pll (E0h) A[0] enable, A[1] use the PLL
    /// (9.67): <see cref="SystemClockHz"/> = reference (M + 1) / (N + 1) when both are set, else the reference;
    /// <see cref="VcoHz"/> must be 250-800 MHz (9.68). set_lshift_freq (E6h): <see cref="PixelClockHz"/> = system
    /// clock (LCDC_FPR + 1) / 2^20. set_hori_period (B4h) HT, set_vert_period (B6h) VT: <see cref="FrameRateHz"/> =
    /// pixel clock / ((HT + 1) (VT + 1)). Other settings (GPIO, PWM, DBC, gamma, scroll, tear, partial) are stored.</item>
    /// <item>Not modelled: reads (the GPIO bus here is write only), the TE output, scrolling and partial display, idle
    /// mode, deep sleep.</item>
    /// </list>
    /// <see cref="Pixel"/> (RRGGBB), <see cref="CountColor"/> (0xRRGGBB as a number), <see cref="RenderFrame"/>.
    /// </summary>
    public class SSD1963 : IGPIOReceiver, Video.IDisplayFrameSource
    {
        public SSD1963(IMachine machine, long referenceClockHz = 10000000)
        {
            this.referenceClockHz = referenceClockHz;
            bus = new Parallel8080(Write, Reset);
            Reset();
        }

        public const int BufferWidth = 864, BufferHeight = 480;

        public void Reset()
        {
            Array.Clear(frame, 0, frame.Length);
            pllEnable = pllUse = false;
            pllM = 45;
            pllN = 3;
            SoftReset();
            PixelsWritten = 0;
            Commands = 0;
        }

        public void OnGPIO(int number, bool value)
        {
            bus.OnGPIO(number, value);
        }

        // ---- state ----

        public int Width => Math.Min(BufferWidth, hdp + 1);
        public int Height => Math.Min(BufferHeight, vdp + 1);
        public bool DisplayOn { get; private set; }
        public bool Sleeping { get; private set; }
        public bool Inverted { get; private set; }
        public int AddressMode { get; private set; }
        public int PixelFormat { get; private set; }
        public int LcdMode => lcdA;
        public int StartColumn => sc;
        public int EndColumn => ec;
        public int StartPage => sp;
        public int EndPage => ep;
        public long PixelsWritten { get; private set; }
        public int Commands { get; private set; }
        public long BusWrites => bus.Writes;
        public int PllM => pllM;
        public int PllN => pllN;
        public bool PllLocked => pllEnable && pllUse;
        public long VcoHz => referenceClockHz * (pllM + 1);
        public long SystemClockHz => PllLocked ? referenceClockHz * (pllM + 1) / (pllN + 1) : referenceClockHz;
        public long PixelClockHz => (long)((double)SystemClockHz * (lshift + 1) / (1 << 20));
        public int HorizontalTotal => ht + 1;
        public int VerticalTotal => vt + 1;
        public double FrameRateHz => (double)PixelClockHz / ((ht + 1) * (vt + 1));

        /// <summary>The parameters last written with a command (hex), e.g. Parameters 0xB4.</summary>
        public string Parameters(int command)
        {
            return stored.TryGetValue(command & 0xFF, out var p) ? BitConverter.ToString(p.ToArray()).Replace("-", "") : "";
        }

        // ---- the panel ----

        public int FrameWidth => Width;
        public int FrameHeight => Height;
        public bool FrameIsGrey => false;

        /// <summary>The dot (x, y) of the panel as 0xRRGGBB (black when the display is off).</summary>
        public int Color(int x, int y)
        {
            if(x < 0 || y < 0 || x >= Width || y >= Height || !DisplayOn)
            {
                return 0;
            }
            if((AddressMode & 0x02) != 0)
            {
                x = Width - 1 - x;
            }
            if((AddressMode & 0x01) != 0)
            {
                y = Height - 1 - y;
            }
            var v = frame[y * BufferWidth + x];
            if((AddressMode & 0x08) != 0)
            {
                v = ((v & 0xFF) << 16) | (v & 0xFF00) | (v >> 16);
            }
            if(Inverted)
            {
                v = ~v & 0xFFFFFF;
            }
            return v;
        }

        public string Pixel(int x, int y)
        {
            return Color(x, y).ToString("X6");
        }

        public int CountColor(int x0, int y0, int w, int h, int rgb)
        {
            var n = 0;
            for(var y = Math.Max(0, y0); y < Math.Min(Height, y0 + h); y++)
            {
                for(var x = Math.Max(0, x0); x < Math.Min(Width, x0 + w); x++)
                {
                    if(Color(x, y) == rgb)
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
            var counts = new Dictionary<int, int>();
            for(var y = 0; y < Height; y++)
            {
                for(var x = 0; x < Width; x++)
                {
                    var c = Color(x, y);
                    counts[c] = counts.TryGetValue(c, out var n) ? n + 1 : 1;
                }
            }
            return string.Join(" ", counts.OrderByDescending(kv => kv.Value).Take(top).Select(kv => kv.Key.ToString("X6") + ":" + kv.Value));
        }

        public byte[] RenderFrame()
        {
            int w = Width, h = Height;
            var image = new byte[w * h * 3];
            for(var y = 0; y < h; y++)
            {
                for(var x = 0; x < w; x++)
                {
                    var v = Color(x, y);
                    var o = (y * w + x) * 3;
                    image[o] = (byte)(v >> 16);
                    image[o + 1] = (byte)(v >> 8);
                    image[o + 2] = (byte)v;
                }
            }
            return image;
        }

        // ---- the MCU interface ----

        private void Write(bool dc, int data)
        {
            if(!dc)
            {
                Command(data & 0xFF);
            }
            else if(command == 0x2C || command == 0x3C)
            {
                PixelData(data);
            }
            else
            {
                Parameter(data & 0xFF);
            }
        }

        private void Command(int c)
        {
            Commands++;
            command = c;
            parameters.Clear();
            cycle = 0;
            switch(c)
            {
            case 0x01: SoftReset(); command = 0x01; break;
            case 0x10: Sleeping = true; break;
            case 0x11: Sleeping = false; break;
            case 0x20: Inverted = false; break;
            case 0x21: Inverted = true; break;
            case 0x28: DisplayOn = false; break;
            case 0x29: DisplayOn = true; break;
            case 0x2C:
                column = (AddressMode & 0x40) != 0 ? ec : sc;
                page = (AddressMode & 0x80) != 0 ? ep : sp;
                done = false;
                break;
            case 0x3C:
                break;                  // goes on from the last position
            }
        }

        private void Parameter(int b)
        {
            parameters.Add((byte)b);
            stored[command] = new List<byte>(parameters);
            var p = parameters;
            switch(command)
            {
            case 0x2A:
                if(p.Count == 4)
                {
                    sc = (p[0] << 8) | p[1];
                    ec = (p[2] << 8) | p[3];
                }
                break;
            case 0x2B:
                if(p.Count == 4)
                {
                    sp = (p[0] << 8) | p[1];
                    ep = (p[2] << 8) | p[3];
                }
                break;
            case 0x36:
                AddressMode = b;
                break;
            case 0xB0:
                if(p.Count == 1) lcdA = b & 0x3F;
                if(p.Count == 4) hdp = ((p[2] & 7) << 8) | p[3];
                if(p.Count == 6) vdp = ((p[4] & 7) << 8) | p[5];
                break;
            case 0xB4:
                if(p.Count == 2) ht = ((p[0] & 7) << 8) | p[1];
                break;
            case 0xB6:
                if(p.Count == 2) vt = ((p[0] & 7) << 8) | p[1];
                break;
            case 0xE0:
                pllEnable = (b & 1) != 0;
                pllUse = (b & 2) != 0;
                break;
            case 0xE2:
                if(p.Count == 3 && (p[2] & 0x04) != 0)
                {
                    pllM = p[0];
                    pllN = p[1] & 0x1F;
                }
                break;
            case 0xE6:
                if(p.Count == 3) lshift = ((p[0] & 0x0F) << 16) | (p[1] << 8) | p[2];
                break;
            case 0xF0:
                PixelFormat = b & 7;
                cycle = 0;
                break;
            }
        }

        private void PixelData(int d)
        {
            switch(PixelFormat)
            {
            case 0:     // 8-bit: R, G, B
                acc[cycle++] = d & 0xFF;
                if(cycle == 3)
                {
                    cycle = 0;
                    Store((acc[0] << 16) | (acc[1] << 8) | acc[2]);
                }
                break;
            case 1:     // 12-bit: R7-0 G7-4, then G3-0 B7-0
                acc[cycle++] = d & 0xFFF;
                if(cycle == 2)
                {
                    cycle = 0;
                    Store((acc[0] << 12) | acc[1]);
                }
                break;
            case 2:     // 16-bit packed: R1 G1, B1 R2, G2 B2
                acc[cycle++] = d & 0xFFFF;
                if(cycle == 2)
                {
                    Store((acc[0] << 8) | (acc[1] >> 8));
                }
                else if(cycle == 3)
                {
                    cycle = 0;
                    Store(((acc[1] & 0xFF) << 16) | acc[2]);
                }
                break;
            case 3:     // 16-bit 565
                Store((Widen((d >> 11) & 0x1F, 5) << 16) | (Widen((d >> 5) & 0x3F, 6) << 8) | Widen(d & 0x1F, 5));
                break;
            case 4:     // 18-bit
                Store((Widen((d >> 12) & 0x3F, 6) << 16) | (Widen((d >> 6) & 0x3F, 6) << 8) | Widen(d & 0x3F, 6));
                break;
            case 6:     // 9-bit: R5-0 G5-3, then G2-0 B5-0
                acc[cycle++] = d & 0x1FF;
                if(cycle == 2)
                {
                    cycle = 0;
                    var v = (acc[0] << 9) | acc[1];
                    Store((Widen((v >> 12) & 0x3F, 6) << 16) | (Widen((v >> 6) & 0x3F, 6) << 8) | Widen(v & 0x3F, 6));
                }
                break;
            default:    // 24-bit
                Store(d & 0xFFFFFF);
                break;
            }
        }

        private static int Widen(int v, int bits)
        {
            return (v << (8 - bits)) | (v >> (2 * bits - 8));
        }

        private void Store(int rgb)
        {
            if(done)
            {
                return;
            }
            if(column < BufferWidth && page < BufferHeight)
            {
                frame[page * BufferWidth + column] = rgb;
            }
            PixelsWritten++;
            var colBack = (AddressMode & 0x40) != 0;
            var pageBack = (AddressMode & 0x80) != 0;
            if((AddressMode & 0x20) == 0)
            {
                if(Step(ref column, colBack, sc, ec) && Step(ref page, pageBack, sp, ep))
                {
                    done = true;
                }
            }
            else if(Step(ref page, pageBack, sp, ep) && Step(ref column, colBack, sc, ec))
            {
                done = true;
            }
        }

        /// <summary>One step from start to end (or back); true when it passed the end and went back to the start.</summary>
        private static bool Step(ref int v, bool back, int start, int end)
        {
            if(!back)
            {
                if(v >= end)
                {
                    v = start;
                    return true;
                }
                v++;
                return false;
            }
            if(v <= start)
            {
                v = end;
                return true;
            }
            v--;
            return false;
        }

        private void SoftReset()
        {
            DisplayOn = false;
            Sleeping = true;
            Inverted = false;
            AddressMode = 0;
            PixelFormat = 5;
            lcdA = 0;
            hdp = 0x27F;
            vdp = 0x1DF;
            ht = 0x2AF;
            vt = 0x1EF;
            lshift = 0x7FFFF;
            sc = ec = sp = ep = 0;
            column = page = 0;
            done = false;
            command = -1;
            cycle = 0;
            parameters.Clear();
            stored.Clear();
        }

        private readonly Parallel8080 bus;
        private readonly long referenceClockHz;
        private readonly int[] frame = new int[BufferWidth * BufferHeight];
        private readonly List<byte> parameters = new List<byte>();
        private readonly Dictionary<int, List<byte>> stored = new Dictionary<int, List<byte>>();
        private readonly int[] acc = new int[3];
        private int command, cycle, sc, ec, sp, ep, column, page, hdp, vdp, ht, vt, lshift, lcdA, pllM, pllN;
        private bool pllEnable, pllUse, done;
    }
}
