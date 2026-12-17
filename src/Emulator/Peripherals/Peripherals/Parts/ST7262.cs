//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Video;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Sitronix ST7262 (ST7262E43), source / gate driver with timing controller of the 800 x 480 parallel RGB TFT panels
    /// (the 4.3 - 7 inch "RGB" panels with 40-pin FPC), fed by an LCD-TFT controller that streams the picture: here the
    /// STM32 LTDC (<c>video: ltdc</c>), whose frame Renode renders. Facts from the ST7262E43 data sheet V0.1 (pin
    /// functions 6.1, RGB interface 7.3, the parallel 24-bit RGB input timing table 7.3.4, register 10h).
    /// <list type="bullet">
    /// <item>No command interface is needed: the panel modules strap the pins (the 3-wire SPI / I2C of chapter 7.1 is
    /// not modelled). GPIO input 0 is DISP (L standby, H normal display; <c>dispTiedHigh</c> for modules that tie it
    /// high, the default), input 1 GRB (global reset, low active: dark while low). HDIR / VDIR are straps
    /// (<c>leftToRight</c>, <c>topToBottom</c>, both H by default): L mirrors the picture.</item>
    /// <item>The host timing is read from the LTDC registers (SSCR 08h, BPCR 0Ch, AWCR 10h, TWCR 14h, GCR 18h as the
    /// STM32 reference manuals define them: HSW - 1, HSW + HBP - 1, HSW + HBP + width - 1, total - 1) and compared with
    /// table 7.3.4: display period 800 DCLK x 480 lines, period Th 808-896 DCLK, Thbp 4-48, Thfp 4-48, Thw 2-8, Tv
    /// 488-504 lines, Tvbp 4-12, Tvfp 4-12, Tvw 2-8. The table's typical values (Th 816 = 800 + 8 + 8 with Thw 4)
    /// show that the back porch counts from the start of the sync pulse, so Thbp = HSW + HBP of the LTDC.
    /// <see cref="TimingOk"/> and <see cref="TimingReport"/>; DCLK 23-27 MHz and the sync polarities are not
    /// checked (the LTDC pixel clock comes from the RCC).</item>
    /// <item>The glass shows the LTDC frame while the LTDC is enabled (GCR LTDCEN), DISP is high, GRB is high and the
    /// display period is 800 x 480; otherwise it is dark (black). <see cref="Pixel"/> (RRGGBB), <see cref="LitPixels"/>,
    /// <see cref="CountColor"/>, <see cref="Frames"/> (frames the LTDC rendered while the panel showed them).</item>
    /// </list>
    /// </summary>
    public class ST7262 : IGPIOReceiver, IDisplayFrameSource
    {
        public ST7262(IMachine machine, AutoRepaintingVideo video = null, bool dispTiedHigh = true, bool leftToRight = true,
            bool topToBottom = true)
        {
            this.video = video;
            this.dispTiedHigh = dispTiedHigh;
            this.leftToRight = leftToRight;
            this.topToBottom = topToBottom;
            if(video != null)
            {
                video.FrameRendered += _ =>
                {
                    if(Showing)
                    {
                        Frames++;
                    }
                };
            }
            Reset();
        }

        public const int PanelWidth = 800, PanelHeight = 480;

        public void Reset()
        {
            Disp = dispTiedHigh;
            ResetLineHigh = true;
            Frames = 0;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                Disp = value;
            }
            else if(number == 1)
            {
                ResetLineHigh = value;
            }
        }

        public bool Disp { get; private set; }
        public bool ResetLineHigh { get; private set; }
        public int Frames { get; private set; }

        // ---- the host's timing ----

        public bool HostEnabled => (Reg(0x18) & 1) != 0;
        public int Thw => (int)((Reg(0x08) >> 16) & 0xFFF) + 1;
        public int Tvw => (int)(Reg(0x08) & 0x7FF) + 1;
        public int Thbp => (int)((Reg(0x0C) >> 16) & 0xFFF) + 1;
        public int Tvbp => (int)(Reg(0x0C) & 0x7FF) + 1;
        public int Thdisp => (int)((Reg(0x10) >> 16) & 0xFFF) + 1 - Thbp;
        public int Tvdisp => (int)(Reg(0x10) & 0x7FF) + 1 - Tvbp;
        public int Th => (int)((Reg(0x14) >> 16) & 0xFFF) + 1;
        public int Tv => (int)(Reg(0x14) & 0x7FF) + 1;
        public int Thfp => Th - Thbp - Thdisp;
        public int Tvfp => Tv - Tvbp - Tvdisp;

        /// <summary>Each timing of table 7.3.4 that is out of its range, or "ok".</summary>
        public string TimingReport
        {
            get
            {
                var bad = "";
                Check(ref bad, "Thdisp", Thdisp, 800, 800);
                Check(ref bad, "Th", Th, 808, 896);
                Check(ref bad, "Thbp", Thbp, 4, 48);
                Check(ref bad, "Thfp", Thfp, 4, 48);
                Check(ref bad, "Thw", Thw, 2, 8);
                Check(ref bad, "Tvdisp", Tvdisp, 480, 480);
                Check(ref bad, "Tv", Tv, 488, 504);
                Check(ref bad, "Tvbp", Tvbp, 4, 12);
                Check(ref bad, "Tvfp", Tvfp, 4, 12);
                Check(ref bad, "Tvw", Tvw, 2, 8);
                return bad.Length == 0 ? "ok" : bad.Trim();
            }
        }

        public bool TimingOk => TimingReport == "ok";

        /// <summary>True while the glass shows the host's picture.</summary>
        public bool Showing => video != null && HostEnabled && Disp && ResetLineHigh && Thdisp == PanelWidth && Tvdisp == PanelHeight;

        // ---- the glass ----

        public int FrameWidth => PanelWidth;
        public int FrameHeight => PanelHeight;
        public bool FrameIsGrey => false;

        /// <summary>The dot (x, y) as 0xRRGGBB.</summary>
        public int Color(int x, int y)
        {
            var frame = Picture(out var width, out var height);
            if(frame == null || x < 0 || y < 0 || x >= PanelWidth || y >= PanelHeight)
            {
                return 0;
            }
            return Dot(frame, width, height, x, y);
        }

        public string Pixel(int x, int y) => Color(x, y).ToString("X6");

        public int CountColor(int x0, int y0, int w, int h, int rgb)
        {
            var frame = Picture(out var width, out var height);
            var n = 0;
            for(var y = Math.Max(0, y0); y < Math.Min(PanelHeight, y0 + h); y++)
            {
                for(var x = Math.Max(0, x0); x < Math.Min(PanelWidth, x0 + w); x++)
                {
                    if((frame == null ? 0 : Dot(frame, width, height, x, y)) == rgb)
                    {
                        n++;
                    }
                }
            }
            return n;
        }

        public int LitPixels => PanelWidth * PanelHeight - CountColor(0, 0, PanelWidth, PanelHeight, 0);

        public byte[] RenderFrame()
        {
            var frame = Picture(out var width, out var height);
            var image = new byte[PanelWidth * PanelHeight * 3];
            if(frame == null)
            {
                return image;
            }
            for(var y = 0; y < PanelHeight; y++)
            {
                for(var x = 0; x < PanelWidth; x++)
                {
                    var v = Dot(frame, width, height, x, y);
                    var o = (y * PanelWidth + x) * 3;
                    image[o] = (byte)(v >> 16);
                    image[o + 1] = (byte)(v >> 8);
                    image[o + 2] = (byte)v;
                }
            }
            return image;
        }

        private int Dot(byte[] frame, int width, int height, int x, int y)
        {
            var sx = leftToRight ? x : PanelWidth - 1 - x;
            var sy = topToBottom ? y : PanelHeight - 1 - y;
            if(sx >= width || sy >= height)
            {
                return 0;
            }
            var i = (sy * width + sx) * 4;
            return (frame[i] << 16) | (frame[i + 1] << 8) | frame[i + 2];
        }

        private byte[] Picture(out int width, out int height)
        {
            width = height = 0;
            if(!Showing || video.Width == 0 || video.Height == 0)
            {
                return null;
            }
            try
            {
                var image = video.TakeScreenshot();
                width = image.Width;
                height = image.Height;
                return image.Bytes;
            }
            catch(RecoverableException)
            {
                return null;
            }
        }

        private uint Reg(long offset)
        {
            return video is IDoubleWordPeripheral ltdc ? ltdc.ReadDoubleWord(offset) : 0;
        }

        private static void Check(ref string bad, string name, int value, int min, int max)
        {
            if(value < min || value > max)
            {
                bad += string.Format(" {0}={1}({2}-{3})", name, value, min, max);
            }
        }

        private readonly AutoRepaintingVideo video;
        private readonly bool dispTiedHigh, leftToRight, topToBottom;
    }
}
