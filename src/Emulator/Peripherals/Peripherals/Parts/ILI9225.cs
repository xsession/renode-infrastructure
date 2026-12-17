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
    /// Ilitek ILI9225 (ILI9225G), 176RGB x 220 a-Si TFT single chip driver, as on the 2.0 / 2.2 inch SPI modules
    /// (pins CLK, SDI, RS, RST, CS). Facts from the ILI9225 data sheet V0.22 (register list 8.2, GRAM 10) and the way
    /// the modules are driven (the TFT_22_ILI9225 library: 16-bit index with RS low, 16-bit data with RS high, each word
    /// MSB first, CS toggled per word).
    /// <list type="bullet">
    /// <item>Interface: 4-wire SPI with RS on GPIO input 0 (low: index register, high: register data or GRAM data),
    /// RES# on input 4 (falling edge resets). Bytes pair into 16-bit words, high byte first; the pairing restarts when
    /// CS rises or RS changes. With <c>startByte: true</c> the data sheet's own SPI (7.3) is used instead: each CS
    /// frame starts with 0111 0 ID RS RW and carries 16-bit words for that RS (writes only; reads return 0).</item>
    /// <item>GRAM 176 x 220, address AD[7:0] = x (0-AFh), AD[15:8] = y (0-DBh), set by R20h / R21h. GRAM data (R22h)
    /// is RGB565 (one 16-bit SPI word per pixel); the address counter moves by entry mode R03h: I/D1 (vertical
    /// increment), I/D0 (horizontal increment), AM (0 horizontal first, 1 vertical first), inside the window R36h/R37h
    /// (HEA / HSA) and R38h/R39h (VEA / VSA), wrapping to the other edge of the window as the data sheet's figure 25
    /// shows. BGR (R03h bit 12) swaps R and B of written data.</item>
    /// <item>R01h driver output control: SS (bit 8) source shift direction, GS (bit 9) gate direction, NL[4:0] driven
    /// gate lines (8 per step, 1Ch = 220); lines beyond NL are dark. R07h display control 1: D[1:0] = 11 and GON = 1
    /// show the picture, otherwise the panel is dark; CL (bit 3) 8-colour mode (only the top bit of each colour);
    /// REV (bit 2) grey-level inversion. R10h STB (bit 0) / DSTB (bit 1): standby, dark. R28h = 00CEh software reset.
    /// Gamma, power, timing, scroll and partial registers are stored but do not change the picture.</item>
    /// <item>The glass (module wiring, from how its driver draws upright and in the right colours): source S528 is at
    /// the left edge, so SS = 1 shows GRAM column 0 at the left (SS = 0 mirrors it). GRAM holds the written word with R
    /// and B swapped when BGR = 1; SS = 1 reverses the dot order of each pixel, so colours are right when SS = BGR
    /// (data sheet 8.2.3: "set SS = 1, BGR = 1"), otherwise red and blue trade places;
    /// gate G1 is the top row with GS = 0. The panel is normally white, so the driver sets REV = 1 for a positive
    /// picture: REV = 0 shows every colour inverted. A dark panel (off, standby) is shown black.</item>
    /// </list>
    /// <see cref="Pixel"/> (RRGGBB on the glass), <see cref="Color565"/>, <see cref="Gram"/>,
    /// <see cref="CountColor"/>, <see cref="Register"/> and <see cref="RenderFrame"/>.
    /// </summary>
    public class ILI9225 : ISPIPeripheral, IGPIOReceiver, Video.IDisplayFrameSource
    {
        public ILI9225(IMachine machine, bool startByte = false)
        {
            this.startByte = startByte;
            Reset();
        }

        public const int Width = 176, Height = 220;

        public int FrameWidth => Width;
        public int FrameHeight => Height;
        public bool FrameIsGrey => false;

        public int Index => index;
        public int AddressX => ac & 0xFF;
        public int AddressY => ac >> 8;
        public long PixelsWritten { get; private set; }
        public int RegisterWrites { get; private set; }

        public bool DisplayOn => (Register(0x07) & 0x13) == 0x13 && (Register(0x10) & 0x03) == 0;
        public bool Standby => (Register(0x10) & 0x03) != 0;
        public bool Bgr => (Register(0x03) & 0x1000) != 0;
        public int EntryMode => Register(0x03);

        public void Reset()
        {
            Array.Clear(gram, 0, gram.Length);
            Array.Clear(regs, 0, regs.Length);
            // reset values from the data sheet's register list (8.2)
            regs[0x02] = 0x0100;
            regs[0x03] = 0x0020;
            regs[0x08] = 0x0008;
            regs[0x0B] = 0x1100;
            regs[0x0F] = 0x0501;
            regs[0x10] = 0x0200;
            regs[0x14] = 0x8000;
            regs[0x31] = 0x00DB;
            regs[0x34] = 0x00DB;
            regs[0x36] = 0x00AF;
            regs[0x38] = 0x00DB;
            index = 0;
            ac = 0;
            word = -1;
            rs = false;
            frameStart = true;
            frameRs = false;
            PixelsWritten = 0;
            RegisterWrites = 0;
        }

        public int Register(int r)
        {
            return r < 0 || r > 0xFF ? -1 : regs[r];
        }

        // ---- interface ----

        public byte Transmit(byte data)
        {
            bool isData;
            if(startByte)
            {
                if(frameStart)
                {
                    frameStart = false;
                    if((data & 0xF8) == 0x70)
                    {
                        frameRs = (data & 0x02) != 0;
                        frameValid = (data & 0x01) == 0;
                    }
                    else
                    {
                        frameValid = false;
                    }
                    return 0;
                }
                if(!frameValid)
                {
                    return 0;
                }
                isData = frameRs;
            }
            else
            {
                isData = rs;
            }
            if(word < 0)
            {
                word = data;
                return 0;
            }
            var value = (word << 8) | data;
            word = -1;
            if(isData)
            {
                Data(value);
            }
            else
            {
                index = value & 0xFF;
            }
            return 0;
        }

        public void FinishTransmission()
        {
            word = -1;
            frameStart = true;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                if(value != rs)
                {
                    word = -1;
                }
                rs = value;
            }
            else if(number == 4)
            {
                if(!value && res)
                {
                    Reset();
                }
                res = value;
            }
        }

        // ---- the glass ----

        /// <summary>The GRAM word (RGB565 as stored) at GRAM column x, row y.</summary>
        public int Gram(int x, int y)
        {
            return x < 0 || x >= Width || y < 0 || y >= Height ? -1 : gram[y * Width + x];
        }

        /// <summary>Glass pixel (x, y) as R5G6B5 (0 when the panel is dark).</summary>
        public int Color565(int x, int y)
        {
            if(x < 0 || x >= Width || y < 0 || y >= Height || !DisplayOn)
            {
                return 0;
            }
            var r1 = Register(0x01);
            var ss = (r1 & 0x100) != 0;
            var gs = (r1 & 0x200) != 0;
            var nl = r1 & 0x1F;
            var lines = nl >= 0x1C ? 220 : nl == 0x1B ? 216 : nl * 8;
            var gate = gs ? Height - 1 - y : y;
            if(gate >= lines)
            {
                return 0;
            }
            int v = gram[y * Width + (ss ? x : Width - 1 - x)];
            if(ss)
            {
                v = Swap(v);            // SS = 1 reverses the source order, so the R and B dots of each pixel trade places
            }
            var r7 = Register(0x07);
            if((r7 & 0x04) == 0)
            {
                v = ~v & 0xFFFF;               // REV = 0 on the normally white glass
            }
            if((r7 & 0x08) != 0)
            {
                v &= 0x8410;                    // 8-colour mode: the top bit of each colour
                v |= (v & 0x8000) != 0 ? 0xF800 : 0;
                v |= (v & 0x0400) != 0 ? 0x07E0 : 0;
                v |= (v & 0x0010) != 0 ? 0x001F : 0;
            }
            return v;
        }

        public string Pixel(int x, int y)
        {
            var v = Color565(x, y);
            int r = v >> 11, g = (v >> 5) & 0x3F, b = v & 0x1F;
            return string.Format("{0:X2}{1:X2}{2:X2}", (r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2));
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

        /// <summary>The most frequent glass colours as "RRGGBB:count".</summary>
        public string Colors(int top = 5)
        {
            return string.Join(" ", Enumerable.Range(0, Width * Height).Select(i => Pixel(i % Width, i / Width))
                .GroupBy(c => c).OrderByDescending(g => g.Count()).Take(top).Select(g => g.Key + ":" + g.Count()));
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

        // ---- registers ----

        private static int Swap(int v)
        {
            return ((v & 0x1F) << 11) | (v & 0x07E0) | (v >> 11);
        }

        private void Data(int value)
        {
            if(index == 0x22)
            {
                Pixel16(value);
                return;
            }
            RegisterWrites++;
            regs[index] = (ushort)value;
            switch(index)
            {
            case 0x20:
                ac = (ac & 0xFF00) | (value & 0xFF);
                break;
            case 0x21:
                ac = (ac & 0x00FF) | ((value & 0xFF) << 8);
                break;
            case 0x28:
                if(value == 0x00CE)
                {
                    var keep = PixelsWritten;
                    Reset();
                    PixelsWritten = keep;
                }
                break;
            }
        }

        private void Pixel16(int value)
        {
            int x = ac & 0xFF, y = ac >> 8;
            if(x < Width && y < Height)
            {
                gram[y * Width + x] = (ushort)(Bgr ? Swap(value) : value);
            }
            PixelsWritten++;
            int hsa = regs[0x37] & 0xFF, hea = regs[0x36] & 0xFF, vsa = regs[0x39] & 0xFF, vea = regs[0x38] & 0xFF;
            var entry = regs[0x03];
            var incX = (entry & 0x10) != 0;
            var incY = (entry & 0x20) != 0;
            var vertical = (entry & 0x08) != 0;
            if(vertical)
            {
                if(Step(ref y, incY, vsa, vea))
                {
                    Step(ref x, incX, hsa, hea);
                }
            }
            else if(Step(ref x, incX, hsa, hea))
            {
                Step(ref y, incY, vsa, vea);
            }
            ac = (y << 8) | x;
        }

        /// <summary>Moves one step inside [lo, hi]; true when it wrapped to the other edge.</summary>
        private static bool Step(ref int v, bool increment, int lo, int hi)
        {
            if(increment)
            {
                if(v >= hi)
                {
                    v = lo;
                    return true;
                }
                v++;
                return false;
            }
            if(v <= lo)
            {
                v = hi;
                return true;
            }
            v--;
            return false;
        }

        private readonly ushort[] gram = new ushort[Width * Height];
        private readonly ushort[] regs = new ushort[256];
        private readonly bool startByte;
        private int index, ac, word;
        private bool rs, res = true, frameStart, frameRs, frameValid;
    }
}
