//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// UltraChip UC8151 (IL0373), UC8176 and UC8179 e-paper controllers with their glass (the 2.13 inch flexible,
    /// 4.2 inch first version, 5.83 and 7.5 inch modules, black-and-white or black-white-red), on 4-wire SPI.
    /// <paramref name="family"/> is 8151, 8176 or 8179. GPIO input 0 is D/C (low: command), input 1 RESET (low resets;
    /// the picture stays). <see cref="Busy"/> is BUSY_N: low while the controller works (power on, refresh), high
    /// when idle, as on these modules.
    /// <list type="bullet">
    /// <item>Data transmission 10 (DTM1) and 13 (DTM2) write the two image memories row by row from the window
    /// start, eight pixels per byte with the first one in bit 7: resolution 61 (UC8151: HRES in one byte, VRES in two;
    /// UC8176/8179: two bytes each), or the panel size. Partial window 90 (HRST, HRED, VRST, VRED), partial in 91 and
    /// out 92: the data and the refresh are then confined to the window.</item>
    /// <item>The glass changes on display refresh 12, after power on 04 (without power the refresh does nothing), after
    /// <paramref name="fullRefresh"/> seconds (<paramref name="partialRefresh"/> in partial mode); BUSY_N is low
    /// meanwhile. Panel setting 00: KW/R (bit 4, 1 = black and white only: the picture is DTM2), UD (bit 3, 0 scans the
    /// gates upwards: the picture is flipped vertically), SHL (bit 2, 0 shifts the sources left: mirrored), RST_N
    /// (bit 0, 0 resets). VCOM and data interval 50, DDX: with DDX bit 0 set a 0 bit is black (else a 1 bit), with
    /// DDX bit 1 set a 0 bit of DTM2 is red in KWR mode (else a 1 bit).</item>
    /// <item>Power off 02, deep sleep 07 with check code A5 (commands ignored until RESET). Status 71 reads the busy
    /// flag. Power, booster, PLL, LUT, temperature and timing commands are accepted and ignored.</item>
    /// </list>
    /// </summary>
    public class UC81xx : ISPIPeripheral, IGPIOReceiver, Video.IDisplayFrameSource
    {
        public UC81xx(IMachine machine, int width = 800, int height = 480, int family = 8179, bool red = false,
            uint accent = 0xC81E1E, double fullRefresh = 4.0, double partialRefresh = 1.0, double powerOn = 0.08)
        {
            this.machine = machine;
            Width = width;
            Height = height;
            this.family = family;
            this.red = red;
            this.accent = accent;
            this.fullRefresh = fullRefresh;
            this.partialRefresh = partialRefresh;
            this.powerOn = powerOn;
            dtm1 = new byte[(width + 7) / 8 * height];
            dtm2 = new byte[(width + 7) / 8 * height];
            glass = new uint[width * height];
            for(var i = 0; i < glass.Length; i++)
            {
                glass[i] = White;
            }
            Busy = new GPIO();
            Reset();
        }

        /// <summary>BUSY_N: low while busy.</summary>
        public GPIO Busy { get; }

        /// <summary>The level of the BUSY pin (high = busy on the SSD168x, low = busy on the UC81xx).</summary>
        public bool BusyLevel => Busy.IsSet;

        public int Width { get; }
        public int Height { get; }
        public int Updates { get; private set; }
        public bool PoweredOn => poweredOn;

        public void Reset()
        {
            generation++;
            command = -1;
            parameters.Clear();
            psr = (byte)(red ? 0x0F : 0x1F);
            cdi = 0x31;                                 // DDX = 01
            hres = Width;
            vres = Height;
            partialMode = false;
            ptl = new[] { 0, Width - 1, 0, Height - 1 };
            poweredOn = false;
            deepSleep = false;
            address = 0;
            Busy.Set();                                 // idle
        }

        public byte Transmit(byte data)
        {
            if(deepSleep)
            {
                return 0;
            }
            if(!dc)
            {
                command = data;
                parameters.Clear();
                address = 0;
                return Execute();
            }
            if(command == 0x10 || command == 0x13)
            {
                WriteData(command == 0x10 ? dtm1 : dtm2, data);
            }
            else if(command >= 0)
            {
                parameters.Add(data);
                Execute();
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
            else if(number == 1 && !value)
            {
                Reset();
            }
        }

        public int FrameWidth => Width;
        public int FrameHeight => Height;
        public bool FrameIsGrey => false;

        public byte[] RenderFrame()
        {
            var frame = new byte[glass.Length * 3];
            for(var i = 0; i < glass.Length; i++)
            {
                frame[3 * i] = (byte)(glass[i] >> 16);
                frame[3 * i + 1] = (byte)(glass[i] >> 8);
                frame[3 * i + 2] = (byte)glass[i];
            }
            return frame;
        }

        public uint Pixel(int px, int py) => px >= 0 && py >= 0 && px < Width && py < Height ? glass[py * Width + px] : White;

        private byte Execute()
        {
            var p = parameters;
            var n = p.Count;
            switch(command)
            {
            case 0x00:
                if(n == 1)
                {
                    psr = p[0];
                    if((psr & 0x01) == 0)               // RST_N = 0: soft reset
                    {
                        var keep = psr;
                        Reset();
                        psr = (byte)(keep | 0x01);
                    }
                }
                break;
            case 0x02:
                poweredOn = false;
                Work(0.02, null);
                break;
            case 0x04:
                Work(powerOn, () => poweredOn = true);
                break;
            case 0x07:
                if(n == 1 && p[0] == 0xA5)
                {
                    deepSleep = true;
                }
                break;
            case 0x12:
                Refresh();
                break;
            case 0x50:
                if(n == 1 || n == 2)
                {
                    cdi = p[0];
                }
                break;
            case 0x61:
                if(family == 8151 && n == 3)
                {
                    hres = p[0] & 0xF8;
                    vres = ((p[1] & 1) << 8) | p[2];
                }
                else if(family != 8151 && n == 4)
                {
                    hres = ((p[0] & 0x03) << 8) | (p[1] & 0xF8);
                    vres = ((p[2] & 0x03) << 8) | p[3];
                }
                hres = Math.Min(Math.Max(8, hres), Width);
                vres = Math.Min(Math.Max(1, vres), Height);
                break;
            case 0x71:                                  // status: bit 0 is BUSY_N
                return (byte)(Busy.IsSet ? 0x01 : 0x00);
            case 0x90:
                if(family == 8151 && n == 7)
                {
                    ptl = new[] { p[0] & 0xF8, p[1] | 0x07, ((p[2] & 1) << 8) | p[3], ((p[4] & 1) << 8) | p[5] };
                }
                else if(family != 8151 && n == 9)
                {
                    ptl = new[] { ((p[0] & 3) << 8) | (p[1] & 0xF8), ((p[2] & 3) << 8) | p[3] | 0x07, ((p[4] & 3) << 8) | p[5], ((p[6] & 3) << 8) | p[7] };
                }
                break;
            case 0x91:
                partialMode = true;
                break;
            case 0x92:
                partialMode = false;
                break;
            }
            return 0;
        }

        // the data of DTM1/DTM2 fill the resolution (or the partial window) row by row
        private void WriteData(byte[] memory, byte data)
        {
            int left = 0, top = 0, right = hres - 1, bottom = vres - 1;
            if(partialMode)
            {
                left = ptl[0]; right = Math.Min(ptl[1], hres - 1); top = ptl[2]; bottom = Math.Min(ptl[3], vres - 1);
            }
            var bytesAcross = Math.Max(1, (right - left + 1 + 7) / 8);
            var rowIndex = address / bytesAcross;
            var byteIndex = address % bytesAcross;
            address++;
            var row = top + rowIndex;
            var column = left + 8 * byteIndex;
            if(row > bottom || row >= Height || column >= Width)
            {
                return;
            }
            memory[row * ((Width + 7) / 8) + column / 8] = data;
        }

        private void Refresh()
        {
            if(!poweredOn)
            {
                this.Log(LogLevel.Warning, "display refresh without power on (04): the glass does not change");
                return;
            }
            var picture = new uint[glass.Length];
            var kw = (psr & 0x10) != 0 || !red;
            var up = (psr & 0x08) != 0;
            var right = (psr & 0x04) != 0;
            var zeroBlack = (cdi & 0x01) != 0;
            var zeroRed = (cdi & 0x02) != 0;
            int left = 0, top = 0, rightEdge = hres - 1, bottom = vres - 1;
            if(partialMode)
            {
                left = ptl[0]; rightEdge = ptl[1]; top = ptl[2]; bottom = ptl[3];
            }
            for(var gy = 0; gy < Height; gy++)
            {
                for(var gx = 0; gx < Width; gx++)
                {
                    var i = gy * Width + gx;
                    // the image memory address that drives glass dot (gx, gy)
                    var column = right ? gx : hres - 1 - gx;
                    var row = up ? gy : vres - 1 - gy;
                    if(gx >= hres || gy >= vres || column < left || column > rightEdge || row < top || row > bottom)
                    {
                        picture[i] = Undriven;
                        continue;
                    }
                    var stride = (Width + 7) / 8;
                    bool Bit(byte[] m) => (m[row * stride + column / 8] >> (7 - column % 8) & 1) != 0;
                    if(kw)
                    {
                        picture[i] = Bit(dtm2) != zeroBlack ? Black : White;
                    }
                    else
                    {
                        var isRed = Bit(dtm2) != zeroRed;
                        var isBlack = Bit(dtm1) != zeroBlack;
                        picture[i] = isRed ? accent : (isBlack ? Black : White);
                    }
                }
            }
            Work(partialMode ? partialRefresh : fullRefresh, () =>
            {
                for(var i = 0; i < glass.Length; i++)
                {
                    if(picture[i] != Undriven)
                    {
                        glass[i] = picture[i];
                    }
                }
                Updates++;
            });
        }

        // BUSY_N low for the time the controller works, then the action, then high again
        private void Work(double seconds, Action done)
        {
            var g = ++generation;
            Busy.Unset();
            PartTime.After(machine, seconds, () =>
            {
                if(g != generation)
                {
                    return;
                }
                done?.Invoke();
                Busy.Set();
            });
        }

        private const uint White = 0xF2F1EC, Black = 0x161616, Undriven = 0xFFFFFFFF;

        private readonly IMachine machine;
        private readonly int family;
        private readonly bool red;
        private readonly uint accent;
        private readonly double fullRefresh, partialRefresh, powerOn;
        private readonly byte[] dtm1, dtm2;
        private readonly uint[] glass;
        private readonly List<byte> parameters = new List<byte>();
        private int[] ptl;
        private int command, hres, vres, address, generation;
        private byte psr, cdi;
        private bool dc, partialMode, poweredOn, deepSleep;
    }
}
