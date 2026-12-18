//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Linq;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// HUB75 RGB LED matrix panel (P2.5-P10 indoor/outdoor panels, 32 x 16, 32 x 32, 64 x 32, 64 x 64 ...): column driver
    /// chips that are shift registers with an output latch, and a row decoder. The pins (HUB75 connector), as GPIO inputs:
    /// 0 R1, 1 G1, 2 B1 (upper half), 3 R2, 4 G2, 5 B2 (lower half), 6 A, 7 B, 8 C, 9 D, 10 E (row address), 11 CLK,
    /// 12 LAT (STB), 13 OE (active low).
    /// <list type="bullet">
    /// <item>At each rising edge of CLK the six colour lines shift one column in. After <c>width</c> clocks the column
    /// clocked first is at x = 0 (the drivers clock x = 0 first: Adafruit RGBmatrixPanel's buffer order, hzeller's
    /// rpi-rgb-led-matrix DumpToMatrix "col = 0" upward).</item>
    /// <item><c>driver: "ICN2037"</c> (or any plain shift-register driver: MBI5024, ICN2038, ...): the latch follows the
    /// shift registers while LAT is high and holds at LAT's falling edge.</item>
    /// <item><c>driver: "FM6126A"</c>: LAT high during the last 11 clocks of a row writes configuration register 1, during
    /// the last 12 clocks register 2, each 16 bits per driver chip, the bit clocked first is bit 15 (hzeller's InitFM6126:
    /// "0111111111111111 full bright" for register 1, "0000000001000000 panel on" for register 2; the ESP32-HUB75-MatrixPanel
    /// DMA library sends the same). A short LAT pulse (at most 3 clocks while high) latches the data at its falling edge.
    /// Until register 2 has bit 6 ("panel on") the outputs stay dark - the panels that "show nothing" without the init.</item>
    /// <item>The rows <c>address</c> and <c>address + height / 2</c> light while OE is low, with the latched columns. The model
    /// integrates that time per LED in windows of <c>window</c> seconds: <see cref="Duty"/> is the lit fraction of the time
    /// scaled by the number of scanned rows (1.0 = lit for the whole of its row's turn in every scan), so the brightness
    /// a driver makes by OE pulse width or binary code modulation shows up as Duty / <see cref="Level"/>.</item>
    /// </list>
    /// The address lines used are those needed for height / 2 rows (A-C for 16 rows, A-D for 32, A-E for 64); 1/4- and
    /// 1/8-scan outdoor panels with other row orders are not modelled. Not from any data sheet (none was found for the
    /// ICN2037 or FM6126A): the window length (20 ms default), what register 1 does (kept, not applied), the FM6126A's state
    /// before its init (dark), and that the colour lines of all six channels shift together on one clock.
    /// <see cref="Color"/> gives an LED as RRGGBB, each channel FF when its duty is above 2 %, <see cref="Level"/> as
    /// RRGGBB of duty x 255; the picture (<see cref="RenderFrame"/>) is Level.
    /// </summary>
    public class Hub75Panel : IGPIOReceiver, Video.IDisplayFrameSource
    {
        public Hub75Panel(IMachine machine, int width = 32, int height = 16, string driver = "ICN2037", double window = 0.02)
        {
            this.machine = machine;
            Width = Math.Max(1, width);
            Height = Math.Max(2, height & ~1);
            Driver = driver.ToUpperInvariant() == "FM6126A" ? "FM6126A" : "ICN2037";
            this.window = window > 0 ? window : 0.02;
            Rows = Height / 2;
            shift = new bool[6, Width];
            latch = new bool[6, Width];
            on = new double[3, Width * Height];
            last = new double[3, Width * Height];
            Reset();
        }

        public int Width { get; }
        public int Height { get; }
        public string Driver { get; }
        /// <summary>Rows scanned (height / 2).</summary>
        public int Rows { get; }
        public int Address { get; private set; }
        /// <summary>Data latches (LAT falling edges that took data).</summary>
        public int Latches { get; private set; }
        public int Clocks { get; private set; }
        /// <summary>FM6126A configuration registers of the first driver chip (hex, 16 bits).</summary>
        public string Reg1 => reg1.ToString("X4");
        public string Reg2 => reg2.ToString("X4");
        public bool OutputsEnabled => !oe && PanelOn;
        public bool PanelOn => Driver != "FM6126A" || (reg2 & 0x0040) != 0;
        /// <summary>Completed measuring windows.</summary>
        public int Windows { get; private set; }

        public void Reset()
        {
            Array.Clear(shift, 0, shift.Length);
            Array.Clear(latch, 0, latch.Length);
            Array.Clear(on, 0, on.Length);
            Array.Clear(last, 0, last.Length);
            Array.Clear(lines, 0, lines.Length);
            oe = true;
            lat = clk = false;
            Address = 0;
            Latches = 0;
            Clocks = 0;
            clocksWhileLat = 0;
            reg1 = reg2 = 0;
            Windows = 0;
            started = false;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number > 13)
            {
                return;
            }
            var now = PartTime.Now(machine);
            Advance(now);
            switch(number)
            {
            case 11:
                if(value && !clk)
                {
                    Clock();
                }
                clk = value;
                break;
            case 12:
                if(value && !lat)
                {
                    clocksWhileLat = 0;
                    if(Driver != "FM6126A")
                    {
                        CopyLatch();
                    }
                }
                else if(!value && lat)
                {
                    LatFalling();
                }
                lat = value;
                break;
            case 13:
                oe = value;
                break;
            default:
                lines[number] = value;
                if(number >= 6)
                {
                    var a = 0;
                    for(var i = 0; i < 5; i++)
                    {
                        if(lines[6 + i])
                        {
                            a |= 1 << i;
                        }
                    }
                    Address = a & (Rows - 1);
                }
                break;
            }
        }

        /// <summary>Lit fraction of channel c (0 R, 1 G, 2 B) of LED (x, y) in the last window, x rows scanned.</summary>
        public double Duty(int x, int y, int c = -1)
        {
            if(x < 0 || x >= Width || y < 0 || y >= Height)
            {
                return -1;
            }
            Advance(PartTime.Now(machine));
            if(c >= 0 && c < 3)
            {
                return last[c, y * Width + x] * Rows;
            }
            return Enumerable.Range(0, 3).Max(k => last[k, y * Width + x]) * Rows;
        }

        public string Level(int x, int y)
        {
            if(x < 0 || x >= Width || y < 0 || y >= Height)
            {
                return "";
            }
            Advance(PartTime.Now(machine));
            return string.Concat(Enumerable.Range(0, 3).Select(k => Byte(last[k, y * Width + x] * Rows).ToString("X2")));
        }

        public string Color(int x, int y)
        {
            if(x < 0 || x >= Width || y < 0 || y >= Height)
            {
                return "";
            }
            Advance(PartTime.Now(machine));
            return string.Concat(Enumerable.Range(0, 3).Select(k => last[k, y * Width + x] * Rows > 0.02 ? "FF" : "00"));
        }

        /// <summary>LEDs with any channel lit (duty above 2 %) in the last window.</summary>
        public int LitCount
        {
            get
            {
                Advance(PartTime.Now(machine));
                var n = 0;
                for(var i = 0; i < Width * Height; i++)
                {
                    if(last[0, i] * Rows > 0.02 || last[1, i] * Rows > 0.02 || last[2, i] * Rows > 0.02)
                    {
                        n++;
                    }
                }
                return n;
            }
        }

        public int FrameWidth => Width;
        public int FrameHeight => Height;
        public bool FrameIsGrey => false;

        public byte[] RenderFrame()
        {
            Advance(PartTime.Now(machine));
            var frame = new byte[Width * Height * 3];
            for(var i = 0; i < Width * Height; i++)
            {
                for(var k = 0; k < 3; k++)
                {
                    frame[i * 3 + k] = Byte(last[k, i] * Rows);
                }
            }
            return frame;
        }

        private static byte Byte(double duty) => (byte)Math.Max(0, Math.Min(255, Math.Round(duty * 255)));

        private void Clock()
        {
            Clocks++;
            for(var ch = 0; ch < 6; ch++)
            {
                for(var x = 0; x < Width - 1; x++)
                {
                    shift[ch, x] = shift[ch, x + 1];
                }
                shift[ch, Width - 1] = lines[ch];
            }
            if(lat)
            {
                clocksWhileLat++;
                if(Driver != "FM6126A")
                {
                    CopyLatch();
                }
            }
        }

        private void LatFalling()
        {
            if(Driver != "FM6126A")
            {
                CopyLatch();
                Latches++;
                return;
            }
            if(clocksWhileLat == 11)
            {
                reg1 = Register();
            }
            else if(clocksWhileLat == 12)
            {
                reg2 = Register();
            }
            else if(clocksWhileLat <= 3)
            {
                CopyLatch();
                Latches++;
            }
        }

        // the 16 bits of the first driver chip (columns 0-15 of R1), the bit clocked first is bit 15
        private int Register()
        {
            var v = 0;
            for(var i = 0; i < 16 && i < Width; i++)
            {
                if(shift[0, i])
                {
                    v |= 1 << (15 - i);
                }
            }
            return v;
        }

        private void CopyLatch()
        {
            Array.Copy(shift, latch, shift.Length);
        }

        private void Advance(double now)
        {
            if(!started)
            {
                started = true;
                windowStart = lastTime = now;
                return;
            }
            if(now - windowStart > 3 * window)
            {
                // a long stretch without edges: the state was constant, so the last whole window sees just that
                var end = now - (now - windowStart) % window;
                Array.Clear(on, 0, on.Length);
                Accumulate(end - window, end);
                CloseWindow();
                windowStart = end;
                lastTime = end;
            }
            while(now >= windowStart + window)
            {
                var boundary = windowStart + window;
                Accumulate(lastTime, boundary);
                CloseWindow();
                windowStart = boundary;
                lastTime = boundary;
            }
            Accumulate(lastTime, now);
            lastTime = now;
        }

        private void Accumulate(double t0, double t1)
        {
            var dt = t1 - t0;
            if(dt <= 0 || !OutputsEnabled)
            {
                return;
            }
            var upper = Address * Width;
            var lower = (Address + Rows) * Width;
            for(var x = 0; x < Width; x++)
            {
                for(var k = 0; k < 3; k++)
                {
                    if(latch[k, x])
                    {
                        on[k, upper + x] += dt;
                    }
                    if(latch[3 + k, x])
                    {
                        on[k, lower + x] += dt;
                    }
                }
            }
        }

        private void CloseWindow()
        {
            for(var k = 0; k < 3; k++)
            {
                for(var i = 0; i < Width * Height; i++)
                {
                    last[k, i] = on[k, i] / window;
                }
            }
            Array.Clear(on, 0, on.Length);
            Windows++;
        }

        private readonly IMachine machine;
        private readonly double window;
        private readonly bool[,] shift, latch;
        private readonly double[,] on, last;
        private readonly bool[] lines = new bool[11];
        private bool oe, lat, clk, started;
        private int clocksWhileLat, reg1, reg2;
        private double windowStart, lastTime;
    }
}
