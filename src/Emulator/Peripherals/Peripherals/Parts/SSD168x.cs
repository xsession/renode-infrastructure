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
    /// Solomon Systech SSD1680 / SSD1681 / SSD1683 e-paper controller with its glass (the 1.54, 2.13, 2.66, 2.7,
    /// 2.9 and 4.2 inch black-and-white and black-white-red modules), on 4-wire SPI. GPIO input 0 is D/C (low:
    /// command), input 1 RESET (low resets the controller and wakes it from deep sleep; the picture stays). The
    /// <see cref="Busy"/> output is high while the controller works (reset, RAM fill, display update), as BUSY on
    /// these modules; firmware waits for it to fall.
    /// <list type="bullet">
    /// <item>Two RAMs of <paramref name="sources"/> x <paramref name="gates"/> pixels, one bit each, eight pixels per
    /// byte with the first one in bit 7: black/white (24, 1 = white) and red (26). Data entry mode 11 (X and Y
    /// increment or decrement, X first or Y first), RAM X window 44 (in bytes), Y window 45, X counter 4E, Y counter
    /// 4F, automatic RAM fill 46/47.</item>
    /// <item>The glass changes only on a display update: update sequence 22, then master activation 20 starts it.
    /// When the sequence includes the display step (bit 2) the glass takes the RAM after <paramref name="fullRefresh"/>
    /// seconds, or <paramref name="partialRefresh"/> with display mode 2 (bit 3); BUSY is high meanwhile. Display update
    /// control 21: per RAM normal, bypass as 0, or inverse; source output mode (second byte, bit 7: S8 to S167).
    /// Driver output control 01: gate count (MUX) and TB (reverse gate scan). A red module shows red where the red
    /// RAM has a 1; a black-and-white one keeps the red RAM as the previous picture for its partial update.</item>
    /// <item>4 grey levels: once the host loads its own waveform (0x32 with a full LUT, as the 4-grey drivers do), a
    /// black-and-white panel shows the two RAMs as one 2-bit grey value (BW, second RAM): 11 white, 10 light grey,
    /// 01 dark grey, 00 black. A software reset (0x12) goes back to the OTP waveform.</item>
    /// <item>The glass: <paramref name="width"/> x <paramref name="height"/> dots on sources from
    /// <paramref name="firstSource"/> and gates from 0. Without power the picture stays; dots of gates the controller
    /// does not scan keep what they had. Deep sleep 10 (any mode but 0): commands are ignored until RESET.</item>
    /// <item>Accepted and ignored: booster 0C, gate/source voltage 03/04, VCOM 2C, LUT 32, temperature 18/1A,
    /// border 3C, end option 3F and the others.</item>
    /// </list>
    /// </summary>
    public class SSD168x : ISPIPeripheral, IGPIOReceiver, Video.IDisplayFrameSource
    {
        public SSD168x(IMachine machine, int width = 122, int height = 250, int sources = 176, int gates = 296,
            int firstSource = 8, bool red = false, uint accent = 0xC81E1E, double fullRefresh = 2.0,
            double partialRefresh = 0.3, double resetTime = 0.002)
        {
            this.machine = machine;
            Width = width;
            Height = height;
            this.sources = sources;
            this.gates = gates;
            this.firstSource = firstSource;
            this.red = red;
            this.accent = accent;
            this.fullRefresh = fullRefresh;
            this.partialRefresh = partialRefresh;
            this.resetTime = resetTime;
            bytesPerRow = (sources + 7) / 8;
            bw = new byte[bytesPerRow * gates];
            redRam = new byte[bytesPerRow * gates];
            glass = new uint[width * height];
            for(var i = 0; i < glass.Length; i++)
            {
                glass[i] = White;                       // a new panel is white
            }
            Busy = new GPIO();
            Reset();
        }

        public GPIO Busy { get; }

        /// <summary>The level of the BUSY pin (high = busy on the SSD168x, low = busy on the UC81xx).</summary>
        public bool BusyLevel => Busy.IsSet;

        public int Width { get; }
        public int Height { get; }

        /// <summary>Display updates that changed the glass since the model was made.</summary>
        public int Updates { get; private set; }

        public bool DeepSleep => deepSleep;

        public void Reset()
        {
            generation++;
            command = -1;
            parameters.Clear();
            Registers();
            deepSleep = false;
            Busy.Unset();
        }

        private void Registers()
        {
            greyLut = false;                            // the waveform comes from OTP again
            entryMode = 0x03;
            xStart = 0;
            xEnd = bytesPerRow - 1;
            yStart = 0;
            yEnd = gates - 1;
            x = y = 0;
            mux = gates - 1;
            gateReverse = false;
            option21a = 0x00;
            option21b = 0x00;
            sequence = 0xFF;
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
                Execute();
            }
            else if(command == 0x24 || command == 0x26)
            {
                WriteRam(data);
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

        /// <summary>The glass dot as 0xRRGGBB.</summary>
        public uint Pixel(int px, int py) => px >= 0 && py >= 0 && px < Width && py < Height ? glass[py * Width + px] : White;

        private void Execute()
        {
            var p = parameters;
            var n = p.Count;
            switch(command)
            {
            case 0x01:                                  // driver output: MUX (9 bits), GD/SM/TB
                if(n == 2)
                {
                    mux = Math.Min(gates - 1, p[0] | ((p[1] & 1) << 8));
                }
                if(n == 3)
                {
                    gateReverse = (p[2] & 0x01) != 0;
                }
                break;
            case 0x10:
                if(n == 1 && (p[0] & 0x03) != 0)
                {
                    deepSleep = true;
                }
                break;
            case 0x11:
                if(n == 1)
                {
                    entryMode = p[0] & 0x07;
                }
                break;
            case 0x12:                                  // software reset: registers, not RAM
                Registers();
                Work(resetTime, null);
                break;
            case 0x20:
                Activate();
                break;
            case 0x21:
                if(n == 1)
                {
                    option21a = p[0];
                }
                if(n == 2)
                {
                    option21b = p[1];
                }
                break;
            case 0x22:
                if(n == 1)
                {
                    sequence = p[0];
                }
                break;
            case 0x44:
                if(n == 1)
                {
                    xStart = Math.Min(p[0], bytesPerRow - 1);
                }
                if(n == 2)
                {
                    xEnd = Math.Min(p[1], bytesPerRow - 1);
                }
                break;
            case 0x45:
                if(n == 2)
                {
                    yStart = Math.Min(p[0] | (p[1] << 8), gates - 1);
                }
                if(n == 4)
                {
                    yEnd = Math.Min(p[2] | (p[3] << 8), gates - 1);
                }
                break;
            case 0x4E:
                if(n == 1)
                {
                    x = Math.Min(p[0], bytesPerRow - 1);
                }
                break;
            case 0x4F:
                if(n == 1)
                {
                    y = Math.Min((int)p[0], gates - 1);
                }
                if(n == 2)
                {
                    y = Math.Min(p[0] | (p[1] << 8), gates - 1);
                }
                break;
            case 0x32:                                  // waveform LUT from the host: the 4-grey drivers send one
                if(n >= 100 && !red)
                {
                    greyLut = true;
                }
                break;
            case 0x46:
            case 0x47:                                  // auto write RAM: the whole RAM with A[7]
                if(n == 1)
                {
                    var target = command == 0x46 ? bw : redRam;
                    var value = (p[0] & 0x80) != 0 ? (byte)0xFF : (byte)0x00;
                    for(var i = 0; i < target.Length; i++)
                    {
                        target[i] = value;
                    }
                    Work(0.01, null);
                }
                break;
            }
        }

        private void WriteRam(byte data)
        {
            var target = command == 0x24 ? bw : redRam;
            if(x >= 0 && x < bytesPerRow && y >= 0 && y < gates)
            {
                target[y * bytesPerRow + x] = data;
            }
            var dx = (entryMode & 0x01) != 0 ? 1 : -1;
            var dy = (entryMode & 0x02) != 0 ? 1 : -1;
            if((entryMode & 0x04) == 0)                 // X first
            {
                if(x == xEnd)
                {
                    x = xStart;
                    y = y == yEnd ? yStart : y + dy;
                }
                else
                {
                    x += dx;
                }
            }
            else
            {
                if(y == yEnd)
                {
                    y = yStart;
                    x = x == xEnd ? xStart : x + dx;
                }
                else
                {
                    y += dy;
                }
            }
            x = Math.Max(0, Math.Min(bytesPerRow - 1, x));
            y = Math.Max(0, Math.Min(gates - 1, y));
        }

        private void Activate()
        {
            if((sequence & 0x04) == 0)
            {
                Work(0.05, null);                        // clock, analog, LUT or temperature only
                return;
            }
            var partial = (sequence & 0x08) != 0;
            var picture = Compose();                    // the RAM as it is now: the panel drives it
            Work(partial ? partialRefresh : fullRefresh, () =>
            {
                for(var i = 0; i < glass.Length; i++)
                {
                    if(picture[i] != Undriven)
                    {
                        glass[i] = picture[i];
                    }
                }
                Updates++;
                this.Log(LogLevel.Debug, "display update {0} ({1})", Updates, partial ? "partial" : "full");
            });
        }

        private uint[] Compose()
        {
            var picture = new uint[glass.Length];
            var sourceBase = (option21b & 0x80) != 0 ? 8 : 0;
            for(var gy = 0; gy < Height; gy++)
            {
                var row = gateReverse ? mux - gy : gy;
                for(var gx = 0; gx < Width; gx++)
                {
                    var i = gy * Width + gx;
                    var column = firstSource + gx - sourceBase;
                    if(gy > mux || row < 0 || row >= gates || column < 0 || column >= sources)
                    {
                        picture[i] = Undriven;
                        continue;
                    }
                    var white = Option(Bit(bw, column, row), option21a & 0x0F);
                    if(greyLut)
                    {
                        // four grey levels from the two RAMs, as the 4-grey waveform drives them:
                        // BW 1 / red 1 white, 1 / 0 light grey, 0 / 1 dark grey, 0 / 0 black
                        var second = Option(Bit(redRam, column, row), option21a >> 4);
                        picture[i] = white ? (second ? White : LightGrey) : (second ? DarkGrey : Black);
                        continue;
                    }
                    var colour = red && Option(Bit(redRam, column, row), option21a >> 4);
                    picture[i] = colour ? accent : (white ? White : Black);
                }
            }
            return picture;
        }

        private bool Bit(byte[] ram, int column, int row) => (ram[row * bytesPerRow + column / 8] >> (7 - column % 8) & 1) != 0;

        private static bool Option(bool bit, int option)
        {
            switch(option & 0x0C)
            {
            case 0x04: return false;                    // bypass RAM content as 0
            case 0x08: return !bit;                     // inverse RAM content
            default: return bit;
            }
        }

        // BUSY high for the time the controller works, then the action, then BUSY low
        private void Work(double seconds, Action done)
        {
            var g = ++generation;
            Busy.Set();
            PartTime.After(machine, seconds, () =>
            {
                if(g != generation)
                {
                    return;
                }
                done?.Invoke();
                Busy.Unset();
            });
        }

        private const uint White = 0xF2F1EC, Black = 0x161616, LightGrey = 0xA9A8A3, DarkGrey = 0x5C5C5A, Undriven = 0xFFFFFFFF;

        private readonly IMachine machine;
        private readonly int sources, gates, firstSource, bytesPerRow;
        private readonly bool red;
        private readonly uint accent;
        private readonly double fullRefresh, partialRefresh, resetTime;
        private readonly byte[] bw, redRam;
        private readonly uint[] glass;
        private readonly List<byte> parameters = new List<byte>();
        private bool greyLut;
        private int command, entryMode, xStart, xEnd, yStart, yEnd, x, y, mux, generation;
        private byte option21a, option21b, sequence;
        private bool dc, gateReverse, deepSleep;
    }
}
