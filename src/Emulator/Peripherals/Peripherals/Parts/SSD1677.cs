//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Solomon Systech SSD1677 active-matrix e-paper controller (up to 960 sources x 680 gates, black/white or
    /// black/white/red) with its glass, on 4-wire SPI. GPIO input 0 is D/C# (low: command), input 1 RES# (low resets
    /// the controller and wakes it from deep sleep; the picture stays). <see cref="Busy"/> is high while the controller
    /// works; firmware waits for it to fall. Level 1 is a black dot, 2 a red one (red panels).
    /// Facts: the SSD1677 command table and reference program of the 13.3 inch e-Paper (K) user manual (Waveshare),
    /// the other SSD16xx controllers for what that table leaves out.
    /// <list type="bullet">
    /// <item>RAM: black/white 24h (1 = white) and red 26h (1 = red; on a black/white panel the previous picture),
    /// eight pixels a byte, the first in bit 7. X and Y are pixel addresses of 10 bits: window 44h (XS, XE) and 45h
    /// (YS, YE), two bytes each, low byte first (POR XE 3BFh, YE 2A7h); counters 4Eh (X) and 4Fh (Y). Data entry 11h:
    /// ID[1:0] X / Y increment (1) or decrement (0), AM (bit 2) Y first. A byte moves X by 8.</item>
    /// <item>The glass changes only on a display update: 22h sequence, then 20h master activation. With the display
    /// step (bit 2, as in C7h / F7h) the glass takes the RAM after <paramref name="fullRefresh"/> seconds,
    /// <paramref name="partialRefresh"/> with display mode 2 (bit 3, as in FFh); a sequence without it (B1h: load
    /// LUT) takes 0.05 s; BUSY is high meanwhile. 21h: per RAM normal (0), bypass as 0 (4h), inverse (8h), red in
    /// A[7:4], black/white in A[3:0].</item>
    /// <item>12h software reset (BUSY high <paramref name="resetTime"/> s, registers to POR, RAM kept), 10h deep sleep
    /// (A != 0: BUSY stays high, commands ignored until RES#), 01h driver output control (MUX = A[9:0] + 1, B[0]
    /// TB reverses the gate scan), 32h LUT (counted), and accepted: 03h, 04h, 18h, 1Ah, 2Ch, 3Ch, 0Ch, 3Fh and the
    /// others (their parameters are the bytes with D/C# high until the next command).</item>
    /// <item>The glass: <paramref name="width"/> x <paramref name="height"/> dots on sources and gates from 0.</item>
    /// </list>
    /// </summary>
    public class SSD1677 : DotMatrixPanel, ISPIPeripheral, IGPIOReceiver
    {
        public SSD1677(IMachine machine, int width = 800, int height = 480, bool red = false, double fullRefresh = 3.5,
            double partialRefresh = 0.6, double resetTime = 0.002) : base(width, height)
        {
            this.machine = machine;
            this.red = red;
            this.fullRefresh = fullRefresh;
            this.partialRefresh = partialRefresh;
            this.resetTime = resetTime;
            Busy = new GPIO();
            glass = new byte[width * height];
            Blank();
            Reset();
        }

        public GPIO Busy { get; }
        public bool BusyLevel => Busy.IsSet;
        public override int MaxLevel => 2;

        public bool DeepSleep { get; private set; }
        public int Updates { get; private set; }
        public int PartialUpdates { get; private set; }
        public int LutLoads { get; private set; }
        public int LutWrites { get; private set; }
        public int Sequence => sequence;
        public int EntryMode => entryMode;
        public int Mux => mux;
        public int X => x;
        public int Y => y;
        public int Commands { get; private set; }
        public long DataWrites { get; private set; }
        /// <summary>Seconds BUSY was high for the last display update.</summary>
        public double LastUpdateSeconds { get; private set; }

        public override void Reset()
        {
            generation++;
            Busy.Unset();
            DeepSleep = false;
            Registers();
            command = -1;
            parameters.Clear();
        }

        /// <summary>Glass and RAM back to white (power off for long enough); not on RES#.</summary>
        public void Blank()
        {
            Array.Clear(glass, 0, glass.Length);
            for(var i = 0; i < bw.Length; i++)
            {
                bw[i] = 0xFF;
                redRam[i] = 0;
            }
        }

        private void Registers()
        {
            entryMode = 3;
            xs = 0;
            xe = 0x3BF;
            ys = 0;
            ye = 0x2A7;
            x = 0;
            y = 0;
            mux = 680;
            gateReverse = false;
            sequence = 0xFF;
            option21 = 0;
            ram = null;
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

        public byte Transmit(byte b)
        {
            if(DeepSleep)
            {
                return 0;
            }
            if(!dc)
            {
                Commands++;
                command = b;
                parameters.Clear();
                ram = null;
                Command(b);
                return 0;
            }
            if(ram != null)
            {
                WriteRam(b);
                return 0;
            }
            if(command < 0)
            {
                return 0;
            }
            parameters.Add(b);
            Parameter(command, parameters);
            return 0;
        }

        public void FinishTransmission()
        {
        }

        private void Command(byte c)
        {
            switch(c)
            {
            case 0x12:
                Registers();
                Work(resetTime, null);
                break;
            case 0x20: Activate(); break;
            case 0x24: ram = bw; break;
            case 0x26: ram = redRam; break;
            }
        }

        private void Parameter(int c, List<byte> p)
        {
            var n = p.Count;
            switch(c)
            {
            case 0x01:
                if(n == 2)
                {
                    mux = (p[0] | ((p[1] & 3) << 8)) + 1;
                }
                if(n == 3)
                {
                    gateReverse = (p[2] & 1) != 0;
                }
                break;
            case 0x10:
                if(n == 1 && (p[0] & 3) != 0)
                {
                    DeepSleep = true;
                    generation++;
                    Busy.Set();
                }
                break;
            case 0x11: if(n == 1) { entryMode = p[0] & 7; } break;
            case 0x21: if(n == 1) { option21 = p[0]; } break;
            case 0x22: if(n == 1) { sequence = p[0]; } break;
            case 0x32: if(n == 1) { LutWrites++; } break;
            case 0x44:
                if(n == 2) { xs = Word(p, 0); }
                if(n == 4) { xe = Word(p, 2); }
                break;
            case 0x45:
                if(n == 2) { ys = Word(p, 0); }
                if(n == 4) { ye = Word(p, 2); }
                break;
            case 0x4E: if(n == 2) { x = Word(p, 0); } break;
            case 0x4F: if(n == 2) { y = Word(p, 0); } break;
            }
        }

        private static int Word(List<byte> p, int i) => (p[i] | (p[i + 1] << 8)) & 0x3FF;

        private void WriteRam(byte b)
        {
            DataWrites++;
            if(x >= 0 && y >= 0 && y < Gates)
            {
                for(var i = 0; i < 8; i++)
                {
                    var px = x + i;
                    if(px < Sources)
                    {
                        var idx = y * Sources + px;
                        var bit = (b >> (7 - i)) & 1;
                        var mask = (byte)(0x80 >> (idx % 8));
                        ram[idx / 8] = (byte)(bit != 0 ? ram[idx / 8] | mask : ram[idx / 8] & ~mask);
                    }
                }
            }
            var dx = (entryMode & 1) != 0 ? 8 : -8;
            var dy = (entryMode & 2) != 0 ? 1 : -1;
            var xEnd = (entryMode & 1) != 0 ? x + 8 > xe : x - 8 < xs;
            var xStart = (entryMode & 1) != 0 ? xs : xe - 7;
            var yAtEnd = (entryMode & 2) != 0 ? y >= ye : y <= ys;
            var yStart = (entryMode & 2) != 0 ? ys : ye;
            if((entryMode & 4) == 0)
            {
                if(xEnd)
                {
                    x = xStart;
                    y = yAtEnd ? yStart : y + dy;
                }
                else
                {
                    x += dx;
                }
            }
            else if(yAtEnd)
            {
                y = yStart;
                x = xEnd ? xStart : x + dx;
            }
            else
            {
                y += dy;
            }
        }

        private void Activate()
        {
            if((sequence & 0x04) == 0)
            {
                LutLoads++;
                Work(0.05, null);
                return;
            }
            var partial = (sequence & 0x08) != 0;
            var picture = Compose();
            var seconds = partial ? partialRefresh : fullRefresh;
            Work(seconds, () =>
            {
                for(var i = 0; i < glass.Length; i++)
                {
                    if(picture[i] != Undriven)
                    {
                        glass[i] = picture[i];
                    }
                }
                Updates++;
                if(partial)
                {
                    PartialUpdates++;
                }
                LastUpdateSeconds = seconds;
            });
        }

        private byte[] Compose()
        {
            var picture = new byte[glass.Length];
            for(var gy = 0; gy < Height; gy++)
            {
                var row = gateReverse ? mux - 1 - gy : gy;
                for(var gx = 0; gx < Width; gx++)
                {
                    var i = gy * Width + gx;
                    if(gy >= mux || row < 0 || row >= Gates || gx >= Sources)
                    {
                        picture[i] = Undriven;
                        continue;
                    }
                    var white = Option(Bit(bw, gx, row), option21 & 0x0F);
                    var r = red && Option(Bit(redRam, gx, row), option21 >> 4);
                    picture[i] = r ? (byte)2 : (white ? (byte)0 : (byte)1);
                }
            }
            return picture;
        }

        private static bool Bit(byte[] r, int px, int py)
        {
            var idx = py * Sources + px;
            return ((r[idx / 8] >> (7 - idx % 8)) & 1) != 0;
        }

        private static bool Option(bool bit, int option)
        {
            switch(option & 0x0C)
            {
            case 0x04: return false;
            case 0x08: return !bit;
            default: return bit;
            }
        }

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

        protected override int Level(int gx, int gy) => glass[gy * Width + gx];

        private const int Sources = 960, Gates = 680;
        private const byte Undriven = 0xFF;

        private readonly IMachine machine;
        private readonly bool red;
        private readonly double fullRefresh, partialRefresh, resetTime;
        private readonly byte[] glass;
        private readonly byte[] bw = new byte[Sources * Gates / 8];
        private readonly byte[] redRam = new byte[Sources * Gates / 8];
        private readonly List<byte> parameters = new List<byte>();
        private byte[] ram;
        private int command, entryMode, xs, xe, ys, ye, x, y, mux, sequence, option21, generation;
        private bool dc, gateReverse;
    }
}
