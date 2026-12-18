//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// A 128 x 64 LCD module with two Samsung KS0108B column drivers (left and right 64 columns), driven over its
    /// 8-bit parallel bus on GPIO pins. Inputs: 0 D/I (RS, high data), 1 E, 2 R/W (high read), 3 CS1 (left half),
    /// 5 CS2 (right half), 4 RST (low: reset), 8-15 DB0-DB7. Level 1 is a dark dot.
    /// Facts: KS0108B data sheet (Samsung).
    /// <list type="bullet">
    /// <item>A write (R/W low) is taken at the falling edge of E by every half whose CS is active. The chip pins are
    /// CS1B / CS2B low active and CS3 high active; modules route them differently, so <paramref name="csActiveHigh"/>
    /// says the level that selects a half on the module's CS1 / CS2 pins (high on the modules U8g2's KS0108
    /// constructor is written for, which sets the CS of the half it talks to high).</item>
    /// <item>Each half: RAM 8 pages x 64 columns (a byte is 8 rows of a column, DB0 on top), Y address 40h-7Fh (the
    /// column, it moves on after each data write, round to 0 past 63), page B8h-BFh, display start line C0h-FFh, display
    /// on / off 3Fh / 3Eh. RST low: display off, start line 0 (RAM kept). Reads (status, data) are not driven back.</item>
    /// <item>Glass row y shows RAM line (y + start line) mod 64 of its half; glass column x is column x mod 64 of the
    /// left half (x &lt; 64) or the right one (ADC high: Y0 on S1).</item>
    /// </list>
    /// </summary>
    public class KS0108 : DotMatrixPanel, IGPIOReceiver
    {
        public KS0108(IMachine machine, bool csActiveHigh = true, int halves = 2) : base(64 * Math.Max(1, Math.Min(3, halves)), 64)
        {
            this.csActiveHigh = csActiveHigh;
            chips = new Half[Math.Max(1, Math.Min(3, halves))];
            for(var i = 0; i < chips.Length; i++)
            {
                chips[i] = new Half();
            }
            Reset();
        }

        public bool LeftOn => chips[0].On;
        public bool RightOn => chips.Length > 1 && chips[1].On;
        public int LeftStartLine => chips[0].Start;
        public int RightStartLine => chips.Length > 1 ? chips[1].Start : 0;
        public int Commands { get; private set; }
        public long DataWrites { get; private set; }

        public override void Reset()
        {
            foreach(var c in chips)
            {
                Array.Clear(c.Ram, 0, c.Ram.Length);
                c.On = false;
                c.Start = 0;
                c.Page = 0;
                c.Y = 0;
            }
            Commands = 0;
            DataWrites = 0;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number >= 8 && number < 16)
            {
                var bit = 1 << (number - 8);
                data = value ? data | bit : data & ~bit;
                return;
            }
            switch(number)
            {
            case 0: di = value; break;
            case 2: rw = value; break;
            case 3: cs[0] = value; break;
            case 5: cs[1] = value; break;
            case 6: cs[2] = value; break;
            case 4:
                if(!value)
                {
                    foreach(var c in chips)
                    {
                        c.On = false;
                        c.Start = 0;
                    }
                }
                break;
            case 1:
                if(e && !value && !rw)
                {
                    Write((byte)data);
                }
                e = value;
                break;
            }
        }

        private void Write(byte b)
        {
            var any = false;
            for(var i = 0; i < chips.Length; i++)
            {
                if(cs[i] != csActiveHigh)
                {
                    continue;
                }
                any = true;
                var c = chips[i];
                if(di)
                {
                    c.Ram[c.Page * 64 + c.Y] = b;
                    c.Y = (c.Y + 1) & 63;
                }
                else if((b & 0xFE) == 0x3E)
                {
                    c.On = (b & 1) != 0;
                }
                else if((b & 0xC0) == 0x40)
                {
                    c.Y = b & 63;
                }
                else if((b & 0xF8) == 0xB8)
                {
                    c.Page = b & 7;
                }
                else if((b & 0xC0) == 0xC0)
                {
                    c.Start = b & 63;
                }
            }
            if(any)
            {
                if(di)
                {
                    DataWrites++;
                }
                else
                {
                    Commands++;
                }
            }
        }

        protected override int Level(int x, int y)
        {
            var c = chips[x / 64];
            if(!c.On)
            {
                return 0;
            }
            var line = (y + c.Start) & 63;
            return (c.Ram[(line / 8) * 64 + x % 64] >> (line % 8)) & 1;
        }

        private class Half
        {
            public readonly byte[] Ram = new byte[512];
            public bool On;
            public int Start, Page, Y;
        }

        private readonly bool csActiveHigh;
        private readonly Half[] chips;
        private readonly bool[] cs = new bool[3];
        private int data;
        private bool di, rw, e;
    }
}
