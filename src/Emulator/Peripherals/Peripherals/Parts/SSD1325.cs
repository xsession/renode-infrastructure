//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Solomon Systech SSD1325, 128 x 80 dot matrix OLED controller with 16 grey levels (the 128 x 64 grey OLED
    /// modules). Host side, rows: <see cref="SolomonGreyOled"/>; parameters come with D/C# low (SSD1325 Rev 2.3,
    /// Table 18), data goes to RAM at the address pointers without a write command.
    /// <list type="bullet">
    /// <item>GDDRAM 64 byte columns x 80 rows, two pixels a byte: column c drives SEG 2c with D[3:0] and SEG 2c+1
    /// with D[7:4]. Column 15h (0-63) and row 75h (0-79) windows.</item>
    /// <item>Re-map A0h: A[0] column address remap (column 63 on SEG 0/1), A[1] nibble remap (D[7:4] on the even
    /// SEG), A[2] vertical increment, A[4] COM remap (scan from COM[N-1]), A[6] COM split odd/even. Start line A1h,
    /// offset A2h, MUX A8h (16-80), modes A4h normal / A5h all on / A6h all off / A7h inverse, AEh/AFh, contrast 81h,
    /// current range 84h-86h, grey table B8h (8 bytes), and the set-up commands (AD, B0-B4, BC, BE, BF) with their
    /// parameters; E3h NOP.</item>
    /// <item>Graphic acceleration: 23h options (A[0] fill rectangle), 24h draw rectangle (column start, row start,
    /// column end, row end, byte pattern: outline, and inside too when the fill is on), 25h copy (column start, row
    /// start, column end, row end, new column, new row), 26h horizontal scroll set-up and 2Eh/2Fh (kept, not
    /// animated).</item>
    /// <item>The glass: <paramref name="width"/> x <paramref name="height"/>, wired so that under the configuration
    /// of U8g2's NHD 128x64 driver (A0h 52h, MUX 64, offset 4Ch, start 0) glass pixel x shows column x / 2, the
    /// high nibble for even x, and glass row y RAM row y.</item>
    /// </list>
    /// </summary>
    public class SSD1325 : SolomonGreyOled
    {
        public SSD1325(IMachine machine, int width = 128, int height = 64, int bondRemap = 0x52, int bondMux = 64,
            int bondOffset = 0x4C) : base(width, height, 64, 80, 1, false)
        {
            BondRows(() =>
            {
                remap = (byte)bondRemap;
                ApplyRemap();
                mux = bondMux;
                displayOffset = bondOffset;
            }, 0, x => (x / 2, (x & 1) == 0 ? 1 : 0));
        }

        public byte Remap => remap;
        public int Contrast { get; private set; }
        public bool FillRectangle { get; private set; }
        public int Rectangles { get; private set; }
        public int Copies { get; private set; }
        public bool Scrolling { get; private set; }

        protected override int Coms => 80;

        protected override void ResetRegisters()
        {
            remap = 0;
            Contrast = 0x40;
            FillRectangle = false;
            Rectangles = 0;
            Copies = 0;
            Scrolling = false;
            base.ResetRegisters();
            mux = 80;
            ApplyRemap();
        }

        protected override int ParameterCount(byte c)
        {
            switch(c)
            {
            case 0x15: case 0x75: return 2;
            case 0x81: case 0xA0: case 0xA1: case 0xA2: case 0xA8: case 0xAD: case 0xB0: case 0xB1: case 0xB2:
            case 0xB3: case 0xB4: case 0xBC: case 0xBE: case 0xBF: case 0x23: return 1;
            case 0xB8: return 8;
            case 0x24: return 5;
            case 0x25: return 6;
            case 0x26: return 3;
            default: return 0;
            }
        }

        protected override void Execute(byte c, List<byte> p)
        {
            switch(c)
            {
            case 0x15: SetColumnWindow(p[0] & 0x3F, p[1] & 0x3F); break;
            case 0x75: SetRowWindow(p[0] & 0x7F, p[1] & 0x7F); break;
            case 0x81: Contrast = p[0] & 0x7F; break;
            case 0xA0:
                remap = p[0];
                ApplyRemap();
                break;
            case 0xA1: startLine = (p[0] & 0x7F) % RamRows; break;
            case 0xA2: displayOffset = (p[0] & 0x7F) % Coms; break;
            case 0xA4: DisplayMode = 0; break;
            case 0xA5: DisplayMode = 1; break;
            case 0xA6: DisplayMode = 2; break;
            case 0xA7: DisplayMode = 3; break;
            case 0xA8: mux = Math.Max(16, Math.Min(80, (p[0] & 0x7F) + 1)); break;
            case 0xAE: DisplayOn = false; break;
            case 0xAF: DisplayOn = true; break;
            case 0x23: FillRectangle = (p[0] & 0x01) != 0; break;
            case 0x24:
                Rectangles++;
                DrawRectangle(p[0] & 0x3F, p[1] & 0x7F, p[2] & 0x3F, p[3] & 0x7F, p[4]);
                break;
            case 0x25:
                Copies++;
                Copy(p[0] & 0x3F, p[1] & 0x7F, p[2] & 0x3F, p[3] & 0x7F, p[4] & 0x3F, p[5] & 0x7F);
                break;
            case 0x2E: Scrolling = false; break;
            case 0x2F: Scrolling = true; break;
            }
        }

        private void DrawRectangle(int c0, int r0, int c1, int r1, byte pattern)
        {
            for(var r = r0; r <= r1; r++)
            {
                for(var col = c0; col <= c1; col++)
                {
                    var edge = r == r0 || r == r1 || col == c0 || col == c1;
                    if(edge || FillRectangle)
                    {
                        SetRamByte(r, col, pattern);
                    }
                }
            }
        }

        private void Copy(int c0, int r0, int c1, int r1, int nc, int nr)
        {
            var w = c1 - c0 + 1;
            var h = r1 - r0 + 1;
            if(w <= 0 || h <= 0)
            {
                return;
            }
            var buf = new byte[w, h];
            for(var r = 0; r < h; r++)
            {
                for(var col = 0; col < w; col++)
                {
                    buf[col, r] = RamByte(r0 + r, c0 + col);
                }
            }
            for(var r = 0; r < h; r++)
            {
                for(var col = 0; col < w; col++)
                {
                    SetRamByte(nr + r, nc + col, buf[col, r]);
                }
            }
        }

        private void ApplyRemap()
        {
            verticalIncrement = (remap & 0x04) != 0;
            comReverse = (remap & 0x10) != 0;
            comSplit = (remap & 0x40) != 0;
            ColumnsChanged();
        }

        protected override int SegOf(int c, int n)
        {
            var col = (remap & 0x01) != 0 ? 63 - c : c;
            var nib = (remap & 0x02) != 0 ? 1 - n : n;
            // column remap moves whole byte columns, nibble remap swaps the pair (both: column 63 D[7:4] on SEG0)
            return 2 * col + nib;
        }

        private byte remap;
    }
}
