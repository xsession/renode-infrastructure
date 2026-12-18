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
    /// Solomon Systech SSD1362, 256 x 64 dot matrix OLED controller with 16 grey levels. Host side, rows and lock:
    /// <see cref="SolomonGreyOled"/>; parameters come with D/C# low (SSD1362 Rev 1.0, Table 8-1), data goes to RAM
    /// at the address pointers without a write command.
    /// <list type="bullet">
    /// <item>GDDRAM 128 byte columns x 64 rows, two pixels a byte (D[3:0] on the even logical SEG). Column 15h
    /// (0-127) and row 75h (0-63) windows.</item>
    /// <item>Re-map A0h: A[0] column address remap, A[1] nibble remap, A[2] vertical increment, A[4] COM remap,
    /// A[6] SEG split odd/even (reset 1), A[7] SEG left/right swap. Start line A1h, offset A2h, MUX A8h (4-64),
    /// modes A4h normal / A5h all on / A6h all off / A7h inverse, AEh/AFh, contrast 81h, scroll area A3h (kept),
    /// grey table B8h (15 bytes) / B9h, fade 23h, and the set-up commands (AB, AD, B1, B3, B5, B6, BC, BD, BE)
    /// with their parameters.</item>
    /// <item>SEG pads: the data sheet's pad figures were not legible enough to be sure of the split and swap
    /// orders. Modelled: logical SEG L = 2 x column + nibble (after the column / nibble remaps); split puts even L
    /// on pads 0-127 and odd L on pads 128-255; swap exchanges the two halves. The glass is wired under U8g2's
    /// configuration (A0h C3h, MUX 64, offset 0, start 0) so that glass pixel x shows column x / 2, high nibble for
    /// even x - that picture is exact; other A0h settings follow the assumed pad order.</item>
    /// </list>
    /// </summary>
    public class SSD1362 : SolomonGreyOled
    {
        public SSD1362(IMachine machine, int width = 256, int height = 64, int bondRemap = 0xC3, int bondMux = 64,
            int bondOffset = 0, int bondStartLine = 0) : base(width, height, 128, 64, 1, false)
        {
            BondRows(() =>
            {
                remap = (byte)bondRemap;
                ApplyRemap();
                mux = bondMux;
                displayOffset = bondOffset;
                startLine = bondStartLine;
            }, bondStartLine, x => (x / 2, (x & 1) == 0 ? 1 : 0));
        }

        public byte Remap => remap;
        public int Contrast { get; private set; }
        public int Fade { get; private set; }

        protected override int Coms => 64;

        protected override void ResetRegisters()
        {
            remap = 0x40;
            Contrast = 0x7F;
            Fade = 0;
            base.ResetRegisters();
            mux = 64;
            ApplyRemap();
        }

        protected override int ParameterCount(byte c)
        {
            switch(c)
            {
            case 0x15: case 0x75: case 0xA3: return 2;
            case 0x81: case 0xA0: case 0xA1: case 0xA2: case 0xA8: case 0xAB: case 0xAD: case 0xB1: case 0xB3:
            case 0xB5: case 0xB6: case 0xBC: case 0xBD: case 0xBE: case 0xFD: case 0x23: return 1;
            case 0xB8: return 15;
            default: return 0;
            }
        }

        protected override void Execute(byte c, List<byte> p)
        {
            switch(c)
            {
            case 0x15: SetColumnWindow(p[0] & 0x7F, p[1] & 0x7F); break;
            case 0x75: SetRowWindow(p[0] & 0x3F, p[1] & 0x3F); break;
            case 0x81: Contrast = p[0]; break;
            case 0xA0:
                remap = p[0];
                ApplyRemap();
                break;
            case 0xA1: startLine = p[0] & 0x3F; break;
            case 0xA2: displayOffset = p[0] & 0x3F; break;
            case 0xA4: DisplayMode = 0; break;
            case 0xA5: DisplayMode = 1; break;
            case 0xA6: DisplayMode = 2; break;
            case 0xA7: DisplayMode = 3; break;
            case 0xA8: mux = Math.Max(4, (p[0] & 0x3F) + 1); break;
            case 0xAE: DisplayOn = false; break;
            case 0xAF: DisplayOn = true; break;
            case 0x23: Fade = p[0]; break;
            }
        }

        private void ApplyRemap()
        {
            verticalIncrement = (remap & 0x04) != 0;
            comReverse = (remap & 0x10) != 0;
            comSplit = false;
            ColumnsChanged();
        }

        protected override int SegOf(int c, int n)
        {
            var col = (remap & 0x01) != 0 ? 127 - c : c;
            var nib = (remap & 0x02) != 0 ? 1 - n : n;
            var l = 2 * col + nib;
            var pad = (remap & 0x40) != 0 ? ((l & 1) == 0 ? l / 2 : 128 + l / 2) : l;
            return (remap & 0x80) != 0 ? (pad + 128) % 256 : pad;
        }

        private byte remap;
    }
}
