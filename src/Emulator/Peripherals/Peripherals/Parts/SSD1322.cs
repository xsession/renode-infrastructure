//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System.Collections.Generic;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Solomon Systech SSD1322, 480 x 128 dot matrix OLED controller with 16 grey levels, as on the 256 x 64
    /// (2.8 / 3.12 inch) grey OLED modules. Host side, rows and lock: <see cref="SolomonGreyOled"/>; parameters
    /// come with D/C# high (SSD1322 Rev 1.2 command table 9-1).
    /// <list type="bullet">
    /// <item>GDDRAM 120 column addresses x 128 rows; one column address is 4 pixels (two bytes, 4 bits a pixel).
    /// Column 15h (0-119) and row 75h (0-127) windows; data goes to RAM only after Write RAM 5Ch, until the next
    /// command (10.1.3).</item>
    /// <item>Set Re-map A0h + A + B (10.1.6, Figure 10-5): A[0] vertical increment, A[1] column remap, A[2] nibble
    /// remap, A[4] COM scan from COM[N-1] to COM0, A[5] COM split odd/even, B[4] dual COM line mode. Figure 10-5:
    /// column c holds D(2c+1)[3:0], D(2c+1)[7:4], D(2c)[3:0], D(2c)[7:4] (D(2c) is the first byte written) on
    /// SEG 4c .. 4c+3; A[1] reverses the columns (SEG 479-..), A[2] the order of the four nibbles. With dual COM
    /// the chip scans 64 COM lines.</item>
    /// <item>Start line A1h, offset A2h, MUX ratio CAh (16-128), display modes A4h all off (GS0), A5h all on
    /// (GS15), A6h normal, A7h inverse, sleep AEh / AFh, partial display A8h + 2 / exit A9h (kept, the glass is
    /// shown whole), contrast C1h, master current C7h, grey table B8h (15 bytes) / B9h / 00h (levels shown
    /// linear), and the other set-up commands (AB, B1, B3, B4, B5, B6, BB, BE, D1) with their parameters.</item>
    /// <item>The glass: <paramref name="width"/> x <paramref name="height"/>; glass column x is SEG
    /// <paramref name="segmentOffset"/> + x, or with <paramref name="mirrorX"/> SEG segmentOffset + width-1-x.
    /// The defaults are the 256 x 64 module U8g2's SSD1322 NHD / ZJY constructors are written for: column window
    /// from 1Ch (SEG 112-367), A0h 06h 11h (column and nibble remap, dual COM), MUX 64 - pixel 0 of a row is the
    /// high nibble of the first byte of column 1Ch, on SEG 367. Glass rows: <see cref="SolomonGreyOled"/>, wired
    /// for the A0h first parameter <paramref name="bondRemapA"/> and MUX <paramref name="bondMux"/> (the ZJY module
    /// U8g2 drives with A0h 16h 11h and its window from column 18h: bondRemapA 0x16, segmentOffset 128).</item>
    /// </list>
    /// </summary>
    public class SSD1322 : SolomonGreyOled
    {
        public SSD1322(IMachine machine, int width = 256, int height = 64, int segmentOffset = 112, bool mirrorX = true,
            int bondRemapA = 0x06, int bondMux = 64)
            : base(width, height, 240, 128, 2, true)
        {
            this.segmentOffset = segmentOffset;
            this.mirrorX = mirrorX;
            BondRows(() =>
            {
                remapA = (byte)bondRemapA;
                remapB = 0x11;
                ApplyRemap();
                mux = bondMux;
            }, 0);
        }

        public byte RemapA => remapA;
        public byte RemapB => remapB;
        public bool DualCom => (remapB & 0x10) != 0;
        public int Contrast { get; private set; }
        public int MasterCurrent { get; private set; }
        public bool Partial { get; private set; }
        public bool LinearGreyTable { get; private set; }

        protected override bool NeedsWriteCommand => true;
        protected override int Coms => DualCom ? 64 : 128;

        protected override void ResetRegisters()
        {
            remapA = 0x00;
            remapB = 0x01;
            Contrast = 0x7F;
            MasterCurrent = 0x0F;
            Partial = false;
            LinearGreyTable = true;
            base.ResetRegisters();
            mux = 128;
            ApplyRemap();
        }

        protected override int ParameterCount(byte c)
        {
            switch(c)
            {
            case 0x15: case 0x75: case 0xA0: case 0xA8: case 0xB4: case 0xD1: return 2;
            case 0xA1: case 0xA2: case 0xAB: case 0xB1: case 0xB3: case 0xB5: case 0xB6: case 0xBB: case 0xBE:
            case 0xC1: case 0xC7: case 0xCA: case 0xFD: return 1;
            case 0xB8: return 15;
            default: return 0;
            }
        }

        protected override void Execute(byte c, List<byte> p)
        {
            switch(c)
            {
            case 0x15: SetColumnWindow(p[0] & 0x7F, p[1] & 0x7F); break;
            case 0x75: SetRowWindow(p[0] & 0x7F, p[1] & 0x7F); break;
            case 0x5C: StartRamWrite(); break;
            case 0xA0:
                remapA = p[0];
                remapB = p[1];
                ApplyRemap();
                break;
            case 0xA1: startLine = p[0] & 0x7F; break;
            case 0xA2: displayOffset = p[0] & 0x7F; break;
            case 0xA4: DisplayMode = 2; break;
            case 0xA5: DisplayMode = 1; break;
            case 0xA6: DisplayMode = 0; break;
            case 0xA7: DisplayMode = 3; break;
            case 0xA8: Partial = true; break;
            case 0xA9: Partial = false; break;
            case 0xAE: DisplayOn = false; break;
            case 0xAF: DisplayOn = true; break;
            case 0xB8: LinearGreyTable = false; break;
            case 0xB9: LinearGreyTable = true; break;
            case 0xC1: Contrast = p[0]; break;
            case 0xC7: MasterCurrent = p[0] & 0x0F; break;
            case 0xCA: mux = System.Math.Max(16, (p[0] & 0x7F) + 1); break;
            }
        }

        private void ApplyRemap()
        {
            verticalIncrement = (remapA & 0x01) != 0;
            comReverse = (remapA & 0x10) != 0;
            comSplit = (remapA & 0x20) != 0;
        }

        protected override int RamLevel(int x, int ramRow)
        {
            var seg = segmentOffset + (mirrorX ? Width - 1 - x : x);
            if(seg < 0 || seg > 479)
            {
                return 0;
            }
            var colRemap = (remapA & 0x02) != 0;
            var nibRemap = (remapA & 0x04) != 0;
            int c, pos;
            if(!colRemap)
            {
                c = seg / 4;
                pos = nibRemap ? 3 - seg % 4 : seg % 4;
            }
            else if(!nibRemap)
            {
                c = (479 - seg) / 4;
                pos = (479 - seg) % 4;
            }
            else
            {
                c = (479 - seg) / 4;
                pos = seg - 476 + 4 * c;
            }
            // positions 0-3: D(2c+1)[3:0], D(2c+1)[7:4], D(2c)[3:0], D(2c)[7:4]
            var b = RamByte(ramRow, 2 * c + (pos < 2 ? 1 : 0));
            return (pos & 1) == 0 ? b & 0x0F : b >> 4;
        }

        private readonly int segmentOffset;
        private readonly bool mirrorX;
        private byte remapA, remapB;
    }
}
