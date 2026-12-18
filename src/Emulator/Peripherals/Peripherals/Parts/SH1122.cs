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
    /// Sino Wealth SH1122, 256 x 64 dot matrix OLED driver with 16 grey levels. Host side (SPI with D/C# on
    /// input 0, 8080 on GPIO, I2C with a control byte), rows: <see cref="SolomonGreyOled"/>; command parameters
    /// come with D/C# low (SH1122 V1.0 command table).
    /// <list type="bullet">
    /// <item>RAM 128 byte columns x 64 rows, two pixels a byte: D[7:4] the left one (SEG 2c with ADC normal).
    /// Column address 00h-0Fh (low 4 bits) / 10h-17h (high 3 bits), row address B0h + 1 byte (0-63); data writes
    /// the byte at the pointers and moves the column on; past column 127 it goes to column 0 of the next row.
    /// Read-modify-write E0h / EEh (the column comes back at EEh).</item>
    /// <item>Display start line 40h-7Fh, offset D3h + 1, COM scan C0h / C8h, ADC A0h / A1h (A1h: column 0 D[7:4]
    /// on SEG 255), MUX A8h + 1, entire display A4h / A5h (all on), normal / reverse A6h / A7h, AEh / AFh, contrast
    /// 81h + 1, DC-DC ADh + 1, clocks D5h, discharge D9h, VCOM DBh, VSEGM DCh (+ 1 each), VSL 30h-3Fh, NOP E3h.</item>
    /// <item>The glass: <paramref name="width"/> x <paramref name="height"/>, glass x on SEG x, glass row y on COM y
    /// (U8g2's set-up: ADC normal, COM normal, start 0).</item>
    /// </list>
    /// </summary>
    public class SH1122 : SolomonGreyOled
    {
        public SH1122(IMachine machine, int width = 256, int height = 64) : base(width, height, 128, 64, 1, false)
        {
            BondRows(() => { mux = 64; }, 0, x => (x / 2, (x & 1) == 0 ? 1 : 0));
        }

        public bool AdcReverse => adcReverse;
        public bool ComReverse => comReverse;
        public bool EntireOn { get; private set; }
        public bool Reverse { get; private set; }
        public int Contrast { get; private set; }

        protected override int Coms => 64;

        protected override void ResetRegisters()
        {
            adcReverse = false;
            EntireOn = false;
            Reverse = false;
            Contrast = 0x80;
            rmwColumn = -1;
            base.ResetRegisters();
            mux = 64;
            ColumnsChanged();
        }

        protected override int ParameterCount(byte c)
        {
            switch(c)
            {
            case 0x81: case 0xA8: case 0xAD: case 0xB0: case 0xD3: case 0xD5: case 0xD9: case 0xDB: case 0xDC: return 1;
            default: return 0;
            }
        }

        protected override void Execute(byte c, List<byte> p)
        {
            if(c < 0x10)
            {
                column = (column & 0x70) | c;
                return;
            }
            if(c < 0x18)
            {
                column = ((c & 0x07) << 4) | (column & 0x0F);
                return;
            }
            if(c >= 0x40 && c < 0x80)
            {
                startLine = c & 0x3F;
                return;
            }
            switch(c)
            {
            case 0x81: Contrast = p[0]; break;
            case 0xA0: adcReverse = false; ColumnsChanged(); break;
            case 0xA1: adcReverse = true; ColumnsChanged(); break;
            case 0xA4: EntireOn = false; Mode(); break;
            case 0xA5: EntireOn = true; Mode(); break;
            case 0xA6: Reverse = false; Mode(); break;
            case 0xA7: Reverse = true; Mode(); break;
            case 0xA8: mux = Math.Max(1, (p[0] & 0x3F) + 1); break;
            case 0xAE: DisplayOn = false; break;
            case 0xAF: DisplayOn = true; break;
            case 0xB0: row = p[0] & 0x3F; break;
            case 0xC0: comReverse = false; break;
            case 0xC8: comReverse = true; break;
            case 0xD3: displayOffset = p[0] & 0x3F; break;
            case 0xE0: rmwColumn = column; break;
            case 0xEE:
                if(rmwColumn >= 0)
                {
                    column = rmwColumn;
                }
                rmwColumn = -1;
                break;
            }
        }

        private void Mode()
        {
            DisplayMode = EntireOn ? 1 : (Reverse ? 3 : 0);
        }

        protected override int SegOf(int c, int n)
        {
            var seg = 2 * c + (n == 1 ? 0 : 1);
            return adcReverse ? 255 - seg : seg;
        }

        private bool adcReverse;
        private int rmwColumn;
    }
}
