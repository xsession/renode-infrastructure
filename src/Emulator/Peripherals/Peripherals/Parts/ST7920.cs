//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Sitronix ST7920, the controller of the 128 x 64 "12864" graphic LCDs, in its serial mode (PSB low, as
    /// U8g2 and the RepRap displays wire it): a transfer starts with the sync byte 0xF8 | RW &lt;&lt; 2 | RS &lt;&lt; 1,
    /// then each 8-bit value comes as two bytes, the high nibble and the low nibble each in bits 7-4.
    /// <list type="bullet">
    /// <item>Basic instructions (RE = 0): clear 0x01, home 0x02, entry mode 0x04, display control 0x08|D|C|B,
    /// function set 0x20|DL|RE, DDRAM address 0x80. Extended (RE = 1): graphic display on with function set G
    /// (0x26 / 0x36), GDRAM address as two writes 0x80|vertical (0 to 31) then 0x80|horizontal (0 to 15).
    /// Data writes 16-bit words; the horizontal address advances after each word and wraps within the row.</item>
    /// <item>Graphic RAM is 256 x 32: the glass shows words 0 to 7 of rows 0 to 31 as its upper half and words 8 to
    /// 15 of the same rows as its lower half, bit 15 of a word at the left.</item>
    /// <item>Text (DDRAM, half-width codes 0x20-0x7F, 8 x 16 cells, rows at 0x80, 0x90, 0x88, 0x98) is drawn with
    /// the 5 x 7 A00 glyphs doubled in height, not with the ST7920's own HCGROM font; the 16 x 16 CGROM characters
    /// are not drawn. Text and graphics are ORed on the glass as on the chip.</item>
    /// </list>
    /// </summary>
    public class ST7920 : ISPIPeripheral, IGPIOReceiver, Video.IDisplayFrameSource
    {
        public ST7920(IMachine machine)
        {
            Reset();
        }

        public bool DisplayOn => displayOn;
        public bool GraphicOn => graphicOn;
        public bool Extended => extended;

        public void Reset()
        {
            Array.Clear(gdram, 0, gdram.Length);
            for(var i = 0; i < ddram.Length; i++)
            {
                ddram[i] = 0x20;
            }
            displayOn = graphicOn = extended = false;
            ddAddress = 0;
            gdY = gdX = 0;
            gdStep = 0;
            phase = -1;
            highNibble = 0;
            rs = false;
        }

        public byte Transmit(byte data)
        {
            if((data & 0xF9) == 0xF8)                   // sync: 11111, RW, RS, 0
            {
                rs = (data & 0x02) != 0;
                phase = (data & 0x04) != 0 ? -1 : 0;    // reads are not served
                return 0;
            }
            if(phase < 0)
            {
                return 0;
            }
            if(phase == 0)
            {
                highNibble = data & 0xF0;
                phase = 1;
                return 0;
            }
            phase = 0;
            var value = (byte)(highNibble | (data >> 4));
            if(rs)
            {
                Data(value);
            }
            else
            {
                Instruction(value);
            }
            return 0;
        }

        public void FinishTransmission()
        {
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 1 && !value)                   // RST
            {
                Reset();
            }
        }

        public int FrameWidth => 128;
        public int FrameHeight => 64;
        public bool FrameIsGrey => true;

        public byte[] RenderFrame()
        {
            var frame = new byte[128 * 64];
            if(!displayOn)
            {
                return frame;
            }
            if(graphicOn)
            {
                for(var y = 0; y < 64; y++)
                {
                    var row = y % 32;
                    var firstWord = y < 32 ? 0 : 8;
                    for(var x = 0; x < 128; x++)
                    {
                        var word = gdram[row * 16 + firstWord + x / 16];
                        if((word >> (15 - x % 16) & 1) != 0)
                        {
                            frame[y * 128 + x] = 255;
                        }
                    }
                }
            }
            for(var line = 0; line < 4; line++)
            {
                for(var cell = 0; cell < 16; cell++)
                {
                    var code = ddram[TextIndex(line, cell)];
                    for(var gx = 0; gx < 5; gx++)
                    {
                        var bits = HD44780Controller.GlyphColumn(code, gx);
                        for(var gy = 0; gy < 7; gy++)
                        {
                            if((bits >> gy & 1) == 0)
                            {
                                continue;
                            }
                            for(var k = 0; k < 2; k++)
                            {
                                frame[(line * 16 + 1 + gy * 2 + k) * 128 + cell * 8 + 1 + gx] = 255;
                            }
                        }
                    }
                }
            }
            return frame;
        }

        // DDRAM byte of half-width cell (line, cell): lines start at word addresses 0x00, 0x10, 0x08, 0x18
        private static int TextIndex(int line, int cell) => (new[] { 0x00, 0x10, 0x08, 0x18 }[line] * 2) + cell;

        private void Instruction(byte c)
        {
            if((c & 0xE0) == 0x20)                      // function set (both sets)
            {
                extended = (c & 0x04) != 0;
                if(extended)
                {
                    graphicOn = (c & 0x02) != 0;
                }
                return;
            }
            if(extended)
            {
                if((c & 0x80) != 0)
                {
                    if(gdStep == 0)
                    {
                        gdY = c & 0x3F;
                        gdStep = 1;
                    }
                    else
                    {
                        gdX = c & 0x0F;
                        gdStep = 0;
                        wordHalf = 0;
                    }
                }
                return;                                 // standby, scroll, reverse, sleep: not modelled
            }
            if(c == 0x01)
            {
                for(var i = 0; i < ddram.Length; i++)
                {
                    ddram[i] = 0x20;
                }
                ddAddress = 0;
            }
            else if((c & 0xFE) == 0x02)
            {
                ddAddress = 0;
            }
            else if((c & 0xF8) == 0x08)
            {
                displayOn = (c & 0x04) != 0;
            }
            else if((c & 0x80) != 0)
            {
                ddAddress = (c & 0x1F) * 2;
            }
        }

        private void Data(byte d)
        {
            if(extended)
            {
                var i = (gdY % 32) * 16 + gdX;
                gdram[i] = wordHalf == 0 ? (ushort)((d << 8) | (gdram[i] & 0xFF)) : (ushort)((gdram[i] & 0xFF00) | d);
                if(++wordHalf == 2)
                {
                    wordHalf = 0;
                    gdX = (gdX + 1) % 16;
                }
                return;
            }
            ddram[ddAddress % ddram.Length] = d;
            ddAddress = (ddAddress + 1) % ddram.Length;
        }

        private readonly ushort[] gdram = new ushort[32 * 16];
        private readonly byte[] ddram = new byte[64];
        private bool rs, displayOn, graphicOn, extended;
        private int phase, highNibble, ddAddress, gdY, gdX, gdStep, wordHalf;
    }
}
