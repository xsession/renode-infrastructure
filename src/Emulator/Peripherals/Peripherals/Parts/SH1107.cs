//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Sino Wealth SH1107, the 128 SEG x 128 COM monochrome OLED controller of the 1.12 inch 128x128 and the 1.3 inch
    /// 128x64 ("64x128") modules. Interfaces as the <see cref="SSD1306"/>: I2C (address 0x3C/0x3D) with a control
    /// byte per transfer (Co = bit 7, D/C = bit 6), or 4-wire SPI with D/C on GPIO input 0.
    /// RAM: 128 x 128 bits, 16 pages (B0-BF) of 128 columns (00-0F low nibble, 10-17 high bits). Unlike the
    /// SSD1306, a page's 8 bits lie along the SEG lines (segment remap A0/A1 changes the "RAM page address to
    /// segment driver" relation and reverses the bit order) and a column is one COM line: the display start line
    /// DC xx (two bytes) names the column shown first, the display offset D3 xx the COM line it is shown on, the
    /// multiplex ratio A8 xx (N = xx + 1, 1-128) how many lines are scanned, C0/C8 the scan direction (COM0 to
    /// COM[N-1] or back). Addressing mode 20 (page: the column goes up and wraps at 127, the page stays) or 21
    /// (vertical: the page goes up and wraps at 15, the column stays). Contrast 81 xx (POR 80), entire display on
    /// A4/A5, inverse A6/A7, display off/on AE/AF, DC-DC AD xx, clock D5 xx, precharge D9 xx, VCOM DB xx,
    /// read-modify-write E0 / end EE (the address returns to where E0 found it), NOP E3. Status read: BUSY (bit 7,
    /// always 0 here), ON/OFF (bit 6, 1 = display off), ID 000111.
    /// The glass: <c>rows</c> COM lines (128 or 64) bonded from COM <c>comBase</c> (default 0 for 128 rows; for
    /// 64 rows 96, so that COM96-127 and COM0-31 carry its rows - the offset 0x60 with multiplex 0x3F or 0x7F that
    /// Adafruit's and U8g2's drivers send for these modules then shows RAM columns 0-63 in order; the data sheet
    /// does not say which COM pads a 64-row module uses, so this is inferred from those drivers), and 128 SEG lines.
    /// Pixel(x, y): x = glass row (COM, 0..rows-1), y = SEG line (0..127) - the orientation in which the drivers'
    /// rotation 0 draws (x = column, y = page * 8 + bit). <see cref="Render"/> shows it as text.
    /// </summary>
    public class SH1107 : II2CPeripheral, ISPIPeripheral, IGPIOReceiver, Video.IDisplayFrameSource
    {
        public SH1107(IMachine machine, int rows = 128, int comBase = -1)
        {
            Rows = rows;
            this.comBase = comBase >= 0 ? comBase : (rows >= 128 ? 0 : 96);
            Reset();
        }

        /// <summary>COM lines of the glass (the drivers' WIDTH).</summary>
        public int Rows { get; }

        /// <summary>SEG lines of the glass (the drivers' HEIGHT).</summary>
        public int Segments => 128;

        public bool DisplayOn { get; private set; }
        public bool Inverted { get; private set; }
        public int Contrast { get; private set; }
        public bool VerticalAddressing { get; private set; }
        public int Multiplex => mux;
        public int DisplayOffset => displayOffset;
        public int StartLine => startLine;

        public void Reset()
        {
            Array.Clear(ram, 0, ram.Length);
            DisplayOn = false;
            Inverted = false;
            Contrast = 0x80;
            VerticalAddressing = false;
            column = 0;
            page = 0;
            startLine = 0;
            displayOffset = 0;
            mux = 128;
            segRemap = false;
            comReverse = false;
            entireOn = false;
            rmw = false;
            pending.Clear();
            dc = false;
        }

        // ---- I2C ----

        public void Write(byte[] data)
        {
            var i = 0;
            while(i < data.Length)
            {
                var control = data[i++];
                var co = (control & 0x80) != 0;
                var isData = (control & 0x40) != 0;
                if(co)
                {
                    if(i < data.Length)
                    {
                        Byte(isData, data[i++]);
                    }
                    continue;
                }
                for(; i < data.Length; i++)
                {
                    Byte(isData, data[i]);
                }
            }
        }

        public byte[] Read(int count = 1)
        {
            return Enumerable.Repeat(Status, count).ToArray();
        }

        public void FinishTransmission()
        {
        }

        /// <summary>BUSY (0), ON/OFF (1 = off), ID 000111.</summary>
        public byte Status => (byte)((DisplayOn ? 0x00 : 0x40) | 0x07);

        // ---- SPI ----

        public byte Transmit(byte data)
        {
            Byte(dc, data);
            return 0;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                dc = value;
            }
        }

        // ---- the glass ----

        public int FrameWidth => Rows;

        public int FrameHeight => Segments;

        public bool FrameIsGrey => true;

        public byte[] RenderFrame()
        {
            var frame = new byte[FrameWidth * FrameHeight];
            for(var y = 0; y < FrameHeight; y++)
            {
                for(var x = 0; x < FrameWidth; x++)
                {
                    frame[y * FrameWidth + x] = Pixel(x, y) ? (byte)255 : (byte)0;
                }
            }
            return frame;
        }

        /// <summary>The RAM column shown on glass row x, or -1 when that COM line is not scanned.</summary>
        public int ColumnOnRow(int x)
        {
            var com = (comBase + x) & 127;
            var k = (com - displayOffset) & 127;           // the scanned line driven on this COM
            if(k >= mux)
            {
                return -1;
            }
            if(comReverse)
            {
                k = mux - 1 - k;                           // scan COM[N-1] .. COM0
            }
            return (k + startLine) & 127;
        }

        public bool Pixel(int x, int y)
        {
            if(x < 0 || x >= Rows || y < 0 || y >= Segments || !DisplayOn)
            {
                return false;
            }
            bool on;
            if(entireOn)
            {
                on = true;
            }
            else
            {
                var col = ColumnOnRow(x);
                if(col < 0)
                {
                    return false;
                }
                var bit = segRemap ? 127 - y : y;
                on = (ram[(bit >> 3) * 128 + col] >> (bit & 7) & 1) != 0;
            }
            return on != Inverted;
        }

        public int LitPixels
        {
            get
            {
                var n = 0;
                for(var y = 0; y < Segments; y++)
                {
                    for(var x = 0; x < Rows; x++)
                    {
                        if(Pixel(x, y))
                        {
                            n++;
                        }
                    }
                }
                return n;
            }
        }

        /// <summary>Lit pixels inside a rectangle (x, y, width, height in glass coordinates).</summary>
        public int LitIn(int x0, int y0, int w, int h)
        {
            var n = 0;
            for(var y = y0; y < y0 + h; y++)
            {
                for(var x = x0; x < x0 + w; x++)
                {
                    if(Pixel(x, y))
                    {
                        n++;
                    }
                }
            }
            return n;
        }

        /// <summary>The glass as text, two rows per line, in the drivers' rotation 0 (x across, y down).</summary>
        public string Render()
        {
            var sb = new StringBuilder();
            for(var y = 0; y < Segments; y += 2)
            {
                for(var x = 0; x < Rows; x++)
                {
                    var top = Pixel(x, y);
                    var bottom = Pixel(x, y + 1);
                    sb.Append(top ? (bottom ? '█' : '▀') : (bottom ? '▄' : ' '));
                }
                sb.Append('\n');
            }
            return sb.ToString();
        }

        /// <summary>The glass turned 90 degrees (x down, y across): the landscape view of a 64x128 module.</summary>
        public string RenderLandscape()
        {
            var sb = new StringBuilder();
            for(var x = 0; x < Rows; x += 2)
            {
                for(var y = Segments - 1; y >= 0; y--)
                {
                    var top = Pixel(x, y);
                    var bottom = Pixel(x + 1, y);
                    sb.Append(top ? (bottom ? '█' : '▀') : (bottom ? '▄' : ' '));
                }
                sb.Append('\n');
            }
            return sb.ToString();
        }

        public void SaveRender(string path)
        {
            System.IO.File.WriteAllText(path, Render());
        }

        /// <summary>RAM bytes of a page (0-15) as hex.</summary>
        public string PageHex(int p)
        {
            return BitConverter.ToString(ram, (p & 15) * 128, 128).Replace("-", "");
        }

        private void Byte(bool isData, byte b)
        {
            if(isData)
            {
                ram[(page & 15) * 128 + (column & 127)] = b;
                if(VerticalAddressing)
                {
                    page = (page + 1) & 15;
                }
                else
                {
                    column = (column + 1) & 127;
                }
                return;
            }
            if(pending.Count > 0)
            {
                pending.Add(b);
                Execute(pending[0], b);
                pending.Clear();
                return;
            }
            switch(b)
            {
            case 0x81: case 0xA8: case 0xAD: case 0xD3: case 0xD5: case 0xD9: case 0xDB: case 0xDC:
                pending.Add(b);     // two-byte commands
                return;
            }
            Execute(b, 0);
        }

        private void Execute(byte c, byte p)
        {
            if(c <= 0x0F)
            {
                column = (column & 0x70) | c;
                return;
            }
            if(c <= 0x17)
            {
                column = (column & 0x0F) | ((c & 0x07) << 4);
                return;
            }
            if(c >= 0xB0 && c <= 0xBF)
            {
                page = c & 15;
                return;
            }
            if(c >= 0xC0 && c <= 0xCF)
            {
                comReverse = (c & 0x08) != 0;
                return;
            }
            switch(c)
            {
            case 0x20: VerticalAddressing = false; break;
            case 0x21: VerticalAddressing = true; break;
            case 0x81: Contrast = p; break;
            case 0xA0: segRemap = false; break;
            case 0xA1: segRemap = true; break;
            case 0xA4: entireOn = false; break;
            case 0xA5: entireOn = true; break;
            case 0xA6: Inverted = false; break;
            case 0xA7: Inverted = true; break;
            case 0xA8: mux = (p & 0x7F) + 1; break;
            case 0xAE: DisplayOn = false; break;
            case 0xAF: DisplayOn = true; break;
            case 0xD3: displayOffset = p & 0x7F; break;
            case 0xDC: startLine = p & 0x7F; break;
            case 0xE0: rmw = true; rmwColumn = column; rmwPage = page; break;
            case 0xEE:
                if(rmw)
                {
                    column = rmwColumn;
                    page = rmwPage;
                    rmw = false;
                }
                break;
            default: break;     // DC-DC AD, clock D5, precharge D9, VCOM DB, NOP E3: no visible effect here
            }
        }

        private readonly byte[] ram = new byte[16 * 128];
        private readonly int comBase;
        private readonly List<byte> pending = new List<byte>();
        private int column, page, startLine, displayOffset, mux, rmwColumn, rmwPage;
        private bool segRemap, comReverse, entireOn, dc, rmw;
    }
}
