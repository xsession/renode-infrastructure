//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Linq;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Sitronix ST7565 (ST7565R / ST7565P), 65 x 132 dot matrix monochrome LCD controller, the chip of the "ST7565
    /// 128x64" graphic LCD modules. Interfaces: 4-wire SPI with A0 on GPIO input 0 (low: command, high: display
    /// data), or the 8080 parallel bus on GPIO pins (<see cref="Parallel8080"/>: 0 A0, 1 WR#, 2 RD#, 3 CS#, 4 RES#,
    /// 8-15 D0-D7). <see cref="ST7567"/> derives from it (adds I2C).
    /// <list type="bullet">
    /// <item>Display data RAM 132 columns x 65 rows: pages 0-7 of 8 rows (D0 = top row of the page) and page 8 with
    /// one row (D0 only), the icon row on COMS. Page address B0-B8, column address 1x (upper nibble) + 0x (lower
    /// nibble), 0-131. Data writes increase the column; on the ST7565 the increment stops at 83h (data sheet
    /// "The Column Addresses"), on the ST7567A it wraps to 0 (section 9-2-6). Read-modify-write E0 / end EE (the
    /// column returns to where E0 was given).</item>
    /// <item>ADC select A0 / A1: column n drives SEG n / SEG 131-n. Common output mode C0 / C8 (bit 3): COM n shows
    /// line n / line 63-n, counted from the display start line 40-7F (6 bits; the RAM row is (start + line) mod 64).
    /// Display on / off AF / AE, normal / reverse A6 / A7, all points on A5 / A4, power save = display off with all
    /// points on (blank glass, RAM kept; A4 then AF leave it).</item>
    /// <item>State only (no effect on the frame): LCD bias A2 / A3, power control 28-2F (VB VR VF), V0 regulator
    /// resistor ratio 20-27, electronic volume 81 + 6-bit level, booster ratio F8 + 1 byte (ST7565R / P and the
    /// ST7567), static indicator AC / AD + 1 byte (ST7565 only), NOP E3. Reset E2 clears start line, column, page,
    /// COM direction, read-modify-write, regulator ratio (4) and electronic volume (0x20) as the data sheets' reset
    /// tables; the hardware reset (RES# falling edge, or <see cref="Reset"/>) also sets display off, normal display,
    /// ADC normal, bias 1/9, power control off. After power on the RAM is undefined: this model starts it cleared.</item>
    /// <item>The glass: <paramref name="width"/> x <paramref name="height"/> dots; glass column x is wired to
    /// SEG <paramref name="segmentOffset"/> + x, or (<paramref name="mirrorX"/>) SEG segmentOffset + width-1-x; glass
    /// row y to COM y, or (<paramref name="mirrorY"/>) COM height-1-y. With <paramref name="iconRow"/> the frame has
    /// one more row at the bottom, the COMS icon row. The defaults (mirrorX, offset 0) are the wiring of the modules
    /// U8g2's ST7565 "64128N" / generic constructors and the ST7567 "JLX12864" / "OS12864" ones are written for
    /// (ADC reverse A1, COM normal C0, RAM column 4 at the left edge); modules driven with A0 / C8 (U8g2's
    /// "ERC12864", "LM6059" ...) want mirrorX false, mirrorY true.</item>
    /// </list>
    /// <see cref="Pixel"/>, <see cref="LitPixels"/>, <see cref="LitIn"/>, <see cref="Render"/> and
    /// <see cref="RenderFrame"/> (255 = dark dot) show what the glass shows.
    /// </summary>
    public class ST7565 : ISPIPeripheral, IGPIOReceiver, Video.IDisplayFrameSource
    {
        public ST7565(IMachine machine, int width = 128, int height = 64, int segmentOffset = 0, bool mirrorX = true,
            bool mirrorY = false, bool iconRow = false) : this(width, height, segmentOffset, mirrorX, mirrorY, iconRow, false)
        {
        }

        protected ST7565(int width, int height, int segmentOffset, bool mirrorX, bool mirrorY, bool iconRow, bool st7567)
        {
            Width = Math.Max(1, Math.Min(132, width));
            Height = Math.Max(1, Math.Min(64, height));
            this.segmentOffset = segmentOffset;
            this.mirrorX = mirrorX;
            this.mirrorY = mirrorY;
            this.iconRow = iconRow;
            this.st7567 = st7567;
            bus = new Parallel8080((dc, d) => Byte(dc, (byte)d), Reset);
            Reset();
        }

        public int Width { get; }
        public int Height { get; }
        public bool DisplayOn { get; private set; }
        public bool Reversed { get; private set; }
        public bool AllPointsOn { get; private set; }
        /// <summary>Power save: display off and all points on (compound command).</summary>
        public bool PowerSave => !DisplayOn && AllPointsOn;
        public bool AdcReverse { get; private set; }
        public bool ComReverse { get; private set; }
        public int StartLine { get; private set; }
        public int Page => page;
        public int Column => column;
        public int Bias { get; private set; }               // 9 for 1/9 (A2), 7 for 1/7 (A3) at 1/65 duty
        public int PowerControl { get; private set; }       // VB VR VF
        public int RegulatorRatio { get; private set; }
        public int ElectronicVolume { get; private set; }
        public int Booster { get; private set; }
        public bool StaticIndicator { get; private set; }
        public int DataWrites { get; private set; }
        public int Commands { get; private set; }

        public virtual void Reset()
        {
            Array.Clear(ram, 0, ram.Length);
            DisplayOn = false;
            Reversed = false;
            AllPointsOn = false;
            AdcReverse = false;
            Bias = 9;
            PowerControl = 0;
            Booster = 0;
            StaticIndicator = false;
            SoftReset();
            pending = -1;
            extension = false;
            DataWrites = 0;
            Commands = 0;
        }

        // ---- SPI (A0 on input 0) and the parallel bus ----

        public byte Transmit(byte data)
        {
            Byte(bus.DataSelected, data);
            return 0;
        }

        public virtual void FinishTransmission()
        {
        }

        public virtual void OnGPIO(int number, bool value)
        {
            bus.OnGPIO(number, value);
        }

        /// <summary>One byte with A0 low (command) or high (display data).</summary>
        public void Byte(bool a0, byte b)
        {
            if(a0)
            {
                Data(b);
            }
            else
            {
                Command(b);
            }
        }

        // ---- the glass ----

        public int FrameWidth => Width;
        public int FrameHeight => Height + (iconRow ? 1 : 0);
        public bool FrameIsGrey => true;

        /// <summary>True where the glass shows a dark dot at (x, y); y = Height is the icon row.</summary>
        public bool Pixel(int x, int y)
        {
            if(x < 0 || x >= Width || y < 0 || y >= FrameHeight || !DisplayOn)
            {
                return false;
            }
            var seg = segmentOffset + (mirrorX ? Width - 1 - x : x);
            if(seg < 0 || seg > 131)
            {
                return false;
            }
            var col = AdcReverse ? 131 - seg : seg;
            bool on;
            if(y == Height)
            {
                on = (ram[8 * 132 + col] & 1) != 0;              // COMS: page 8, D0
            }
            else
            {
                var com = mirrorY ? Height - 1 - y : y;
                var line = ComReverse ? 63 - com : com;
                var row = (StartLine + line) & 63;
                on = (ram[(row >> 3) * 132 + col] >> (row & 7) & 1) != 0;
            }
            if(AllPointsOn)
            {
                on = true;
            }
            return on != Reversed;
        }

        public int LitPixels => LitIn(0, 0, Width, FrameHeight);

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

        /// <summary>The glass as text, two rows per character ('▀', '▄', '█', ' ').</summary>
        public string Render()
        {
            var sb = new StringBuilder();
            for(var y = 0; y < FrameHeight; y += 2)
            {
                for(var x = 0; x < Width; x++)
                {
                    var top = Pixel(x, y);
                    var bottom = Pixel(x, y + 1);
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

        /// <summary>A RAM page (0-8) as hex, 132 columns.</summary>
        public string PageHex(int p)
        {
            return BitConverter.ToString(ram, Math.Max(0, Math.Min(8, p)) * 132, 132).Replace("-", "");
        }

        // ---- commands ----

        protected void Data(byte b)
        {
            if(page == 8)
            {
                b &= 1;
            }
            if(column <= 131)
            {
                ram[page * 132 + column] = b;
            }
            DataWrites++;
            if(column < 131)
            {
                column++;
            }
            else if(st7567)
            {
                column = 0;             // ST7567A 9-2-6: wraps to 0 after the last column
            }
            // ST7565: "the increment of column addresses stops with 83H"
        }

        protected void Command(byte b)
        {
            Commands++;
            if(pending >= 0)
            {
                var c = pending;
                pending = -1;
                switch(c)
                {
                case 0x81: ElectronicVolume = b & 0x3F; break;
                case 0xF8: Booster = st7567 ? b & 1 : b & 3; break;
                case 0xAC: case 0xAD: break;                    // static indicator register (flash mode)
                case 0x85: break;                               // ST7567A N-line inversion count
                }
                return;
            }
            if(extension)
            {
                // ST7567A extension command set: high power mode, display setting mode (duty, bias, frame rate);
                // FE leaves it. The duty set there is not modelled (the glass is shown at 1/65 duty).
                if(b == 0xFE)
                {
                    extension = false;
                }
                return;
            }
            if(b <= 0x0F)
            {
                column = (column & 0xF0) | b;
            }
            else if(b <= 0x1F)
            {
                column = (column & 0x0F) | ((b & 0x0F) << 4);
            }
            else if(b <= 0x27)
            {
                RegulatorRatio = b & 7;
            }
            else if(b <= 0x2F)
            {
                PowerControl = b & 7;
            }
            else if(b >= 0x40 && b <= 0x7F)
            {
                StartLine = b & 0x3F;
            }
            else if(b >= 0xB0 && b <= 0xBF)
            {
                page = Math.Min(8, b & 0x0F);
            }
            else if((b & 0xF0) == 0xC0)
            {
                ComReverse = (b & 0x08) != 0;
            }
            else
            {
                switch(b)
                {
                case 0xAE: DisplayOn = false; break;
                case 0xAF: DisplayOn = true; break;
                case 0xA0: AdcReverse = false; break;
                case 0xA1: AdcReverse = true; break;
                case 0xA6: Reversed = false; break;
                case 0xA7: Reversed = true; break;
                case 0xA4: AllPointsOn = false; break;
                case 0xA5: AllPointsOn = true; break;
                case 0xA2: Bias = 9; break;
                case 0xA3: Bias = 7; break;
                case 0xE0: rmw = true; rmwColumn = column; break;
                case 0xEE: if(rmw) { column = rmwColumn; } rmw = false; break;
                case 0xE2: SoftReset(); break;
                case 0xE3: break;
                case 0x81: case 0xF8: pending = b; break;
                case 0xAC: case 0xAD:
                    if(!st7567)
                    {
                        StaticIndicator = b == 0xAD;
                        pending = b;
                    }
                    break;
                case 0x84: break;                                       // ST7567A release N-line
                case 0x85: if(st7567) { pending = b; } break;
                case 0xFF: if(st7567) { extension = true; } break;      // ST7567A extension command set
                default: break;                                         // test (F0-FF on the ST7565) and others
                }
            }
        }

        private void SoftReset()
        {
            StartLine = 0;
            column = 0;
            page = 0;
            ComReverse = false;
            rmw = false;
            RegulatorRatio = 4;
            ElectronicVolume = 0x20;
        }

        protected readonly Parallel8080 bus;
        private readonly byte[] ram = new byte[9 * 132];
        private readonly int segmentOffset;
        private readonly bool mirrorX, mirrorY, iconRow, st7567;
        private int column, page, pending, rmwColumn;
        private bool rmw, extension;
    }
}
