//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.Linq;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    using Antmicro.Renode.Peripherals.Video;

    /// <summary>
    /// The HD44780 character LCD controller: instruction set (clear, home, entry mode, display on/off,
    /// cursor/display shift, function set, CGRAM/DDRAM address, data write and read, busy flag), 8-bit and
    /// 4-bit interface (nibbles high first after "function set 4-bit"), 80-byte DDRAM, 8 custom characters.
    /// </summary>
    public class HD44780Controller
    {
        public HD44780Controller(int columns, int rows)
        {
            Columns = columns;
            Rows = rows;
            Reset();
        }

        public int Columns { get; }
        public int Rows { get; }
        public bool DisplayOn { get; private set; }
        public bool CursorOn { get; private set; }
        public bool Blink { get; private set; }
        public bool EightBit { get; private set; }
        public int Address => address;
        public int Writes { get; private set; }

        public void Reset()
        {
            for(var i = 0; i < ddram.Length; i++)
            {
                ddram[i] = 0x20;
            }
            Array.Clear(cgram, 0, cgram.Length);
            address = 0;
            cgramMode = false;
            increment = true;
            shiftDisplay = false;
            displayShift = 0;
            DisplayOn = CursorOn = Blink = false;
            EightBit = true;
            twoLines = Rows > 1;
            nibblePending = false;
            Writes = 0;
        }

        /// <summary>One enable pulse with RS, RW and the data lines (D0-D7; in 4-bit mode only D4-D7 matter).</summary>
        public byte Strobe(bool rs, bool rw, byte bus)
        {
            if(EightBit)
            {
                return Transfer(rs, rw, bus);
            }
            if(!nibblePending)
            {
                nibbleHigh = (byte)(bus & 0xF0);
                nibblePending = true;
                if(rw)
                {
                    return (byte)(Read(rs) & 0xF0);
                }
                return 0;
            }
            nibblePending = false;
            if(rw)
            {
                return (byte)((lastRead << 4) & 0xF0);
            }
            return Transfer(rs, false, (byte)(nibbleHigh | (bus >> 4)));
        }

        public string Line(int row)
        {
            var sb = new StringBuilder();
            var start = RowAddress(row);
            for(var c = 0; c < Columns; c++)
            {
                var a = twoLines ? (start + ((c + displayShift) % 40 + 40) % 40) : (((c + displayShift) % 80 + 80) % 80);
                var ch = ddram[a % 80];
                sb.Append(ch < 8 ? (char)('0' + ch) : ch >= 0x20 && ch < 0x7F ? (char)ch : '?');
            }
            return sb.ToString();
        }

        public string Text => string.Join("\n", Enumerable.Range(0, Rows).Select(Line));

        /// <summary>Dots of the glass across: cells of 5 x 8 dots with one dot between cells.</summary>
        public int DotsWide => Columns * 6 - 1;

        public int DotsHigh => Rows * 9 - 1;

        /// <summary>
        /// The glass dot for dot, one byte per dot (255 = dark dot), <see cref="DotsWide"/> x <see cref="DotsHigh"/>:
        /// each visible DDRAM cell through the character generator (codes 0 to 15 are the eight CGRAM patterns,
        /// 0x20 to 0x7F the A00 ROM, 0xFF the full block; the other codes of the ROM, katakana and symbols, show
        /// empty), display shift applied, the cursor as the underline in row 8 of its cell. All clear while the
        /// display is off.
        /// </summary>
        public byte[] RenderDots()
        {
            var frame = new byte[DotsWide * DotsHigh];
            if(!DisplayOn)
            {
                return frame;
            }
            for(var row = 0; row < Rows; row++)
            {
                var start = RowAddress(row);
                for(var c = 0; c < Columns; c++)
                {
                    var a = (twoLines ? (start + ((c + displayShift) % 40 + 40) % 40) : (((c + displayShift) % 80 + 80) % 80)) % 80;
                    var ch = ddram[a];
                    for(var y = 0; y < 8; y++)
                    {
                        int bits;                               // bit 4 is the left dot
                        if(ch < 16)
                        {
                            bits = cgram[(ch & 7) * 8 + y] & 0x1F;
                        }
                        else if(ch == 0xFF)
                        {
                            bits = 0x1F;
                        }
                        else if(ch >= 0x20 && ch < 0x80 && y < 7)
                        {
                            bits = 0;
                            for(var x = 0; x < 5; x++)
                            {
                                bits |= ((Font[(ch - 0x20) * 5 + x] >> y) & 1) << (4 - x);
                            }
                        }
                        else
                        {
                            bits = 0;
                        }
                        if(y == 7 && CursorOn && !cgramMode && a == StoredAddress)
                        {
                            bits = 0x1F;
                        }
                        for(var x = 0; x < 5; x++)
                        {
                            if(((bits >> (4 - x)) & 1) != 0)
                            {
                                frame[(row * 9 + y) * DotsWide + c * 6 + x] = 255;
                            }
                        }
                    }
                }
            }
            return frame;
        }

        // where the address counter points in the ddram array (line 2 starts at 0x40 on the chip, at 40 here)
        private int StoredAddress => DdramIndex(address);

        /// <summary>Column <paramref name="x"/> (0 to 4) of a character of the A00 ROM, bit 0 the top dot.</summary>
        public static int GlyphColumn(int code, int x) => code >= 0x20 && code < 0x80 && x >= 0 && x < 5 ? Font[(code - 0x20) * 5 + x] : 0;

        // character generator ROM A00, codes 0x20 to 0x7F: five columns per character, bit 0 at the top
        private static readonly byte[] Font =
        {
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x5F, 0x00, 0x00, 0x00, 0x07, 0x00, 0x07, 0x00, 0x14, 0x7F, 0x14, 0x7F, 0x14,
            0x24, 0x2A, 0x7F, 0x2A, 0x12, 0x23, 0x13, 0x08, 0x64, 0x62, 0x36, 0x49, 0x55, 0x22, 0x50, 0x00, 0x05, 0x03, 0x00, 0x00,
            0x00, 0x1C, 0x22, 0x41, 0x00, 0x00, 0x41, 0x22, 0x1C, 0x00, 0x14, 0x08, 0x3E, 0x08, 0x14, 0x08, 0x08, 0x3E, 0x08, 0x08,
            0x00, 0x50, 0x30, 0x00, 0x00, 0x08, 0x08, 0x08, 0x08, 0x08, 0x00, 0x60, 0x60, 0x00, 0x00, 0x20, 0x10, 0x08, 0x04, 0x02,
            0x3E, 0x51, 0x49, 0x45, 0x3E, 0x00, 0x42, 0x7F, 0x40, 0x00, 0x42, 0x61, 0x51, 0x49, 0x46, 0x21, 0x41, 0x45, 0x4B, 0x31,
            0x18, 0x14, 0x12, 0x7F, 0x10, 0x27, 0x45, 0x45, 0x45, 0x39, 0x3C, 0x4A, 0x49, 0x49, 0x30, 0x01, 0x71, 0x09, 0x05, 0x03,
            0x36, 0x49, 0x49, 0x49, 0x36, 0x06, 0x49, 0x49, 0x29, 0x1E, 0x00, 0x36, 0x36, 0x00, 0x00, 0x00, 0x56, 0x36, 0x00, 0x00,
            0x08, 0x14, 0x22, 0x41, 0x00, 0x14, 0x14, 0x14, 0x14, 0x14, 0x00, 0x41, 0x22, 0x14, 0x08, 0x02, 0x01, 0x51, 0x09, 0x06,
            0x32, 0x49, 0x79, 0x41, 0x3E, 0x7E, 0x11, 0x11, 0x11, 0x7E, 0x7F, 0x49, 0x49, 0x49, 0x36, 0x3E, 0x41, 0x41, 0x41, 0x22,
            0x7F, 0x41, 0x41, 0x22, 0x1C, 0x7F, 0x49, 0x49, 0x49, 0x41, 0x7F, 0x09, 0x09, 0x09, 0x01, 0x3E, 0x41, 0x49, 0x49, 0x7A,
            0x7F, 0x08, 0x08, 0x08, 0x7F, 0x00, 0x41, 0x7F, 0x41, 0x00, 0x20, 0x40, 0x41, 0x3F, 0x01, 0x7F, 0x08, 0x14, 0x22, 0x41,
            0x7F, 0x40, 0x40, 0x40, 0x40, 0x7F, 0x02, 0x0C, 0x02, 0x7F, 0x7F, 0x04, 0x08, 0x10, 0x7F, 0x3E, 0x41, 0x41, 0x41, 0x3E,
            0x7F, 0x09, 0x09, 0x09, 0x06, 0x3E, 0x41, 0x51, 0x21, 0x5E, 0x7F, 0x09, 0x19, 0x29, 0x46, 0x46, 0x49, 0x49, 0x49, 0x31,
            0x01, 0x01, 0x7F, 0x01, 0x01, 0x3F, 0x40, 0x40, 0x40, 0x3F, 0x1F, 0x20, 0x40, 0x20, 0x1F, 0x3F, 0x40, 0x38, 0x40, 0x3F,
            0x63, 0x14, 0x08, 0x14, 0x63, 0x07, 0x08, 0x70, 0x08, 0x07, 0x61, 0x51, 0x49, 0x45, 0x43, 0x00, 0x7F, 0x41, 0x41, 0x00,
            0x15, 0x16, 0x7C, 0x16, 0x15, 0x00, 0x41, 0x41, 0x7F, 0x00, 0x04, 0x02, 0x01, 0x02, 0x04, 0x40, 0x40, 0x40, 0x40, 0x40,
            0x00, 0x01, 0x02, 0x04, 0x00, 0x20, 0x54, 0x54, 0x54, 0x78, 0x7F, 0x48, 0x44, 0x44, 0x38, 0x38, 0x44, 0x44, 0x44, 0x20,
            0x38, 0x44, 0x44, 0x48, 0x7F, 0x38, 0x54, 0x54, 0x54, 0x18, 0x08, 0x7E, 0x09, 0x01, 0x02, 0x0C, 0x52, 0x52, 0x52, 0x3E,
            0x7F, 0x08, 0x04, 0x04, 0x78, 0x00, 0x44, 0x7D, 0x40, 0x00, 0x20, 0x40, 0x44, 0x3D, 0x00, 0x7F, 0x10, 0x28, 0x44, 0x00,
            0x00, 0x41, 0x7F, 0x40, 0x00, 0x7C, 0x04, 0x18, 0x04, 0x78, 0x7C, 0x08, 0x04, 0x04, 0x78, 0x38, 0x44, 0x44, 0x44, 0x38,
            0x7C, 0x14, 0x14, 0x14, 0x08, 0x08, 0x14, 0x14, 0x18, 0x7C, 0x7C, 0x08, 0x04, 0x04, 0x08, 0x48, 0x54, 0x54, 0x54, 0x20,
            0x04, 0x3F, 0x44, 0x40, 0x20, 0x3C, 0x40, 0x40, 0x20, 0x7C, 0x1C, 0x20, 0x40, 0x20, 0x1C, 0x3C, 0x40, 0x30, 0x40, 0x3C,
            0x44, 0x28, 0x10, 0x28, 0x44, 0x0C, 0x50, 0x50, 0x50, 0x3C, 0x44, 0x64, 0x54, 0x4C, 0x44, 0x00, 0x08, 0x36, 0x41, 0x00,
            0x00, 0x00, 0x7F, 0x00, 0x00, 0x00, 0x41, 0x36, 0x08, 0x00, 0x08, 0x08, 0x2A, 0x1C, 0x08, 0x08, 0x08, 0x1C, 0x2A, 0x08
        };

        private int RowAddress(int row)
        {
            if(!twoLines)
            {
                return 0;
            }
            // 20x4: rows 2 and 3 continue rows 0 and 1
            var baseAddr = (row % 2) == 0 ? 0 : 40;
            return baseAddr + (row >= 2 ? Columns : 0);
        }

        private byte Transfer(bool rs, bool rw, byte value)
        {
            if(rw)
            {
                lastRead = Read(rs);
                return lastRead;
            }
            if(rs)
            {
                WriteData(value);
            }
            else
            {
                Instruction(value);
            }
            return 0;
        }

        private byte Read(bool rs)
        {
            if(!rs)
            {
                return (byte)(address & 0x7F);  // busy flag clear
            }
            var v = cgramMode ? cgram[address & 0x3F] : ddram[DdramIndex(address)];
            Advance();
            return v;
        }

        private void WriteData(byte value)
        {
            Writes++;
            if(cgramMode)
            {
                cgram[address & 0x3F] = value;
            }
            else
            {
                ddram[DdramIndex(address)] = value;
            }
            Advance();
            if(shiftDisplay && !cgramMode)
            {
                displayShift += increment ? 1 : -1;
            }
        }

        private int DdramIndex(int a)
        {
            if(!twoLines)
            {
                return a % 80;
            }
            return (a & 0x40) != 0 ? 40 + (a & 0x3F) % 40 : (a & 0x3F) % 40;
        }

        private void Advance()
        {
            if(cgramMode)
            {
                address = (address + (increment ? 1 : -1)) & 0x3F;
                return;
            }
            var idx = DdramIndex(address);
            idx = (idx + (increment ? 1 : -1) + 80) % 80;
            address = twoLines ? (idx >= 40 ? 0x40 + idx - 40 : idx) : idx;
        }

        private void Instruction(byte v)
        {
            if((v & 0x80) != 0)
            {
                address = twoLines ? (v & 0x7F) : (v & 0x7F) % 80;
                cgramMode = false;
            }
            else if((v & 0x40) != 0)
            {
                address = v & 0x3F;
                cgramMode = true;
            }
            else if((v & 0x20) != 0)
            {
                EightBit = (v & 0x10) != 0;
                twoLines = (v & 0x08) != 0;
                nibblePending = false;
            }
            else if((v & 0x10) != 0)
            {
                if((v & 0x08) != 0)
                {
                    displayShift += (v & 0x04) != 0 ? -1 : 1;
                }
                else
                {
                    Advance2((v & 0x04) != 0);
                }
            }
            else if((v & 0x08) != 0)
            {
                DisplayOn = (v & 0x04) != 0;
                CursorOn = (v & 0x02) != 0;
                Blink = (v & 0x01) != 0;
            }
            else if((v & 0x04) != 0)
            {
                increment = (v & 0x02) != 0;
                shiftDisplay = (v & 0x01) != 0;
            }
            else if((v & 0x02) != 0)
            {
                address = 0;
                cgramMode = false;
                displayShift = 0;
            }
            else if((v & 0x01) != 0)
            {
                for(var i = 0; i < ddram.Length; i++)
                {
                    ddram[i] = 0x20;
                }
                address = 0;
                cgramMode = false;
                displayShift = 0;
                increment = true;
            }
        }

        private void Advance2(bool right)
        {
            var saved = increment;
            increment = right;
            Advance();
            increment = saved;
        }

        private readonly byte[] ddram = new byte[80];
        private readonly byte[] cgram = new byte[64];
        private int address, displayShift;
        private bool cgramMode, increment, shiftDisplay, twoLines, nibblePending;
        private byte nibbleHigh, lastRead;
    }

    /// <summary>
    /// HD44780 character LCD (16x2, 20x4) on GPIO pins: input 0 RS, 1 RW (unconnected = write), 2 E, 3-10 D0-D7
    /// (4-bit wiring uses D4-D7 = inputs 7-10). Data are latched on the falling edge of E. <see cref="Text"/>
    /// shows the visible characters (custom characters as their codes 0-7).
    /// </summary>
    public class HD44780 : IGPIOReceiver, IDisplayFrameSource
    {
        public HD44780(IMachine machine, int columns = 16, int rows = 2)
        {
            Controller = new HD44780Controller(columns, rows);
        }

        public HD44780Controller Controller { get; }

        public int FrameWidth => Controller.DotsWide;

        public int FrameHeight => Controller.DotsHigh;

        public bool FrameIsGrey => true;

        public byte[] RenderFrame() => Controller.RenderDots();

        public string Text => Controller.Text;

        public string Line(int row) => Controller.Line(row);

        public bool DisplayOn => Controller.DisplayOn;

        public void Reset()
        {
            Controller.Reset();
            pins = 0;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number > 10)
            {
                return;
            }
            var before = pins;
            pins = value ? pins | (1 << number) : pins & ~(1 << number);
            if(number == 2 && (before & 4) != 0 && !value)
            {
                Controller.Strobe((pins & 1) != 0, (pins & 2) != 0, (byte)(pins >> 3));
            }
        }

        private int pins;
    }

    /// <summary>
    /// HD44780 LCD with a PCF8574 I2C backpack (the LiquidCrystal_I2C wiring: P0 RS, P1 RW, P2 E, P3 backlight,
    /// P4-P7 D4-D7), at address 0x27 (PCF8574T) or 0x3F (PCF8574AT). Each byte written sets the port; E falling
    /// latches into the controller. Reading returns the port.
    /// </summary>
    public class LCD_PCF8574 : II2CPeripheral, IDisplayFrameSource
    {
        public LCD_PCF8574(IMachine machine, int columns = 16, int rows = 2)
        {
            Controller = new HD44780Controller(columns, rows);
        }

        public HD44780Controller Controller { get; }

        public string Text => Controller.Text;

        public string Line(int row) => Controller.Line(row);

        public bool Backlight => (port & 0x08) != 0;

        public int FrameWidth => Controller.DotsWide;

        public int FrameHeight => Controller.DotsHigh;

        public bool FrameIsGrey => true;

        public byte[] RenderFrame() => Controller.RenderDots();

        public bool DisplayOn => Controller.DisplayOn;

        /// <summary>The PCF8574 port as last written.</summary>
        public byte Port => port;

        /// <summary>Bytes written over I2C.</summary>
        public int BytesWritten { get; private set; }

        public void Reset()
        {
            Controller.Reset();
            port = 0xFF;
            BytesWritten = 0;
        }

        public void Write(byte[] data)
        {
            foreach(var b in data)
            {
                BytesWritten++;
                var before = port;
                port = b;
                if((before & 0x04) != 0 && (b & 0x04) == 0)
                {
                    Controller.Strobe((b & 1) != 0, (b & 2) != 0, (byte)(b & 0xF0));
                }
            }
        }

        public byte[] Read(int count = 1)
        {
            return Enumerable.Repeat(port, count).ToArray();
        }

        public void FinishTransmission()
        {
        }

        private byte port = 0xFF;
    }
}
