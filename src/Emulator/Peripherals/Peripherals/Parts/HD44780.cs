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
    public class HD44780 : IGPIOReceiver
    {
        public HD44780(IMachine machine, int columns = 16, int rows = 2)
        {
            Controller = new HD44780Controller(columns, rows);
        }

        public HD44780Controller Controller { get; }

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
    public class LCD_PCF8574 : II2CPeripheral
    {
        public LCD_PCF8574(IMachine machine, int columns = 16, int rows = 2)
        {
            Controller = new HD44780Controller(columns, rows);
        }

        public HD44780Controller Controller { get; }

        public string Text => Controller.Text;

        public string Line(int row) => Controller.Line(row);

        public bool Backlight => (port & 0x08) != 0;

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
