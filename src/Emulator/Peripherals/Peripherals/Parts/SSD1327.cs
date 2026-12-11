//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Solomon Systech SSD1327, 128x128 OLED with 16 grey levels (the 1.5 inch grey modules). I2C (address 0x3C or
    /// 0x3D, a control byte before the bytes: Co bit 7, D/C bit 6) or 4-wire SPI (GPIO input 0 is D/C: low for
    /// commands and their parameters, high for display data).
    /// <list type="bullet">
    /// <item>GDDRAM: 64 columns x 128 rows of bytes, two pixels per byte, the high nibble on the lower segment
    /// (nibble remap A0 bit 1 exchanges them). Column address 15 (start, end), row address 75; data fills the
    /// window row by row, or column by column with A0 bit 2.</item>
    /// <item>Rows as the chip scans them (<see cref="OledScan"/>): multiplex A8, start line A1, display offset A2,
    /// COM remap A0 bit 4, COM split odd/even A0 bit 6. Columns: column remap A0 bit 0 reverses the segments.
    /// The glass is wired for remap 0x51 (column remap, COM remap, COM split), what the drivers of these modules
    /// send; reset is 0x00, which shows the picture mirrored and interleaved, as the real module does.</item>
    /// <item>Display modes A4 normal, A5 all on (level 15), A6 all off, A7 inverse; off/on AE/AF. Contrast 81,
    /// phase B1, clock B3, second pre-charge B6, grey table B8, linear table B9, pre-charge voltage BC, VCOMH BE,
    /// function select A and B (AB, D5), lock FD and scrolling 26/27/2E/2F are accepted; the grey table does not
    /// change the frame (levels are linear here).</item>
    /// </list>
    /// </summary>
    public class SSD1327 : II2CPeripheral, ISPIPeripheral, IGPIOReceiver, Video.IDisplayFrameSource
    {
        public SSD1327(IMachine machine, int width = 128, int height = 128, int columnOffset = 0)
        {
            Width = width;
            Height = height;
            this.columnOffset = columnOffset;
            Reset();
        }

        public int Width { get; }
        public int Height { get; }
        public bool DisplayOn { get; private set; }
        public int Contrast { get; private set; }
        public byte Remap => remap;

        public void Reset()
        {
            Array.Clear(ram, 0, ram.Length);
            command.Clear();
            DisplayOn = false;
            Contrast = 0x7F;
            columnStart = column = 0;
            columnEnd = 63;
            rowStart = row = 0;
            rowEnd = 127;
            remap = 0;
            startLine = 0;
            displayOffset = 0;
            mux = 127;
            displayMode = 0xA4;
            dc = false;
        }

        // ---- I2C: a control byte (Co bit 7, D/C bit 6), then commands or data ----

        public void Write(byte[] data)
        {
            var i = 0;
            while(i < data.Length)
            {
                var control = data[i++];
                var isData = (control & 0x40) != 0;
                if((control & 0x80) != 0)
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
            return new byte[count];
        }

        public void FinishTransmission()
        {
        }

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

        public int FrameWidth => Width;
        public int FrameHeight => Height;
        public bool FrameIsGrey => true;

        public byte[] RenderFrame()
        {
            var frame = new byte[Width * Height];
            for(var y = 0; y < Height; y++)
            {
                for(var x = 0; x < Width; x++)
                {
                    frame[y * Width + x] = (byte)(Pixel(x, y) * 17);
                }
            }
            return frame;
        }

        /// <summary>Grey level 0-15 that glass dot (x, y) shows.</summary>
        public int Pixel(int x, int y)
        {
            if(!DisplayOn || x < 0 || y < 0 || x >= Width || y >= Height)
            {
                return 0;
            }
            var r = OledScan.RamRow(y, Height, 128, true, true, false, mux + 1, (remap & 0x40) != 0, (remap & 0x10) != 0,
                false, displayOffset, startLine, 128);
            if(r < 0)
            {
                return 0;
            }
            switch(displayMode)
            {
            case 0xA5:
                return 15;
            case 0xA6:
                return 0;
            }
            // the glass is wired with column remap on: glass x is segment 127 - x
            var segment = 127 - (columnOffset * 2 + x);
            if((remap & 0x01) != 0)
            {
                segment = 127 - segment;
            }
            var value = ram[r * 64 + segment / 2];
            var high = (segment & 1) == 0;
            if((remap & 0x02) != 0)
            {
                high = !high;
            }
            var level = high ? value >> 4 : value & 0x0F;
            return displayMode == 0xA7 ? 15 - level : level;
        }

        private void Byte(bool isData, byte value)
        {
            if(isData)
            {
                WriteData(value);
                return;
            }
            command.Add(value);
            if(!Parameters.TryGetValue(command[0], out var needed))
            {
                needed = 0;
            }
            if(command.Count < needed + 1)
            {
                return;
            }
            Execute(command);
            command.Clear();
        }

        private void Execute(List<byte> c)
        {
            switch(c[0])
            {
            case 0x15:
                columnStart = column = c[1] & 0x3F;
                columnEnd = c[2] & 0x3F;
                break;
            case 0x75:
                rowStart = row = c[1] & 0x7F;
                rowEnd = c[2] & 0x7F;
                break;
            case 0x81: Contrast = c[1]; break;
            case 0xA0: remap = c[1]; break;
            case 0xA1: startLine = c[1] & 0x7F; break;
            case 0xA2: displayOffset = c[1] & 0x7F; break;
            case 0xA8: mux = Math.Max(15, c[1] & 0x7F); break;
            case 0xA4: case 0xA5: case 0xA6: case 0xA7: displayMode = c[0]; break;
            case 0xAE: DisplayOn = false; break;
            case 0xAF: DisplayOn = true; break;
            }
        }

        private void WriteData(byte value)
        {
            ram[row * 64 + column] = value;
            if((remap & 0x04) != 0)
            {
                if(row++ >= rowEnd)
                {
                    row = rowStart;
                    if(column++ >= columnEnd)
                    {
                        column = columnStart;
                    }
                }
            }
            else if(column++ >= columnEnd)
            {
                column = columnStart;
                if(row++ >= rowEnd)
                {
                    row = rowStart;
                }
            }
        }

        private static readonly Dictionary<byte, int> Parameters = new Dictionary<byte, int>
        {
            { 0x15, 2 }, { 0x75, 2 }, { 0x81, 1 }, { 0xA0, 1 }, { 0xA1, 1 }, { 0xA2, 1 }, { 0xA8, 1 }, { 0xAB, 1 },
            { 0xB1, 1 }, { 0xB3, 1 }, { 0xB6, 1 }, { 0xB8, 15 }, { 0xBC, 1 }, { 0xBE, 1 }, { 0xD5, 1 }, { 0xFD, 1 },
            { 0x26, 7 }, { 0x27, 7 },
        };

        private readonly byte[] ram = new byte[64 * 128];
        private readonly List<byte> command = new List<byte>();
        private readonly int columnOffset;
        private int columnStart, columnEnd, rowStart, rowEnd, column, row, startLine, displayOffset, mux;
        private byte remap, displayMode;
        private bool dc;
    }
}
