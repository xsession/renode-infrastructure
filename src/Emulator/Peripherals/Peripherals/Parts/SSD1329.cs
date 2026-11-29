//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;
using System.Collections.Generic;
using System.Text;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// SSD1329 OLED controller with 16 grey levels, as on the RIT P14201 128x96 panel of the EK-LM3S2965
    /// (RIT128x96x4 driver). 4-wire SPI: bytes are commands while the D/C input (GPIO input 0) is low, display data
    /// while it is high.
    /// <list type="bullet">
    /// <item>GDDRAM: 64 columns x 128 rows of bytes, two pixels per byte (the left one in the high nibble).
    /// Column address 0x15 (start, end), row address 0x75 (start, end); data fills the window, column first or
    /// row first as remap 0xA0 bit 2 says.</item>
    /// <item>Other commands are kept with their parameters: contrast 0x81, current 0x82, icons 0x94, remap 0xA0,
    /// start line 0xA1, offset 0xA2, display modes 0xA4-0xA7 (all on, all off, inverse), multiplex 0xA8, off / on
    /// 0xAE / 0xAF, phase 0xB1, row period 0xB2, clock 0xB3, grey table 0xB8 (15 levels), 0xBB, pre-charge 0xBC,
    /// VCOMH 0xBE, NOP 0xE3, command lock 0xFD.</item>
    /// <item><see cref="Pixel"/> (0-15), <see cref="LitPixels"/>, <see cref="Render"/> (text art) and
    /// <see cref="Text"/> (5x7 characters read back from the panel, after <see cref="LoadFont"/>) show the panel.</item>
    /// </list>
    /// </summary>
    public class SSD1329 : ISPIPeripheral, IGPIOReceiver, IPeripheral, Video.IDisplayFrameSource
    {
        public SSD1329(int width = 128, int height = 96)
        {
            Width = width;
            Height = height;
            ram = new byte[Rows, Columns];
            Reset();
        }

        public int Width { get; }

        public int Height { get; }

        public bool DisplayOn { get; private set; }

        public int Contrast { get; private set; }

        /// <summary>Data bytes written since reset.</summary>
        public int DataBytes { get; private set; }

        public void Reset()
        {
            Array.Clear(ram, 0, ram.Length);
            command.Clear();
            dataMode = false;
            DisplayOn = false;
            Contrast = 0x80;
            columnStart = 0;
            columnEnd = Columns - 1;
            rowStart = 0;
            rowEnd = Rows - 1;
            column = 0;
            row = 0;
            remap = 0;
            displayMode = 0xA4;
            DataBytes = 0;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                dataMode = value;
            }
        }

        public byte Transmit(byte data)
        {
            if(dataMode)
            {
                WriteData(data);
            }
            else
            {
                Command(data);
            }
            return 0;
        }

        public void FinishTransmission()
        {
        }

        public int FrameWidth => Width;

        public int FrameHeight => Height;

        public bool FrameIsGrey => true;

        /// <summary>The panel as grey bytes (0-255), for <see cref="Video.DisplayFrame"/>.</summary>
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

        /// <summary>Grey level 0-15 of pixel (x, y) as the panel shows it.</summary>
        public int Pixel(int x, int y)
        {
            if(x < 0 || y < 0 || x >= Width || y >= Height || !DisplayOn)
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
            var value = ram[y, x / 2];
            var level = (x & 1) == 0 ? value >> 4 : value & 0xF;
            return displayMode == 0xA7 ? 15 - level : level;
        }

        public int LitPixels
        {
            get
            {
                var count = 0;
                for(var y = 0; y < Height; y++)
                {
                    for(var x = 0; x < Width; x++)
                    {
                        count += Pixel(x, y) > 0 ? 1 : 0;
                    }
                }
                return count;
            }
        }

        /// <summary>The panel as text: one character per pixel, darker to brighter " .:-=+*#".</summary>
        public string Render()
        {
            const string shades = " .:-=+*#";
            var text = new StringBuilder();
            for(var y = 0; y < Height; y++)
            {
                for(var x = 0; x < Width; x++)
                {
                    text.Append(shades[Pixel(x, y) / 2]);
                }
                text.AppendLine();
            }
            return text.ToString();
        }

        /// <summary>
        /// Reads back the text the RIT driver draws: 6-pixel cells (5 columns of a 5x7 glyph and a blank one) at
        /// x = <paramref name="x"/> + 6 i, rows <paramref name="y"/> to <paramref name="y"/> + 7. Unknown glyphs read '?'.
        /// </summary>
        public string Text(int x, int y, int characters)
        {
            var result = new StringBuilder();
            for(var i = 0; i < characters; i++)
            {
                var columns = new byte[5];
                for(var c = 0; c < 5; c++)
                {
                    for(var r = 0; r < 8; r++)
                    {
                        if(Pixel(x + 6 * i + c, y + r) > 0)
                        {
                            columns[c] |= (byte)(1 << r);
                        }
                    }
                }
                result.Append(glyphs.TryGetValue(Key(columns), out var ch) ? ch : '?');
            }
            return result.ToString().TrimEnd();
        }

        private static string Key(byte[] columns) => BitConverter.ToString(columns);

        private void Command(byte value)
        {
            command.Add(value);
            var opcode = command[0];
            if(!Parameters.TryGetValue(opcode, out var needed))
            {
                needed = 0;
            }
            if(command.Count < needed + 1)
            {
                return;
            }
            Execute(opcode);
            command.Clear();
        }

        private void Execute(byte opcode)
        {
            switch(opcode)
            {
            case 0x15:
                columnStart = Math.Min(command[1], (byte)(Columns - 1));
                columnEnd = Math.Min(command[2], (byte)(Columns - 1));
                column = columnStart;
                break;
            case 0x75:
                rowStart = Math.Min(command[1], (byte)(Rows - 1));
                rowEnd = Math.Min(command[2], (byte)(Rows - 1));
                row = rowStart;
                break;
            case 0x81:
                Contrast = command[1];
                break;
            case 0xA0:
                remap = command[1];
                break;
            case 0xA4:
            case 0xA5:
            case 0xA6:
            case 0xA7:
                displayMode = opcode;
                break;
            case 0xAE:
                DisplayOn = false;
                break;
            case 0xAF:
                DisplayOn = true;
                break;
            }
        }

        private void WriteData(byte value)
        {
            ram[row, column] = value;
            DataBytes++;
            if((remap & 0x04) != 0)
            {
                // vertical increment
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

        private bool dataMode;
        private int columnStart;
        private int columnEnd;
        private int rowStart;
        private int rowEnd;
        private int column;
        private int row;
        private byte remap;
        private byte displayMode;
        private readonly byte[,] ram;
        private readonly List<byte> command = new List<byte>();

        private const int Columns = 64;
        private const int Rows = 128;

        private static readonly Dictionary<byte, int> Parameters = new Dictionary<byte, int>
        {
            { 0x15, 2 }, { 0x75, 2 }, { 0x81, 1 }, { 0x82, 1 }, { 0x94, 1 }, { 0xA0, 1 }, { 0xA1, 1 }, { 0xA2, 1 },
            { 0xA8, 1 }, { 0xB1, 1 }, { 0xB2, 1 }, { 0xB3, 1 }, { 0xB8, 15 }, { 0xBB, 1 }, { 0xBC, 1 }, { 0xBE, 1 },
            { 0xFD, 1 },
        };

        /// <summary>
        /// Loads the 5x7 font <see cref="Text"/> recognizes from a C source with a font table (rows of five hex column
        /// bytes, ' ' first), e.g. the RIT128x96x4 driver's g_pucFont.
        /// </summary>
        public void LoadFont(string path)
        {
            glyphs.Clear();
            var source = System.IO.File.ReadAllText(path);
            var index = 0;
            foreach(System.Text.RegularExpressions.Match m in System.Text.RegularExpressions.Regex.Matches(source,
                @"\{\s*(0x[0-9a-fA-F]{2})\s*,\s*(0x[0-9a-fA-F]{2})\s*,\s*(0x[0-9a-fA-F]{2})\s*,\s*(0x[0-9a-fA-F]{2})\s*,\s*(0x[0-9a-fA-F]{2})\s*\}"))
            {
                var columns = new byte[5];
                for(var c = 0; c < 5; c++)
                {
                    columns[c] = Convert.ToByte(m.Groups[c + 1].Value, 16);
                }
                var key = Key(columns);
                if(!glyphs.ContainsKey(key))
                {
                    glyphs[key] = (char)(' ' + index);
                }
                index++;
            }
            this.Log(LogLevel.Info, "Font: {0} glyphs from {1}", glyphs.Count, path);
        }

        private readonly Dictionary<string, char> glyphs = new Dictionary<string, char>();
    }
}
