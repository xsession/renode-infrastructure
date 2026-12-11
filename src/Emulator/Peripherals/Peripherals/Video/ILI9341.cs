//
// Copyright (c) 2010-2026 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Video
{
    /// <summary>
    /// Ilitek ILI9341, 240 x 320 TFT controller on SPI, with the glass of the usual 2.2 to 3.2 inch modules.
    /// The frame memory is kept in glass coordinates: column 0, row 0 is the top left dot of the portrait glass seen
    /// from the front with the flex cable at the bottom. Memory access control (0x36) maps the address counter onto
    /// it as the chip does: MV (bit 5) exchanges column and row, then MX (bit 6) and MY (bit 7) set the direction
    /// along the glass columns and rows. On these modules the picture is upright with MX set (0x48, what the Arduino
    /// libraries send for rotation 0); with the reset value 0x00 it is mirrored left to right, as on the real part.
    /// BGR (bit 3) tells the chip the colour filter order of the glass, which is BGR here: without the bit red and
    /// blue are exchanged. Also modelled: column and page address (0x2A, 0x2B, limits follow MV), memory write and
    /// continue (0x2C, 0x3C), pixel format (0x3A: 16 bits, or 18 bits as three bytes), inversion (0x20, 0x21),
    /// display on and off (0x28, 0x29), sleep (0x10, 0x11), software reset (0x01). Other commands are accepted and
    /// their parameters dropped. D/C is GPIO input 0; without it the model guesses from the commands.
    /// </summary>
    public class ILI9341 : ISPIPeripheral, IPeripheral, IGPIOReceiver, IDisplayFrameSource
    {
        public ILI9341()
        {
            memory = new byte[Width * Height * 3];
            Reset();
        }

        public void Reset()
        {
            dataMode = false;
            currentCommand = 0;
            column = page = columnStart = pageStart = parameters = pixelBytes = 0;
            madctl = 0;
            bytesPerPixel = 2;
            inverted = false;
            columnEnd = Width - 1;
            pageEnd = Height - 1;
            displayOn = false;
            sleepMode = true;
            Array.Clear(memory, 0, memory.Length);
        }

        public void FinishTransmission()
        {
            // CS deasserted
        }

        /// <summary>D/C (GPIO 0): low = command, high = data. Without it the model guesses from the commands.</summary>
        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                dcPin = value;
                dcUsed = true;
            }
        }

        public byte Transmit(byte data)
        {
            var command = dcUsed ? !dcPin : !dataMode;
            if(command)
            {
                currentCommand = data;
                parameters = 0;
                dataMode = false;
                switch(data)
                {
                    case 0x01: Reset(); break; // Software reset
                    case 0x11: sleepMode = false; break; // Sleep out
                    case 0x10: sleepMode = true; break;  // Sleep in
                    case 0x20: inverted = false; break;
                    case 0x21: inverted = true; break;
                    case 0x29: displayOn = true; this.Log(LogLevel.Debug, "Display ON"); break;
                    case 0x28: displayOn = false; break;
                    case 0x2C: column = columnStart; page = pageStart; pixelBytes = 0; dataMode = true; break; // Memory write
                    case 0x3C: pixelBytes = 0; dataMode = true; break; // Memory write continue
                    case 0x2A: case 0x2B: case 0x36: case 0x3A: dataMode = true; break; // parameters follow
                }
                return 0;
            }
            switch(currentCommand)
            {
            case 0x2C:
            case 0x3C:
                WritePixelByte(data);
                break;
            case 0x2A:                                  // CASET: start and end column, 16 bits each
            case 0x2B:                                  // PASET: start and end page (row)
                windowBytes[parameters & 3] = data;
                parameters++;
                if(parameters == 4)
                {
                    var first = (windowBytes[0] << 8) | windowBytes[1];
                    var last = (windowBytes[2] << 8) | windowBytes[3];
                    if(currentCommand == 0x2A)
                    {
                        columnStart = Math.Min(first, Columns - 1);
                        columnEnd = Math.Min(last, Columns - 1);
                    }
                    else
                    {
                        pageStart = Math.Min(first, Pages - 1);
                        pageEnd = Math.Min(last, Pages - 1);
                    }
                    dataMode = false;
                }
                break;
            case 0x36:
                if(parameters++ == 0)
                {
                    madctl = data;
                    // the address window is in the exchanged coordinates from now on; keep it inside
                    columnStart = Math.Min(columnStart, Columns - 1);
                    columnEnd = Math.Min(columnEnd, Columns - 1);
                    pageStart = Math.Min(pageStart, Pages - 1);
                    pageEnd = Math.Min(pageEnd, Pages - 1);
                }
                dataMode = false;
                break;
            case 0x3A:
                if(parameters++ == 0)
                {
                    bytesPerPixel = (data & 0x07) == 0x06 ? 3 : 2;
                }
                dataMode = false;
                break;
            default:
                if(!dcUsed)
                {
                    dataMode = false;                   // guessing: one parameter byte
                }
                break;
            }
            return 0;
        }

        private void WritePixelByte(byte data)
        {
            pixel[pixelBytes++] = data;
            if(pixelBytes < bytesPerPixel)
            {
                return;
            }
            pixelBytes = 0;
            byte r, g, b;
            if(bytesPerPixel == 3)                      // 18 bits: six bits in the top of each byte
            {
                r = Six(pixel[0] >> 2);
                g = Six(pixel[1] >> 2);
                b = Six(pixel[2] >> 2);
            }
            else                                        // RGB565, high byte first
            {
                var v = (pixel[0] << 8) | pixel[1];
                int r5 = (v >> 11) & 0x1F, g6 = (v >> 5) & 0x3F, b5 = v & 0x1F;
                r = (byte)((r5 << 3) | (r5 >> 2));
                g = Six(g6);
                b = (byte)((b5 << 3) | (b5 >> 2));
            }
            // address counter (column, page) -> glass dot (x, y)
            int alongColumns = Exchange ? page : column, alongRows = Exchange ? column : page;
            var x = (madctl & 0x40) != 0 ? alongColumns : Width - 1 - alongColumns;
            var y = (madctl & 0x80) != 0 ? Height - 1 - alongRows : alongRows;
            if(x >= 0 && x < Width && y >= 0 && y < Height)
            {
                var index = (y * Width + x) * 3;
                memory[index] = r;
                memory[index + 1] = g;
                memory[index + 2] = b;
            }
            if(column < columnEnd)
            {
                column++;
                return;
            }
            column = columnStart;
            page = page < pageEnd ? page + 1 : pageStart;
        }

        private static byte Six(int v) => (byte)(((v & 0x3F) << 2) | ((v & 0x3F) >> 4));

        public bool DisplayOn => displayOn;

        /// <summary>The last value written to memory access control (0x36).</summary>
        public byte MemoryAccessControl => madctl;

        public int FrameWidth => Width;

        public int FrameHeight => Height;

        public bool FrameIsGrey => false;

        /// <summary>The glass as R, G, B bytes, portrait, 240 wide (black while the display is off or asleep), for
        /// <see cref="DisplayFrame"/>.</summary>
        public byte[] RenderFrame()
        {
            var frame = new byte[Width * Height * 3];
            if(!displayOn || sleepMode)
            {
                return frame;
            }
            var bgr = (madctl & 0x08) != 0;
            for(var i = 0; i < memory.Length; i += 3)
            {
                byte r = memory[i], g = memory[i + 1], b = memory[i + 2];
                if(!bgr)                                // the glass is BGR: without the bit red and blue change places
                {
                    var t = r; r = b; b = t;
                }
                if(inverted)
                {
                    r = (byte)~r; g = (byte)~g; b = (byte)~b;
                }
                frame[i] = r;
                frame[i + 1] = g;
                frame[i + 2] = b;
            }
            return frame;
        }

        public int Width => 240;
        public int Height => 320;

        private bool Exchange => (madctl & 0x20) != 0;
        private int Columns => Exchange ? Height : Width;
        private int Pages => Exchange ? Width : Height;

        private readonly byte[] memory;
        private readonly byte[] pixel = new byte[3];
        private bool dataMode;
        private byte currentCommand, madctl;
        private int column, page, columnStart, pageStart, parameters, pixelBytes, bytesPerPixel;
        private int columnEnd = 239, pageEnd = 319;
        private bool dcPin, dcUsed, inverted;
        private readonly byte[] windowBytes = new byte[4];
        private bool displayOn;
        private bool sleepMode = true;
    }
}
