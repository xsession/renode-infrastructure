//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Video
{
    /// <summary>
    /// A colour TFT module with a MIPI DBI controller on 4-wire SPI (ILI9341, ILI9486, ILI9488, ST7735S, ST7789,
    /// GC9A01): the controller's frame memory, and the glass wired to part of it.
    /// <list type="bullet">
    /// <item>Frame memory <paramref name="ramWidth"/> x <paramref name="ramHeight"/> (132 x 162 on the ST7735S,
    /// 240 x 320 on the ST7789). The glass (<paramref name="width"/> x <paramref name="height"/>) shows the part that
    /// starts at <paramref name="columnOffset"/>, <paramref name="rowOffset"/> as seen with the module upright:
    /// exactly the column and row offsets a driver adds in its upright rotation. <paramref name="mirrorX"/> and
    /// <paramref name="mirrorY"/> say that the upright rotation needs MX and MY (the glass is mounted that way
    /// round). In other rotations the offsets come out as the real module needs them, e.g. 80 rows on a 240 x 240
    /// ST7789 turned by 180 degrees.</item>
    /// <item>Memory access control 36: MV exchanges the column and page counters, then MX reverses the memory
    /// column and MY the memory row. BGR (bit 3): <paramref name="bgrGlass"/> modules have a BGR colour filter and
    /// show the right colours with the bit set; without it red and blue change places (and the other way round on
    /// RGB glass).</item>
    /// <item>Pixel format 3A: 16 bits (RGB565, high byte first) or 18 bits (three bytes, six bits each at the top).
    /// Column and page address 2A/2B, memory write 2C and continue 3C (the window wraps), vertical scrolling
    /// definition 33 and start address 37, normal mode 13, idle mode 38/39 (eight colours), inversion 20/21,
    /// display off/on 28/29, sleep 10/11, software reset 01. <paramref name="invertedGlass"/> is an IPS glass that
    /// shows the right colours only after inversion on (21), as the ST7789 and GC9A01 modules. While the display
    /// is off or asleep the glass shows its blank colour: white on a normally-white (TN) glass, black on IPS.</item>
    /// <item>Reads (the master clocks dummy bytes with D/C high): 04 ID, 09 status, 0A power mode, 0B memory access
    /// control, 0C pixel format, DA-DC ID bytes, D3 ID4 (ILI93xx). Other commands are taken and their parameters
    /// dropped. GPIO input 0 is D/C; without it the model guesses from the commands. <paramref name="round"/>:
    /// a round glass (GC9A01): the corners have no dots.</item>
    /// </list>
    /// </summary>
    public class MipiTftPanel : ISPIPeripheral, IPeripheral, IGPIOReceiver, IDisplayFrameSource
    {
        public MipiTftPanel(int width = 240, int height = 320, int ramWidth = 0, int ramHeight = 0, int columnOffset = 0,
            int rowOffset = 0, bool mirrorX = false, bool mirrorY = false, bool bgrGlass = false, bool invertedGlass = false,
            bool round = false, uint id = 0)
        {
            Width = width;
            Height = height;
            RamWidth = ramWidth > 0 ? ramWidth : width;
            RamHeight = ramHeight > 0 ? ramHeight : height;
            this.columnOffset = columnOffset;
            this.rowOffset = rowOffset;
            this.mirrorX = mirrorX;
            this.mirrorY = mirrorY;
            this.bgrGlass = bgrGlass;
            this.invertedGlass = invertedGlass;
            this.round = round;
            this.id = id;
            memory = new byte[RamWidth * RamHeight * 3];
            Reset();
        }

        public int Width { get; }
        public int Height { get; }
        public int RamWidth { get; }
        public int RamHeight { get; }

        public void Reset()
        {
            dataMode = false;
            currentCommand = 0;
            column = page = columnStart = pageStart = parameters = pixelBytes = 0;
            madctl = 0;
            colmod = 0x66;                              // 18 bits per pixel after reset
            inverted = idle = scrolling = false;
            columnEnd = Columns - 1;
            pageEnd = Pages - 1;
            topFixed = 0;
            scrollArea = RamHeight;
            bottomFixed = 0;
            scrollStart = 0;
            displayOn = false;
            sleepMode = true;
            readQueue.Clear();
            Array.Clear(memory, 0, memory.Length);
        }

        public void FinishTransmission()
        {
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
                Command(data);
                return 0;
            }
            if(readQueue.Count > 0)
            {
                return readQueue.Dequeue();
            }
            Parameter(data);
            return 0;
        }

        private void Command(byte data)
        {
            currentCommand = data;
            parameters = 0;
            dataMode = false;
            readQueue.Clear();
            switch(data)
            {
            case 0x01: Reset(); break;
            case 0x11: sleepMode = false; break;
            case 0x10: sleepMode = true; break;
            case 0x13: scrolling = false; break;
            case 0x12: scrolling = false; break;
            case 0x20: inverted = false; break;
            case 0x21: inverted = true; break;
            case 0x38: idle = false; break;
            case 0x39: idle = true; break;
            case 0x29: displayOn = true; this.Log(LogLevel.Debug, "Display ON"); break;
            case 0x28: displayOn = false; break;
            case 0x2C: column = columnStart; page = pageStart; pixelBytes = 0; dataMode = true; break;
            case 0x3C: pixelBytes = 0; dataMode = true; break;
            case 0x04: Reply(0, (byte)(id >> 16), (byte)(id >> 8), (byte)id); break;
            case 0x09: Reply(0, (byte)((displayOn ? 0x04 : 0) | (sleepMode ? 0 : 0x80)), (byte)(colmod & 0x77), 0, 0); break;
            case 0x0A: Reply(0, (byte)(0x08 | (displayOn ? 0x04 : 0) | (sleepMode ? 0 : 0x10) | (idle ? 0x40 : 0))); break;
            case 0x0B: Reply(0, madctl); break;
            case 0x0C: Reply(0, colmod); break;
            case 0xDA: Reply(0, (byte)(id >> 16)); break;
            case 0xDB: Reply(0, (byte)(id >> 8)); break;
            case 0xDC: Reply(0, (byte)id); break;
            case 0xD3: Reply(0, 0, (byte)(id >> 8), (byte)id); break;
            default: dataMode = true; break;            // parameters follow, or none
            }
        }

        private void Reply(params byte[] bytes)
        {
            foreach(var b in bytes)
            {
                readQueue.Enqueue(b);
            }
            dataMode = true;
        }

        private void Parameter(byte data)
        {
            switch(currentCommand)
            {
            case 0x2C:
            case 0x3C:
                WritePixelByte(data);
                return;
            case 0x2A:                                  // CASET: start and end column, 16 bits each
            case 0x2B:                                  // RASET (PASET): start and end page
                windowBytes[parameters & 3] = data;
                if(++parameters == 4)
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
                return;
            case 0x33:                                  // VSCRDEF: top fixed, scroll area, bottom fixed
                scrollBytes[parameters % 6] = data;
                if(++parameters == 6)
                {
                    topFixed = (scrollBytes[0] << 8) | scrollBytes[1];
                    scrollArea = (scrollBytes[2] << 8) | scrollBytes[3];
                    bottomFixed = (scrollBytes[4] << 8) | scrollBytes[5];
                    dataMode = false;
                }
                return;
            case 0x37:                                  // VSCRSADD: the first memory row of the scroll area
                scrollBytes[parameters & 1] = data;
                if(++parameters == 2)
                {
                    scrollStart = (scrollBytes[0] << 8) | scrollBytes[1];
                    scrolling = true;
                    dataMode = false;
                }
                return;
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
                return;
            case 0x3A:
                if(parameters++ == 0)
                {
                    colmod = data;
                }
                dataMode = false;
                return;
            default:
                if(!dcUsed)
                {
                    dataMode = false;                   // guessing: one parameter byte
                }
                return;
            }
        }

        private void WritePixelByte(byte data)
        {
            pixel[pixelBytes++] = data;
            if(pixelBytes < BytesPerPixel)
            {
                return;
            }
            pixelBytes = 0;
            byte a, b, c;                               // six bits each, in the order sent
            if(BytesPerPixel == 3)
            {
                a = (byte)(pixel[0] >> 2);
                b = (byte)(pixel[1] >> 2);
                c = (byte)(pixel[2] >> 2);
            }
            else
            {
                var v = (pixel[0] << 8) | pixel[1];
                int a5 = (v >> 11) & 0x1F, c5 = v & 0x1F;
                a = (byte)((a5 << 1) | (a5 >> 4));
                b = (byte)((v >> 5) & 0x3F);
                c = (byte)((c5 << 1) | (c5 >> 4));
            }
            // address counter (column, page) -> memory (column, row)
            int memoryColumn = Exchange ? page : column, memoryRow = Exchange ? column : page;
            if((madctl & 0x40) != 0)
            {
                memoryColumn = RamWidth - 1 - memoryColumn;
            }
            if((madctl & 0x80) != 0)
            {
                memoryRow = RamHeight - 1 - memoryRow;
            }
            if(memoryColumn >= 0 && memoryColumn < RamWidth && memoryRow >= 0 && memoryRow < RamHeight)
            {
                var index = (memoryRow * RamWidth + memoryColumn) * 3;
                memory[index] = a;
                memory[index + 1] = b;
                memory[index + 2] = c;
            }
            if(column < columnEnd)
            {
                column++;
                return;
            }
            column = columnStart;
            page = page < pageEnd ? page + 1 : pageStart;
        }

        private int BytesPerPixel => (colmod & 0x07) == 0x05 ? 2 : 3;

        public bool DisplayOn => displayOn;
        public bool Sleeping => sleepMode;

        /// <summary>The last value written to memory access control (0x36).</summary>
        public byte MemoryAccessControl => madctl;

        public byte PixelFormat => colmod;

        public int FrameWidth => Width;
        public int FrameHeight => Height;
        public bool FrameIsGrey => false;

        /// <summary>The glass as R, G, B bytes, <see cref="Width"/> x <see cref="Height"/>, for <see cref="DisplayFrame"/>.</summary>
        public byte[] RenderFrame()
        {
            var frame = new byte[Width * Height * 3];
            var blank = !displayOn || sleepMode;
            var swap = ((madctl & 0x08) != 0) != bgrGlass;
            var invert = inverted != invertedGlass;
            for(var y = 0; y < Height; y++)
            {
                var gate = rowOffset + y;
                var memoryRow = Scrolled(mirrorY ? RamHeight - 1 - gate : gate);
                for(var x = 0; x < Width; x++)
                {
                    var o = (y * Width + x) * 3;
                    if(round && !InsideCircle(x, y))
                    {
                        continue;
                    }
                    if(blank)
                    {
                        var level = invertedGlass ? (byte)0 : (byte)255;   // IPS: black; TN: white
                        frame[o] = frame[o + 1] = frame[o + 2] = level;
                        continue;
                    }
                    var source = columnOffset + x;
                    var memoryColumn = mirrorX ? RamWidth - 1 - source : source;
                    if(memoryColumn < 0 || memoryColumn >= RamWidth || memoryRow < 0 || memoryRow >= RamHeight)
                    {
                        continue;
                    }
                    var i = (memoryRow * RamWidth + memoryColumn) * 3;
                    int r = memory[i], g = memory[i + 1], b = memory[i + 2];
                    if(swap)
                    {
                        var t = r; r = b; b = t;
                    }
                    if(invert)
                    {
                        r = 63 - r; g = 63 - g; b = 63 - b;
                    }
                    if(idle)
                    {
                        r = (r & 0x20) != 0 ? 63 : 0; g = (g & 0x20) != 0 ? 63 : 0; b = (b & 0x20) != 0 ? 63 : 0;
                    }
                    frame[o] = (byte)((r << 2) | (r >> 4));
                    frame[o + 1] = (byte)((g << 2) | (g >> 4));
                    frame[o + 2] = (byte)((b << 2) | (b >> 4));
                }
            }
            return frame;
        }

        private bool InsideCircle(int x, int y)
        {
            double dx = x + 0.5 - Width / 2.0, dy = y + 0.5 - Height / 2.0, r = Math.Min(Width, Height) / 2.0;
            return dx * dx + dy * dy <= r * r;
        }

        // vertical scrolling moves the rows of the scroll area in the memory's own row order
        private int Scrolled(int memoryRow)
        {
            if(!scrolling || scrollArea <= 0 || memoryRow < topFixed || memoryRow >= topFixed + scrollArea)
            {
                return memoryRow;
            }
            var shift = scrollStart - topFixed;
            return topFixed + ((memoryRow - topFixed + shift) % scrollArea + scrollArea) % scrollArea;
        }

        private bool Exchange => (madctl & 0x20) != 0;
        private int Columns => Exchange ? RamHeight : RamWidth;
        private int Pages => Exchange ? RamWidth : RamHeight;

        private readonly byte[] memory;
        private readonly byte[] pixel = new byte[3];
        private readonly byte[] windowBytes = new byte[4];
        private readonly byte[] scrollBytes = new byte[6];
        private readonly Queue<byte> readQueue = new Queue<byte>();
        private readonly int columnOffset, rowOffset;
        private readonly bool mirrorX, mirrorY, bgrGlass, invertedGlass, round;
        private readonly uint id;
        private bool dataMode;
        private byte currentCommand, madctl, colmod;
        private int column, page, columnStart, pageStart, parameters, pixelBytes;
        private int columnEnd, pageEnd, topFixed, scrollArea, bottomFixed, scrollStart;
        private bool dcPin, dcUsed, inverted, idle, scrolling;
        private bool displayOn;
        private bool sleepMode = true;
    }
}
