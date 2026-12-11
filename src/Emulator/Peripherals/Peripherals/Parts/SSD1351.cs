//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Solomon Systech SSD1351, 128x128 colour OLED (the 1.5 inch RGB modules), 4-wire SPI: GPIO input 0 is D/C,
    /// low for a command byte, high for its parameters and for pixel data after write RAM (5C).
    /// <list type="bullet">
    /// <item>GDDRAM 128 x 128 pixels of 18 bits. Column address 15 and row address 75 (start, end) set the window;
    /// 5C writes into it, row by row, or column by column with remap A0 bit 0. Colour depth A0 bits 7-6: 65k
    /// (two bytes, RGB565 order of the fields A-B-C) or 262k (three bytes of six bits); A0 bit 2 sends the fields
    /// to the sub-pixels in C-B-A order.</item>
    /// <item>Rows as the chip scans them (<see cref="OledScan"/>): multiplex CA, start line A1, display offset A2
    /// (reset 0x60), COM scan reverse A0 bit 4, odd/even split A0 bit 5. Column remap A0 bit 1. The glass is wired
    /// for remap 0x74 (65k, split, reverse scan, C-B-A), what the drivers of these modules send.</item>
    /// <item>Display modes A4 all off, A5 all on, A6 normal, A7 inverse; sleep AE/AF; command lock FD (0x16 locks,
    /// 0x12 unlocks; locked, only FD is taken). Function select AB, phase B1, clock B3, VSL B4, GPIO B5, second
    /// pre-charge B6, grey table B8/B9, pre-charge BB, VCOMH BE, contrast C1, master current C7 and scrolling are
    /// accepted; the currents do not dim the frame.</item>
    /// </list>
    /// </summary>
    public class SSD1351 : ISPIPeripheral, IGPIOReceiver, Video.IDisplayFrameSource
    {
        public SSD1351(IMachine machine, int width = 128, int height = 128)
        {
            Width = width;
            Height = height;
            Reset();
        }

        public int Width { get; }
        public int Height { get; }
        public bool DisplayOn { get; private set; }
        public byte Remap => remap;

        public void Reset()
        {
            Array.Clear(ram, 0, ram.Length);
            DisplayOn = false;
            remap = 0x40;
            startLine = 0;
            displayOffset = 0x60;
            mux = 127;
            displayMode = 0xA6;
            columnStart = column = 0;
            columnEnd = 127;
            rowStart = row = 0;
            rowEnd = 127;
            locked = false;
            command = -1;
            parameters.Clear();
            pixel.Clear();
            dc = false;
        }

        public byte Transmit(byte data)
        {
            if(!dc)
            {
                if(locked && data != 0xFD)
                {
                    command = -1;
                    return 0;
                }
                command = data;
                parameters.Clear();
                pixel.Clear();
                Execute();
                return 0;
            }
            if(command == 0x5C)
            {
                PixelByte(data);
            }
            else if(command >= 0)
            {
                parameters.Add(data);
                Execute();
            }
            return 0;
        }

        public void FinishTransmission()
        {
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                dc = value;
            }
        }

        public int FrameWidth => Width;
        public int FrameHeight => Height;
        public bool FrameIsGrey => false;

        public byte[] RenderFrame()
        {
            var frame = new byte[Width * Height * 3];
            if(!DisplayOn || displayMode == 0xA4)
            {
                return frame;
            }
            var swap = (remap & 0x04) == 0;              // the glass wants C-B-A: with A-B-C the fields land swapped
            for(var y = 0; y < Height; y++)
            {
                var r = OledScan.RamRow(y, 128, 128, true, true, false, mux + 1, (remap & 0x20) != 0, (remap & 0x10) != 0,
                    false, displayOffset, startLine, 128);
                for(var x = 0; x < Width; x++)
                {
                    var o = (y * Width + x) * 3;
                    if(displayMode == 0xA5)
                    {
                        frame[o] = frame[o + 1] = frame[o + 2] = 255;
                        continue;
                    }
                    if(r < 0)
                    {
                        continue;
                    }
                    var c = (remap & 0x02) != 0 ? 127 - x : x;
                    var i = (r * 128 + c) * 3;
                    int a = ram[i], b = ram[i + 1], cc = ram[i + 2];
                    if(swap)
                    {
                        var t = a; a = cc; cc = t;
                    }
                    if(displayMode == 0xA7)
                    {
                        a = 63 - a; b = 63 - b; cc = 63 - cc;
                    }
                    frame[o] = (byte)((a << 2) | (a >> 4));
                    frame[o + 1] = (byte)((b << 2) | (b >> 4));
                    frame[o + 2] = (byte)((cc << 2) | (cc >> 4));
                }
            }
            return frame;
        }

        private void Execute()
        {
            var n = parameters.Count;
            switch(command)
            {
            case 0x15:
                if(n == 2)
                {
                    columnStart = column = parameters[0] & 0x7F;
                    columnEnd = parameters[1] & 0x7F;
                }
                break;
            case 0x75:
                if(n == 2)
                {
                    rowStart = row = parameters[0] & 0x7F;
                    rowEnd = parameters[1] & 0x7F;
                }
                break;
            case 0x5C:
                column = columnStart;
                row = rowStart;
                break;
            case 0xA0: if(n == 1) { remap = parameters[0]; } break;
            case 0xA1: if(n == 1) { startLine = parameters[0] & 0x7F; } break;
            case 0xA2: if(n == 1) { displayOffset = parameters[0] & 0x7F; } break;
            case 0xCA: if(n == 1) { mux = Math.Max(15, parameters[0] & 0x7F); } break;
            case 0xA4: case 0xA5: case 0xA6: case 0xA7: displayMode = (byte)command; break;
            case 0xAE: DisplayOn = false; break;
            case 0xAF: DisplayOn = true; break;
            case 0xFD:
                if(n == 1)
                {
                    if(parameters[0] == 0x16)
                    {
                        locked = true;
                    }
                    else if(parameters[0] == 0x12)
                    {
                        locked = false;
                    }
                }
                break;
            }
        }

        private void PixelByte(byte data)
        {
            pixel.Add(data);
            var depth = remap >> 6;
            var size = depth == 2 ? 3 : 2;
            if(pixel.Count < size)
            {
                return;
            }
            int a, b, c;
            if(size == 3)
            {
                a = pixel[0] & 0x3F; b = pixel[1] & 0x3F; c = pixel[2] & 0x3F;
            }
            else
            {
                var v = (pixel[0] << 8) | pixel[1];
                var a5 = (v >> 11) & 0x1F;
                var c5 = v & 0x1F;
                a = (a5 << 1) | (a5 >> 4);
                b = (v >> 5) & 0x3F;
                c = (c5 << 1) | (c5 >> 4);
            }
            pixel.Clear();
            var i = (row * 128 + column) * 3;
            ram[i] = (byte)a;
            ram[i + 1] = (byte)b;
            ram[i + 2] = (byte)c;
            if((remap & 0x01) != 0)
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

        private readonly byte[] ram = new byte[128 * 128 * 3];
        private readonly List<byte> parameters = new List<byte>();
        private readonly List<byte> pixel = new List<byte>();
        private int command, columnStart, columnEnd, rowStart, rowEnd, column, row, startLine, displayOffset, mux;
        private byte remap, displayMode;
        private bool locked, dc;
    }
}
