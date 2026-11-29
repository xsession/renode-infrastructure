//
// Copyright (c) 2010-2025 Antmicro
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
    // Ilitek ILI9341 - 240x320 RGB565 TFT LCD controller (SPI)
    public class ILI9341 : ISPIPeripheral, IPeripheral, IGPIOReceiver, IDisplayFrameSource
    {
        public ILI9341()
        {
            buffer = new byte[240 * 320 * 2];
            Reset();
        }

        public void Reset()
        {
            dataMode = false;
            currentCommand = 0;
            column = page = columnStart = pageStart = parameters = 0;
            columnEnd = Width - 1;
            pageEnd = Height - 1;
            half = false;
            displayOn = false;
            Array.Clear(buffer, 0, buffer.Length);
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
                    case 0x29: displayOn = true; this.Log(LogLevel.Debug, "Display ON"); break;
                    case 0x28: displayOn = false; break;
                    case 0x2C: column = columnStart; page = pageStart; half = false; dataMode = true; break; // Memory write
                    case 0x3C: dataMode = true; break; // Memory write continue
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
                        columnStart = Math.Min(first, Width - 1);
                        columnEnd = Math.Min(last, Width - 1);
                    }
                    else
                    {
                        pageStart = Math.Min(first, Height - 1);
                        pageEnd = Math.Min(last, Height - 1);
                    }
                    dataMode = false;
                }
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
            var index = (page * Width + column) * 2 + (half ? 1 : 0);
            if(index < buffer.Length)
            {
                buffer[index] = data;
            }
            half = !half;
            if(half)
            {
                return;
            }
            if(column < columnEnd)
            {
                column++;
                return;
            }
            column = columnStart;
            page = page < pageEnd ? page + 1 : pageStart;
        }

        public bool DisplayOn => displayOn;
        public int FrameWidth => Width;

        public int FrameHeight => Height;

        public bool FrameIsGrey => false;

        /// <summary>The panel as R, G, B bytes (black while the display is off), for <see cref="DisplayFrame"/>.</summary>
        public byte[] RenderFrame()
        {
            var frame = new byte[Width * Height * 3];
            if(!displayOn)
            {
                return frame;
            }
            for(int i = 0, j = 0; i + 1 < buffer.Length; i += 2, j += 3)
            {
                var v = (buffer[i] << 8) | buffer[i + 1];             // RGB565 as sent, high byte first
                int r = (v >> 11) & 0x1F, g = (v >> 5) & 0x3F, b = v & 0x1F;
                frame[j] = (byte)((r << 3) | (r >> 2));
                frame[j + 1] = (byte)((g << 2) | (g >> 4));
                frame[j + 2] = (byte)((b << 3) | (b >> 2));
            }
            return frame;
        }

        public int Width => 240;
        public int Height => 320;

        private byte[] buffer;
        private bool dataMode;
        private byte currentCommand;
        private int column, page, columnStart, pageStart, parameters;
        private int columnEnd = 239, pageEnd = 319;
        private bool half, dcPin, dcUsed;
        private readonly byte[] windowBytes = new byte[4];
        private bool displayOn;
        private bool sleepMode = true;

    }
}
