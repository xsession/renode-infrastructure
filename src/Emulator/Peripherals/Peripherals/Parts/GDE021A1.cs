//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Good Display GDE021A1, the 2.04" 172x72 e-paper with four grey levels of the 32L0538DISCOVERY (SSD1606-class
    /// controller, ST's BSP driver gde021a1.c), on SPI. GPIO input 0 is D/C (low: command), 1 is RESET (low resets).
    /// Commands: 0x10 deep sleep, 0x11 data entry mode (X/Y increment, which counter moves first), 0x12 software reset,
    /// 0x20 master activation (the panel shows the RAM), 0x21/0x22 update control, 0x24 write RAM, 0x44/0x45 RAM X/Y
    /// window, 0x4E/0x4F RAM X/Y counters; the others (LUT, VCOM, booster, border) are accepted and ignored. The RAM
    /// holds 18 bytes (4 pixels each, 2 bits, the first pixel in bits 7-6; 3 = white, 0 = black) per line, 172 lines.
    /// The picture is what the last master activation showed: X across 72 pixel rows, Y along 172 columns.
    /// </summary>
    public class GDE021A1 : ISPIPeripheral, IGPIOReceiver, Video.IDisplayFrameSource
    {
        public GDE021A1(IMachine machine)
        {
            Reset();
        }

        public int Updates { get; private set; }

        public void Reset()
        {
            Array.Clear(ram, 0, ram.Length);
            for(var i = 0; i < shown.Length; i++)
            {
                shown[i] = 0xFF;                       // a fresh panel is white
            }
            command = -1;
            parameters.Clear();
            xStart = 0;
            xEnd = BytesPerLine - 1;
            yStart = 0;
            yEnd = Lines - 1;
            x = y = 0;
            entryMode = 3;
            dataMode = false;
        }

        public byte Transmit(byte data)
        {
            if(!dataMode)
            {
                command = data;
                parameters.Clear();
                Execute(command, parameters);
            }
            else if(command == 0x24)
            {
                WriteRam(data);
            }
            else
            {
                parameters.Add(data);
                Execute(command, parameters);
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
                dataMode = value;
            }
            else if(number == 1 && !value)
            {
                Reset();
            }
        }

        public int FrameWidth => Lines;

        public int FrameHeight => BytesPerLine * 4;

        public bool FrameIsGrey => true;

        /// <summary>The panel: 172 columns (RAM Y) by 72 rows (RAM X, 4 pixels per byte), grey 0-255.</summary>
        public byte[] RenderFrame()
        {
            var frame = new byte[FrameWidth * FrameHeight];
            for(var line = 0; line < Lines; line++)
            {
                for(var b = 0; b < BytesPerLine; b++)
                {
                    var value = shown[line * BytesPerLine + b];
                    for(var k = 0; k < 4; k++)
                    {
                        var level = (value >> (6 - 2 * k)) & 3;
                        frame[(b * 4 + k) * FrameWidth + line] = (byte)(level * 85);
                    }
                }
            }
            return frame;
        }

        private void Execute(int cmd, List<byte> p)
        {
            switch(cmd)
            {
            case 0x11:
                if(p.Count == 1)
                {
                    entryMode = p[0] & 7;
                }
                break;
            case 0x12:
                Reset();
                break;
            case 0x20:                                  // master activation: the panel takes the RAM
                Array.Copy(ram, shown, ram.Length);
                Updates++;
                break;
            case 0x44:
                if(p.Count == 1)
                {
                    xStart = p[0] % BytesPerLine;
                }
                else if(p.Count == 2)
                {
                    xEnd = p[1] % BytesPerLine;
                }
                break;
            case 0x45:
                if(p.Count == 1)
                {
                    yStart = p[0] % Lines;
                }
                else if(p.Count == 2)
                {
                    yEnd = p[1] % Lines;
                }
                break;
            case 0x4E:
                if(p.Count == 1)
                {
                    x = p[0] % BytesPerLine;
                }
                break;
            case 0x4F:
                if(p.Count == 1)
                {
                    y = p[0] % Lines;
                }
                break;
            }
        }

        private void WriteRam(byte value)
        {
            ram[y * BytesPerLine + x] = value;
            var xIncrement = (entryMode & 1) != 0;
            var yIncrement = (entryMode & 2) != 0;
            var yFirst = (entryMode & 4) != 0;
            if(!yFirst)
            {
                if(StepX(xIncrement))
                {
                    StepY(yIncrement);
                }
            }
            else if(StepY(yIncrement))
            {
                StepX(xIncrement);
            }
        }

        /// <summary>Moves the X counter inside the window; true when it wrapped.</summary>
        private bool StepX(bool increment)
        {
            if(increment)
            {
                if(x == xEnd)
                {
                    x = xStart;
                    return true;
                }
                x = (x + 1) % BytesPerLine;
            }
            else
            {
                if(x == xStart)
                {
                    x = xEnd;
                    return true;
                }
                x = (x + BytesPerLine - 1) % BytesPerLine;
            }
            return false;
        }

        private bool StepY(bool increment)
        {
            if(increment)
            {
                if(y == yEnd)
                {
                    y = yStart;
                    return true;
                }
                y = (y + 1) % Lines;
            }
            else
            {
                if(y == yStart)
                {
                    y = yEnd;
                    return true;
                }
                y = (y + Lines - 1) % Lines;
            }
            return false;
        }

        private const int BytesPerLine = 18;
        private const int Lines = 172;

        private readonly byte[] ram = new byte[BytesPerLine * Lines];
        private readonly byte[] shown = new byte[BytesPerLine * Lines];
        private readonly List<byte> parameters = new List<byte>();
        private int command;
        private int xStart, xEnd, yStart, yEnd, x, y, entryMode;
        private bool dataMode;
    }
}
