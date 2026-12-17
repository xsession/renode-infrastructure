//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Raydium RM67162 AMOLED driver (the 1.91 inch 240x536 panel of the LilyGO T-Display-S3 AMOLED) on its QSPI
    /// interface. There is no D/C line: every CS-low frame starts with an instruction byte and a 24-bit address,
    /// and the address carries the MIPI DCS command as 0x00, CMD, 0x00:
    /// <list type="bullet">
    /// <item>0x02 CMD-ADDR-DATA all on one line: a DCS command and its parameters (LilyGO's lcd_send_cmd:
    /// cmd = 0x02, addr = command &lt;&lt; 8).</item>
    /// <item>0x32 (and 0x12, the variant with a 4-line address) instruction and address on one line, data on four:
    /// pixel data, with address 0x002C00 (RAMWR, from the window start) or 0x003C00 (write memory continue). A frame
    /// may last over many SPI transactions while CS stays low (LilyGO's lcd_PushColors sends 16 KB chunks with the
    /// instruction and address left out after the first).</item>
    /// <item>0x03 / 0x0B read: the bytes clocked back are the DCS read command's answer.</item>
    /// </list>
    /// The model sees the logical byte stream: how many lines carried each phase does not change the bytes, so any
    /// SPI or QSPI master that hands its bytes over as an ISPIPeripheral drives it. Frames are cut by CS (GPIO input 0,
    /// active low) when it is wired, otherwise by FinishTransmission (one frame per transfer). Reset: GPIO input 1
    /// (active low), optional.
    /// The DCS commands go to a <see cref="MipiDisplay"/> core: SWRESET 01, SLPIN/SLPOUT 10/11, INVOFF/INVON 20/21,
    /// DISPOFF/DISPON 28/29, CASET 2A / RASET 2B (start and end, 16 bits each), RAMWR 2C / 3C (RGB565 big-endian),
    /// MADCTL 36 (MY 80, MX 40, MV 20, BGR 08), COLMOD 3A (0x55 / 0x75: 16 bits per pixel; other depths are kept as
    /// state but pixels are always taken as RGB565). Here: write display brightness 51 (<see cref="Brightness"/>,
    /// 0-255), CTRL display 53, tearing effect on/off 35/34 (state only), manufacturer command page FE (commands
    /// sent while the page is not 0 are kept as raw writes and do not reach the DCS core).
    /// Not modelled (no public data sheet was found): the manufacturer pages' registers, the 18/24-bit pixel
    /// formats, partial display, the TE output timing, reads beyond the DCS identification/status commands.
    /// </summary>
    public class RM67162 : ISPIPeripheral, IGPIOReceiver, Video.IDisplayFrameSource
    {
        public RM67162(IMachine machine, int width = 240, int height = 536)
        {
            core = new MipiDisplay(machine, width, height, 0x000000);
            Reset();
        }

        public int Width => core.Width;
        public int Height => core.Height;
        public bool DisplayOn => core.DisplayOn;
        public bool Sleeping => core.Sleeping;
        public bool Inverted => core.Inverted;
        public byte Madctl => core.Madctl;
        public long PixelsWritten => core.PixelsWritten;
        public int Brightness { get; private set; }
        public int ControlDisplay { get; private set; }
        public int PixelFormat { get; private set; }
        public bool TearingEffect { get; private set; }
        public int Page { get; private set; }
        /// <summary>Frames received (instruction + address seen).</summary>
        public int FramesReceived { get; private set; }
        /// <summary>The last DCS command, as hex.</summary>
        public string LastCommand => lastCommand < 0 ? "" : string.Format("{0:X2}", lastCommand);
        /// <summary>Frames whose instruction byte was not 02/32/12/03/0B.</summary>
        public int UnknownInstructions { get; private set; }

        public void Reset()
        {
            core.Reset();
            Brightness = 0;
            ControlDisplay = 0;
            PixelFormat = 0x77;
            TearingEffect = false;
            Page = 0;
            FramesReceived = 0;
            UnknownInstructions = 0;
            lastCommand = -1;
            header.Clear();
            parameters.Clear();
            csLow = false;
            csSeen = false;
        }

        public string Pixel(int x, int y) => core.Pixel(x, y);

        public int CountColor(string rrggbb) => core.CountColor(rrggbb);

        public string Colors(int top = 5) => core.Colors(top);

        public void SavePpm(string path) => core.SavePpm(path);

        public byte Transmit(byte data)
        {
            if(csSeen && !csLow)
            {
                return 0xFF;            // not selected
            }
            if(header.Count < 4)
            {
                header.Add(data);
                if(header.Count == 4)
                {
                    StartFrame();
                }
                return 0;
            }
            return Data(data);
        }

        public void FinishTransmission()
        {
            if(!csSeen)
            {
                EndFrame();
            }
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                csSeen = true;
                if(!value && !csLow)
                {
                    csLow = true;
                    header.Clear();
                    parameters.Clear();
                }
                else if(value && csLow)
                {
                    EndFrame();
                    csLow = false;
                }
            }
            else if(number == 1 && !value)
            {
                Reset();
            }
        }

        public int FrameWidth => Width;
        public int FrameHeight => Height;
        public bool FrameIsGrey => false;

        public byte[] RenderFrame()
        {
            var frame = new byte[Width * Height * 3];
            if(!DisplayOn || Sleeping)
            {
                return frame;
            }
            for(var y = 0; y < Height; y++)
            {
                for(var x = 0; x < Width; x++)
                {
                    var c = Convert.ToUInt32(core.Pixel(x, y), 16);
                    var o = (y * Width + x) * 3;
                    frame[o] = (byte)(c >> 16);
                    frame[o + 1] = (byte)(c >> 8);
                    frame[o + 2] = (byte)c;
                }
            }
            return frame;
        }

        private void StartFrame()
        {
            FramesReceived++;
            instruction = header[0];
            command = header[2];
            switch(instruction)
            {
            case 0x02: case 0x32: case 0x12: case 0x03: case 0x0B:
                break;
            default:
                UnknownInstructions++;
                instruction = -1;
                return;
            }
            lastCommand = command;
            if(Page != 0 && command != 0xFE)
            {
                return;                 // manufacturer page: not a DCS command
            }
            if(command == 0xFE)
            {
                return;                 // the page number follows as a parameter
            }
            // the DCS core: command byte with D/C low, then everything else with D/C high
            core.OnGPIO(0, false);
            core.Transmit((byte)command);
            core.OnGPIO(0, true);
        }

        private byte Data(byte data)
        {
            if(instruction < 0)
            {
                return 0;
            }
            parameters.Add(data);
            switch(command)
            {
            case 0xFE:
                if(parameters.Count == 1)
                {
                    Page = data;
                }
                return 0;
            case 0x51: if(parameters.Count == 1) { Brightness = data; } break;
            case 0x53: if(parameters.Count == 1) { ControlDisplay = data; } break;
            case 0x35: TearingEffect = true; break;
            case 0x3A: if(parameters.Count == 1) { PixelFormat = data; } break;
            }
            if(Page != 0)
            {
                return 0;
            }
            return core.Transmit(data);
        }

        private void EndFrame()
        {
            if(header.Count == 4 && instruction >= 0 && parameters.Count == 0 && Page == 0)
            {
                // commands without parameters that only act once their frame ends
                switch(command)
                {
                case 0x34: TearingEffect = false; break;
                case 0x35: TearingEffect = true; break;
                }
            }
            header.Clear();
            parameters.Clear();
            instruction = -1;
        }

        private readonly MipiDisplay core;
        private readonly List<byte> header = new List<byte>();
        private readonly List<byte> parameters = new List<byte>();
        private int instruction = -1, command, lastCommand;
        private bool csLow, csSeen;
    }
}
