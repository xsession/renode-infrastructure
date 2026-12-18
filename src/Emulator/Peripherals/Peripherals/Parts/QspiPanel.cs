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
    /// Base of the QSPI display controllers of the ESP32-S3 boards (SH8601, CO5300, RM690B0, ST77916, NV3041A, AXS15231B,
    /// SPD2010; RM67162 works the same way). They have no D/C line: every CS-low frame starts with an instruction byte and
    /// a 24-bit address that carries the MIPI DCS command as 0x00, CMD, 0x00 (Espressif's esp_lcd drivers:
    /// LCD_OPCODE_WRITE_CMD 0x02, LCD_OPCODE_WRITE_COLOR 0x32, LCD_OPCODE_READ_CMD 0x03 / 0x0B, command = cmd &lt;&lt; 8;
    /// Arduino_GFX's Arduino_ESP32QSPI the same):
    /// <list type="bullet">
    /// <item>0x02: command and parameters (Arduino_ESP32QSPI sends them on one line or four, the bytes are the same).</item>
    /// <item>0x32 (0x12): pixel data with address 0x002C00 (RAMWR: from the window start; Espressif's drivers, LilyGO) or
    /// 0x003C00 (RAMWRC: continue; Arduino_GFX sends RAMWR as a 0x02 command first, then 0x32 / 0x3C00). A frame may last
    /// over many SPI transactions while CS stays low; transactions after the first leave the instruction and address
    /// out.</item>
    /// <item>0x03 / 0x0B: read; the bytes clocked back answer the DCS read command (ID 04, DA-DC, status 0A-0C).</item>
    /// </list>
    /// The model sees the logical byte stream, so any SPI or QSPI master that hands bytes to an ISPIPeripheral drives it.
    /// Frames are cut by CS (GPIO input 0, active low) when it is wired, otherwise by FinishTransmission. GPIO input 1 is
    /// RESET (active low). The DCS commands go to a <see cref="MipiDisplay"/> core (SWRESET, SLPIN/SLPOUT, INVOFF/INVON,
    /// DISPOFF/DISPON, CASET, RASET, RAMWR, RAMWRC, MADCTL, COLMOD; pixels RGB565 big-endian).
    /// A variant names its page command (a register that switches between the user command set and manufacturer pages,
    /// e.g. FE on Raydium parts): while a manufacturer page is selected, frames do not reach the DCS core and are counted
    /// in <see cref="VendorWrites"/>. Variants with brightness control keep 51 (brightness), 53 (CTRL display), 58 (CE)
    /// and 63 (HBM brightness) as state. Other vendor commands (the init tables' power, gamma and timing registers) are
    /// accepted and kept nowhere. Not modelled: the 18/24-bit pixel formats (pixels are always taken as RGB565), partial
    /// display, the TE output, reads of other registers.
    /// </summary>
    public abstract class QspiPanel : ISPIPeripheral, IGPIOReceiver, Video.IDisplayFrameSource
    {
        /// <param name="width">Frame memory width (the controller's maximum unless a board says otherwise).</param>
        /// <param name="viewX">The glass's first column in frame memory (the column offset drivers add).</param>
        /// <param name="viewWidth">The glass's width, 0 = the whole frame memory.</param>
        protected QspiPanel(IMachine machine, int width, int height, int viewX = 0, int viewY = 0, int viewWidth = 0, int viewHeight = 0)
        {
            core = new MipiDisplay(machine, width, height, 0x000000);
            this.viewX = Math.Max(0, Math.Min(width - 1, viewX));
            this.viewY = Math.Max(0, Math.Min(height - 1, viewY));
            this.viewWidth = viewWidth > 0 ? Math.Min(viewWidth, width - this.viewX) : width - this.viewX;
            this.viewHeight = viewHeight > 0 ? Math.Min(viewHeight, height - this.viewY) : height - this.viewY;
            Reset();
        }

        public abstract string Controller { get; }

        public int Width => core.Width;
        public int Height => core.Height;
        public bool DisplayOn => core.DisplayOn;
        public bool Sleeping => core.Sleeping;
        public bool Inverted => core.Inverted;
        /// <summary>MADCTL as written (before the variant's bit meaning is applied).</summary>
        public byte Madctl { get; private set; }
        public long PixelsWritten => core.PixelsWritten;
        /// <summary>51h (0-255), -1 for variants without it.</summary>
        public int Brightness { get; private set; }
        public int ControlDisplay { get; private set; }
        public int Contrast { get; private set; }
        public int HbmBrightness { get; private set; }
        public int PixelFormat { get; private set; }
        /// <summary>The selected command page (0 = the user command set).</summary>
        public int Page { get; private set; }
        public int FramesReceived { get; private set; }
        public int VendorWrites { get; private set; }
        public int UnknownInstructions { get; private set; }
        /// <summary>The last command, as hex.</summary>
        public string LastCommand => lastCommand < 0 ? "" : string.Format("{0:X2}", lastCommand);

        public virtual void Reset()
        {
            core.Reset();
            Madctl = 0;
            Brightness = HasBrightness ? 0 : -1;
            ControlDisplay = 0;
            Contrast = 0;
            HbmBrightness = 0;
            PixelFormat = 0;
            Page = 0;
            FramesReceived = 0;
            VendorWrites = 0;
            UnknownInstructions = 0;
            lastCommand = -1;
            header.Clear();
            parameters.Clear();
            instruction = -1;
            csLow = false;
            csSeen = false;
        }

        public string Pixel(int x, int y) => core.Pixel(x, y);

        public int CountColor(string rrggbb) => core.CountColor(rrggbb);

        /// <summary>Like <see cref="CountColor"/> with the colour as a number (0xRRGGBB), for monitor scripts without quotes.</summary>
        public int CountRgb(int rgb) => core.CountColor((rgb & 0xFFFFFF).ToString("X6"));

        public string Colors(int top = 5) => core.Colors(top);

        public void SavePpm(string path) => core.SavePpm(path);

        public byte Transmit(byte data)
        {
            if(csSeen && !csLow)
            {
                return 0xFF;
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
                var seen = csSeen;
                var low = csLow;
                Reset();
                csSeen = seen;
                csLow = low;
            }
        }

        /// <summary>The glass (the picture): viewWidth x viewHeight from (viewX, viewY) of frame memory.</summary>
        public int FrameWidth => viewWidth;
        public int FrameHeight => viewHeight;
        public bool FrameIsGrey => false;

        public byte[] RenderFrame()
        {
            var frame = new byte[FrameWidth * FrameHeight * 3];
            if(!DisplayOn || Sleeping)
            {
                return frame;
            }
            for(var y = 0; y < FrameHeight; y++)
            {
                for(var x = 0; x < FrameWidth; x++)
                {
                    var c = Convert.ToUInt32(core.Pixel(x + viewX, y + viewY), 16);
                    var o = (y * FrameWidth + x) * 3;
                    frame[o] = (byte)(c >> 16);
                    frame[o + 1] = (byte)(c >> 8);
                    frame[o + 2] = (byte)c;
                }
            }
            return frame;
        }

        /// <summary>The page command (-1: none) and which of its parameters holds the page.</summary>
        protected virtual int PageCommand => -1;
        protected virtual int PageParameter => 0;
        /// <summary>The variant keeps 51/53/58/63 as brightness state.</summary>
        protected virtual bool HasBrightness => false;
        /// <summary>MADCTL as the variant's bits mean it, in the standard MY 80 / MX 40 / MV 20 / BGR 08 form.</summary>
        protected virtual byte MapMadctl(byte value) => value;

        /// <summary>The SH8601 / CO5300 MADCTL bits in the standard form (MX 40, MY 80, BGR 08).</summary>
        protected static byte AmoledMadctl(byte value)
        {
            var r = value & 0x08;
            if((value & 0x40) != 0 || (value & 0x02) != 0)
            {
                r |= 0x40;
            }
            if((value & 0x05) == 0x05)
            {
                r |= 0x80;
            }
            return (byte)r;
        }

        /// <summary>A command frame on the user page, before it goes to the DCS core; true = the variant took it.</summary>
        protected virtual bool OwnCommand(int command, IList<byte> parameters) => false;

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
            toCore = command != PageCommand && Page == 0;
            if(!toCore)
            {
                if(command != PageCommand)
                {
                    VendorWrites++;
                }
                return;
            }
            if(command == 0x36 || command == 0x3A || (HasBrightness && (command == 0x51 || command == 0x53 || command == 0x58 || command == 0x63)))
            {
                held = true;        // parameters go to the core once the frame is complete
                return;
            }
            held = false;
            SendCommand(command);
        }

        private void SendCommand(int c)
        {
            core.OnGPIO(0, false);
            core.Transmit((byte)c);
            core.OnGPIO(0, true);
        }

        private byte Data(byte data)
        {
            if(instruction < 0)
            {
                return 0;
            }
            parameters.Add(data);
            if(command == PageCommand)
            {
                if(parameters.Count == PageParameter + 1)
                {
                    Page = data;
                }
                return 0;
            }
            if(!toCore || held)
            {
                return 0;
            }
            return core.Transmit(data);
        }

        private void EndFrame()
        {
            if(header.Count == 4 && instruction >= 0 && toCore && held)
            {
                Held(command, parameters);
            }
            header.Clear();
            parameters.Clear();
            instruction = -1;
            held = false;
        }

        private void Held(int c, List<byte> p)
        {
            if(OwnCommand(c, p))
            {
                return;
            }
            switch(c)
            {
            case 0x36:
                if(p.Count >= 1)
                {
                    Madctl = p[0];
                    SendCommand(0x36);
                    core.Transmit(MapMadctl(p[0]));
                }
                break;
            case 0x3A:
                if(p.Count >= 1)
                {
                    PixelFormat = p[0];
                    SendCommand(0x3A);
                    core.Transmit(p[0]);
                }
                break;
            case 0x51: if(p.Count >= 1) { Brightness = p[0]; } break;
            case 0x53: if(p.Count >= 1) { ControlDisplay = p[0]; } break;
            case 0x58: if(p.Count >= 1) { Contrast = p[0]; } break;
            case 0x63: if(p.Count >= 1) { HbmBrightness = p[0]; } break;
            }
        }

        protected readonly MipiDisplay core;
        private readonly List<byte> header = new List<byte>();
        private readonly List<byte> parameters = new List<byte>();
        private int instruction = -1, command, lastCommand;
        private bool csLow, csSeen, toCore, held;
        private readonly int viewX, viewY, viewWidth, viewHeight;
    }
}
