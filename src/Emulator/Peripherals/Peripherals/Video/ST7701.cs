//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Video
{
    /// <summary>
    /// Sitronix ST7701(S) MIPI DSI panel driver, as on the Arduino GIGA Display Shield (480x800). Commands arrive as DSI
    /// packets from the host it is registered on (<c>display: Video.ST7701 @ dsi0</c>): soft reset (0x01), sleep in/out
    /// (0x10/0x11), display off/on (0x28/0x29), MADCTL/COLMOD and the vendor registers, including the Command2 bank
    /// select (0xFF 77 01 00 00 1x), which are stored per bank. Reads of ID1-3 (0xDA-0xDC) and RDDID (0x04) return
    /// <see cref="Id"/>. The panel shows what the controller in video mode streams (<c>video</c>, the LTDC):
    /// <see cref="Pixel"/>, <see cref="LitPixels"/> and <see cref="Frames"/> look at that picture while the panel is out
    /// of sleep and on, and see black otherwise.
    /// </summary>
    public class ST7701 : IMipiDsiPanel
    {
        public ST7701(IMachine machine, AutoRepaintingVideo video = null)
        {
            this.video = video;
            if(video != null)
            {
                video.FrameRendered += _ =>
                {
                    if(Showing)
                    {
                        Frames++;
                    }
                };
            }
            Reset();
        }

        public void Reset()
        {
            SleepOut = false;
            DisplayOn = false;
            Commands = 0;
            Bank = 0;
            Frames = 0;
            registers.Clear();
        }

        public void HandlePacket(byte dataType, byte virtualChannel, byte[] payload)
        {
            if(payload.Length == 0)
            {
                return;
            }
            Commands++;
            var command = payload[0];
            var parameters = dataType == 0x05 ? new byte[0] : payload.Skip(1).ToArray();
            switch(command)
            {
            case 0x01:
                var commands = Commands;
                Reset();
                Commands = commands;
                break;
            case 0x10:
                SleepOut = false;
                break;
            case 0x11:
                SleepOut = true;
                break;
            case 0x28:
                DisplayOn = false;
                break;
            case 0x29:
                DisplayOn = true;
                break;
            case 0xFF:
                // Command2 bank select: 77 01 00 00 then 0x10 (BK0), 0x11 (BK1) or 0x00 (back to Command1)
                if(parameters.Length >= 5 && parameters[0] == 0x77 && parameters[1] == 0x01)
                {
                    Bank = parameters[4] & 0x13;
                }
                break;
            }
            registers[Key(Bank, command)] = parameters;
            this.Log(LogLevel.Debug, "command {0:X2} bank {1:X2}: {2}", command, Bank, BitConverter.ToString(parameters));
        }

        public byte[] HandleRead(byte dataType, byte virtualChannel, byte[] payload, int count)
        {
            var command = payload.Length > 0 ? payload[0] : (byte)0;
            byte[] answer;
            switch(command)
            {
            case 0x04:
                answer = new[] { (byte)(Id >> 16), (byte)(Id >> 8), (byte)Id };
                break;
            case 0xDA:
            case 0xDB:
            case 0xDC:
                answer = new[] { (byte)(Id >> (8 * (0xDC - command))) };
                break;
            case 0x0A:
                // RDDPM: booster on, sleep out, display on
                answer = new[] { (byte)((SleepOut ? 0x90 : 0x08) | (DisplayOn ? 0x04 : 0)) };
                break;
            default:
                answer = registers.TryGetValue(Key(Bank, command), out var v) ? v : new byte[0];
                break;
            }
            return answer.Concat(new byte[Math.Max(0, count - answer.Length)]).Take(count).ToArray();
        }

        /// <summary>The parameters last written to <paramref name="command"/> in <paramref name="bank"/> (0 for Command1, 0x10, 0x11), hex.</summary>
        public string Register(int bank, int command) =>
            registers.TryGetValue(Key(bank, (byte)command), out var v) ? string.Concat(v.Select(b => b.ToString("X2"))) : "";

        /// <summary>The colour at (<paramref name="x"/>, <paramref name="y"/>) as RRGGBB.</summary>
        public string Pixel(int x, int y)
        {
            var frame = Picture(out var width, out var height);
            if(frame == null || x < 0 || y < 0 || x >= width || y >= height)
            {
                return "000000";
            }
            var i = (y * width + x) * 4;
            return $"{frame[i]:X2}{frame[i + 1]:X2}{frame[i + 2]:X2}";
        }

        /// <summary>Pixels that are not black.</summary>
        public int LitPixels
        {
            get
            {
                var frame = Picture(out var width, out var height);
                if(frame == null)
                {
                    return 0;
                }
                var lit = 0;
                for(var i = 0; i < width * height * 4; i += 4)
                {
                    if(frame[i] != 0 || frame[i + 1] != 0 || frame[i + 2] != 0)
                    {
                        lit++;
                    }
                }
                return lit;
            }
        }

        public bool SleepOut { get; private set; }

        public bool DisplayOn { get; private set; }

        /// <summary>Frames the controller sent while the panel was showing them.</summary>
        public int Frames { get; private set; }

        public int Commands { get; private set; }

        public int Bank { get; private set; }

        /// <summary>ID1-ID3 (0xDA-0xDC, RDDID): ID1 in bits 23-16.</summary>
        public int Id { get; set; }

        private bool Showing => SleepOut && DisplayOn;

        private byte[] Picture(out int width, out int height)
        {
            width = height = 0;
            if(!Showing || video == null || video.Width == 0 || video.Height == 0)
            {
                return null;
            }
            try
            {
                var image = video.TakeScreenshot();
                width = image.Width;
                height = image.Height;
                return image.Bytes;
            }
            catch(RecoverableException)
            {
                return null;
            }
        }

        private static int Key(int bank, byte command) => bank << 8 | command;

        private readonly AutoRepaintingVideo video;
        private readonly Dictionary<int, byte[]> registers = new Dictionary<int, byte[]>();
    }
}
