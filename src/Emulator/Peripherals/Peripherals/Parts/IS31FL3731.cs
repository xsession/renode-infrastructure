//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Linq;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// IS31FL3731 (Lumissil, formerly ISSI) 144-LED charlieplexed matrix driver on I2C (address 0x74-0x77: 1110 1 AD;
    /// AD to GND 0x74, SCL 0x75, SDA 0x76, VCC 0x77). From the data sheet (Rev. G, tables 1-19):
    /// <list type="bullet">
    /// <item>Command register FDh selects the page the following register writes and reads go to: 00h-07h frame 1-8,
    /// 0Bh the function register (others reserved, ignored here). The register address increments after every
    /// data byte.</item>
    /// <item>Frame page: 00h-11h LED control (on/off, 18 bytes: CA1, CB1, CA2, CB2 ... CB9, bit 0 = Cx-1 / Cx-9),
    /// 12h-23h blink control (same layout), 24h-B3h PWM (144 bytes, 256 steps; LED n = 24h + n, n = 16 x row + column,
    /// columns 0-7 matrix A, 8-15 matrix B).</item>
    /// <item>Function page: 00h configuration (MODE D4:D3: 00 picture, 01 auto frame play, 1x audio frame play; FS
    /// D2:D0 start frame), 01h picture display (PFS), 02h auto play 1 (CNS loops D6:D4, 0 = endless; FNS frames
    /// D2:D0, 0 = all), 03h auto play 2 (frame delay A: FDT = 11 ms x A, A = 0 means 64), 05h display option (IC
    /// D5: frame 1's PWM for all frames; BE D3 blink enable; BPT = 0.27 s x A (D2:D0), 50 % duty), 06h audio sync,
    /// 07h frame state (read only: INT D4, set when an auto play movie ends and cleared by reading; CFD D2:D0),
    /// 08h/09h breath control, 0Ah shutdown (SSD D0: 0 = software shutdown, the reset value), 0Bh AGC, 0Ch ADC rate.</item>
    /// <item>Auto frame play: from frame FS, FNS frames, CNS loops; when the loops end the movie stops in the next
    /// frame of the cycle (the data sheet's example: start 4, 3 frames, 3 loops, stops in frame 7) and INT is set.</item>
    /// </list>
    /// Shown (<see cref="RenderFrame"/>, 16 x 9 grey, or 15 x 7 in the CharlieWing's order with <c>layout: "wing"</c>
    /// as the Adafruit library maps its pixels): the displayed frame's PWM where the LED control bit is set; blinking
    /// LEDs are dark in the second half of the blink period; nothing in software shutdown.
    /// Not modelled: audio frame play and audio synchronisation (no audio input; audio frame play shows frame FS),
    /// breathing (the registers are kept), the AGC. Not in the data sheet, so chosen here: the frame registers start
    /// at 0 (the sheet says "not assured"); they read back their contents also while not in shutdown (the sheet
    /// only promises reads in shutdown); BPT with A = 0 means no blinking.
    /// </summary>
    public class IS31FL3731 : II2CPeripheral, Video.IDisplayFrameSource
    {
        public IS31FL3731(IMachine machine, string layout = "")
        {
            this.machine = machine;
            wing = layout == "wing";
            Reset();
        }

        public int FrameWidth => wing ? 15 : 16;

        public int FrameHeight => wing ? 7 : 9;

        public bool FrameIsGrey => true;

        public byte[] RenderFrame()
        {
            var frame = new byte[FrameWidth * FrameHeight];
            for(var y = 0; y < FrameHeight; y++)
            {
                for(var x = 0; x < FrameWidth; x++)
                {
                    frame[y * FrameWidth + x] = (byte)Level(wing ? WingLed(x, y) : x + 16 * y);
                }
            }
            return frame;
        }

        public void Reset()
        {
            Array.Clear(frames, 0, frames.Length);
            Array.Clear(function, 0, function.Length);
            page = 0;
            pointer = 0;
            modeSince = Now;
            interrupt = false;
            ended = false;
            Writes = 0;
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            pointer = data[0];
            for(var i = 1; i < data.Length; i++)
            {
                WriteRegister(pointer, data[i]);
                pointer++;
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = ReadRegister(pointer);
                pointer++;
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        /// <summary>Register writes (data bytes) received.</summary>
        public int Writes { get; private set; }

        /// <summary>The page FDh points at (0-7 frames, 11 function).</summary>
        public int Page => page;

        public bool Shutdown => (function[0x0A] & 1) == 0;

        /// <summary>picture, auto, audio.</summary>
        public string Mode => (function[0] & 0x18) == 0 ? "picture" : (function[0] & 0x18) == 0x08 ? "auto" : "audio";

        /// <summary>The frame shown now (1-8).</summary>
        public int ShownFrame => CurrentFrame() + 1;

        /// <summary>Function register r.</summary>
        public int FunctionRegister(int r) => r >= 0 && r < function.Length ? function[r] : -1;

        /// <summary>Frame f (1-8) register r (00h-B3h).</summary>
        public int FrameRegister(int f, int r) => f >= 1 && f <= 8 && r >= 0 && r < FrameSize ? frames[f - 1, r] : -1;

        /// <summary>PWM of LED n (0-143) in frame f (1-8).</summary>
        public int Pwm(int f, int n) => FrameRegister(f, 0x24 + n);

        /// <summary>LED n (0-143) of frame f (1-8) has its LED control bit set.</summary>
        public bool LedOn(int f, int n) => f >= 1 && f <= 8 && n >= 0 && n < 144 && (frames[f - 1, n / 8] >> (n % 8) & 1) != 0;

        /// <summary>The light of LED n (0-143) now, 0-255, as <see cref="RenderFrame"/> shows it.</summary>
        public int Level(int n)
        {
            if(n < 0 || n >= 144 || Shutdown)
            {
                return 0;
            }
            var f = CurrentFrame();
            if((frames[f, n / 8] >> (n % 8) & 1) == 0)
            {
                return 0;
            }
            if((function[5] & 0x08) != 0 && (frames[f, 0x12 + n / 8] >> (n % 8) & 1) != 0)
            {
                var period = 0.27 * (function[5] & 7);
                if(period > 0 && (Now % period) >= period / 2)
                {
                    return 0;
                }
            }
            var pwmFrame = (function[5] & 0x20) != 0 ? 0 : f;
            return frames[pwmFrame, 0x24 + n];
        }

        /// <summary>LEDs lit now.</summary>
        public int LitLeds => Enumerable.Range(0, 144).Count(n => Level(n) > 0);

        /// <summary>The picture now as 9 rows of 16 two-digit hex levels ('..' for dark), rows separated by '/'.</summary>
        public string Picture
        {
            get
            {
                var sb = new StringBuilder();
                for(var y = 0; y < 9; y++)
                {
                    if(y > 0)
                    {
                        sb.Append('/');
                    }
                    for(var x = 0; x < 16; x++)
                    {
                        var l = Level(x + 16 * y);
                        sb.Append(l == 0 ? ".." : l.ToString("X2"));
                    }
                }
                return sb.ToString();
            }
        }

        private void WriteRegister(byte reg, byte value)
        {
            Writes++;
            if(reg == 0xFD)
            {
                if(value <= 7 || value == 0x0B)
                {
                    page = value;
                }
                return;
            }
            if(page == 0x0B)
            {
                if(reg >= function.Length || reg == 0x07)
                {
                    return;
                }
                if(reg == 0 || reg == 2 || reg == 3)
                {
                    // a new movie starts when the play settings change
                    modeSince = Now;
                    interrupt = false;
                    ended = false;
                }
                function[reg] = value;
                return;
            }
            if(reg < FrameSize)
            {
                frames[page, reg] = value;
            }
        }

        private byte ReadRegister(byte reg)
        {
            if(reg == 0xFD)
            {
                return (byte)page;
            }
            if(page == 0x0B)
            {
                if(reg == 0x07)
                {
                    var f = CurrentFrame();
                    var v = (byte)((interrupt ? 0x10 : 0) | f);
                    interrupt = false;
                    return v;
                }
                return reg < function.Length ? function[reg] : (byte)0;
            }
            return reg < FrameSize ? frames[page, reg] : (byte)0;
        }

        private int CurrentFrame()
        {
            var start = function[0] & 7;
            switch(function[0] & 0x18)
            {
            case 0x00:
                return function[1] & 7;
            case 0x08:
                break;
            default:
                return start;
            }
            var count = (function[2] & 7) == 0 ? 8 : function[2] & 7;
            var loops = (function[2] >> 4) & 7;
            var a = function[3] & 0x3F;
            var delay = 0.011 * (a == 0 ? 64 : a);
            var step = (long)((Now - modeSince) / delay);
            if(loops != 0 && step >= (long)count * loops)
            {
                if(!ended)
                {
                    ended = true;
                    interrupt = true;
                }
                return (start + count) % 8;
            }
            return (int)((start + step % count) % 8);
        }

        // the Adafruit CharlieWing's pixel (x 0-14, y 0-6) to the LED number (Adafruit_IS31FL3731_Wing::drawPixel)
        private static int WingLed(int x, int y)
        {
            if(x > 7)
            {
                x = 15 - x;
                y += 8;
            }
            else
            {
                y = 7 - y;
            }
            return y + 16 * x;
        }

        private double Now => machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds;

        private const int FrameSize = 0xB4;

        private readonly IMachine machine;
        private readonly bool wing;
        private readonly byte[,] frames = new byte[8, FrameSize];
        private readonly byte[] function = new byte[0x0D];
        private int page;
        private byte pointer;
        private double modeSince;
        private bool interrupt, ended;
    }
}
