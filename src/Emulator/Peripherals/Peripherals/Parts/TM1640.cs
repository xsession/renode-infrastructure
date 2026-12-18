//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Linq;
using System.Text;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// TM1640 (Titan Micro) LED driver: 16 grids x 8 segments (common-cathode digits or an 8 x 16 matrix), on a two-wire
    /// write-only interface SCLK / DIN, from the TM1640 data sheet V1.0 (sections VI-VIII):
    /// <list type="bullet">
    /// <item>GPIO inputs: 0 = SCLK, 1 = DIN. START is DIN falling while SCLK is high, END is DIN rising while SCLK is
    /// high. Bits go LSB first, taken on the rising edge of SCLK. There is no acknowledge and no data output.</item>
    /// <item>The first byte after START is the command, by B7:B6: 01 data command (B2 = 0 address + 1, 1 fixed address;
    /// B3 = 1 test mode), 11 address command (B3:B0 = 00H-0FH; the display bytes follow in the same transfer), 10 display
    /// control (B3 = display on, B2:B0 = pulse width 1, 2, 4, 10, 11, 12, 13, 14 sixteenths).</item>
    /// <item>END in the middle of a byte makes that byte invalid; the bytes completed before it stay valid. The END of
    /// the data sheet's figure 2 comes after one more SCLK pulse (SCLK low, DIN low, SCLK high, DIN high): that single
    /// clock is not counted as a broken byte.</item>
    /// <item>Address n holds GRID(n+1), B0 = SEG1 ... B7 = SEG8. The power-on address is 00H.</item>
    /// </list>
    /// Not in the data sheet, so chosen here: the display is off and the registers are 0 after power-on, the data command
    /// starts as "address + 1", and with address + 1 the bytes past 0FH are dropped (the address does not wrap).
    /// <see cref="Segments"/> / <see cref="Text"/> read the first <c>digits</c> grids as 7-segment digits (SEG1 = a ...
    /// SEG7 = g, SEG8 = point, the data sheet's hardware connection); <see cref="Display"/> all 16 registers; as a picture
    /// the chip is a 16 x 8 matrix (column = grid, row = segment), as on the common 8 x 16 LED matrix modules.
    /// </summary>
    public class TM1640 : IGPIOReceiver, Video.IDisplayFrameSource
    {
        public TM1640(IMachine machine, int digits = 16)
        {
            this.digits = Math.Max(1, Math.Min(16, digits));
            Reset();
        }

        public bool DisplayOn { get; private set; }

        /// <summary>The pulse width setting B2:B0 (0-7).</summary>
        public int Brightness { get; private set; }

        /// <summary>The pulse width in sixteenths (1, 2, 4, 10-14), 0 while the display is off.</summary>
        public int PulseWidth => DisplayOn ? Widths[Brightness] : 0;

        public bool TestMode { get; private set; }

        public bool FixedAddress { get; private set; }

        /// <summary>Transfers (START ... END) seen.</summary>
        public int Transfers { get; private set; }

        /// <summary>Bytes thrown away because END came in the middle of them.</summary>
        public int BrokenBytes { get; private set; }

        public string Display => string.Join(" ", display.Select(b => b.ToString("X2")));

        public int Register(int n) => n >= 0 && n < 16 ? display[n] : -1;

        /// <summary>The digits' segment bytes (bit 0 = a, bit 7 = point), 0 while the display is off.</summary>
        public string Segments => string.Join(" ", Enumerable.Range(0, digits).Select(g => (DisplayOn ? display[g] : 0).ToString("X2")));

        public string Text
        {
            get
            {
                if(!DisplayOn)
                {
                    return "";
                }
                var sb = new StringBuilder();
                for(var i = 0; i < digits; i++)
                {
                    var idx = Array.IndexOf(Glyphs, (byte)(display[i] & 0x7F));
                    sb.Append(idx >= 0 ? GlyphChars[idx] : '?');
                    if((display[i] & 0x80) != 0)
                    {
                        sb.Append('.');
                    }
                }
                return sb.ToString();
            }
        }

        /// <summary>LED at grid (1-16) and segment (1-8) is lit.</summary>
        public bool Led(int grid, int segment) => DisplayOn && grid >= 1 && grid <= 16 && segment >= 1 && segment <= 8
            && (display[grid - 1] >> (segment - 1) & 1) != 0;

        public void Reset()
        {
            Array.Clear(display, 0, display.Length);
            DisplayOn = false;
            Brightness = 0;
            TestMode = false;
            FixedAddress = false;
            Transfers = 0;
            BrokenBytes = 0;
            address = 0;
            clk = din = true;
            inFrame = false;
            bits = 0;
            shift = 0;
            byteIndex = 0;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                if(value && !clk && inFrame)
                {
                    if(din)
                    {
                        shift |= 1 << bits;
                    }
                    if(++bits == 8)
                    {
                        ByteReceived((byte)shift);
                        bits = 0;
                        shift = 0;
                    }
                }
                clk = value;
            }
            else if(number == 1)
            {
                if(clk && din && !value)
                {
                    inFrame = true;     // START
                    bits = 0;
                    shift = 0;
                    byteIndex = 0;
                }
                else if(clk && !din && value && inFrame)
                {
                    inFrame = false;    // END
                    Transfers++;
                    if(bits > 1)
                    {
                        BrokenBytes++;  // the END of the data sheet's figure has one clock of its own
                    }
                }
                din = value;
            }
        }

        public int FrameWidth => 16;

        public int FrameHeight => 8;

        public bool FrameIsGrey => true;

        public byte[] RenderFrame()
        {
            var frame = new byte[16 * 8];
            var level = (byte)(PulseWidth * 255 / 14);
            for(var g = 0; g < 16; g++)
            {
                for(var s = 0; s < 8; s++)
                {
                    frame[s * 16 + g] = DisplayOn && (display[g] >> s & 1) != 0 ? level : (byte)0;
                }
            }
            return frame;
        }

        private void ByteReceived(byte b)
        {
            if(byteIndex++ == 0)
            {
                command = b;
                switch(b & 0xC0)
                {
                case 0x40:
                    FixedAddress = (b & 0x04) != 0;
                    TestMode = (b & 0x08) != 0;
                    break;
                case 0x80:
                    DisplayOn = (b & 0x08) != 0;
                    Brightness = b & 7;
                    break;
                case 0xC0:
                    address = b & 0x0F;
                    break;
                }
                return;
            }
            if((command & 0xC0) != 0xC0)
            {
                return;
            }
            if(address < 16)
            {
                display[address] = b;
            }
            if(!FixedAddress)
            {
                address++;
            }
        }

        private static readonly int[] Widths = { 1, 2, 4, 10, 11, 12, 13, 14 };
        private static readonly byte[] Glyphs = { 0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F, 0x77, 0x7C, 0x39, 0x5E, 0x79, 0x71, 0x40, 0x00, 0x76, 0x38, 0x73, 0x3E, 0x54, 0x5C, 0x63 };
        private const string GlyphChars = "0123456789AbCdEF- HLPUno°";

        private readonly int digits;
        private readonly byte[] display = new byte[16];
        private bool clk, din, inFrame;
        private int bits, shift, byteIndex, address;
        private byte command;
    }
}
