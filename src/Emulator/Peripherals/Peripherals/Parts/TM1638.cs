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
    /// TM1638 LED driver with key scan (Titan Micro): 8 grids x 10 segments of LEDs and an 8 x 3 key matrix, on a
    /// three-wire interface STB / CLK / DIO (from the data sheet, sections 4-8):
    /// <list type="bullet">
    /// <item>GPIO inputs: 0 = STB, 1 = CLK, 2 = DIO as the MCU drives them (wire the open-drain "bus" view, AVR port
    /// output 8+n, so an undriven line reads high). <see cref="Dio"/> goes to the DIO pin's input: the chip's N-channel
    /// open-drain output (high = released, the module's pull-up). Inputs 8-15 press the module's buttons S1-S8,
    /// inputs 16-39 the matrix keys (16 + 8 x (K - 1) + KS - 1), true = pressed (for the Lab's push buttons).</item>
    /// <item>STB falling starts a transfer, the first byte is the instruction; STB high ends it (CLK is ignored while
    /// STB is high). Bits go LSB first and are taken on the rising edge of CLK.</item>
    /// <item>Instructions by B7:B6: 01 data (B1:B0 = 00 write display data, 10 read key-scan data; B2 = 0 automatic
    /// address increment, 1 fixed address; B3 test mode), 11 address (B3:B0 = 00H-0FH; data bytes follow in the same
    /// transfer; an address of 10H or more is ignored), 10 display control (B3 = display on, B2:B0 = pulse width
    /// 1, 2, 4, 10, 11, 12, 13, 14 sixteenths).</item>
    /// <item>Display register n (00H-0FH): even addresses hold SEG1-SEG8 (B0-B7), odd addresses SEG9-SEG10 (B0-B1) of
    /// GRID n/2+1.</item>
    /// <item>Reading keys: after the 8th bit of the read instruction the chip puts out the key data, one bit at each
    /// falling edge of CLK (the MCU reads it at the rising edge), BYTE1 to BYTE4, LSB first. BYTEi holds KS(2i-1)
    /// in B0 (K3), B1 (K2), B2 (K1) and KS(2i) in B4 (K3), B5 (K2), B6 (K1); a pressed key reads 1.</item>
    /// </list>
    /// Not in the data sheet, so chosen here: the state after power-on (display off, pulse width 1/16, registers 0,
    /// write mode with address increment), and DIO released after the fourth key byte.
    /// The common "LED &amp; KEY" module (8 digits on GRID1-8 SEG1-8, 8 LEDs on SEG9, 8 buttons on K3): <see cref="Segments"/>
    /// / <see cref="Text"/> are its digits (left to right), <see cref="Leds"/> its LEDs, <see cref="PressButton"/> its
    /// buttons S1-S8 as TM1638plus reads them (S1-S4 = KS1, KS3, KS5, KS7; S5-S8 = KS2, KS4, KS6, KS8).
    /// </summary>
    public class TM1638 : IGPIOReceiver
    {
        public TM1638(IMachine machine)
        {
            Dio = new GPIO();
            Reset();
        }

        public GPIO Dio { get; }

        public bool DisplayOn { get; private set; }

        /// <summary>The pulse width setting B2:B0 (0-7).</summary>
        public int Brightness { get; private set; }

        /// <summary>The pulse width in sixteenths (1, 2, 4, 10-14), 0 while the display is off.</summary>
        public int PulseWidth => DisplayOn ? Widths[Brightness] : 0;

        public bool TestMode { get; private set; }

        /// <summary>Transfers (STB low to high) seen.</summary>
        public int Transfers { get; private set; }

        /// <summary>Key reads (read instructions) seen.</summary>
        public int KeyReads { get; private set; }

        /// <summary>The 16 display registers, hex.</summary>
        public string Display => string.Join(" ", display.Select(b => b.ToString("X2")));

        /// <summary>Display register n.</summary>
        public int Register(int n) => n >= 0 && n < 16 ? display[n] : -1;

        /// <summary>SEG1-SEG8 of each grid (the even registers): the digits of a 7-segment module, bit 0 = A, bit 7 = point.
        /// For Video.SegmentDisplay (driver: this model). Empty while the display is off.</summary>
        public string Segments => string.Join(" ", Enumerable.Range(0, 8).Select(g => (DisplayOn ? display[2 * g] : 0).ToString("X2")));

        /// <summary>The digits as characters ('?' for a pattern that is no character; ':' after a digit with its point).</summary>
        public string Text
        {
            get
            {
                if(!DisplayOn)
                {
                    return "";
                }
                var sb = new StringBuilder();
                for(var g = 0; g < 8; g++)
                {
                    var b = display[2 * g];
                    var idx = Array.IndexOf(Glyphs, (byte)(b & 0x7F));
                    sb.Append(idx >= 0 ? GlyphChars[idx] : '?');
                    if((b & 0x80) != 0)
                    {
                        sb.Append('.');
                    }
                }
                return sb.ToString();
            }
        }

        /// <summary>SEG9 of GRID1-8 (the odd registers, bit 0): the 8 LEDs of the LED &amp; KEY module, '1' = lit, left to right.</summary>
        public string Leds => new string(Enumerable.Range(0, 8).Select(g => DisplayOn && (display[2 * g + 1] & 1) != 0 ? '1' : '0').ToArray());

        /// <summary>The four key-scan bytes the chip would send now, hex.</summary>
        public string Keys => string.Join(" ", KeyBytes().Select(b => b.ToString("X2")));

        /// <summary>Key at K line k (1-3) and KS line ks (1-8) pressed or released.</summary>
        public void SetKey(int k, int ks, bool pressed)
        {
            if(k < 1 || k > 3 || ks < 1 || ks > 8)
            {
                throw new ArgumentException("k is 1-3, ks is 1-8");
            }
            keys[k - 1, ks - 1] = pressed;
        }

        /// <summary>Button S1-S8 of the LED &amp; KEY module (all on K3).</summary>
        public void PressButton(int s, bool pressed)
        {
            if(s < 1 || s > 8)
            {
                throw new ArgumentException("s is 1-8");
            }
            SetKey(3, s <= 4 ? 2 * s - 1 : 2 * (s - 4), pressed);
        }

        public void ReleaseAll()
        {
            Array.Clear(keys, 0, keys.Length);
        }

        public void Reset()
        {
            stb = clk = dio = true;
            Array.Clear(display, 0, display.Length);
            Array.Clear(keys, 0, keys.Length);
            DisplayOn = false;
            Brightness = 0;
            TestMode = false;
            fixedAddress = false;
            readMode = false;
            reading = false;
            address = 0;
            bitCount = 0;
            shift = 0;
            byteIndex = 0;
            Transfers = 0;
            KeyReads = 0;
            Dio.Set(true);
        }

        public void OnGPIO(int number, bool value)
        {
            switch(number)
            {
            case 0:
                if(value == stb)
                {
                    return;
                }
                stb = value;
                reading = false;
                startRead = false;
                if(!value)
                {
                    bitCount = 0;
                    shift = 0;
                    byteIndex = 0;
                }
                else
                {
                    Transfers++;
                    Dio.Set(true);
                }
                break;
            case 1:
                if(value == clk)
                {
                    return;
                }
                clk = value;
                if(stb)
                {
                    return;
                }
                if(reading)
                {
                    if(!value)
                    {
                        OutputNextKeyBit();
                    }
                    return;
                }
                if(value)
                {
                    if(dio)
                    {
                        shift |= 1 << bitCount;
                    }
                    if(++bitCount == 8)
                    {
                        ByteReceived((byte)shift);
                        bitCount = 0;
                        shift = 0;
                    }
                }
                else if(startRead)
                {
                    // the falling edge that ends the read instruction's 8th bit puts out the first key bit
                    startRead = false;
                    reading = true;
                    readBit = 0;
                    latched = KeyBytes();
                    KeyReads++;
                    OutputNextKeyBit();
                }
                break;
            case 2:
                dio = value;
                break;
            default:
                if(number >= 8 && number < 16)
                {
                    PressButton(number - 7, value);
                }
                else if(number >= 16 && number < 40)
                {
                    SetKey((number - 16) / 8 + 1, (number - 16) % 8 + 1, value);
                }
                break;
            }
        }

        private void OutputNextKeyBit()
        {
            if(readBit >= 32)
            {
                Dio.Set(true);
                return;
            }
            Dio.Set(((latched[readBit / 8] >> (readBit % 8)) & 1) != 0);
            readBit++;
        }

        private byte[] KeyBytes()
        {
            var r = new byte[4];
            for(var i = 0; i < 4; i++)
            {
                for(var half = 0; half < 2; half++)
                {
                    var ks = 2 * i + half;
                    var b = 0;
                    if(keys[2, ks])
                    {
                        b |= 1;
                    }
                    if(keys[1, ks])
                    {
                        b |= 2;
                    }
                    if(keys[0, ks])
                    {
                        b |= 4;
                    }
                    r[i] |= (byte)(b << (4 * half));
                }
            }
            return r;
        }

        private void ByteReceived(byte b)
        {
            if(byteIndex++ == 0)
            {
                command = b;
                switch(b & 0xC0)
                {
                case 0x40:
                    readMode = (b & 0x03) == 0x02;
                    fixedAddress = (b & 0x04) != 0;
                    TestMode = (b & 0x08) != 0;
                    if(readMode)
                    {
                        startRead = true;
                    }
                    break;
                case 0x80:
                    DisplayOn = (b & 0x08) != 0;
                    Brightness = b & 0x07;
                    break;
                case 0xC0:
                    address = b & 0x0F;
                    break;
                }
                return;
            }
            if((command & 0xC0) != 0xC0 || readMode)
            {
                return;
            }
            if(address < 16)
            {
                display[address] = b;
            }
            if(!fixedAddress)
            {
                address++;
            }
        }

        private static readonly int[] Widths = { 1, 2, 4, 10, 11, 12, 13, 14 };
        private static readonly byte[] Glyphs = { 0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F, 0x77, 0x7C, 0x39, 0x5E, 0x79, 0x71, 0x40, 0x00, 0x76, 0x38, 0x73, 0x3E, 0x54, 0x5C, 0x63 };
        private const string GlyphChars = "0123456789AbCdEF- HLPUno°";

        private readonly byte[] display = new byte[16];
        private readonly bool[,] keys = new bool[3, 8];
        private byte[] latched = new byte[4];
        private bool stb, clk, dio, fixedAddress, readMode, reading, startRead;
        private int bitCount, shift, byteIndex, address, readBit;
        private byte command;
    }
}
