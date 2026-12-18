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
    /// TM1650 (Titan Micro) LED driver with key scan: 4 digits x 8 segments (or 7 segments and a key flag) and a 7 x 4 key
    /// matrix, on a two-wire interface that looks like I2C but has no device address (TM1650 data sheet V1.0 English and
    /// V2.0/V2.1 Chinese, sections "protocol", "command", "key scan codes"):
    /// <list type="bullet">
    /// <item>GPIO inputs: 0 = SCL, 1 = SDA as the MCU drives them (wire the open-drain "bus" view, AVR port output 8+n, so a
    /// released line reads high); inputs 8-35 are the keys (8 + 4 x (KI - 1) + DIG - 1, true = pressed). <see cref="Sda"/>
    /// goes to the SDA pin's input: the chip's open-drain output (high = released).</item>
    /// <item>START: SDA falls while SCL is high; STOP: SDA rises while SCL is high. Bytes go MSB first, taken at the rising
    /// edge of SCL. After the falling edge of the 8th clock the chip pulls SDA low (ACK).</item>
    /// <item>A transfer is two bytes. 48H then the system parameters: B6:B4 brightness (000 = level 8, 001-111 = levels
    /// 1-7), B3 = 1 7-segment mode (DP/KP is the key flag output), 0 8-segment mode, B2 = 1 standby, B0 = 1 display on.
    /// 68H / 6AH / 6CH / 6EH then the segment byte of DIG1-DIG4 (B0 = A ... B6 = G, B7 = DP).</item>
    /// <item>Read key: 49H / 4FH (01001xx1), then the chip puts out the key code MSB first, each bit from a falling edge of
    /// SCL. Key code: B7 = 0, B6 = 1 while the key is pressed, B5:B3 = KI - 1, B2 = 1, B1:B0 = DIG - 1 (44H-77H); KI1 and
    /// KI2 together on one DIG give 7CH-7FH; of several keys the lowest code wins; when the key is released B6 goes to 0;
    /// the code is 2EH from power-on until a key is pressed. Keys are scanned only while the display is on.</item>
    /// <item>In 7-segment mode with the display on, <see cref="KeyFlag"/> (DP/KP) is low from a key press until the key
    /// data is read (or the display goes off).</item>
    /// </list>
    /// Not in the data sheets, so chosen here: the display is off and the digit registers 0 after power-on; the ACK is
    /// released at the falling edge of the 9th clock (the data sheet says "at the rising edge"; I2C masters sample it while
    /// SCL is high); a transfer of a single byte or with other first bytes is ignored; the key code is taken at the moment
    /// of the read (no 2 x 40 ms debounce).
    /// <see cref="Segments"/> / <see cref="Text"/> are the four digits (for Video.SegmentDisplay), <see cref="Level"/> the
    /// brightness level (1-8, 0 when off or in standby).
    /// </summary>
    public class TM1650 : IGPIOReceiver
    {
        public TM1650(IMachine machine)
        {
            Sda = new GPIO();
            Reset();
        }

        public GPIO Sda { get; }

        /// <summary>DP/KP as the key flag in 7-segment mode (true = high, no key waiting).</summary>
        public bool KeyFlag => !(SevenSegment && Showing && keyWaiting);

        public bool DisplayOn { get; private set; }

        public bool Standby { get; private set; }

        public bool SevenSegment { get; private set; }

        /// <summary>The brightness field B6:B4 as written (0 = level 8).</summary>
        public int Brightness { get; private set; }

        /// <summary>The brightness level 1-8, 0 when the display does not show.</summary>
        public int Level => Showing ? (Brightness == 0 ? 8 : Brightness) : 0;

        public bool Showing => DisplayOn && !Standby;

        /// <summary>The key code the next read gives.</summary>
        public int KeyCode => CurrentCode();

        public int KeyReads { get; private set; }

        public int Transfers { get; private set; }

        public string Display => string.Join(" ", digit.Select(b => b.ToString("X2")));

        public string Segments => string.Join(" ", digit.Select(b => (Showing ? (SevenSegment ? b & 0x7F : b) : 0).ToString("X2")));

        public string Text
        {
            get
            {
                if(!Showing)
                {
                    return "";
                }
                var sb = new StringBuilder();
                foreach(var b in digit)
                {
                    var idx = Array.IndexOf(Glyphs, (byte)(b & 0x7F));
                    sb.Append(idx >= 0 ? GlyphChars[idx] : '?');
                    if(!SevenSegment && (b & 0x80) != 0)
                    {
                        sb.Append('.');
                    }
                }
                return sb.ToString();
            }
        }

        /// <summary>Press (true) or release the key between KI (1-7) and DIG (1-4).</summary>
        public void SetKey(int ki, int dig, bool pressed)
        {
            if(ki < 1 || ki > 7 || dig < 1 || dig > 4)
            {
                return;
            }
            var was = keys[ki - 1, dig - 1];
            keys[ki - 1, dig - 1] = pressed;
            if(pressed && !was && Showing)
            {
                lastCode = CurrentCode();
                keyWaiting = true;
            }
        }

        public void Reset()
        {
            Array.Clear(digit, 0, digit.Length);
            Array.Clear(keys, 0, keys.Length);
            DisplayOn = false;
            Standby = false;
            SevenSegment = false;
            Brightness = 0;
            KeyReads = 0;
            Transfers = 0;
            lastCode = 0x2E;
            keyWaiting = false;
            scl = sda = true;
            inFrame = false;
            ResetByte();
            Sda.Set(true);
        }

        public void OnGPIO(int number, bool value)
        {
            if(number >= 8 && number < 8 + 28)
            {
                var k = number - 8;
                SetKey(k / 4 + 1, k % 4 + 1, value);
                return;
            }
            if(number == 0)
            {
                if(value == scl)
                {
                    return;
                }
                scl = value;
                if(inFrame)
                {
                    if(value)
                    {
                        ClockRising();
                    }
                    else
                    {
                        ClockFalling();
                    }
                }
            }
            else if(number == 1)
            {
                if(value == sda)
                {
                    return;
                }
                sda = value;
                if(scl && !value)
                {
                    inFrame = true;     // START
                    byteIndex = 0;
                    ResetByte();
                    Sda.Set(true);
                }
                else if(scl && value && inFrame)
                {
                    inFrame = false;    // STOP
                    Transfers++;
                    Sda.Set(true);
                }
            }
        }

        private void ResetByte()
        {
            bits = 0;
            shift = 0;
            reading = false;
        }

        private void ClockRising()
        {
            if(reading || bits >= 8)
            {
                if(reading && bits < 8)
                {
                    bits++;     // the master samples our bit
                }
                else
                {
                    bits = 9;   // 9th clock (ACK)
                }
                return;
            }
            shift = (shift << 1) | (sda ? 1 : 0);
            bits++;
        }

        private void ClockFalling()
        {
            if(reading)
            {
                if(bits < 8)
                {
                    Sda.Set((readValue >> (7 - bits) & 1) != 0);
                }
                else if(bits == 8)
                {
                    Sda.Set(true);  // the master's acknowledge clock
                }
                else
                {
                    ResetByte();
                    byteIndex++;
                    Sda.Set(true);
                }
                return;
            }
            if(bits == 8)
            {
                Sda.Set(false);     // ACK
                ByteReceived((byte)shift);
            }
            else if(bits == 9)
            {
                Sda.Set(true);
                var startRead = pendingRead;
                pendingRead = false;
                ResetByte();
                if(startRead)
                {
                    reading = true;
                    readValue = CurrentCode();
                    keyWaiting = false;
                    KeyReads++;
                    Sda.Set((readValue >> 7 & 1) != 0);
                }
            }
        }

        private void ByteReceived(byte b)
        {
            if(byteIndex == 0)
            {
                first = b;
                byteIndex = 1;
                pendingRead = (b & 0xF9) == 0x49;
                return;
            }
            if(byteIndex == 1)
            {
                if(first == 0x48)
                {
                    Brightness = (b >> 4) & 7;
                    SevenSegment = (b & 0x08) != 0;
                    Standby = (b & 0x04) != 0;
                    DisplayOn = (b & 0x01) != 0;
                    if(!Showing)
                    {
                        keyWaiting = false;
                    }
                }
                else if(first >= 0x68 && first <= 0x6E && (first & 1) == 0)
                {
                    digit[(first - 0x68) / 2] = b;
                }
            }
            byteIndex++;
        }

        private int CurrentCode()
        {
            if(!Showing)
            {
                return lastCode;
            }
            var best = -1;
            for(var d = 0; d < 4; d++)
            {
                if(keys[0, d] && keys[1, d])
                {
                    best = 0x7C + d;    // KI1 + KI2 on one DIG comes first
                    break;
                }
            }
            if(best < 0)
            {
                for(var ki = 0; ki < 7 && best < 0; ki++)
                {
                    for(var d = 0; d < 4; d++)
                    {
                        if(keys[ki, d])
                        {
                            best = 0x44 | ki << 3 | d;
                            break;
                        }
                    }
                }
            }
            if(best >= 0)
            {
                lastCode = best;
                return best;
            }
            if((lastCode & 0x40) != 0)
            {
                lastCode &= ~0x40;  // released
            }
            return lastCode;
        }

        private static readonly byte[] Glyphs = { 0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F, 0x77, 0x7C, 0x39, 0x5E, 0x79, 0x71, 0x40, 0x00, 0x76, 0x38, 0x73, 0x3E, 0x54, 0x5C, 0x63 };
        private const string GlyphChars = "0123456789AbCdEF- HLPUno°";

        private readonly byte[] digit = new byte[4];
        private readonly bool[,] keys = new bool[7, 4];
        private bool scl, sda, inFrame, reading, pendingRead, keyWaiting;
        private int bits, shift, byteIndex, readValue, lastCode;
        private byte first;
    }
}
