//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Linq;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// TM1637 LED driver with a 4- or 6-digit 7-segment display, on its two-wire interface (not I2C):
    /// input 0 is CLK, input 1 is DIO as the MCU drives them (open-drain view: on an AVR port output 8+n);
    /// <see cref="Dio"/> goes to the DIO pin's input for the acknowledge. START is DIO falling while CLK is
    /// high, STOP DIO rising while CLK is high; bytes are LSB first, sampled on CLK rising, and the chip pulls
    /// DIO low from the falling edge after the 8th bit to the falling edge of the 9th clock (ACK).
    /// Commands: 0x40/0x44 data (auto-increment/fixed address), 0xC0 | address then segment bytes, 0x80 |
    /// 0x08 (on) | brightness. <see cref="Segments"/> are the digit bytes (bit 7 = colon/point),
    /// <see cref="Text"/> renders them as characters.
    /// </summary>
    public class TM1637 : IGPIOReceiver
    {
        public TM1637(IMachine machine, int digits = 4)
        {
            this.digits = digits;
            Dio = new GPIO();
            Reset();
        }

        public GPIO Dio { get; }

        public bool DisplayOn { get; private set; }

        public int Brightness { get; private set; }

        public string Segments => string.Join(" ", display.Take(digits).Select(b => b.ToString("X2")));

        public string Text
        {
            get
            {
                var sb = new StringBuilder();
                for(var i = 0; i < digits; i++)
                {
                    var b = display[i];
                    var idx = Array.IndexOf(Glyphs, (byte)(b & 0x7F));
                    sb.Append(idx >= 0 ? GlyphChars[idx] : '?');
                    if((b & 0x80) != 0)
                    {
                        sb.Append(':');
                    }
                }
                return DisplayOn ? sb.ToString() : "";
            }
        }

        public void Reset()
        {
            clk = dio = true;
            inFrame = false;
            bitCount = 0;
            shift = 0;
            byteIndex = 0;
            Array.Clear(display, 0, display.Length);
            DisplayOn = false;
            Brightness = 0;
            Dio.Set(true);
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                if(value == clk)
                {
                    return;
                }
                clk = value;
                if(!inFrame)
                {
                    return;
                }
                if(value)
                {
                    if(bitCount < 8)
                    {
                        if(dio)
                        {
                            shift |= 1 << bitCount;
                        }
                        bitCount++;
                    }
                }
                else
                {
                    if(bitCount == 8)
                    {
                        Dio.Set(false);     // ACK during the 9th clock
                        ByteReceived((byte)shift);
                        bitCount = 9;
                    }
                    else if(bitCount == 9)
                    {
                        Dio.Set(true);
                        bitCount = 0;
                        shift = 0;
                    }
                }
                return;
            }
            if(number == 1)
            {
                if(value == dio)
                {
                    return;
                }
                dio = value;
                if(clk && !value)
                {
                    inFrame = true;     // START
                    bitCount = 0;
                    shift = 0;
                    byteIndex = 0;
                }
                else if(clk && value && inFrame)
                {
                    inFrame = false;    // STOP
                    Dio.Set(true);
                }
            }
        }

        private void ByteReceived(byte b)
        {
            if(byteIndex == 0)
            {
                switch(b & 0xC0)
                {
                case 0x40:
                    autoIncrement = (b & 0x04) == 0;
                    break;
                case 0x80:
                    DisplayOn = (b & 0x08) != 0;
                    Brightness = b & 7;
                    break;
                case 0xC0:
                    address = b & 0x07;
                    break;
                default:
                    break;
                }
                command = b;
            }
            else if((command & 0xC0) == 0xC0)
            {
                if(address < display.Length)
                {
                    display[address] = b;
                }
                if(autoIncrement)
                {
                    address++;
                }
            }
            byteIndex++;
        }

        private static readonly byte[] Glyphs = { 0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F, 0x77, 0x7C, 0x39, 0x5E, 0x79, 0x71, 0x40, 0x00, 0x76, 0x38, 0x73, 0x3E, 0x54, 0x5C, 0x63 };
        private const string GlyphChars = "0123456789AbCdEF- HLPUno°";

        private readonly int digits;
        private readonly byte[] display = new byte[6];
        private bool clk, dio, inFrame, autoIncrement = true;
        private int bitCount, shift, byteIndex, address;
        private byte command;
    }
}
