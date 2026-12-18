//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// P9813 (DMS Microelectronics) chainable full-colour LED driver, as on the Grove "Chainable RGB LED" and the Total
    /// Control Lighting pixels: a two-wire synchronous line, data (DIN) latched on the rising edge of the clock (CIN),
    /// MSB first (data sheet section 5). A frame is a start frame of 32 zero bits, then one 32-bit word per LED: the flag
    /// bits (two ones), the check bits ~B7 ~B6 ~G7 ~G6 ~R7 ~R6, then blue, green, red (8 bits each) - and 32 zero bits
    /// after the last LED. Each driver keeps the first word after a start frame and passes the rest on.
    /// The data sheet does not say what a driver does with a word whose check bits are wrong: this model keeps the
    /// colour and counts the word in <see cref="BadWords"/>.
    /// Wired two ways: on an SPI master as an always-selected slave (MOSI = DIN, SCK = CIN; register at -1 on the AVR
    /// SPI), or bit-banged: GPIO input 0 = DIN, input 1 = CIN. <see cref="Color"/> gives an LED as RRGGBB.
    /// </summary>
    public class P9813 : IGPIOReceiver, ISPIPeripheral, Video.IDisplayFrameSource
    {
        public P9813(IMachine machine, int count = 8, int columns = 0)
        {
            Count = count;
            this.columns = columns > 0 ? columns : count;
            leds = new uint[count];
            Reset();
        }

        public int Count { get; }

        /// <summary>Start frames followed by at least one LED word.</summary>
        public int Frames { get; private set; }

        /// <summary>LED words whose check bits do not match their colour.</summary>
        public int BadWords { get; private set; }

        /// <summary>LED words received since the last start frame (including those passed beyond the chain).</summary>
        public int LastFrameLeds { get; private set; }

        /// <summary>Rising CIN edges seen on the GPIO inputs, and how many of them took a 1.</summary>
        public int ClockEdges { get; private set; }
        public int OneBits { get; private set; }

        public void Reset()
        {
            Array.Clear(leds, 0, leds.Length);
            zeros = 0;
            synced = inWord = false;
            word = 0;
            wordBits = index = 0;
            Frames = BadWords = LastFrameLeds = 0;
            data = clock = false;
        }

        /// <summary>LED n as RRGGBB.</summary>
        public string Color(int n) => n < 0 || n >= Count ? "" : leds[n].ToString("X6");

        public string Colors => string.Join(" ", Enumerable.Range(0, Count).Select(Color));

        public byte Transmit(byte b)
        {
            for(var i = 7; i >= 0; i--)
            {
                Bit((b >> i & 1) != 0);
            }
            return 0xFF;
        }

        public void FinishTransmission()
        {
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                data = value;
            }
            else if(number == 1)
            {
                if(value && !clock)
                {
                    ClockEdges++;
                    if(data)
                    {
                        OneBits++;
                    }
                    Bit(data);
                }
                clock = value;
            }
        }

        public int FrameWidth => columns;
        public int FrameHeight => (Count + columns - 1) / columns;
        public bool FrameIsGrey => false;

        public byte[] RenderFrame()
        {
            var frame = new byte[FrameWidth * FrameHeight * 3];
            for(var n = 0; n < Count; n++)
            {
                frame[n * 3] = (byte)(leds[n] >> 16);
                frame[n * 3 + 1] = (byte)(leds[n] >> 8);
                frame[n * 3 + 2] = (byte)leds[n];
            }
            return frame;
        }

        private void Bit(bool bit)
        {
            if(inWord)
            {
                word = (word << 1) | (bit ? 1u : 0u);
                if(++wordBits == 32)
                {
                    inWord = false;
                    var blue = (word >> 16) & 0xFF;
                    var green = (word >> 8) & 0xFF;
                    var red = word & 0xFF;
                    var check = (~blue & 0xC0) >> 2 | (~green & 0xC0) >> 4 | (~red & 0xC0) >> 6;
                    if(((word >> 24) & 0x3F) != check)
                    {
                        BadWords++;
                    }
                    if(index == 0)
                    {
                        Frames++;
                    }
                    if(index < Count)
                    {
                        leds[index] = red << 16 | green << 8 | blue;
                    }
                    index++;
                    LastFrameLeds = index;
                }
                return;
            }
            if(!bit)
            {
                if(++zeros >= 32)
                {
                    synced = true;
                    index = 0;
                }
                return;
            }
            zeros = 0;
            if(synced)
            {
                // a word starts with its first flag bit
                inWord = true;
                word = 1;
                wordBits = 1;
            }
        }

        private readonly uint[] leds;
        private readonly int columns;
        private int zeros, wordBits, index;
        private uint word;
        private bool synced, inWord, data, clock;
    }
}
