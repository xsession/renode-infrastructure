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
    /// APA102 / APA102C / SK9822 ("DotStar") LED chain: a two-wire synchronous line, data (DI) sampled on the
    /// rising edge of the clock (CI), MSB first. A frame is a start frame of 32 zero bits, then one 32-bit word per
    /// LED - three ones, a 5-bit global brightness, then blue, green, red (8 bits each) - and an end frame (ones;
    /// its only job is to push the last bits through the chain, half a clock per LED). Every LED keeps the first
    /// LED word after a start frame and passes the rest on; the LED shows its colour as soon as its word is in
    /// (there is no latch, and no timing to obey: the clock can stop at any time).
    /// Wired two ways: on an SPI master as an always-selected slave (MOSI = DI, SCK = CI; register at -1 on the
    /// AVR SPI), or bit-banged on two pins: GPIO input 0 = DI, input 1 = CI.
    /// <see cref="Color"/> gives an LED as RRGGBB (the 8-bit values as sent), <see cref="Brightness"/> its 5-bit
    /// global brightness (0-31), <see cref="Shown"/> the light it gives (each channel x brightness / 31);
    /// <see cref="Frames"/> counts start frames that were followed by LED data. As a picture (for
    /// <see cref="Video.DisplayFrame"/>) the chain is <c>columns</c> LEDs wide, as the WS2812 model.
    /// </summary>
    public class APA102 : IGPIOReceiver, ISPIPeripheral, Video.IDisplayFrameSource
    {
        public APA102(IMachine machine, int count = 8, int columns = 0, bool serpentine = false)
        {
            Count = count;
            this.columns = columns > 0 ? columns : count;
            this.serpentine = serpentine;
            leds = new uint[count];
            Reset();
        }

        public int Count { get; }

        /// <summary>Start frames followed by at least one LED word.</summary>
        public int Frames { get; private set; }

        /// <summary>LED words received since the last start frame (including those passed beyond the chain).</summary>
        public int LastFrameLeds { get; private set; }

        public void Reset()
        {
            Array.Clear(leds, 0, leds.Length);
            zeros = 0;
            synced = false;
            inWord = false;
            word = 0;
            wordBits = 0;
            index = 0;
            Frames = 0;
            LastFrameLeds = 0;
            data = clock = false;
        }

        /// <summary>LED n as RRGGBB (the colour bytes as sent, without the global brightness).</summary>
        public string Color(int n)
        {
            if(n < 0 || n >= Count)
            {
                return "";
            }
            var w = leds[n];
            return string.Format("{0:X2}{1:X2}{2:X2}", w & 0xFF, (w >> 8) & 0xFF, (w >> 16) & 0xFF);
        }

        /// <summary>LED n's 5-bit global brightness (0-31).</summary>
        public int Brightness(int n)
        {
            return n < 0 || n >= Count ? -1 : (int)(leds[n] >> 24) & 0x1F;
        }

        /// <summary>LED n's light as RRGGBB: every channel scaled by brightness / 31.</summary>
        public string Shown(int n)
        {
            if(n < 0 || n >= Count)
            {
                return "";
            }
            var w = leds[n];
            var bri = (w >> 24) & 0x1F;
            Func<uint, uint> s = c => (c * bri + 15) / 31;
            return string.Format("{0:X2}{1:X2}{2:X2}", s(w & 0xFF), s((w >> 8) & 0xFF), s((w >> 16) & 0xFF));
        }

        public string Colors => string.Join(" ", Enumerable.Range(0, Count).Select(Color));

        public string Brightnesses => string.Join(" ", Enumerable.Range(0, Count).Select(Brightness));

        // ---- SPI (MOSI = DI, SCK = CI) ----

        public byte Transmit(byte b)
        {
            for(var i = 7; i >= 0; i--)
            {
                Bit((b >> i & 1) != 0);
            }
            return 0xFF;    // the chain has no data output to the master
        }

        public void FinishTransmission()
        {
        }

        // ---- bit-banged: input 0 = DI, input 1 = CI ----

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
                    Bit(data);
                }
                clock = value;
            }
        }

        public int FrameWidth => columns;

        public int FrameHeight => (Count + columns - 1) / columns;

        public bool FrameIsGrey => false;

        /// <summary>The light of the LEDs (<see cref="Shown"/>) as R, G, B bytes, laid out <c>columns</c> wide.</summary>
        public byte[] RenderFrame()
        {
            var frame = new byte[FrameWidth * FrameHeight * 3];
            for(var n = 0; n < Count; n++)
            {
                var row = n / columns;
                var column = n % columns;
                if(serpentine && (row & 1) == 1)
                {
                    column = columns - 1 - column;
                }
                var w = leds[n];
                var bri = (w >> 24) & 0x1F;
                var j = (row * columns + column) * 3;
                frame[j] = (byte)(((w & 0xFF) * bri + 15) / 31);
                frame[j + 1] = (byte)((((w >> 8) & 0xFF) * bri + 15) / 31);
                frame[j + 2] = (byte)((((w >> 16) & 0xFF) * bri + 15) / 31);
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
                    // word: 111 bbbbb | blue | green | red ; stored as bri << 24 | red | green << 8 | blue << 16
                    var stored = ((word >> 24) & 0x1F) << 24 | (word & 0xFF) | ((word >> 8) & 0xFF) << 8 | ((word >> 16) & 0xFF) << 16;
                    if(index == 0)
                    {
                        Frames++;
                    }
                    if(index < Count)
                    {
                        leds[index] = stored;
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
                    // start frame: the first LED takes the next word again
                    synced = true;
                    index = 0;
                }
                return;
            }
            zeros = 0;
            if(synced)
            {
                // an LED word starts with its first '1' bit (the three marker bits)
                inWord = true;
                word = 1;
                wordBits = 1;
            }
        }

        private readonly uint[] leds;
        private readonly int columns;
        private readonly bool serpentine;
        private int zeros, wordBits, index;
        private uint word;
        private bool synced, inWord, data, clock;
    }
}
