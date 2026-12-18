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
    /// SK9822 (Opsco / Normand) two-wire RGB LED chain, the APA102 clone. The wire format is the APA102's (an inner
    /// <see cref="APA102"/> does the shifting: start frame of 32 zero bits, one word per LED of three ones, a 5-bit
    /// global brightness, blue, green, red, MSB first, data taken at the rising clock edge). What differs, as measured
    /// by T. Böscke ("SK9822 - a clone of the APA102?", cpldcpu.com, 2016) and as FastLED 3.10's SK9822 encoder notes:
    /// <list type="bullet">
    /// <item>The LEDs do not show a new word at once: an SK9822 copies the word it took into its PWM registers when it
    /// sees the next 32 zero bits (a start frame, or the extra "reset frame" of 32 zeros that SK9822-aware drivers send
    /// after the data). So a driver that sends start frame, LED words and an end frame of ones (FastLED 3.10's SK9822
    /// controller, the APA102 way) shows each picture one update late, all LEDs at the same time. The zeros reach LED n
    /// half a clock per LED later (each LED re-times the stream on the other clock edge), so LED n latches
    /// <c>n / 2</c> clocks after the zero frame is complete at the chain's input.</item>
    /// <item>The 5-bit global brightness sets the drive current (a programmable current source) instead of a second,
    /// slow PWM; the colour PWM runs at about 4.7 kHz (APA102: 19.2 kHz, with a 440 Hz brightness PWM on top).
    /// <see cref="Shown"/> takes the light as colour x brightness / 31 - linear in the current, which the
    /// source above does not state.</item>
    /// </list>
    /// Wiring as APA102: on an SPI master as an always-selected slave (MOSI = DI, SCK = CI), or GPIO input 0 = DI,
    /// input 1 = CI. <see cref="Color"/> / <see cref="Brightness"/> / <see cref="Shown"/> are what the LEDs show (the
    /// latched registers); <see cref="Pending"/> is the word an LED holds but does not show yet; <see cref="Latches"/>
    /// counts zero frames that latched the chain. LEDs start dark (the data sheet's power-on state was not found).
    /// </summary>
    public class SK9822 : IGPIOReceiver, ISPIPeripheral, Video.IDisplayFrameSource
    {
        public SK9822(IMachine machine, int count = 8, int columns = 0, bool serpentine = false)
        {
            Count = count;
            this.columns = columns > 0 ? columns : count;
            this.serpentine = serpentine;
            chain = new APA102(machine, count, columns, serpentine);
            shown = new uint[count];
            Reset();
        }

        public int Count { get; }

        /// <summary>Zero frames (32 zero bits) that latched at least LED 0.</summary>
        public int Latches { get; private set; }

        /// <summary>Start frames followed by LED words (as APA102.Frames).</summary>
        public int Frames => chain.Frames;

        public void Reset()
        {
            chain.Reset();
            Array.Clear(shown, 0, shown.Length);
            zeros = 0;
            sinceZeroFrame = -1;
            latchedUpTo = -1;
            Latches = 0;
            wordBits = 0;
            inWord = synced = false;
            data = clock = false;
        }

        /// <summary>LED n as RRGGBB, as it is shown (the latched colour bytes).</summary>
        public string Color(int n) => n < 0 || n >= Count ? "" : string.Format("{0:X6}", shown[n] & 0xFFFFFF);

        public int Brightness(int n) => n < 0 || n >= Count ? -1 : (int)(shown[n] >> 24);

        /// <summary>LED n's light as RRGGBB: every channel scaled by brightness / 31.</summary>
        public string Shown(int n)
        {
            if(n < 0 || n >= Count)
            {
                return "";
            }
            var w = shown[n];
            var bri = w >> 24;
            Func<uint, uint> s = c => (c * bri + 15) / 31;
            return string.Format("{0:X2}{1:X2}{2:X2}", s((w >> 16) & 0xFF), s((w >> 8) & 0xFF), s(w & 0xFF));
        }

        /// <summary>LED n's received word (RRGGBB, brightness), not latched yet if it differs from Color/Brightness.</summary>
        public string Pending(int n) => n < 0 || n >= Count ? "" : chain.Color(n) + " " + chain.Brightness(n);

        public string Colors => string.Join(" ", Enumerable.Range(0, Count).Select(Color));

        public string Brightnesses => string.Join(" ", Enumerable.Range(0, Count).Select(Brightness));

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
                var row = n / columns;
                var column = n % columns;
                if(serpentine && (row & 1) == 1)
                {
                    column = columns - 1 - column;
                }
                var c = Convert.ToUInt32(Shown(n), 16);
                var j = (row * columns + column) * 3;
                frame[j] = (byte)(c >> 16);
                frame[j + 1] = (byte)(c >> 8);
                frame[j + 2] = (byte)c;
            }
            return frame;
        }

        private void Bit(bool bit)
        {
            // LEDs still waiting for the zero frame that went by: LED n sees it n / 2 clocks later
            if(sinceZeroFrame >= 0)
            {
                sinceZeroFrame++;
                LatchUpTo(Math.Min(Count - 1, 2 * sinceZeroFrame));
            }
            chain.OnGPIO(0, bit);
            chain.OnGPIO(1, true);
            chain.OnGPIO(1, false);
            // a zero frame is 32 zero bits outside an LED word (an LED word may end in up to 29 zeros)
            if(inWord)
            {
                if(++wordBits == 32)
                {
                    inWord = false;
                }
                return;
            }
            if(!bit)
            {
                if(++zeros == 32)
                {
                    synced = true;
                    Latches++;
                    latchedUpTo = -1;
                    sinceZeroFrame = 0;
                    LatchUpTo(0);
                }
                return;
            }
            zeros = 0;
            if(synced)
            {
                inWord = true;
                wordBits = 1;
            }
        }

        private void LatchUpTo(int last)
        {
            for(var n = latchedUpTo + 1; n <= last; n++)
            {
                var c = Convert.ToUInt32(chain.Color(n), 16);
                shown[n] = (uint)chain.Brightness(n) << 24 | c;
            }
            if(last > latchedUpTo)
            {
                latchedUpTo = last;
            }
            if(latchedUpTo >= Count - 1)
            {
                sinceZeroFrame = -1;
            }
        }

        private readonly APA102 chain;
        private readonly uint[] shown;
        private readonly int columns;
        private readonly bool serpentine;
        private int zeros, sinceZeroFrame, latchedUpTo, wordBits;
        private bool data, clock, inWord, synced;
    }
}
