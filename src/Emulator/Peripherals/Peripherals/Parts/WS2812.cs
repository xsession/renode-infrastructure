//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// WS2812B ("NeoPixel") LED chain on its data-in pin (input 0: the MCU pin's push-pull output). Each bit is
    /// a high pulse of about 0.4 µs (0) or 0.8 µs (1) in a 1.25 µs slot (threshold <see cref="Threshold"/>,
    /// 0.6 µs); a low time over 50 µs latches. Every LED takes the first 24 bits (G, R, B, MSB first; RGBW
    /// chains 32 bits with <c>bytesPerLed: 4</c>) and passes the rest on. <see cref="Color"/> gives an LED as
    /// RRGGBB; <see cref="Colors"/> all of them; <see cref="Frames"/> counts latches. As a picture (for
    /// <see cref="Video.DisplayFrame"/>) the chain is <c>columns</c> LEDs wide (default: one row), row after row,
    /// every other row reversed when <c>serpentine</c> (as many matrix boards are wired).
    /// </summary>
    public class WS2812 : IGPIOReceiver, Video.IDisplayFrameSource
    {
        public WS2812(IMachine machine, int count = 8, int bytesPerLed = 3, int columns = 0, bool serpentine = false)
        {
            this.machine = machine;
            Count = count;
            this.bytesPerLed = bytesPerLed;
            this.columns = columns > 0 ? columns : count;
            this.serpentine = serpentine;
            shown = new byte[count * bytesPerLed];
            Reset();
        }

        public int Count { get; }

        public double Threshold { get; set; } = 0.6e-6;

        public int Frames { get; private set; }

        /// <summary>Bits received in the last frame.</summary>
        public int LastFrameBits { get; private set; }

        public void Reset()
        {
            Array.Clear(shown, 0, shown.Length);
            buffer = new byte[shown.Length];
            bits = 0;
            highSince = lowSince = -1;
            Frames = 0;
        }

        /// <summary>LED n as RRGGBB (RRGGBBWW for RGBW chains).</summary>
        public string Color(int n)
        {
            if(n < 0 || n >= Count)
            {
                return "";
            }
            var o = n * bytesPerLed;
            var s = string.Format("{0:X2}{1:X2}{2:X2}", shown[o + 1], shown[o], shown[o + 2]);
            return bytesPerLed == 4 ? s + string.Format("{0:X2}", shown[o + 3]) : s;
        }

        public string Colors => string.Join(" ", Enumerable.Range(0, Count).Select(Color));

        public void OnGPIO(int number, bool value)
        {
            if(number != 0)
            {
                return;
            }
            var now = PartTime.Now(machine);
            if(value)
            {
                if(lowSince >= 0 && now - lowSince > 50e-6 && bits > 0)
                {
                    Latch();
                }
                highSince = now;
                return;
            }
            lowSince = now;
            if(highSince < 0)
            {
                return;
            }
            var width = now - highSince;
            highSince = -1;
            var bit = width > Threshold ? 1 : 0;
            if(bits < buffer.Length * 8)
            {
                if(bit != 0)
                {
                    buffer[bits / 8] |= (byte)(0x80 >> (bits % 8));
                }
                bits++;
            }
            // latch when the line stays low
            var b = bits;
            PartTime.After(machine, 60e-6, () =>
            {
                if(bits == b && b > 0 && highSince < 0)
                {
                    Latch();
                }
            });
        }

        public int FrameWidth => columns;

        public int FrameHeight => (Count + columns - 1) / columns;

        public bool FrameIsGrey => false;

        /// <summary>The LEDs as R, G, B bytes, laid out <c>columns</c> wide.</summary>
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
                var o = n * bytesPerLed;
                var j = (row * columns + column) * 3;
                frame[j] = shown[o + 1];
                frame[j + 1] = shown[o];
                frame[j + 2] = shown[o + 2];
            }
            return frame;
        }

        private void Latch()
        {
            var full = bits / (8 * bytesPerLed) * bytesPerLed;
            Array.Copy(buffer, shown, full);
            LastFrameBits = bits;
            Frames++;
            buffer = new byte[shown.Length];
            bits = 0;
        }

        private readonly IMachine machine;
        private readonly int bytesPerLed;
        private readonly int columns;
        private readonly bool serpentine;
        private readonly byte[] shown;
        private byte[] buffer;
        private int bits;
        private double highSince, lowSince;
    }
}
