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
    /// LPD8806 LED strip (one chip drives two RGB LEDs, 7-bit PWM per channel), on a two-wire synchronous line (data
    /// latched on the rising edge of the clock, MSB first). Every colour byte has bit 7 set and its brightness in bits
    /// 6-0; each chip takes the first colour bytes it sees and passes the rest on. A zero byte (bit 7 clear) resets the
    /// pass-through, so the next colour byte goes to the first LED again (Adafruit LPD8806 library documentation;
    /// FastLED's LPD8806 controller sends 3 bytes per LED then (3n + 63) / 64 zero bytes). The byte order on the
    /// usual strips is green, red, blue (<paramref name="order"/> gives it; FastLED's and Adafruit's drivers say GRB).
    /// Adafruit documents that one zero byte resets the chain for about 32 LEDs; this model resets the whole chain on
    /// any zero byte and records the length of the last zero run (<see cref="LastLatchBytes"/>) so a test can check it.
    /// Wired on an SPI master as an always-selected slave (MOSI = DI, SCK = CI) or bit-banged: GPIO input 0 = DI,
    /// input 1 = CI. <see cref="Color"/> gives an LED as RRGGBB, each channel the 7-bit value doubled (0-254).
    /// </summary>
    public class LPD8806 : IGPIOReceiver, ISPIPeripheral, Video.IDisplayFrameSource
    {
        public LPD8806(IMachine machine, int count = 8, int columns = 0, string order = "GRB")
        {
            if(order.Length != 3 || order.Except("RGB").Any() || order.Distinct().Count() != 3)
            {
                throw new ArgumentException("order must be a permutation of RGB");
            }
            Count = count;
            this.columns = columns > 0 ? columns : count;
            this.order = order;
            values = new byte[count * 3];
            Reset();
        }

        public int Count { get; }

        /// <summary>Latches (runs of zero bytes) that followed colour data.</summary>
        public int Frames { get; private set; }

        /// <summary>Zero bytes in the last run.</summary>
        public int LastLatchBytes { get; private set; }

        /// <summary>Colour bytes received in the last frame (including those passed beyond the strip).</summary>
        public int LastFrameBytes { get; private set; }

        public void Reset()
        {
            Array.Clear(values, 0, values.Length);
            position = 0;
            zeroRun = 0;
            Frames = LastLatchBytes = LastFrameBytes = 0;
            shift = 0;
            bits = 0;
            data = clock = false;
        }

        /// <summary>The 7-bit value of channel c ('R', 'G' or 'B') of LED n.</summary>
        public int Channel(int n, string c) => n < 0 || n >= Count ? -1 : values[n * 3 + order.IndexOf(c.ToUpperInvariant()[0])];

        /// <summary>LED n as RRGGBB, each channel's 7-bit value times two.</summary>
        public string Color(int n)
        {
            if(n < 0 || n >= Count)
            {
                return "";
            }
            return string.Format("{0:X2}{1:X2}{2:X2}", Channel(n, "R") * 2, Channel(n, "G") * 2, Channel(n, "B") * 2);
        }

        public string Colors => string.Join(" ", Enumerable.Range(0, Count).Select(Color));

        public byte Transmit(byte b)
        {
            Byte(b);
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
                    // bytes are counted from power-up (the data sheet gives no other framing)
                    shift = (shift << 1 | (data ? 1 : 0)) & 0xFF;
                    if(++bits == 8)
                    {
                        Byte((byte)shift);
                        bits = 0;
                    }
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
                frame[n * 3] = (byte)(Channel(n, "R") * 2);
                frame[n * 3 + 1] = (byte)(Channel(n, "G") * 2);
                frame[n * 3 + 2] = (byte)(Channel(n, "B") * 2);
            }
            return frame;
        }

        private void Byte(byte b)
        {
            if((b & 0x80) == 0)
            {
                if(zeroRun == 0 && position > 0)
                {
                    Frames++;
                    LastFrameBytes = position;
                }
                zeroRun++;
                LastLatchBytes = zeroRun;
                position = 0;
                return;
            }
            zeroRun = 0;
            if(position < values.Length)
            {
                values[position] = (byte)(b & 0x7F);
            }
            position++;
        }

        private readonly byte[] values;
        private readonly int columns;
        private readonly string order;
        private int position, zeroRun, shift, bits;
        private bool data, clock;
    }
}
