//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// The 8080-series (Intel) parallel MCU interface of a display controller, driven bit by bit from GPIO pins, as
    /// Arduino libraries do it (U8g2's "8080" constructors, UTFT, MCUFRIEND shields). The controller's
    /// <see cref="IGPIOReceiver"/> forwards its inputs here; the input numbers are the same for every part:
    /// <list type="bullet">
    /// <item>0 D/C (A0, RS): low = command, high = data (or parameter);</item>
    /// <item>1 WR#: a write cycle latches D/C and the data lines on the rising edge of WR# while CS# is low;</item>
    /// <item>2 RD#: read strobe (reads are not driven back onto the pins: the bus is write only here);</item>
    /// <item>3 CS#: chip select, low active; an input that is never wired stays low (selected);</item>
    /// <item>4 RES#: a falling edge resets the controller;</item>
    /// <item>8-31 D0-D23 (8-bit buses use D0-D7, 16-bit ones D0-D15).</item>
    /// </list>
    /// The 8080 write cycle (data latched at the rising edge of WR# with CS# low) is the same on all of them; see e.g.
    /// the SSD1963 data sheet section 7.1.2 and the ST7565 / ST7567A data sheets' 8080 timing.
    /// </summary>
    public class Parallel8080
    {
        public Parallel8080(Action<bool, int> write, Action reset = null)
        {
            this.write = write;
            this.reset = reset;
        }

        public const int DC = 0, WR = 1, RD = 2, CS = 3, RES = 4, D0 = 8;

        /// <summary>Write cycles latched (WR# rising edges with CS# low).</summary>
        public long Writes { get; private set; }

        public int Data => data;

        /// <summary>Handles a pin of the parallel bus; false for a number that is not one of them.</summary>
        public bool OnGPIO(int number, bool value)
        {
            if(number >= D0 && number < D0 + 24)
            {
                var bit = 1 << (number - D0);
                data = value ? data | bit : data & ~bit;
                return true;
            }
            switch(number)
            {
            case DC:
                dc = value;
                return true;
            case WR:
                if(value && !wr && !cs)
                {
                    Writes++;
                    write(dc, data);
                }
                wr = value;
                return true;
            case RD:
                return true;
            case CS:
                cs = value;
                return true;
            case RES:
                if(!value && res)
                {
                    reset?.Invoke();
                }
                res = value;
                return true;
            default:
                return false;
            }
        }

        /// <summary>The level of D/C (also used as the A0 / D/C input of the serial interfaces).</summary>
        public bool DataSelected => dc;

        private readonly Action<bool, int> write;
        private readonly Action reset;
        private int data;
        private bool dc, wr, cs, res = true;
    }
}
