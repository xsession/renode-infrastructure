//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// TI TLC59711 12-channel (4 x RGB) 16-bit PWM constant-current LED driver with a 2-wire interface (data sheet
    /// SBVS181A, October 2011, revised July 2012), as on the Adafruit 12-channel breakout; <c>chips</c> devices in a
    /// daisy chain (SDTO of one to SDTI of the next; chip 0 is the one wired to the MCU, so its data are sent last). GPIO inputs: 0 = SCKI, 1 = SDTI (MCU pins, bit-banged or
    /// shiftOut).
    /// <list type="bullet">
    /// <item>224-bit shift register per chip: on each SCKI rising edge SDTI goes into the LSB and everything moves
    /// towards the MSB; the MSB feeds the next chip. No default content at power-up.</item>
    /// <item>Internal latch pulse (figure 25): when no SCKI rising edge comes for 8 x the period between the last two
    /// rising edges, bounded by tD6: 8 / fOSC and 16384 / fOSC (fOSC 10 MHz typical: 0.8 µs and 1.64 ms), each chip whose six
    /// MSBs hold the write command 25h copies its 218 LSBs into its data latch; other chips keep their latch.
    /// The latch is checked lazily: at the next rising edge and whenever a property is read.</item>
    /// <item>Data latch (figure 24, table 5): bit 217 OUTTMG, 216 EXTGCK, 215 TMGRST, 214 DSPRPT, 213 BLANK (1 at
    /// power-up: all outputs off), 212-206 BCB, 205-199 BCG, 198-192 BCR (7-bit global brightness), then 16-bit
    /// grayscale: bits 191-176 OUTB3, 175-160 OUTG3, 159-144 OUTR3, ... 15-0 OUTR0.</item>
    /// <item>Output: on fraction = GS / 65535 (16-bit ES-PWM), current = IOLCMax · BC / 127 (<c>iMax</c> mA from
    /// the IREF resistor; the Adafruit board's value is not taken from a source here: 60 mA default, the part's
    /// maximum). BLANK = 1: off. With DSPRPT = 0 the PWM runs only once after a latch; shown here as off once that
    /// period (65536 GS clocks of the 10 MHz internal oscillator = 6.55 ms, EXTGCK 0) is over.</item>
    /// </list>
    /// <see cref="Grayscale"/>(chip, channel 0..11 = R0 G0 B0 R1 ...), <see cref="BrightnessControl"/>(chip, colour
    /// 0 = R, 1 = G, 2 = B), <see cref="Brightness"/>(chip, channel) = GS/65535 · BC/127 (0 while blank),
    /// <see cref="Function"/>(chip) = "OUTTMG,EXTGCK,TMGRST,DSPRPT,BLANK" bits, <see cref="Latches"/>, <see cref="Rejected"/>
    /// (latch pulses with a chip whose command was not 25h).
    /// </summary>
    public class TLC59711 : IGPIOReceiver
    {
        public TLC59711(IMachine machine, int chips = 1, double iMax = 60)
        {
            if(chips < 1 || chips > 64)
            {
                throw new ConstructionException("TLC59711: chips is 1..64");
            }
            this.machine = machine;
            Chips = chips;
            IMax = iMax;
            shift = new bool[chips * 224];
            latch = new bool[chips][];
            latchTime = new double[chips];
            Reset();
        }

        public int Chips { get; }
        public double IMax { get; set; }
        public int Latches { get; private set; }
        public int Rejected { get; private set; }
        public long Clocks { get; private set; }

        public void Reset()
        {
            for(var c = 0; c < Chips; c++)
            {
                latch[c] = new bool[218];
                latch[c][213] = true;
                latchTime[c] = 0;
            }
            lastEdge = prevPeriod = -1;
            pendingData = false;
            sck = sdti = false;
            Latches = Rejected = 0;
            Clocks = 0;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 1)
            {
                sdti = value;
                return;
            }
            if(number != 0)
            {
                return;
            }
            var rising = !sck && value;
            sck = value;
            if(!rising)
            {
                return;
            }
            var now = PartTime.Now(machine);
            CheckLatch(now);
            if(lastEdge >= 0)
            {
                prevPeriod = now - lastEdge;
            }
            lastEdge = now;
            // shift: the whole chain moves one bit towards the MSB of the last chip
            Array.Copy(shift, 0, shift, 1, shift.Length - 1);
            shift[0] = sdti;
            pendingData = true;
            Clocks++;
        }

        public int Grayscale(int chip, int channel)
        {
            Sync();
            return Field(chip, 16 * (channel % 12), 16);
        }

        public int BrightnessControl(int chip, int colour)
        {
            Sync();
            return Field(chip, 192 + 7 * (colour % 3), 7);
        }

        public bool Blank(int chip)
        {
            Sync();
            return latch[chip][213];
        }

        public string Function(int chip)
        {
            Sync();
            return string.Join(",", new[] { 217, 216, 215, 214, 213 }.Select(b => latch[chip][b] ? "1" : "0"));
        }

        public double Brightness(int chip, int channel)
        {
            Sync();
            var l = latch[chip];
            if(l[213])
            {
                return 0;
            }
            if(!l[214] && !l[216] && PartTime.Now(machine) - latchTime[chip] > 65536 / Fosc)
            {
                return 0;
            }
            return Field(chip, 16 * (channel % 12), 16) / 65535.0 * Field(chip, 192 + 7 * ((channel % 12) % 3), 7) / 127.0;
        }

        /// <summary>Current (mA) of a channel while it is on.</summary>
        public double Current(int chip, int channel) => IMax * BrightnessControl(chip, channel % 3) / 127.0;

        private void Sync()
        {
            CheckLatch(PartTime.Now(machine));
        }

        private void CheckLatch(double now)
        {
            if(!pendingData || prevPeriod < 0)
            {
                return;
            }
            var wait = Math.Max(8 / Fosc, Math.Min(16384 / Fosc, 8 * prevPeriod));
            if(now - lastEdge < wait)
            {
                return;
            }
            pendingData = false;
            Latches++;
            for(var c = 0; c < Chips; c++)
            {
                // chip c holds bits [224 * c, +224): chip 0, wired to the MCU, receives the bits sent last
                var b = 224 * c;
                var cmd = 0;
                for(var k = 0; k < 6; k++)
                {
                    cmd = cmd << 1 | (shift[b + 223 - k] ? 1 : 0);
                }
                if(cmd != 0x25)
                {
                    Rejected++;
                    continue;
                }
                for(var k = 0; k < 218; k++)
                {
                    latch[c][k] = shift[b + k];
                }
                latchTime[c] = lastEdge + wait;
            }
        }

        private int Field(int chip, int lsb, int width)
        {
            var v = 0;
            for(var k = width - 1; k >= 0; k--)
            {
                v = v << 1 | (latch[chip][lsb + k] ? 1 : 0);
            }
            return v;
        }

        private const double Fosc = 10e6;

        private readonly IMachine machine;
        private readonly bool[] shift;
        private readonly bool[][] latch;
        private readonly double[] latchTime;
        private double lastEdge, prevPeriod;
        private bool pendingData, sck, sdti;
    }
}
