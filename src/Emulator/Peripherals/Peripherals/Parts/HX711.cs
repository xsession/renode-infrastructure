//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// HX711 24-bit load-cell ADC. Input 0 is PD_SCK (the MCU pin's push-pull output); <see cref="Dout"/> goes
    /// to the DOUT pin's input. DOUT goes low when a conversion is ready (every 100 ms at 10 SPS, 12.5 ms at
    /// 80 SPS). Each PD_SCK rising edge shifts out the next bit, MSB first; after the 24 data bits 1, 2 or 3
    /// more pulses select channel A gain 128, channel B gain 32 or channel A gain 64 for the next conversion,
    /// and DOUT goes high until it is ready. PD_SCK high for over 60 µs powers the chip down. The reading is
    /// <see cref="Offset"/> + <see cref="Weight"/> · <see cref="Scale"/> counts (gain 128; scaled for the
    /// other gains), clamped to 24 bits two's complement.
    /// </summary>
    public class HX711 : IGPIOReceiver
    {
        public HX711(IMachine machine, double samplesPerSecond = 10)
        {
            this.machine = machine;
            this.samplesPerSecond = samplesPerSecond;
            Dout = new GPIO();
            Reset();
        }

        public GPIO Dout { get; }

        /// <summary>Load on the cell in grams (or any unit matching <see cref="Scale"/>).</summary>
        public double Weight { get; set; }

        /// <summary>Counts per unit of weight at gain 128.</summary>
        public double Scale { get; set; } = 420.0;

        /// <summary>Reading with no load (tare), counts.</summary>
        public int Offset { get; set; } = 8388;

        /// <summary>Reading of channel B (counts at gain 32).</summary>
        public int ChannelB { get; set; }

        public int Gain => gain;

        public bool PoweredDown { get; private set; }

        public void Reset()
        {
            gain = 128;
            pulses = 0;
            highSince = -1;
            PoweredDown = false;
            generation++;
            Dout.Set(true);
            ScheduleReady();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0)
            {
                return;
            }
            var now = PartTime.Now(machine);
            if(value)
            {
                highSince = now;
                if(PoweredDown)
                {
                    return;
                }
                if(!ready && pulses == 0)
                {
                    return;
                }
                pulses++;
                if(pulses <= 24)
                {
                    Dout.Set(((data >> (24 - pulses)) & 1) != 0);
                }
                else
                {
                    Dout.Set(true);
                    ready = false;
                }
                return;
            }
            if(highSince >= 0 && now - highSince > 60e-6)
            {
                // power down then up: restart conversions with gain 128
                PoweredDown = false;
                gain = 128;
                pulses = 0;
                ready = false;
                ScheduleReady();
            }
            else if(pulses >= 25)
            {
                gain = pulses == 25 ? 128 : pulses == 26 ? 32 : 64;
                pulses = 0;
                ScheduleReady();
            }
            highSince = -1;
        }

        private void ScheduleReady()
        {
            var g = ++generation;
            ready = false;
            Dout.Set(true);
            PartTime.After(machine, 1 / samplesPerSecond, () =>
            {
                if(g != generation)
                {
                    return;
                }
                double counts;
                if(gain == 32)
                {
                    counts = ChannelB;
                }
                else
                {
                    counts = Offset + Weight * Scale;
                    if(gain == 64)
                    {
                        counts /= 2;
                    }
                }
                var v = (int)Math.Round(Math.Max(-8388608, Math.Min(8388607, counts)));
                data = (uint)v & 0xFFFFFF;
                ready = true;
                Dout.Set(false);
            });
        }

        private readonly IMachine machine;
        private readonly double samplesPerSecond;
        private uint data;
        private int gain, pulses, generation;
        private bool ready;
        private double highSince;
    }
}
