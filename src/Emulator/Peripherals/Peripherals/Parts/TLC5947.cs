//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Linq;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// TLC5947 24-channel 12-bit PWM constant-current LED sink driver with an internal oscillator (TI SBVS114B), or a chain
    /// of <c>devices</c> of them (SOUT to SIN). GPIO inputs: 0 SIN, 1 SCLK, 2 XLAT, 3 BLANK (leave unwired for "outputs
    /// enabled"). <see cref="Sout"/> is the shift register's MSB, changing at the falling edge of SCLK. From the data sheet
    /// (8.3.1, 8.3.2, 8.4.1):
    /// <list type="bullet">
    /// <item>The 288-bit grayscale shift register takes SIN into its LSB at the rising edge of SCLK; the rising edge of
    /// XLAT copies it to the GS latch. Channel n is bits 12n..12n+11 (OUT23 is sent first, MSB first). In a chain the
    /// device nearest the MCU is channels 0-23.</item>
    /// <item>The internal oscillator (4 MHz typical, 2.4-5.6 MHz) clocks a 12-bit counter; an output with GSn != 0 is on for
    /// GSn clocks of each 4096-clock period (on duty GSn / 4096, equation 1), repeated automatically while BLANK is
    /// low. BLANK high forces all outputs off and resets the counter; XLAT turns all outputs off and the period restarts.</item>
    /// <item>After power-on the shift register and latch are not set to defaults (zeros here).</item>
    /// </list>
    /// Not modelled: the outputs' waveform at MHz rates (the duty is given instead), the 4-channel grouped turn-on delay,
    /// thermal shutdown (see <see cref="Overheated"/>), LED currents.
    /// <see cref="Duty"/> gives GSn / 4096 (0 while blanked or overheated), <see cref="PwmFrequency"/> the period's rate;
    /// as a picture the chain is one row of LEDs at GSn / 4095 x 255.
    /// </summary>
    public class TLC5947 : IGPIOReceiver, Video.IDisplayFrameSource
    {
        public TLC5947(IMachine machine, int devices = 1, double oscillator = 4e6)
        {
            Devices = Math.Max(1, devices);
            Channels = 24 * Devices;
            Oscillator = oscillator;
            shift = new bool[288 * Devices];
            gs = new int[Channels];
            Sout = new GPIO();
            Reset();
        }

        public GPIO Sout { get; }

        public int Channels { get; }

        public int Devices { get; }

        /// <summary>The internal oscillator (Hz).</summary>
        public double Oscillator { get; set; }

        public double PwmFrequency => Oscillator / 4096;

        /// <summary>Thermal shutdown: all outputs off while set.</summary>
        public bool Overheated { get; set; }

        public bool Blank => blank;

        public int Latches { get; private set; }

        /// <summary>SCLK rising edges since the last XLAT.</summary>
        public int BitsSinceLatch { get; private set; }

        public int FrameWidth => Channels;

        public int FrameHeight => 1;

        public bool FrameIsGrey => true;

        public byte[] RenderFrame()
        {
            return Enumerable.Range(0, Channels).Select(n => (byte)(Lit ? Math.Round(gs[n] * 255.0 / 4095) : 0)).ToArray();
        }

        public void Reset()
        {
            Array.Clear(shift, 0, shift.Length);
            Array.Clear(gs, 0, gs.Length);
            sin = sclk = xlat = blank = false;
            Latches = 0;
            BitsSinceLatch = 0;
            Sout.Set(false);
        }

        public int Grayscale(int n) => n >= 0 && n < Channels ? gs[n] : -1;

        /// <summary>On duty of channel n, GSn / 4096.</summary>
        public double Duty(int n) => n < 0 || n >= Channels || !Lit ? 0 : gs[n] / 4096.0;

        /// <summary>On time of channel n per PWM period, microseconds.</summary>
        public double OnTime(int n) => Duty(n) / PwmFrequency * 1e6;

        /// <summary>The grayscale values, channel 0 first.</summary>
        public string Values => string.Join(" ", gs);

        public void OnGPIO(int number, bool value)
        {
            switch(number)
            {
            case 0:
                sin = value;
                break;
            case 1:
                if(value && !sclk)
                {
                    for(var i = shift.Length - 1; i > 0; i--)
                    {
                        shift[i] = shift[i - 1];
                    }
                    shift[0] = sin;
                    BitsSinceLatch++;
                }
                else if(!value && sclk)
                {
                    Sout.Set(shift[shift.Length - 1]);
                }
                sclk = value;
                break;
            case 2:
                if(value && !xlat)
                {
                    for(var n = 0; n < Channels; n++)
                    {
                        var v = 0;
                        for(var b = 11; b >= 0; b--)
                        {
                            v = (v << 1) | (shift[12 * n + b] ? 1 : 0);
                        }
                        gs[n] = v;
                    }
                    Latches++;
                    BitsSinceLatch = 0;
                }
                xlat = value;
                break;
            case 3:
                blank = value;
                break;
            }
        }

        private bool Lit => !blank && !Overheated;

        private readonly bool[] shift;
        private readonly int[] gs;
        private bool sin, sclk, xlat, blank;
    }
}
