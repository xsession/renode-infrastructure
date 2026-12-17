//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Peripherals.Sound;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Maxim (Analog Devices) MAX98357A, the I2S-input class-D mono amplifier (Adafruit's 3006 breakout and its
    /// clones). Pins: BCLK, LRCLK (low = left word, the "A" part), DIN, SD_MODE, GAIN. The data sheet's facts used:
    /// <list type="bullet">
    /// <item>SD_MODE (table 5): below 0.16 V shutdown, 0.16-0.77 V (left + right) / 2, 0.77-1.4 V right, above 1.4 V
    /// left (trip points B0/B1/B2 typical). <see cref="SdModeVoltage"/> sets it; GPIO input 0 is SD_MODE driven
    /// straight by an MCU pin (high = <c>vddio</c>, left; low = 0 V, shutdown). The default, 0.45 V, is the average
    /// mode; what the breakout's own pull-up gives is not taken from a source here.</item>
    /// <item>GAIN: 15 dB (100 kOhm to GND), 12 dB (GND), 9 dB (open, the default), 6 dB (VDD), 3 dB (100 kOhm to
    /// VDD); the gain is relative to 2.1 dBV for a full-scale input, so a 0 dBFS sine gives
    /// 10^((2.1 + gain) / 20) V rms across the speaker (<see cref="OutputPeakVolts"/>), limited by <c>vdd</c>.</item>
    /// <item>LRCLK rates: only 8, 16, 32, 44.1, 48, 88.2 and 96 kHz are supported; this model takes a rate within
    /// 2.5 % of one of them (an nRF52840 gives 15.625 kHz for "16 kHz") and marks others
    /// <see cref="RateSupported"/> = false (and stays silent). 16/24/32-bit words; standby when BCLK stops.</item>
    /// </list>
    /// Not modelled: TDM mode, the DAC's low-pass filter and the 3.7 Hz DC blocker, clipping and pop suppression,
    /// the MAX98357B's left-justified format.
    /// The I2S stream: the model listens to an <see cref="NRF52840_I2S"/> (constructor <c>i2s</c>): at every TXD.PTR
    /// update it reads the configuration registers and the TXD buffer the controller is about to send, as SDOUT
    /// carries it (stereo: left, right interleaved; mono: the one channel, the other slot taken as 0). Other I2S
    /// controllers of the tree have no hook for it (they write files).
    /// For the speaker: <see cref="Level"/> is the output at the current virtual time relative to <c>vdd</c>
    /// (-1..1), a number source for embeddyn's AudioCapture ("sysbus.amp.Level"). For tests: <see cref="Frames"/>,
    /// <see cref="Peak"/> and <see cref="Rms"/> of the selected channel (fraction of full scale),
    /// <see cref="Frequency"/> from its zero crossings at the nominal rate, <see cref="Mode"/>.
    /// </summary>
    public class MAX98357A : IGPIOReceiver
    {
        public MAX98357A(IMachine machine, IPeripheral i2s = null, int gain = 9, double sdModeVoltage = 0.45, double vdd = 5.0,
            double vddio = 3.3)
        {
            this.machine = machine;
            GainDb = gain;
            SdModeVoltage = sdModeVoltage;
            this.vdd = vdd;
            this.vddio = vddio;
            if(i2s != null)
            {
                Attach(i2s);
            }
        }

        public void Attach(IPeripheral i2s)
        {
            if(i2s is NRF52840_I2S nrf)
            {
                this.i2s = nrf;
                nrf.EventTriggered += OnI2SEvent;
                if(string.IsNullOrEmpty(nrf.OutputFile))
                {
                    // the controller also writes what it sends into a file, and fails without one
                    nrf.OutputFile = System.IO.File.Exists("/dev/null") ? "/dev/null"
                        : System.IO.Path.Combine(System.IO.Path.GetTempPath(), "max98357a-" + Guid.NewGuid().ToString("N") + ".pcm");
                }
                return;
            }
            throw new RecoverableException("MAX98357A: only the nRF52840 I2S controller can be attached so far");
        }

        public void Reset()
        {
            ClearStatistics();
            blocks.Clear();
        }

        public void ClearStatistics()
        {
            Frames = 0;
            peak = 0;
            sumSquares = 0;
            crossings = 0;
            firstCrossing = lastCrossing = 0;
            lastSign = 0;
        }

        public int GainDb
        {
            get => gainDb;
            set
            {
                if(value != 3 && value != 6 && value != 9 && value != 12 && value != 15)
                {
                    throw new RecoverableException("MAX98357A gain is 3, 6, 9, 12 or 15 dB");
                }
                gainDb = value;
            }
        }

        public double SdModeVoltage { get; set; }

        /// <summary>"shutdown", "mix" ((L + R) / 2), "right" or "left", from the SD_MODE voltage.</summary>
        public string Mode => SdModeVoltage < 0.16 ? "shutdown" : SdModeVoltage < 0.77 ? "mix" : SdModeVoltage < 1.4 ? "right" : "left";

        /// <summary>The LRCLK rate the controller is set to (Hz), 0 before the first frame.</summary>
        public double SampleRate { get; private set; }

        public bool RateSupported { get; private set; } = true;

        public int SampleBits { get; private set; }

        public int Channels { get; private set; }

        public long Frames { get; private set; }

        /// <summary>Blocks (TXD.PTR updates) received.</summary>
        public long Blocks { get; private set; }

        public double Peak => peak;

        public double Rms => Frames == 0 ? 0 : Math.Sqrt(sumSquares / Frames);

        /// <summary>Frequency of the selected channel from its zero crossings (first to last), at the nominal LRCLK rate.</summary>
        public double Frequency => crossings < 2 || SampleRate == 0 || lastCrossing <= firstCrossing ? 0
            : (crossings - 1) / 2.0 * SampleRate / (lastCrossing - firstCrossing);

        /// <summary>Peak output across the speaker for the peak input so far, in volts.</summary>
        public double OutputPeakVolts => Math.Min(vdd, peak * Math.Sqrt(2) * Math.Pow(10, (2.1 + gainDb) / 20));

        /// <summary>Output at the current virtual time relative to vdd (-1..1); 0 in shutdown or standby.</summary>
        public double Level
        {
            get
            {
                if(Mode == "shutdown" || !RateSupported || blocks.Count == 0)
                {
                    return 0;
                }
                var now = PartTime.Now(machine);
                var scale = Math.Sqrt(2) * Math.Pow(10, (2.1 + gainDb) / 20) / vdd;
                lock(blocks)
                {
                    for(var i = blocks.Count - 1; i >= 0; i--)
                    {
                        var b = blocks[i];
                        if(now >= b.Start)
                        {
                            var k = (int)((now - b.Start) / b.Spacing);
                            if(k >= b.Samples.Length)
                            {
                                return 0;           // past the last block: BCLK stopped, standby
                            }
                            return Math.Max(-1, Math.Min(1, b.Samples[k] * scale));
                        }
                    }
                }
                return 0;
            }
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                SdModeVoltage = value ? vddio : 0;
            }
        }

        private void OnI2SEvent(uint e)
        {
            if(e != EventsTxptrUpdated || i2s == null)
            {
                return;
            }
            var mck = i2s.ReadDoubleWord(0x514);
            var ratio = i2s.ReadDoubleWord(0x518) & 0xF;
            var swidth = i2s.ReadDoubleWord(0x51C) & 3;
            var channels = i2s.ReadDoubleWord(0x528) & 3;
            var ptr = i2s.ReadDoubleWord(0x540);
            var words = i2s.ReadDoubleWord(0x550) & 0x3FFF;
            // the controller's reading of the buffer (as NRF52840_I2S sends it: 8, 16 or 32-bit samples)
            var bits = 8 << (int)Math.Min(2u, swidth);
            SampleBits = bits;
            Channels = channels == 0 ? 2 : 1;
            var rate = MckHz(mck) / RatioValue(ratio);
            SampleRate = rate;
            RateSupported = rate > 0 && Supported.Any(r => Math.Abs(rate - r) <= 0.025 * r);
            var count = (int)(words * (32 / bits));
            var bus = machine.SystemBus;
            var raw = new double[count];
            for(var i = 0; i < count; i++)
            {
                var v = bus.ReadDoubleWord(ptr + (ulong)(i * bits / 8));
                var mask = bits == 32 ? 0xFFFFFFFFu : (1u << bits) - 1;
                v &= mask;
                long s = v;
                if((v & (1u << (bits - 1))) != 0)
                {
                    s -= 1L << bits;
                }
                raw[i] = s / (double)(1L << (bits - 1));
            }
            // frames: (left, right); mono: the master's one channel (CHANNELS = Left or Right), the other slot 0
            var frames = Channels == 2 ? count / 2 : count;
            var output = new double[frames];
            var mode = Mode;
            for(var f = 0; f < frames; f++)
            {
                double l, r;
                if(Channels == 2)
                {
                    l = raw[2 * f];
                    r = raw[2 * f + 1];
                }
                else
                {
                    l = channels == 1 ? raw[f] : 0;
                    r = channels == 2 ? raw[f] : 0;
                }
                double o;
                switch(mode)
                {
                case "left": o = l; break;
                case "right": o = r; break;
                case "mix": o = (l + r) / 2; break;
                default: o = 0; break;
                }
                output[f] = o;
                if(mode != "shutdown" && RateSupported)
                {
                    Frames++;
                    peak = Math.Max(peak, Math.Abs(o));
                    sumSquares += o * o;
                    var sign = o > 0 ? 1 : o < 0 ? -1 : 0;
                    if(sign != 0)
                    {
                        if(lastSign != 0 && sign != lastSign)
                        {
                            if(crossings == 0)
                            {
                                firstCrossing = Frames;
                            }
                            lastCrossing = Frames;
                            crossings++;
                        }
                        lastSign = sign;
                    }
                }
            }
            Blocks++;
            var now = PartTime.Now(machine);
            lock(blocks)
            {
                // the block is played from now; its frames spread over the time to the next block when known
                var spacing = rate > 0 ? 1.0 / rate : 1e-4;
                if(blocks.Count > 0)
                {
                    var previous = blocks[blocks.Count - 1];
                    var measured = (now - previous.Start) / Math.Max(1, previous.Samples.Length);
                    if(measured > 0)
                    {
                        previous.Spacing = measured;
                        spacing = measured;
                    }
                }
                blocks.Add(new Block { Start = now, Spacing = spacing, Samples = output });
                while(blocks.Count > 64)
                {
                    blocks.RemoveAt(0);
                }
            }
        }

        private static double MckHz(uint field)
        {
            switch(field)
            {
            case 0x20000000: return 32e6 / 8;
            case 0x18000000: return 32e6 / 10;
            case 0x16000000: return 32e6 / 11;
            case 0x11000000: return 32e6 / 15;
            case 0x10000000: return 32e6 / 16;
            case 0x0C000000: return 32e6 / 21;
            case 0x0B000000: return 32e6 / 23;
            case 0x08800000: return 32e6 / 30;
            case 0x08400000: return 32e6 / 31;
            case 0x08000000: return 32e6 / 32;
            case 0x06000000: return 32e6 / 42;
            case 0x04100000: return 32e6 / 63;
            case 0x020C0000: return 32e6 / 125;
            default: return 0;
            }
        }

        private static double RatioValue(uint field)
        {
            var values = new[] { 32, 48, 64, 96, 128, 192, 256, 384, 512 };
            return field < values.Length ? values[field] : double.PositiveInfinity;
        }

        private class Block
        {
            public double Start;
            public double Spacing;
            public double[] Samples;
        }

        private static readonly double[] Supported = { 8000, 16000, 32000, 44100, 48000, 88200, 96000 };
        private const uint EventsTxptrUpdated = 0x114;

        private readonly IMachine machine;
        private readonly double vdd, vddio;
        private readonly List<Block> blocks = new List<Block>();
        private NRF52840_I2S i2s;
        private int gainDb;
        private double peak, sumSquares;
        private long crossings, firstCrossing, lastCrossing;
        private int lastSign;
    }
}
