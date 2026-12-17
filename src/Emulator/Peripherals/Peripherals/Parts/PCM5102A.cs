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
    /// TI PCM5102A stereo audio DAC with a hardware-controlled I2S / left-justified input (the common "GY-PCM5102" /
    /// "I2S DAC" modules). Facts from the data sheet SLAS859C (PCM510xA, May 2015):
    /// <list type="bullet">
    /// <item>Output: 2.1 V rms full scale, ground centred (so a 0 dBFS sine peaks at 2.97 V) on OUTL / OUTR.</item>
    /// <item>FMT (pin 16, GPIO input 1): low = I2S, high = left-justified (9.3.2.2). 16 to 32-bit words, two's
    /// complement, MSB first. When the source sends the other format the DAC reads the bits one place off: an I2S word
    /// read as left-justified is shifted right by one with the bit before it (the end of the other slot) on top; a
    /// left-justified word read as I2S loses its MSB and takes the next slot's first bit as its LSB.</item>
    /// <item>XSMT (pin 17, GPIO input 0): high to low starts a soft mute, -1 dB per sample over 104 samples, then
    /// silence; low to high an un-mute in +1 dB steps over 104 samples (9.3.3). Unconnected = <c>xsmt</c>
    /// (a module's pull-up: high).</item>
    /// <item>FLT (pin 11, input 2): low = FIR interpolation, group delay 22 samples; high = IIR low latency, 3.5
    /// samples (tables 3-7): the output follows the input that much later.</item>
    /// <item>DEMP (pin 10, input 3): 44.1 kHz de-emphasis on (high); applied as the standard 50/15 µs shelving filter
    /// when the rate is in the 44.1 kHz band (the data sheet only names the function; the time constants are the
    /// CD standard's).</item>
    /// <item>Clocks (9.3.5): with SCK at ground (<c>sckWired</c> false, the modules' SCK jumper) the PLL makes the
    /// system clock from BCK when BCK is 32 or 64 per LRCK and the rate is one of table 11 (16 kHz only at 64 fS, 8 kHz
    /// not at all); with SCK wired to the controller's MCK it must run (MCKEN) at a table 10 multiple of the rate.
    /// Rates are recognised within ±4 % of 8, 16, 32, 44.1, 48, 88.2, 96, 176.4, 192, 384 kHz. Otherwise the DAC
    /// does not lock (<see cref="Locked"/> false) and its outputs stay at bipolar zero.</item>
    /// <item>Zero data detect (9.3.2.3): 1024 frames of zero on both channels set the analog mute (<see cref="ZeroMute"/>)
    /// until non-zero data comes.</item>
    /// </list>
    /// The tree's NRF52840_I2S keeps CONFIG.FORMAT as a tag (it always reads 0, I2S), so a source sending left-justified
    /// cannot be shown with it yet.
    /// Not modelled: the interpolation filters' frequency response, the power-sense under-voltage mute, the charge pump,
    /// pops. The I2S stream comes from an <see cref="NRF52840_I2S"/> (constructor <c>i2s</c>) like the MAX98357A's: at
    /// every TXD.PTR update the block about to be sent is read (stereo: left, right interleaved; mono: one channel, the
    /// other slot 0; the nRF52840's slot is its sample width, so BCK = 2 x SWIDTH per frame).
    /// For the speaker / line out: <see cref="Level"/> (left) and <see cref="LevelRight"/> at the current virtual time,
    /// -1..1 of full scale (embeddyn's AudioCapture number source "sysbus.dac.Level"). For tests: <see cref="Frames"/>,
    /// <see cref="PeakLeft"/>/<see cref="PeakRight"/> (fraction of full scale, as decoded), <see cref="FrequencyLeft"/>
    /// /<see cref="FrequencyRight"/> from zero crossings, <see cref="SampleRate"/>, <see cref="BckPerFrame"/>,
    /// <see cref="Format"/> (what the source sends), <see cref="Locked"/>, <see cref="SoftMuteGain"/>.
    /// </summary>
    public class PCM5102A : IGPIOReceiver
    {
        public PCM5102A(IMachine machine, IPeripheral i2s = null, bool sckWired = false, bool xsmt = true, bool fmt = false,
            bool flt = false, bool demp = false)
        {
            this.machine = machine;
            SckWired = sckWired;
            xsmtDefault = xsmt;
            fmtDefault = fmt;
            fltDefault = flt;
            dempDefault = demp;
            Reset();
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
                    // the controller also writes what it sends into a file, and fails without one; it opens it without
                    // sharing, so /dev/null fails while another Renode process has it open (seen here): a temporary file,
                    // removed when Renode exits
                    var file = System.IO.Path.Combine(System.IO.Path.GetTempPath(), "pcm5102a-" + Guid.NewGuid().ToString("N") + ".pcm");
                    nrf.OutputFile = file;
                    AppDomain.CurrentDomain.ProcessExit += (s, e) =>
                    {
                        try
                        {
                            System.IO.File.Delete(file);
                        }
                        catch(Exception)
                        {
                        }
                    };
                }
                return;
            }
            throw new RecoverableException("PCM5102A: only the nRF52840 I2S controller can be attached so far");
        }

        // the straps (FMT, FLT, DEMP, SCK) are wiring: a reset keeps them; XSMT returns to its unconnected level
        public void Reset()
        {
            if(!initialised)
            {
                Fmt = fmtDefault;
                Flt = fltDefault;
                Demp = dempDefault;
                initialised = true;
            }
            Xsmt = xsmtDefault;
            muteEdge = double.NegativeInfinity;
            muteFrom = 0;
            ClearStatistics();
            lock(blocks)
            {
                blocks.Clear();
            }
            zeroRun = 0;
            ZeroMute = false;
            Locked = false;
            dempState = new double[2];
            previousTail = 0;
        }

        public void ClearStatistics()
        {
            Frames = 0;
            peak[0] = peak[1] = 0;
            for(var c = 0; c < 2; c++)
            {
                crossings[c] = 0;
                firstCrossing[c] = lastCrossing[c] = 0;
                lastSign[c] = 0;
            }
        }

        public bool SckWired { get; set; }

        /// <summary>XSMT level: true = playing, false = soft mute.</summary>
        public bool Xsmt
        {
            get => xsmt;
            set
            {
                if(value == xsmt)
                {
                    return;
                }
                var now = PartTime.Now(machine);
                muteFrom = AttenuationAt(now);      // a ramp reversed half way starts from where it is
                muteEdge = now;
                xsmt = value;
            }
        }

        public bool Fmt { get; set; }
        public bool Flt { get; set; }
        public bool Demp { get; set; }

        /// <summary>"I2S" or "left-justified": what the FMT pin selects.</summary>
        public string InputFormat => Fmt ? "left-justified" : "I2S";

        /// <summary>The format the source sends ("I2S" / "left-justified"), from the controller's FORMAT.</summary>
        public string Format { get; private set; } = "";

        public bool Locked { get; private set; }

        public bool ZeroMute { get; private set; }

        public double SampleRate { get; private set; }
        public int SampleBits { get; private set; }
        public int BckPerFrame { get; private set; }
        public long Frames { get; private set; }
        public long Blocks { get; private set; }

        public double PeakLeft => peak[0];
        public double PeakRight => peak[1];
        public double FrequencyLeft => Frequency(0);
        public double FrequencyRight => Frequency(1);

        /// <summary>Peak output voltage of the left channel for its peak so far (2.1 V rms full scale).</summary>
        public double OutputPeakVoltsLeft => peak[0] * FullScaleRms * Math.Sqrt(2);
        public double OutputPeakVoltsRight => peak[1] * FullScaleRms * Math.Sqrt(2);

        /// <summary>The soft-mute gain now (1 = playing, 0 = muted).</summary>
        public double SoftMuteGain
        {
            get
            {
                var a = AttenuationAt(PartTime.Now(machine));
                return a >= RampSteps ? 0 : Math.Pow(10, -a / 20);
            }
        }

        public double Level => LevelOf(0);
        public double LevelRight => LevelOf(1);

        public void OnGPIO(int number, bool value)
        {
            switch(number)
            {
            case 0: Xsmt = value; break;
            case 1: Fmt = value; break;
            case 2: Flt = value; break;
            case 3: Demp = value; break;
            default: break;
            }
        }

        // attenuation in dB at time t (0 = none, >= 104 = silent)
        private double AttenuationAt(double t)
        {
            var spacing = SampleRate > 0 ? 1 / SampleRate : 1 / 48000.0;
            var steps = double.IsNegativeInfinity(muteEdge) ? double.PositiveInfinity : Math.Floor((t - muteEdge) / spacing);
            if(xsmt)
            {
                // un-mute: +1 dB per sample from where it was
                return Math.Max(0, Math.Min(RampSteps, muteFrom) - steps);
            }
            return Math.Min(RampSteps, muteFrom + steps);
        }

        private double LevelOf(int channel)
        {
            if(!Locked || ZeroMute)
            {
                return 0;
            }
            var now = PartTime.Now(machine);
            double v = 0;
            var found = false;
            lock(blocks)
            {
                for(var i = blocks.Count - 1; i >= 0 && !found; i--)
                {
                    var b = blocks[i];
                    var start = b.Start + b.Delay * b.Spacing;
                    if(now >= start)
                    {
                        var k = (int)((now - start) / b.Spacing);
                        if(k >= b.Left.Length)
                        {
                            return 0;           // clocks stopped: bipolar zero
                        }
                        v = channel == 0 ? b.Left[k] : b.Right[k];
                        found = true;
                    }
                }
            }
            var a = AttenuationAt(now);
            var gain = a >= RampSteps ? 0 : Math.Pow(10, -a / 20);
            return Math.Max(-1, Math.Min(1, v * gain));
        }

        private double Frequency(int c) => crossings[c] < 2 || SampleRate == 0 || lastCrossing[c] <= firstCrossing[c] ? 0
            : (crossings[c] - 1) / 2.0 * SampleRate / (lastCrossing[c] - firstCrossing[c]);

        private void OnI2SEvent(uint e)
        {
            if(e != EventsTxptrUpdated || i2s == null)
            {
                return;
            }
            var mcken = (i2s.ReadDoubleWord(0x510) & 1) != 0;
            var mck = i2s.ReadDoubleWord(0x514);
            var ratio = RatioValue(i2s.ReadDoubleWord(0x518) & 0xF);
            var swidth = i2s.ReadDoubleWord(0x51C) & 3;
            var format = i2s.ReadDoubleWord(0x524) & 1;
            var channels = i2s.ReadDoubleWord(0x528) & 3;
            var ptr = i2s.ReadDoubleWord(0x540);
            var words = i2s.ReadDoubleWord(0x550) & 0x3FFF;
            // SWIDTH 8 / 16 / 24 bit; 24-bit samples sit in 32-bit words in RAM (low 24 bits)
            var bits = swidth == 0 ? 8 : swidth == 1 ? 16 : 24;
            var memBits = swidth == 0 ? 8 : swidth == 1 ? 16 : 32;
            SampleBits = bits;
            BckPerFrame = 2 * bits;
            Format = format == 0 ? "I2S" : "left-justified";
            var rate = MckHz(mck) / ratio;
            SampleRate = rate;
            Locked = ClockOk(rate, mcken, ratio) && bits >= 16;
            var count = (int)(words * (32 / memBits));
            var bus = machine.SystemBus;
            var raw = new long[count];
            var mask = (1L << bits) - 1;
            for(var i = 0; i < count; i++)
            {
                raw[i] = bus.ReadDoubleWord(ptr + (ulong)(i * memBits / 8)) & mask;
            }
            var stereo = channels == 0;
            var frames = stereo ? count / 2 : count;
            // the slots on the wire: left, right per frame (mono: the other slot 0)
            var slots = new long[2 * frames];
            for(var f = 0; f < frames; f++)
            {
                if(stereo)
                {
                    slots[2 * f] = raw[2 * f];
                    slots[2 * f + 1] = raw[2 * f + 1];
                }
                else
                {
                    slots[2 * f] = channels == 1 ? raw[f] : 0;
                    slots[2 * f + 1] = channels == 2 ? raw[f] : 0;
                }
            }
            var sendsI2S = format == 0;
            var readsI2S = !Fmt;
            var block = new Block { Left = new double[frames], Right = new double[frames] };
            for(var s = 0; s < slots.Length; s++)
            {
                long word = slots[s];
                if(sendsI2S && !readsI2S)
                {
                    // read one bit early: the bit before the MSB is the end (LSB) of the previous slot
                    var before = s > 0 ? slots[s - 1] : previousTail;
                    word = ((before & 1) << (bits - 1)) | (word >> 1);
                }
                else if(!sendsI2S && readsI2S)
                {
                    // read one bit late: MSB lost, the next slot's MSB comes in as the LSB
                    var after = s + 1 < slots.Length ? slots[s + 1] : 0;
                    word = ((word << 1) & mask) | ((after >> (bits - 1)) & 1);
                }
                long signed = word;
                if((word & (1L << (bits - 1))) != 0)
                {
                    signed -= 1L << bits;
                }
                var v = signed / (double)(1L << (bits - 1));
                if(s % 2 == 0)
                {
                    block.Left[s / 2] = v;
                }
                else
                {
                    block.Right[s / 2] = v;
                }
            }
            if(slots.Length > 0)
            {
                previousTail = slots[slots.Length - 1];
            }
            if(Demp && Math.Abs(rate - 44100) <= 0.04 * 44100)
            {
                Deemphasis(block.Left, 0, rate);
                Deemphasis(block.Right, 1, rate);
            }
            Blocks++;
            if(Locked)
            {
                for(var f = 0; f < frames; f++)
                {
                    var l = block.Left[f];
                    var r = block.Right[f];
                    zeroRun = l == 0 && r == 0 ? zeroRun + 1 : 0;
                    if(zeroRun >= ZeroFrames)
                    {
                        ZeroMute = true;
                    }
                    else if(zeroRun == 0)
                    {
                        ZeroMute = false;
                    }
                    Frames++;
                    Count(0, l);
                    Count(1, r);
                }
            }
            var now = PartTime.Now(machine);
            lock(blocks)
            {
                var spacing = rate > 0 ? 1.0 / rate : 1e-4;
                if(blocks.Count > 0)
                {
                    var previous = blocks[blocks.Count - 1];
                    var measured = (now - previous.Start) / Math.Max(1, previous.Left.Length);
                    if(measured > 0)
                    {
                        previous.Spacing = measured;
                        spacing = measured;
                    }
                }
                block.Start = now;
                block.Spacing = spacing;
                block.Delay = Flt ? 3.5 : 22;
                blocks.Add(block);
                while(blocks.Count > 64)
                {
                    blocks.RemoveAt(0);
                }
            }
        }

        private void Count(int c, double v)
        {
            peak[c] = Math.Max(peak[c], Math.Abs(v));
            var sign = v > 0 ? 1 : v < 0 ? -1 : 0;
            if(sign == 0)
            {
                return;
            }
            if(lastSign[c] != 0 && sign != lastSign[c])
            {
                if(crossings[c] == 0)
                {
                    firstCrossing[c] = Frames;
                }
                lastCrossing[c] = Frames;
                crossings[c]++;
            }
            lastSign[c] = sign;
        }

        // 50/15 us de-emphasis: H(s) = (1 + s t2) / (1 + s t1), t1 = 50 us, t2 = 15 us, bilinear transform
        private void Deemphasis(double[] x, int c, double rate)
        {
            const double t1 = 50e-6, t2 = 15e-6;
            var k = 2 * rate;
            var b0 = (1 + k * t2) / (1 + k * t1);
            var b1 = (1 - k * t2) / (1 + k * t1);
            var a1 = (1 - k * t1) / (1 + k * t1);
            for(var i = 0; i < x.Length; i++)
            {
                var input = x[i];
                var y = b0 * input + dempState[c];
                dempState[c] = b1 * input - a1 * y;
                x[i] = y;
            }
        }

        private bool ClockOk(double rate, bool mcken, double ratio)
        {
            var band = Bands.FirstOrDefault(r => Math.Abs(rate - r) <= 0.04 * r);
            if(band == 0)
            {
                return false;
            }
            if(SckWired)
            {
                // table 10: the SCK multiples per rate (PLL-assisted ones included)
                if(!mcken)
                {
                    return false;
                }
                return SckMultiples(band).Contains((int)ratio);
            }
            // PLL from BCK (table 11): 32 or 64 BCK per frame
            var bck = BckPerFrame;
            if(bck != 32 && bck != 64)
            {
                return false;
            }
            if(band == 8000)
            {
                return false;
            }
            if(band == 16000)
            {
                return bck == 64;
            }
            return true;
        }

        private static int[] SckMultiples(double band)
        {
            switch((int)band)
            {
            case 8000:
            case 16000: return new[] { 128, 192, 256, 384, 512, 768, 1024, 1152, 1536, 2048, 3072 };
            case 32000: return new[] { 128, 192, 256, 384, 512, 768, 1024, 1152, 1536 };
            case 44100:
            case 48000: return new[] { 128, 192, 256, 384, 512, 768, 1024 };
            case 88200:
            case 96000: return new[] { 128, 192, 256, 384, 512 };
            case 176400:
            case 192000: return new[] { 128, 192, 256 };
            default: return new[] { 64, 128 };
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
            public double Delay;
            public double[] Left;
            public double[] Right;
        }

        private static readonly double[] Bands = { 8000, 16000, 32000, 44100, 48000, 88200, 96000, 176400, 192000, 384000 };
        private const uint EventsTxptrUpdated = 0x114;
        private const double FullScaleRms = 2.1, RampSteps = 104;
        private const int ZeroFrames = 1024;

        private readonly IMachine machine;
        private readonly bool xsmtDefault, fmtDefault, fltDefault, dempDefault;
        private readonly List<Block> blocks = new List<Block>();
        private readonly double[] peak = new double[2];
        private readonly long[] crossings = new long[2], firstCrossing = new long[2], lastCrossing = new long[2];
        private readonly int[] lastSign = new int[2];
        private NRF52840_I2S i2s;
        private bool xsmt, initialised;
        private double muteEdge, muteFrom;
        private double[] dempState = new double[2];
        private long zeroRun, previousTail;
    }
}
