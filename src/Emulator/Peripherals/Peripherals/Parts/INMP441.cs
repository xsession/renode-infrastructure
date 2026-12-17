//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.IO;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Peripherals.Sound;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// TDK InvenSense INMP441, I2S MEMS microphone (the round "INMP441" breakouts). Pins: SCK, WS, SD, L/R, CHIPEN.
    /// The data sheet's facts used: 24-bit two's complement words, MSB first, one SCK after the WS edge; 64 SCK per
    /// stereo frame (32 per word); L/R low = the left word (WS low), high = the right word; SD tri-states outside the
    /// microphone's word (a 100 kOhm pull-down makes it read 0); sensitivity -26 dBFS for a 1 kHz 94 dB SPL sine,
    /// i.e. a 1 Pa rms tone peaks at (2^23 - 1) x 10^(-26/20) = 420426; zero output for the first 2^18 SCK cycles
    /// after power-up (85 ms at 3.072 MHz: 4096 frames); power-down while CHIPEN is low; SCK 0.5-3.2 MHz, WS 7.8-50 kHz.
    /// The sound: a sine of <see cref="ToneFrequency"/> Hz at <see cref="SoundLevel"/> dB SPL (peaks clip at full
    /// scale). <see cref="RightChannel"/> is L/R (GPIO input 0), <see cref="ChipEnabled"/> CHIPEN (input 1).
    /// The I2S master: an <see cref="NRF52840_I2S"/> (constructor <c>i2s</c>), whose receiver reads a PCM file when
    /// it starts: the model writes <c>seconds</c> of the I2S stream (from power-up) into that file in the master's
    /// format - <c>sampleWidth</c> bits per slot (32: the 24 bits left-aligned, as the 64-SCK frame carries them; 16 or
    /// 8: the top bits), <c>stereo</c> frames left then right, big-endian - and points the controller's InputFile at
    /// it. Width, stereo and <c>sampleRate</c> must match what the firmware configures (the file is read at START, so
    /// changes made after that apply to the next START). <see cref="FrameInSpec"/> tells whether that format is one the
    /// microphone supports (64 SCK per frame, SCK and WS in range).
    /// </summary>
    public class INMP441 : IGPIOReceiver
    {
        public INMP441(IMachine machine, IPeripheral i2s = null, int sampleWidth = 32, int sampleRate = 15625, bool stereo = true,
            double seconds = 2, double toneFrequency = 1000, double soundLevel = 94, bool right = false, string file = "")
        {
            if(sampleWidth != 8 && sampleWidth != 16 && sampleWidth != 24 && sampleWidth != 32)
            {
                throw new ConstructionException("INMP441: sampleWidth is 8, 16, 24 or 32");
            }
            this.sampleWidth = sampleWidth;
            this.sampleRate = sampleRate;
            this.stereo = stereo;
            this.seconds = seconds;
            toneHz = toneFrequency;
            splDb = soundLevel;
            rightChannel = right;
            File = file != "" ? file : Path.Combine(Path.GetTempPath(), "inmp441-" + Guid.NewGuid().ToString("N") + ".pcm");
            if(i2s != null)
            {
                Attach(i2s);
            }
            Write();
        }

        public void Attach(IPeripheral i2s)
        {
            if(i2s is NRF52840_I2S nrf)
            {
                nrf.InputFile = File;
                return;
            }
            throw new RecoverableException("INMP441: only the nRF52840 I2S controller can be attached so far");
        }

        public void Reset()
        {
        }

        /// <summary>The PCM file the I2S controller reads.</summary>
        public string File { get; }

        public double ToneFrequency
        {
            get => toneHz;
            set { toneHz = value; Write(); }
        }

        /// <summary>Sound pressure level of the tone, dB SPL (94 = 1 Pa rms).</summary>
        public double SoundLevel
        {
            get => splDb;
            set { splDb = value; Write(); }
        }

        public bool RightChannel
        {
            get => rightChannel;
            set { rightChannel = value; Write(); }
        }

        public bool ChipEnabled
        {
            get => chipEnabled;
            set { chipEnabled = value; Write(); }
        }

        /// <summary>The tone's peak as a 24-bit output word.</summary>
        public int PeakWord => (int)Math.Min(FullScale, Math.Round(FullScale * Math.Pow(10, (-26 + splDb - 94) / 20)));

        public bool FrameInSpec
        {
            get
            {
                var sck = 64.0 * sampleRate;
                return stereo && 2 * SlotBits == 64 && sck >= 0.5e6 && sck <= 3.2e6 && sampleRate >= 7800 && sampleRate <= 50000;
            }
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                RightChannel = value;
            }
            else if(number == 1)
            {
                ChipEnabled = value;
            }
        }

        private int SlotBits => sampleWidth == 24 ? 32 : sampleWidth;

        private void Write()
        {
            var frames = (int)(seconds * sampleRate);
            var bytes = sampleWidth / 8;
            var peakWord = PeakWord;
            using(var f = new FileStream(File, FileMode.Create, FileAccess.Write))
            {
                var buffer = new byte[bytes];
                for(var n = 0; n < frames; n++)
                {
                    var word = 0;
                    if(chipEnabled && n >= StartupFrames)
                    {
                        word = (int)Math.Round(peakWord * Math.Sin(2 * Math.PI * toneHz * n / sampleRate));
                    }
                    var mine = Slot(word);
                    if(stereo)
                    {
                        Put(f, buffer, rightChannel ? 0u : mine);
                        Put(f, buffer, rightChannel ? mine : 0u);
                    }
                    else
                    {
                        Put(f, buffer, mine);
                    }
                }
            }
        }

        private uint Slot(int word24)
        {
            switch(sampleWidth)
            {
            case 32: return (uint)(word24 << 8);
            case 24: return (uint)word24 & 0xFFFFFF;
            case 16: return (uint)(word24 >> 8) & 0xFFFF;
            default: return (uint)(word24 >> 16) & 0xFF;
            }
        }

        private static void Put(Stream f, byte[] buffer, uint value)
        {
            for(var i = 0; i < buffer.Length; i++)
            {
                buffer[i] = (byte)(value >> (8 * (buffer.Length - 1 - i)));
            }
            f.Write(buffer, 0, buffer.Length);
        }

        private const int FullScale = (1 << 23) - 1;
        private const int StartupFrames = (1 << 18) / 64;

        private readonly int sampleWidth, sampleRate;
        private readonly bool stereo;
        private readonly double seconds;
        private double toneHz, splDb;
        private bool rightChannel, chipEnabled = true;
    }
}
