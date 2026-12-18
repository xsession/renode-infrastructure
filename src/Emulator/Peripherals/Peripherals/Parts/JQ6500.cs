//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Text;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// JQ6500 MP3 player module (JQ6500-16P / -28P), a UART device at 9600 8N1 (attach it to a UART or a
    /// <see cref="PinUART"/>). The maker's data sheet is Chinese-only; the protocol here is the one the driver people use
    /// implements, JQ6500_Serial (James Sleeman):
    /// <list type="bullet">
    /// <item>Frame: 7E, length (2 + number of arguments: it counts the command and the end byte), command, arguments,
    /// EF. One argument: volume set 06 (0-30), EQ set 07 (0 normal, 1 pop, 2 rock, 3 jazz, 4 classic, 5 bass), source
    /// 09 (1 SD card, 4 built-in flash), loop mode 11; two: play by index 03 (index high, low), play file in folder 12
    /// (folder, file).</item>
    /// <item>No argument: 0D play, 0E pause, 01 next, 02 previous, 04 / 05 volume up / down, 0A sleep, 0C reset.
    /// Queries answer an integer as 4 ASCII hex digits (the driver's comment and parser): 42 status (0 stopped,
    /// 1 playing, 2 paused), 43 volume, 44 EQ, 45 loop mode, 47 / 49 file count on SD / flash, 4B / 4D current file
    /// index on SD / flash, 50 position in the file (s), 51 file length (s), 53 folder count. 46 (version) and 52 (file
    /// name) are not answered here.</item>
    /// </list>
    /// Not from a source (constructor arguments): the power-up volume (<c>volume</c>, 20), the number of files
    /// (<c>files</c>), every file's length (<c>trackSeconds</c>), folders (<c>folders</c>). At the end of a file the
    /// player stops unless loop mode 0 ("all") plays the next one (the driver's loop constants: 0 all, 1 folder, 2 one,
    /// 3 random, 4 off - the mode is stored; only "one" (2, replays) and "off" / others (stop) are acted on).
    /// <see cref="Status"/>, <see cref="Track"/>, <see cref="Volume"/>, <see cref="Equalizer"/>, <see cref="Source"/>,
    /// <see cref="Commands"/>, <see cref="CommandLog"/> (commands as hex).
    /// </summary>
    public class JQ6500 : IUART
    {
        public JQ6500(IMachine machine, int files = 10, int folders = 1, double trackSeconds = 5, int volume = 20)
        {
            this.machine = machine;
            Files = files;
            Folders = folders;
            TrackSeconds = trackSeconds;
            defaultVolume = volume;
            Reset();
        }

        public uint BaudRate => 9600;
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.None;

        [field: Transient]
        public event Action<byte> CharReceived;

        public int Files { get; set; }
        public int Folders { get; set; }
        public double TrackSeconds { get; set; }
        public int Track { get; private set; }
        public int Volume { get; private set; }
        public int Equalizer { get; private set; }
        public int Source { get; private set; }
        public int LoopMode { get; private set; }
        public int Commands { get; private set; }
        public string CommandLog => string.Join(",", log);

        public string Status
        {
            get
            {
                switch(StatusCode)
                {
                case 1: return "playing";
                case 2: return "paused";
                default: return "stopped";
                }
            }
        }

        public void Reset()
        {
            frame.Clear();
            Track = 1;
            Volume = defaultVolume;
            Equalizer = 0;
            Source = 1;
            LoopMode = 0;
            Commands = 0;
            state = 0;
            position = 0;
            generation++;
            log.Clear();
        }

        public void WriteChar(byte value)
        {
            if(frame.Count == 0 && value != 0x7E)
            {
                return;
            }
            frame.Add(value);
            if(frame.Count < 2)
            {
                return;
            }
            var length = frame[1];
            if(length < 2 || length > 6)
            {
                frame.Clear();
                return;
            }
            if(frame.Count < length + 2)
            {
                return;
            }
            var f = frame.ToArray();
            frame.Clear();
            if(f[f.Length - 1] != 0xEF)
            {
                return;
            }
            var args = new byte[length - 2];
            Array.Copy(f, 3, args, 0, args.Length);
            Execute(f[2], args);
        }

        private int StatusCode
        {
            get
            {
                Sync();
                return state;
            }
        }

        private double Position
        {
            get
            {
                Sync();
                return state == 1 ? position + PartTime.Now(machine) - started : position;
            }
        }

        private void Execute(byte cmd, byte[] a)
        {
            Commands++;
            if(log.Count < 64)
            {
                log.Add(cmd.ToString("X2"));
            }
            switch(cmd)
            {
            case 0x0D: Play(Track, state == 2 ? Position : 0); break;
            case 0x0E:
                if(state == 1)
                {
                    position = Position;
                    state = 2;
                    generation++;
                }
                break;
            case 0x01: Play(Track >= Files ? 1 : Track + 1, 0); break;
            case 0x02: Play(Track <= 1 ? Files : Track - 1, 0); break;
            case 0x03: if(a.Length == 2) Play(Math.Max(1, Math.Min(Files, a[0] << 8 | a[1])), 0); break;
            case 0x12: if(a.Length == 2) Play(Math.Max(1, Math.Min(Files, a[1])), 0); break;
            case 0x04: Volume = Math.Min(30, Volume + 1); break;
            case 0x05: Volume = Math.Max(0, Volume - 1); break;
            case 0x06: if(a.Length == 1) Volume = Math.Min(30, (int)a[0]); break;
            case 0x07: if(a.Length == 1 && a[0] <= 5) Equalizer = a[0]; break;
            case 0x09: if(a.Length == 1) Source = a[0]; break;
            case 0x11: if(a.Length == 1) LoopMode = a[0]; break;
            case 0x0A: Stop(); break;
            case 0x0C:
                Stop();
                Volume = defaultVolume;
                Equalizer = 0;
                Track = 1;
                break;
            case 0x42: Answer(StatusCode); break;
            case 0x43: Answer(Volume); break;
            case 0x44: Answer(Equalizer); break;
            case 0x45: Answer(LoopMode); break;
            case 0x47: Answer(Source == 1 ? Files : 0); break;
            case 0x49: Answer(Source == 4 ? Files : 0); break;
            case 0x4B: Answer(Source == 1 ? Track : 0); break;
            case 0x4D: Answer(Source == 4 ? Track : 0); break;
            case 0x50: Answer((int)Math.Floor(Position)); break;
            case 0x51: Answer((int)Math.Round(TrackSeconds)); break;
            case 0x53: Answer(Folders); break;
            }
        }

        private void Play(int track, double from)
        {
            Track = track;
            position = from;
            state = 1;
            started = PartTime.Now(machine);
            var g = ++generation;
            PartTime.After(machine, Math.Max(1e-3, TrackSeconds - from), () =>
            {
                if(g != generation || state != 1)
                {
                    return;
                }
                if(LoopMode == 2)
                {
                    Play(Track, 0);
                }
                else if(LoopMode == 0 && Track < Files)
                {
                    Play(Track + 1, 0);
                }
                else
                {
                    state = 0;
                    position = 0;
                }
            });
        }

        private void Stop()
        {
            state = 0;
            position = 0;
            generation++;
        }

        private void Sync()
        {
        }

        private void Answer(int value)
        {
            foreach(var c in Encoding.ASCII.GetBytes((value & 0xFFFF).ToString("X4")))
            {
                CharReceived?.Invoke(c);
            }
        }

        private readonly IMachine machine;
        private readonly int defaultVolume;
        private readonly List<byte> frame = new List<byte>();
        private readonly List<string> log = new List<string>();
        private int state, generation;
        private double position, started;
    }
}
