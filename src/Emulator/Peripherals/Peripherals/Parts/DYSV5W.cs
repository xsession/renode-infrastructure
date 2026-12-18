//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// DY-SV5W / DY-SV17F / DY-SV8F voice playback modules in UART mode (9600 8N1 - the modules' documented UART rate;
    /// attach to a UART or a <see cref="PinUART"/>). The protocol is the one of the driver people use, DYPlayer
    /// (SnijderC, "dyplayer"):
    /// <list type="bullet">
    /// <item>Frame: AA, command, length (number of data bytes), data, checksum = the 8-bit sum of all bytes before it.
    /// Commands: 01 query play state, 02 play, 03 pause, 04 stop, 05 previous, 06 next, 07 play file (2 bytes, high
    /// first), 0A query device, 0B set device (1 byte; with 3 bytes: interlude), 0C query file count, 0D query current
    /// file, 0E / 0F previous directory, 10 stop interlude, 11 first file in directory, 12 file count in directory,
    /// 13 set volume (1 byte, 0-30), 14 / 15 volume up / down, 18 play mode, 19 cycle times, 1A EQ, 1F select (no
    /// play), 1C end combination play.</item>
    /// <item>Answers (what the driver parses): AA, the command, length, data, checksum - play state (01) and device
    /// (0A) one byte, counts and file numbers (0C, 0D, 11, 12) two bytes high first. Play states: 0 stopped, 1 playing,
    /// 2 paused; devices: 0 USB, 1 SD, 2 flash.</item>
    /// <item>Play modes (18): 0 repeat all, 1 repeat one, 2 one off, 3 random, 4 repeat dir, 5 random dir, 6 dir in
    /// sequence, 7 all in sequence - 1 replays, 0 wraps, the others stop at the end (directories are not modelled).</item>
    /// </list>
    /// Not from a source (constructor arguments): the files (<c>files</c>), their length (<c>trackSeconds</c>), the
    /// power-up volume (<c>volume</c>, 20) and device (<c>device</c>, 1 = SD; the DY-SV17F plays from its flash: 2),
    /// the power-up play mode (2, one off).
    /// <see cref="Status"/>, <see cref="Track"/>, <see cref="Volume"/>, <see cref="Device"/>, <see cref="Commands"/>,
    /// <see cref="CommandLog"/>, <see cref="BadFrames"/> (checksum errors).
    /// </summary>
    public class DYSV5W : IUART
    {
        public DYSV5W(IMachine machine, int files = 10, double trackSeconds = 5, int volume = 20, int device = 1)
        {
            this.machine = machine;
            Files = files;
            TrackSeconds = trackSeconds;
            defaultVolume = volume;
            defaultDevice = device;
            Reset();
        }

        public uint BaudRate => 9600;
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.None;

        [field: Transient]
        public event Action<byte> CharReceived;

        public int Files { get; set; }
        public double TrackSeconds { get; set; }
        public int Track { get; private set; }
        public int Volume { get; private set; }
        public int Device { get; private set; }
        public int PlayMode { get; private set; }
        public int Equalizer { get; private set; }
        public int Commands { get; private set; }
        public int BadFrames { get; private set; }
        public string CommandLog => string.Join(",", log);
        public string Status => state == 1 ? "playing" : state == 2 ? "paused" : "stopped";

        public void Reset()
        {
            frame.Clear();
            Track = 1;
            Volume = defaultVolume;
            Device = defaultDevice;
            PlayMode = 2;
            Equalizer = 0;
            Commands = BadFrames = 0;
            state = 0;
            generation++;
            log.Clear();
        }

        public void WriteChar(byte value)
        {
            if(frame.Count == 0 && value != 0xAA)
            {
                return;
            }
            frame.Add(value);
            if(frame.Count < 3 || frame.Count < 4 + frame[2])
            {
                return;
            }
            var f = frame.ToArray();
            frame.Clear();
            var sum = 0;
            for(var i = 0; i < f.Length - 1; i++)
            {
                sum += f[i];
            }
            if((sum & 0xFF) != f[f.Length - 1])
            {
                BadFrames++;
                return;
            }
            var data = new byte[f[2]];
            Array.Copy(f, 3, data, 0, data.Length);
            Execute(f[1], data);
        }

        private void Execute(byte cmd, byte[] d)
        {
            Commands++;
            if(log.Count < 64)
            {
                log.Add(cmd.ToString("X2"));
            }
            switch(cmd)
            {
            case 0x01: Answer(cmd, (byte)state); break;
            case 0x02: Play(Track); break;
            case 0x03: if(state == 1) { state = 2; generation++; } break;
            case 0x04: state = 0; generation++; break;
            case 0x05: Play(Track <= 1 ? Files : Track - 1); break;
            case 0x06: Play(Track >= Files ? 1 : Track + 1); break;
            case 0x07: if(d.Length == 2) Play(Math.Max(1, Math.Min(Files, d[0] << 8 | d[1]))); break;
            case 0x0A: Answer(cmd, (byte)Device); break;
            case 0x0B: if(d.Length == 1) { Device = d[0]; state = 0; generation++; } break;
            case 0x0C: Answer(cmd, (byte)(Files >> 8), (byte)Files); break;
            case 0x0D: Answer(cmd, (byte)(Track >> 8), (byte)Track); break;
            case 0x11: Answer(cmd, 0, 1); break;
            case 0x12: Answer(cmd, (byte)(Files >> 8), (byte)Files); break;
            case 0x13: if(d.Length == 1) Volume = Math.Min(30, (int)d[0]); break;
            case 0x14: Volume = Math.Min(30, Volume + 1); break;
            case 0x15: Volume = Math.Max(0, Volume - 1); break;
            case 0x18: if(d.Length == 1 && d[0] <= 7) PlayMode = d[0]; break;
            case 0x1A: if(d.Length == 1 && d[0] <= 4) Equalizer = d[0]; break;
            case 0x1F: if(d.Length == 2) Track = Math.Max(1, Math.Min(Files, d[0] << 8 | d[1])); break;
            }
        }

        private void Play(int track)
        {
            Track = track;
            state = 1;
            var g = ++generation;
            PartTime.After(machine, TrackSeconds, () =>
            {
                if(g != generation || state != 1)
                {
                    return;
                }
                if(PlayMode == 1)
                {
                    Play(Track);
                }
                else if(PlayMode == 0)
                {
                    Play(Track >= Files ? 1 : Track + 1);
                }
                else if(PlayMode == 7 && Track < Files)
                {
                    Play(Track + 1);
                }
                else
                {
                    state = 0;
                }
            });
        }

        private void Answer(byte cmd, params byte[] data)
        {
            var f = new List<byte> { 0xAA, cmd, (byte)data.Length };
            f.AddRange(data);
            var sum = 0;
            foreach(var b in f)
            {
                sum += b;
            }
            f.Add((byte)sum);
            foreach(var b in f)
            {
                CharReceived?.Invoke(b);
            }
        }

        private readonly IMachine machine;
        private readonly int defaultVolume, defaultDevice;
        private readonly List<byte> frame = new List<byte>();
        private readonly List<string> log = new List<string>();
        private int state, generation;
    }
}
