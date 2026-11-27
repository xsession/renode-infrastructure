//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// DFPlayer Mini MP3 module, a UART device (9600 8N1; attach it to a UART or to a <see cref="PinUART"/>
    /// on SoftwareSerial pins). Frames are 7E FF 06 CMD ACK PH PL CKH CKL EF with checksum -(sum of bytes 1-6).
    /// Commands: 01/02 next/previous, 03 play track, 06 volume, 07 EQ, 09 source, 0A sleep, 0C reset, 0D play,
    /// 0E pause, 0F play folder/file, 12 play mp3 folder, 16 stop, 3F-4F queries (status, volume, EQ, file
    /// counts, current track). With ACK requested it answers 41; after a reset or power on it reports the
    /// SD card online (3F 00 02) about 1.5 s later; a track "plays" for <see cref="TrackSeconds"/> and then
    /// reports finished (3D). <see cref="Status"/>, <see cref="Track"/>, <see cref="Volume"/> show the state.
    /// <see cref="Files"/> is the number of tracks on the card.
    /// </summary>
    public class DFPlayerMini : IUART
    {
        public DFPlayerMini(IMachine machine, int files = 10)
        {
            this.machine = machine;
            Files = files;
            Reset();
        }

        public uint BaudRate => 9600;
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.None;

        [field: Transient]
        public event Action<byte> CharReceived;

        public int Files { get; set; }
        public double TrackSeconds { get; set; } = 5;
        public string Status { get; private set; }
        public int Track { get; private set; }
        public int Volume { get; private set; }
        public int Equalizer { get; private set; }
        public int Commands { get; private set; }

        public void Reset()
        {
            frame.Clear();
            Status = "stopped";
            Track = 0;
            Volume = 30;
            Equalizer = 0;
            Commands = 0;
            generation++;
            PowerOn();
        }

        public void WriteChar(byte value)
        {
            if(frame.Count == 0 && value != 0x7E)
            {
                return;
            }
            frame.Add(value);
            if(frame.Count < 10)
            {
                return;
            }
            var f = frame.ToArray();
            frame.Clear();
            if(f[9] != 0xEF)
            {
                return;
            }
            var sum = 0;
            for(var i = 1; i <= 6; i++)
            {
                sum += f[i];
            }
            var ck = (ushort)(-sum);
            if(((f[7] << 8) | f[8]) != ck)
            {
                this.Log(LogLevel.Warning, "bad checksum");
                return;
            }
            Command(f[3], f[4] != 0, (f[5] << 8) | f[6]);
        }

        private void PowerOn()
        {
            var g = generation;
            PartTime.After(machine, 1.5, () =>
            {
                if(g == generation)
                {
                    Send(0x3F, 0x0002);     // SD card online
                }
            });
        }

        private void Command(byte cmd, bool ack, int arg)
        {
            Commands++;
            if(ack)
            {
                Send(0x41, 0);
            }
            switch(cmd)
            {
            case 0x01: Play(Track % Math.Max(1, Files) + 1); break;
            case 0x02: Play(Track <= 1 ? Files : Track - 1); break;
            case 0x03: Play(arg); break;
            case 0x04: Volume = Math.Min(30, Volume + 1); break;
            case 0x05: Volume = Math.Max(0, Volume - 1); break;
            case 0x06: Volume = Math.Min(30, arg & 0xFF); break;
            case 0x07: Equalizer = arg & 7; break;
            case 0x0A: Status = "sleeping"; break;
            case 0x0C: generation++; Status = "stopped"; PowerOn(); break;
            case 0x0D: if(Track > 0) { Status = "playing"; } break;
            case 0x0E: Status = "paused"; break;
            case 0x0F: Play(arg & 0xFF); break;
            case 0x12: Play(arg); break;
            case 0x16: Status = "stopped"; generation++; break;
            case 0x42: Send(0x42, Status == "playing" ? 0x0201 : Status == "paused" ? 0x0202 : 0x0200); break;
            case 0x43: Send(0x43, Volume); break;
            case 0x44: Send(0x44, Equalizer); break;
            case 0x47: case 0x48: Send(cmd, Files); break;
            case 0x4B: case 0x4C: Send(cmd, Track); break;
            case 0x4E: Send(0x4E, Files); break;
            default: break;
            }
        }

        private void Play(int track)
        {
            if(track < 1 || track > Files)
            {
                Send(0x40, 0x0006);     // file not found
                return;
            }
            Track = track;
            Status = "playing";
            var g = ++generation;
            PartTime.After(machine, TrackSeconds, () =>
            {
                if(g == generation && Status == "playing")
                {
                    Status = "stopped";
                    Send(0x3D, track);  // track finished
                }
            });
        }

        private void Send(byte cmd, int arg)
        {
            var f = new byte[] { 0x7E, 0xFF, 0x06, cmd, 0x00, (byte)(arg >> 8), (byte)arg, 0, 0, 0xEF };
            var sum = 0;
            for(var i = 1; i <= 6; i++)
            {
                sum += f[i];
            }
            var ck = (ushort)(-sum);
            f[7] = (byte)(ck >> 8);
            f[8] = (byte)ck;
            foreach(var b in f)
            {
                CharReceived?.Invoke(b);
            }
        }

        private readonly IMachine machine;
        private readonly List<byte> frame = new List<byte>();
        private int generation;
    }
}
