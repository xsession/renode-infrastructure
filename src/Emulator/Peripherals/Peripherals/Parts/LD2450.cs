//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Hi-Link HLK-LD2450 24 GHz human motion tracking radar, a UART device (256000 8N1 by default) that reports up to three
    /// targets. Attach it by passing an MCU UART as <c>uart</c>. Commands and framing as the <see cref="LD2410"/>'s (see
    /// <see cref="HiLinkRadar"/>).
    /// <para>Report frame (30 bytes): AA FF 03 00, three targets of 8 bytes - x (mm), y (mm), speed (cm/s), each 16 bits
    /// little-endian in sign-and-magnitude form with bit 15 set for a positive value and clear for a negative one, and the
    /// distance resolution (16 bits, mm) - then 55 CC; a slot without a target is all zeros (ESPHome's ld2450 component and
    /// RBEGamer's HLK-LD2450 library decode it so). x is across the radar's face, y away from it (always positive).</para>
    /// <para>Commands (ESPHome's ld2450): FF enable configuration (answer: protocol 0x0001, buffer 0x0040, as the LD2410),
    /// FE end, 80 single-target tracking, 90 multi-target tracking (the default), 91 query the tracking mode (answer
    /// 0x0001 single, 0x0002 multi), A0 firmware, A1 baud index, A2 factory reset, A3 restart, A4 Bluetooth on/off, A5 MAC,
    /// C1 query and C2 set the zone filter: type (0 off, 1 report only targets inside the zones, 2 report only targets
    /// outside them) and three rectangles x1, y1, x2, y2 (signed 16-bit mm, two's complement).</para>
    /// <para>The scene: <see cref="SetTarget"/> (slot 1..3, x mm, y mm, speed cm/s) and <see cref="ClearTarget"/>.
    /// Single-target mode reports the first target (after the zone filter) in the first slot.</para>
    /// Not in the sources read, so chosen here: the report rate (10 Hz, as secondary sources give it), the resolution
    /// value (320 mm), the firmware answer (type 0, V2.02.23090617, laid out as the LD2410's), the mode answer's values,
    /// the zone filter's treatment of the edges (inclusive), the slot used in single-target mode, no reports in configuration mode, MAC 8F 27 2E B8 0F 65,
    /// unknown commands answered with status 1. Not modelled: the radar's field of view (±60°) and range (6 m) limits.
    /// </summary>
    public class LD2450 : HiLinkRadar
    {
        public LD2450(IMachine machine, IUART uart = null) : base(machine, uart, 7)
        {
            FactoryDefaults();
            Reset();
        }

        public bool MultiTarget { get; private set; }
        public bool Bluetooth { get; private set; }
        public int ZoneType { get; private set; }
        public int Resolution { get; set; } = 320;
        /// <summary>Targets in the last report.</summary>
        public int Reported { get; private set; }

        public void SetTarget(int slot, int x, int y, int speed)
        {
            if(slot >= 1 && slot <= 3)
            {
                targets[slot - 1] = (true, x, y, speed);
            }
        }

        /// <summary>Target 1's x (mm); with <see cref="Y1"/> and <see cref="Speed1"/> for Lab knobs. Y1 = 0: no target 1.</summary>
        public int X1
        {
            get => targets[0].Item2;
            set => SetSlot1(value, targets[0].Item3, targets[0].Item4);
        }

        /// <summary>Target 1's y (mm), 0: no target 1.</summary>
        public int Y1
        {
            get => targets[0].Item3;
            set => SetSlot1(targets[0].Item2, value, targets[0].Item4);
        }

        /// <summary>Target 1's speed (cm/s).</summary>
        public int Speed1
        {
            get => targets[0].Item4;
            set => SetSlot1(targets[0].Item2, targets[0].Item3, value);
        }

        public void ClearTarget(int slot)
        {
            if(slot >= 1 && slot <= 3)
            {
                targets[slot - 1] = (false, 0, 0, 0);
            }
        }

        private void SetSlot1(int x, int y, int speed)
        {
            targets[0] = (y > 0, x, y, speed);
        }

        public string Zones => $"{ZoneType}: " + string.Join(" ", Array.ConvertAll(zones, z => $"({z.Item1},{z.Item2})-({z.Item3},{z.Item4})"));

        protected override void Command(int word, byte[] v)
        {
            switch(word)
            {
            case 0x00FF:
                ConfigMode = true;
                Ack(word, 0, 0x01, 0x00, 0x40, 0x00);
                break;
            case 0x00FE:
                ConfigMode = false;
                Ack(word, 0);
                break;
            case 0x0080:
                MultiTarget = false;
                Ack(word, 0);
                break;
            case 0x0090:
                MultiTarget = true;
                Ack(word, 0);
                break;
            case 0x0091:
                Ack(word, 0, (byte)(MultiTarget ? 2 : 1), 0x00);
                break;
            case 0x00A0:
                Ack(word, 0, 0x00, 0x00, 0x02, 0x02, 0x17, 0x06, 0x09, 0x23);
                break;
            case 0x00A1:
                Ack(word, SetBaudIndex(U16(v, 0)) ? 0 : 1);
                break;
            case 0x00A2:
                FactoryDefaults();
                FactoryBaud();
                Ack(word, 0);
                break;
            case 0x00A3:
                Ack(word, 0);
                Restart(AckLatency + 0.001);
                break;
            case 0x00A4:
                Bluetooth = U16(v, 0) != 0;
                Ack(word, 0);
                break;
            case 0x00A5:
                Ack(word, 0, 0x8F, 0x27, 0x2E, 0xB8, 0x0F, 0x65);
                break;
            case 0x00C1:
            {
                var r = new List<byte> { (byte)ZoneType, 0x00 };
                foreach(var z in zones)
                {
                    foreach(var c in new[] { z.Item1, z.Item2, z.Item3, z.Item4 })
                    {
                        r.Add((byte)c);
                        r.Add((byte)(c >> 8));
                    }
                }
                Ack(word, 0, r.ToArray());
                break;
            }
            case 0x00C2:
            {
                if(v.Length < 26 || v[0] > 2)
                {
                    Ack(word, 1);
                    break;
                }
                ZoneType = v[0];
                for(var i = 0; i < 3; i++)
                {
                    short S(int k) => (short)(v[2 + 8 * i + 2 * k] | (v[3 + 8 * i + 2 * k] << 8));
                    zones[i] = (S(0), S(1), S(2), S(3));
                }
                Ack(word, 0);
                break;
            }
            default:
                this.Log(LogLevel.Warning, "LD2450: unknown command word {0:X4}", word);
                Ack(word, 1);
                break;
            }
        }

        protected override void Report()
        {
            var f = new List<byte> { 0xAA, 0xFF, 0x03, 0x00 };
            var slots = new (bool, int, int, int)[3];
            var n = 0;
            for(var i = 0; i < 3; i++)
            {
                var t = targets[i];
                if(!t.Item1 || !Allowed(t.Item2, t.Item3))
                {
                    continue;
                }
                if(MultiTarget)
                {
                    slots[i] = t;
                    n++;
                }
                else if(n == 0)
                {
                    slots[0] = t;   // single-target mode: the first target, in the first slot
                    n++;
                }
            }
            foreach(var t in slots)
            {
                if(t.Item1)
                {
                    AddSigned(f, t.Item2);
                    AddSigned(f, t.Item3);
                    AddSigned(f, t.Item4);
                    f.Add((byte)Resolution);
                    f.Add((byte)(Resolution >> 8));
                }
                else
                {
                    f.AddRange(new byte[8]);
                }
            }
            f.Add(0x55);
            f.Add(0xCC);
            Reported = n;
            Frames++;
            Send(f.ToArray(), 0);
        }

        private bool Allowed(int x, int y)
        {
            if(ZoneType == 0)
            {
                return true;
            }
            var inside = false;
            foreach(var z in zones)
            {
                var (x1, y1, x2, y2) = z;
                if(x1 == x2 && y1 == y2)
                {
                    continue;
                }
                if(x >= Math.Min(x1, x2) && x <= Math.Max(x1, x2) && y >= Math.Min(y1, y2) && y <= Math.Max(y1, y2))
                {
                    inside = true;
                }
            }
            return ZoneType == 1 ? inside : !inside;
        }

        private static void AddSigned(List<byte> f, int v)
        {
            var m = Math.Min(0x7FFF, Math.Abs(v));
            var raw = v >= 0 ? m | 0x8000 : m;
            f.Add((byte)raw);
            f.Add((byte)(raw >> 8));
        }

        private void FactoryDefaults()
        {
            MultiTarget = true;
            Bluetooth = true;
            ZoneType = 0;
            for(var i = 0; i < 3; i++)
            {
                zones[i] = (0, 0, 0, 0);
            }
        }

        private readonly (bool, int, int, int)[] targets = new (bool, int, int, int)[3];
        private readonly (int, int, int, int)[] zones = new (int, int, int, int)[3];
    }
}
