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
    /// LDROBOT LD19 360-degree DTOF lidar: transmit-only UART at 230400 8N1. It measures 4500 times a second and sends
    /// 47-byte packets of 12 points: 0x54, VerLen 0x2C, speed (deg/s), start angle (0.01 deg), 12 x (distance mm (16 bits),
    /// intensity (8 bits)), end angle (0.01 deg), timestamp (ms, 0..29999), CRC-8 (polynomial 0x4D, initial 0, over the
    /// 46 bytes before it); 16-bit values little-endian. The points' angles are evenly spaced from the start to the end
    /// angle. The rotation is held at <see cref="RotationHz"/> (10 Hz internal speed control, PWM pin grounded).
    /// The scene: <see cref="Distance"/> (mm) in every direction, sectors from <see cref="SetSector"/>, 0 = no return.
    /// Sources: LD19 Development Manual V2.3 (4500 measurements/s, 230400 8N1 one-way, the packet layout, VerLen 0x2C,
    /// speed in deg/s, timestamp ms up to 30000, CRC table, 10 +- 0.1 Hz default speed stable within 3 s, PWM control
    /// conditions); LDROBOT's ldlidar_stl_ros driver (packet struct, CRC-8 table 0x00 0x4D 0x9A ..., angle interpolation
    /// (end - start) / 11 with wrap at 360).
    /// Not in the sources, so chosen here: packets start <see cref="StartupTime"/> (1 s) after power-up (the manual: speed
    /// stable within 3 s, packets after stable operation), intensity 200 for a return and 0 without, the start angle of
    /// the first packet 0, no external PWM speed control.
    /// </summary>
    public class LD19 : IUART
    {
        public LD19(IMachine machine, IUART uart = null)
        {
            this.machine = machine;
            this.uart = uart;
            if(uart != null)
            {
                uart.CharReceived += WriteChar;
            }
            Reset();
        }

        public uint BaudRate => 230400;
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.None;

        [field: Transient]
        public event Action<byte> CharReceived;

        public double StartupTime { get; set; } = 1.0;
        public double RotationHz { get; set; } = 10.0;
        public double SampleRate { get; set; } = 4500;
        /// <summary>Distance in every direction not in a sector, mm (0 = no return).</summary>
        public int Distance { get; set; } = 2000;
        public int Intensity { get; set; } = 200;
        public int Packets { get; private set; }

        /// <summary>Directions from <paramref name="from"/> to <paramref name="to"/> degrees (clockwise, may wrap) see a target at <paramref name="mm"/>.</summary>
        public void SetSector(double from, double to, int mm)
        {
            sectors.Add((from, to, mm));
        }

        public void ClearSectors()
        {
            sectors.Clear();
        }

        /// <summary>The distance the lidar sees at <paramref name="degrees"/>, mm.</summary>
        public int DistanceAt(double degrees)
        {
            var a = ((degrees % 360) + 360) % 360;
            var d = Distance;
            foreach(var (from, to, mm) in sectors)
            {
                var span = ((to - from) % 360 + 360) % 360;
                var off = ((a - from) % 360 + 360) % 360;
                if(off <= span)
                {
                    d = mm;
                }
            }
            return d;
        }

        public void Reset()
        {
            var g = ++generation;
            Packets = 0;
            angle = 0;
            PartTime.After(machine, StartupTime, () =>
            {
                if(g != generation)
                {
                    return;
                }
                startTime = PartTime.Now(machine);
                Action tick = null;
                tick = () =>
                {
                    if(g != generation)
                    {
                        return;
                    }
                    SendPacket();
                    PartTime.After(machine, 12 / SampleRate, tick);
                };
                tick();
            });
        }

        public void WriteChar(byte value)
        {
            // one-way: the lidar has no receive line
        }

        private void SendPacket()
        {
            var speed = RotationHz * 360;                      // deg/s
            var step = speed / SampleRate;                     // degrees between points
            var start = (int)Math.Round(angle * 100) % 36000;
            var end = (int)Math.Round((angle + 11 * step) * 100) % 36000;
            var p = new List<byte> { 0x54, 0x2C };
            Add16(p, (int)Math.Round(speed));
            Add16(p, start);
            for(var i = 0; i < 12; i++)
            {
                var d = Math.Max(0, Math.Min(0xFFFF, DistanceAt(angle + i * step)));
                Add16(p, d);
                p.Add((byte)(d > 0 ? Intensity : 0));
            }
            Add16(p, end);
            var ms = (int)Math.Floor((PartTime.Now(machine) - startTime) * 1000) % 30000;
            Add16(p, ms);
            p.Add(Crc8(p));
            angle = (angle + 12 * step) % 360;
            Packets++;
            Send(p.ToArray());
        }

        private static void Add16(List<byte> p, int v)
        {
            p.Add((byte)v);
            p.Add((byte)(v >> 8));
        }

        public static byte Crc8(IList<byte> data)
        {
            byte crc = 0;
            foreach(var b in data)
            {
                crc ^= b;
                for(var i = 0; i < 8; i++)
                {
                    crc = (crc & 0x80) != 0 ? (byte)((crc << 1) ^ 0x4D) : (byte)(crc << 1);
                }
            }
            return crc;
        }

        private void Send(byte[] bytes)
        {
            if(uart != null && uart.BaudRate != 0 && Math.Abs((double)uart.BaudRate - BaudRate) > BaudRate * 0.05)
            {
                return;
            }
            foreach(var b in bytes)
            {
                CharReceived?.Invoke(b);
                uart?.WriteChar(b);
            }
        }

        protected readonly IMachine machine;
        private readonly IUART uart;
        private readonly List<(double, double, int)> sectors = new List<(double, double, int)>();
        private double angle, startTime;
        private int generation;
    }
}
