//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Cubic PM1006 LED particle sensor (the one in the IKEA VINDRIKTNING), a UART device at 9600 8N1 (PM1006K
    /// specification V0.4; ESPHome's pm1006 component requires 9600 8N1). Frames (revspace.nl/VINDRIKTNING, ESPHome
    /// pm1006.cpp, bertrik/pm1006): request 0x11, length N, N bytes (the command first), checksum; answer 0x16, length N,
    /// N bytes (the command echoed first), checksum; all bytes of a frame, checksum included, sum to 0 (mod 256).
    /// The read command 11 02 0B 01 E1 (what the VINDRIKTNING's MCU sends) is answered with 16 11 0B DF1..DF16 CS, PM2.5
    /// in DF3..DF4 (µg/m³, big-endian; <see cref="Pm25"/>). Other DF bytes: 0 here (their meaning is not documented
    /// for the PM1006; the PM1006K's PM1.0/PM10 places belong to its other command). Requests with a wrong checksum or
    /// another command are not answered.
    /// <see cref="PollInterval"/> &gt; 0 stands for the VINDRIKTNING's own MCU: an answer frame comes out every that many
    /// seconds without a request, as an ESP wired to the sensor's TX line sees it (ESPHome's documentation: every 20 s).
    /// Not given by the sources and chosen here: the answer delay (<see cref="ReplyLatency"/>), the other DF bytes.
    /// </summary>
    public class PM1006 : IUART
    {
        public PM1006(IMachine machine, IUART uart = null, double pollInterval = 0)
        {
            this.machine = machine;
            this.uart = uart;
            if(uart != null)
            {
                uart.CharReceived += WriteChar;
            }
            PollInterval = pollInterval;
            Reset();
        }

        public uint BaudRate => 9600;
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.None;

        [field: Transient]
        public event Action<byte> CharReceived;

        /// <summary>PM2.5 mass concentration, µg/m³.</summary>
        public int Pm25 { get; set; } = 12;

        public double ReplyLatency { get; set; } = 0.02;

        /// <summary>Seconds between unsolicited answers (the VINDRIKTNING MCU's polling); 0 = only on request.</summary>
        public double PollInterval
        {
            get => pollInterval;
            set
            {
                pollInterval = value;
                generation++;
                StartPolling();
            }
        }

        public int FramesSent { get; private set; }
        public int Requests { get; private set; }

        public void Reset()
        {
            rx.Clear();
            FramesSent = 0;
            Requests = 0;
            generation++;
            StartPolling();
        }

        public void WriteChar(byte value)
        {
            if(rx.Count == 0 && value != 0x11)
            {
                return;
            }
            rx.Add(value);
            if(rx.Count < 2)
            {
                return;
            }
            var n = rx[1];
            if(n == 0 || n > 32)
            {
                rx.Clear();
                return;
            }
            if(rx.Count < n + 3)
            {
                return;
            }
            var f = rx.ToArray();
            rx.Clear();
            if(f.Aggregate(0, (a, b) => a + b) % 256 != 0)
            {
                return;
            }
            if(f[2] == 0x0B)
            {
                Requests++;
                var g = generation;
                PartTime.After(machine, ReplyLatency, () =>
                {
                    if(g == generation)
                    {
                        Answer();
                    }
                });
            }
        }

        private void StartPolling()
        {
            if(pollInterval <= 0 || machine == null)
            {
                return;
            }
            var g = generation;
            Action tick = null;
            tick = () =>
            {
                if(g != generation)
                {
                    return;
                }
                Answer();
                PartTime.After(machine, pollInterval, tick);
            };
            PartTime.After(machine, pollInterval, tick);
        }

        private void Answer()
        {
            var f = new byte[20];
            f[0] = 0x16;
            f[1] = 0x11;
            f[2] = 0x0B;
            var pm = Math.Max(0, Math.Min(0xFFFF, Pm25));
            f[5] = (byte)(pm >> 8);   // DF3
            f[6] = (byte)pm;          // DF4
            f[19] = (byte)(256 - f.Take(19).Sum(b => b) % 256);
            FramesSent++;
            if(uart != null && uart.BaudRate != 0 && Math.Abs((double)uart.BaudRate - BaudRate) > BaudRate * 0.05)
            {
                return;
            }
            foreach(var b in f)
            {
                CharReceived?.Invoke(b);
                uart?.WriteChar(b);
            }
        }

        private readonly IMachine machine;
        private readonly IUART uart;
        private readonly List<byte> rx = new List<byte>();
        private double pollInterval;
        private int generation;
    }
}
