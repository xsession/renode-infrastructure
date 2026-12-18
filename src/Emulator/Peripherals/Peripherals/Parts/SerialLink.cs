//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// The reply side of a serial device on an MCU UART: bytes go out one after another at the device's line rate
    /// (10 bits a byte, 8N1), each delivered when its stop bit ends; replies queue behind each other. A receiver whose
    /// baud rate differs by more than <see cref="Tolerance"/> (3 %, assumed UART sampling tolerance) gets nothing
    /// (it would see framing errors). <see cref="Cancel"/> drops what is still queued (device reset).
    /// </summary>
    public class SerialLink
    {
        public SerialLink(IMachine machine, IUART uart, Func<uint> baud)
        {
            this.machine = machine;
            this.uart = uart;
            this.baud = baud;
        }

        public double Tolerance { get; set; } = 0.03;

        public int BytesSent { get; private set; }

        public int BytesLost { get; private set; }

        /// <summary>True when the MCU UART's rate matches the device's (or the UART reports none).</summary>
        public bool RateMatches
        {
            get
            {
                var b = baud();
                return uart == null || uart.BaudRate == 0 || Math.Abs((double)uart.BaudRate - b) <= b * Tolerance;
            }
        }

        public void Send(double delay, params byte[] bytes)
        {
            var now = PartTime.Now(machine);
            var byteTime = 10.0 / Math.Max(1u, baud());
            var start = Math.Max(now + delay, free);
            free = start + bytes.Length * byteTime;
            var g = generation;
            for(var i = 0; i < bytes.Length; i++)
            {
                var b = bytes[i];
                PartTime.After(machine, start + (i + 1) * byteTime - now, () =>
                {
                    if(g != generation)
                    {
                        return;
                    }
                    if(!RateMatches)
                    {
                        BytesLost++;
                        return;
                    }
                    BytesSent++;
                    uart?.WriteChar(b);
                });
            }
        }

        public void Cancel()
        {
            generation++;
            free = 0;
        }

        private readonly IMachine machine;
        private readonly IUART uart;
        private readonly Func<uint> baud;
        private double free;
        private int generation;
    }
}
