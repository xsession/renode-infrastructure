//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.UART;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// <summary>
    /// Pin recorder for tests and the board view: connect GPIO outputs to its inputs (<c>gpio0: 13 -> pins@13</c>);
    /// it keeps each input's level, its number of edges and the time of the last edge.
    /// </summary>
    public class PinRecorder : IGPIOReceiver
    {
        public PinRecorder(IMachine machine)
        {
            this.machine = machine;
        }

        public void Reset()
        {
            // the record is kept across a machine reset on purpose (tests read it afterwards)
        }

        public void OnGPIO(int number, bool value)
        {
            levels.TryGetValue(number, out var old);
            if(old == value && levels.ContainsKey(number))
            {
                return;
            }
            levels[number] = value;
            edges.TryGetValue(number, out var count);
            edges[number] = count + 1;
            lastEdge[number] = machine.ElapsedVirtualTime.TimeElapsed.TotalSeconds;
        }

        public bool Level(int number) => levels.TryGetValue(number, out var v) && v;

        public int Edges(int number) => edges.TryGetValue(number, out var c) ? c : 0;

        public double LastEdge(int number) => lastEdge.TryGetValue(number, out var t) ? t : -1;

        /// <summary>Write "pin edges level" lines to <paramref name="path"/>.</summary>
        public void Dump(string path)
        {
            var lines = new List<string>();
            foreach(var pin in edges.Keys)
            {
                lines.Add(string.Format("{0} {1} {2}", pin, edges[pin], Level(pin) ? 1 : 0));
            }
            System.IO.File.WriteAllLines(path, lines);
        }

        public void Clear()
        {
            levels.Clear();
            edges.Clear();
            lastEdge.Clear();
        }

        private readonly IMachine machine;
        private readonly Dictionary<int, bool> levels = new Dictionary<int, bool>();
        private readonly Dictionary<int, int> edges = new Dictionary<int, int>();
        private readonly Dictionary<int, double> lastEdge = new Dictionary<int, double>();
    }

    public static class UARTLoopbackExtensions
    {
        /// <summary>Jumper the UART's TX to its own RX (as the nrfx UARTE samples expect). Each character arrives one
        /// character time (10 bits at <paramref name="baud"/>) after the previous one finished, as on a wire.</summary>
        public static void EnableLoopback(this IUART uart, uint baud = 115200)
        {
            var machine = uart.GetMachine();
            var charTime = TimeInterval.FromMicroseconds((ulong)Math.Max(1, 10_000_000 / baud));
            var busyUntil = TimeInterval.Empty;
            uart.CharReceived += c =>
            {
                var now = machine.ElapsedVirtualTime.TimeElapsed;
                var start = busyUntil > now ? busyUntil : now;
                busyUntil = start + charTime;
                machine.ScheduleAction(busyUntil - now, _ => uart.WriteChar(c));
            };
        }
    }
}
