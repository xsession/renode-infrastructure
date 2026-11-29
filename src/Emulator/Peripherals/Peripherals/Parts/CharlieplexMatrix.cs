//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Linq;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;

namespace Antmicro.Renode.Peripherals
{
    /// <summary>How a GPIO port drives a pin: +1 high, -1 low, 0 not driven (input / high impedance).</summary>
    public interface IPinDriveSource : IPeripheral
    {
        int PinDrive(int pin);

        /// <summary>A pin's direction or output level changed.</summary>
        event Action DriveChanged;
    }
}

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// A charlieplexed LED matrix (the Arduino Uno R4 WiFi's 12×8 and UNO Q's 13×8 matrices): <c>lines</c> lists the
    /// matrix lines as "p:pin" (p indexes <c>port0</c>..<c>port2</c>), <c>leds</c> gives every LED in row-major order as
    /// "anode,cathode" line indices separated by ';'. An LED is on while its anode line drives high and its cathode
    /// line drives low; scanning firmware lights one LED at a time, so <see cref="Frame"/> shows the LEDs that were on
    /// within the last <see cref="PersistenceMs"/> ms ('#' on, '.' off, rows separated by '/'), as the eye sees them.
    /// </summary>
    public class CharlieplexMatrix : IPeripheral, Video.IDisplayFrameSource
    {
        public CharlieplexMatrix(IMachine machine, int rows, int columns, string lines, string leds,
            IPinDriveSource port0, IPinDriveSource port1 = null, IPinDriveSource port2 = null)
        {
            this.machine = machine;
            this.rows = rows;
            this.columns = columns;
            var ports = new[] { port0, port1, port2 };
            this.lines = lines.Split(',').Select(l =>
            {
                var parts = l.Trim().Split(':');
                var port = ports[int.Parse(parts[0])] ?? throw new ConstructionException($"line {l}: no such port");
                return (port, int.Parse(parts[1]));
            }).ToArray();
            this.leds = leds.Split(';').Select(p =>
            {
                var ac = p.Trim().Split(',');
                return (int.Parse(ac[0]), int.Parse(ac[1]));
            }).ToArray();
            if(this.leds.Length != rows * columns)
            {
                throw new ConstructionException($"{this.leds.Length} LEDs given for a {rows}x{columns} matrix");
            }
            lastOn = Enumerable.Repeat(double.NegativeInfinity, this.leds.Length).ToArray();
            litNow = new bool[this.leds.Length];
            foreach(var p in ports.Where(p => p != null).Distinct())
            {
                p.DriveChanged += Sample;
            }
        }

        public void Reset()
        {
            for(var i = 0; i < lastOn.Length; i++)
            {
                lastOn[i] = double.NegativeInfinity;
            }
            litNow = new bool[leds.Length];
        }

        /// <summary>How long (ms) an LED counts as on after it was last lit.</summary>
        public double PersistenceMs { get; set; } = 20;

        /// <summary>The matrix as rows of '#' (on) and '.' (off) separated by '/'.</summary>
        public string Frame
        {
            get
            {
                Sample();
                var now = PartTime.Now(machine);
                var sb = new StringBuilder();
                for(var r = 0; r < rows; r++)
                {
                    if(r > 0)
                    {
                        sb.Append('/');
                    }
                    for(var c = 0; c < columns; c++)
                    {
                        var i = r * columns + c;
                        sb.Append(litNow[i] || now - lastOn[i] <= PersistenceMs / 1000 ? '#' : '.');
                    }
                }
                return sb.ToString();
            }
        }

        /// <summary>Number of LEDs on (within the persistence time).</summary>
        public int LitCount => Frame.Count(ch => ch == '#');

        public int FrameWidth => columns;

        public int FrameHeight => rows;

        public bool FrameIsGrey => true;

        /// <summary>The matrix as the eye sees it (see <see cref="Frame"/>), one grey byte per LED, for
        /// <see cref="Video.DisplayFrame"/>.</summary>
        public byte[] RenderFrame()
        {
            var text = Frame.Replace("/", "");
            var frame = new byte[rows * columns];
            for(var i = 0; i < frame.Length && i < text.Length; i++)
            {
                frame[i] = text[i] == '#' ? (byte)255 : (byte)0;
            }
            return frame;
        }

        public bool IsLit(int row, int column) => Frame.Split('/')[row][column] == '#';

        private void Sample()
        {
            var now = PartTime.Now(machine);
            var drive = lines.Select(l => l.Item1.PinDrive(l.Item2)).ToArray();
            for(var i = 0; i < leds.Length; i++)
            {
                var (a, c) = leds[i];
                var on = a < drive.Length && c < drive.Length && drive[a] > 0 && drive[c] < 0;
                if(on || litNow[i])
                {
                    lastOn[i] = now;    // on now, or on until now
                }
                litNow[i] = on;
            }
        }

        private readonly IMachine machine;
        private readonly int rows;
        private readonly int columns;
        private readonly (IPinDriveSource, int)[] lines;
        private readonly (int, int)[] leds;
        private readonly double[] lastOn;
        private bool[] litNow = new bool[0];
    }
}
