//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>A device on a <see cref="HalfDuplexServoBus"/> (a smart servo).</summary>
    public interface IServoBusDevice
    {
        /// <summary>The device's own line rate (bits per second).</summary>
        uint LineBaud { get; }

        /// <summary>A byte the bus master sent, at virtual time <paramref name="now"/> (seconds).</summary>
        void OnBusByte(byte value, double now);
    }

    /// <summary>
    /// A half-duplex TTL serial bus for smart servos (ROBOTIS Dynamixel, Feetech SCS/STS): one data line shared by
    /// the MCU UART and every servo on it. Pass the MCU UART as <c>uart</c> (or attach the bus through a UART hub:
    /// it is an IUART itself). Servos register with <see cref="Attach"/> (their constructors take the bus).
    /// With <c>directionPin</c> true, GPIO input 0 is the direction line of the bus buffer (Dynamixel Shield DIR,
    /// a 74LVC2G241-style tri-state buffer): high = the MCU drives the bus (servos hear it, the MCU's RX is cut
    /// off), low = the bus drives the MCU's RX. Bytes the MCU sends while DIR is low never reach the bus; reply
    /// bytes that arrive while DIR is still high are lost (<see cref="LostBytes"/>), as on the real buffer.
    /// Without a direction pin (auto-direction adapters) both always pass; <c>echo</c> true also returns each
    /// byte the MCU sends to its own RX (a single wire with TX and RX tied, no buffer).
    /// A servo hears the MCU only when the two line rates agree within <see cref="BaudTolerance"/> (3 %: assumed
    /// UART sampling tolerance, no data sheet gives one); the MCU hears a servo under the same rule. Replies
    /// leave at the servo's line rate, 10 bits a byte (8N1), one servo after another (several replies to one
    /// packet - broadcast PING, SYNC_READ, BULK_READ - are sent in the order the servos ask for; no collisions).
    /// </summary>
    public class HalfDuplexServoBus : IUART, IGPIOReceiver
    {
        public HalfDuplexServoBus(IMachine machine, IUART uart = null, bool directionPin = false, bool echo = false,
            uint baud = 57600)
        {
            this.machine = machine;
            this.uart = uart;
            this.directionPin = directionPin;
            this.echo = echo;
            hubBaud = baud;
            if(uart != null)
            {
                uart.CharReceived += FromMaster;
            }
            Reset();
        }

        /// <summary>Line rate of the master: the MCU UART's when one is connected, else the <c>baud</c> parameter.</summary>
        public uint BaudRate => uart != null && uart.BaudRate != 0 ? uart.BaudRate : hubBaud;
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.None;

        [field: Transient]
        public event Action<byte> CharReceived;

        public double BaudTolerance { get; set; } = 0.03;

        /// <summary>Direction line level (true: the MCU transmits).</summary>
        public bool Direction { get; private set; }

        /// <summary>Bytes the MCU sent that reached the bus.</summary>
        public int BytesFromMaster { get; private set; }
        /// <summary>Bytes the MCU sent while the buffer pointed the other way (DIR low).</summary>
        public int BlockedBytes { get; private set; }
        /// <summary>Reply bytes sent to the MCU.</summary>
        public int BytesToMaster { get; private set; }
        /// <summary>Reply bytes lost: DIR still high when they arrived, or the MCU UART at another rate.</summary>
        public int LostBytes { get; private set; }

        public int Devices => devices.Count;

        public void Attach(IServoBusDevice device)
        {
            devices.Add(device);
        }

        public void Reset()
        {
            Direction = false;
            BytesFromMaster = BlockedBytes = BytesToMaster = LostBytes = 0;
            pending.Clear();
            busyUntil = 0;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                Direction = value;
            }
        }

        /// <summary>A byte from the master when the bus is attached through a UART hub.</summary>
        public void WriteChar(byte value)
        {
            FromMaster(value);
        }

        /// <summary>
        /// Called by a servo while it handles a byte: send <paramref name="bytes"/> after <paramref name="delay"/>
        /// seconds (its return delay time). Replies queued for one master byte go out sorted by <paramref name="order"/>.
        /// </summary>
        public void QueueReply(IServoBusDevice device, byte[] bytes, double delay, int order)
        {
            pending.Add(new Reply { Device = device, Bytes = bytes, Delay = delay, Order = order, Seq = pending.Count });
        }

        private void FromMaster(byte value)
        {
            if(directionPin && !Direction)
            {
                BlockedBytes++;
                return;
            }
            BytesFromMaster++;
            var now = PartTime.Now(machine);
            if(echo)
            {
                Deliver(value, BaudRate);
            }
            var masterBaud = BaudRate;
            foreach(var d in devices.ToArray())
            {
                if(Matches(masterBaud, d.LineBaud))
                {
                    d.OnBusByte(value, now);
                }
            }
            if(pending.Count == 0)
            {
                return;
            }
            var replies = pending.OrderBy(r => r.Order).ThenBy(r => r.Seq).ToList();
            pending.Clear();
            foreach(var r in replies)
            {
                var start = Math.Max(now + r.Delay, busyUntil);
                var bit = 1.0 / Math.Max(1u, r.Device.LineBaud);
                var baud = r.Device.LineBaud;
                for(var i = 0; i < r.Bytes.Length; i++)
                {
                    var b = r.Bytes[i];
                    var at = start + (i + 1) * 10 * bit;
                    PartTime.After(machine, at - now, () => Deliver(b, baud));
                }
                busyUntil = start + r.Bytes.Length * 10 * bit;
            }
        }

        private void Deliver(byte value, uint baud)
        {
            if(directionPin && Direction)
            {
                LostBytes++;
                this.Log(LogLevel.Debug, "Reply byte 0x{0:X2} lost: DIR still high", value);
                return;
            }
            if(uart != null && uart.BaudRate != 0 && !Matches(uart.BaudRate, baud))
            {
                LostBytes++;
                return;
            }
            BytesToMaster++;
            uart?.WriteChar(value);
            CharReceived?.Invoke(value);
        }

        private bool Matches(uint a, uint b)
        {
            return a != 0 && b != 0 && Math.Abs((double)a - b) <= b * BaudTolerance;
        }

        private struct Reply
        {
            public IServoBusDevice Device;
            public byte[] Bytes;
            public double Delay;
            public int Order;
            public int Seq;
        }

        private double busyUntil;
        private readonly List<Reply> pending = new List<Reply>();
        private readonly List<IServoBusDevice> devices = new List<IServoBusDevice>();
        private readonly IMachine machine;
        private readonly IUART uart;
        private readonly bool directionPin;
        private readonly bool echo;
        private readonly uint hubBaud;
    }
}
