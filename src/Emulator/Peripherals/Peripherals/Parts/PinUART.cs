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
    /// A UART on two GPIO lines, for devices on software-serial pins (Arduino SoftwareSerial) or any pin-level
    /// serial link: input 0 is the line the MCU transmits on (its push-pull view), <see cref="TX"/> drives the
    /// MCU's receive pin. 8N1 at <see cref="Baud"/>: bytes the MCU sends come out as <see cref="CharReceived"/>
    /// (connect a terminal, or a device with <see cref="AttachDevice"/>); <see cref="WriteChar"/> sends to the MCU
    /// with exact bit timing (bytes queue one after another).
    /// </summary>
    public class PinUART : IUART, IGPIOReceiver
    {
        public PinUART(IMachine machine, uint baud = 9600)
        {
            this.machine = machine;
            Baud = baud;
            TX = new GPIO();
            waveform = new PinWaveform(machine, TX);
            Reset();
        }

        public GPIO TX { get; }

        public uint Baud { get; set; }

        public uint BaudRate => Baud;
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.None;

        [field: Transient]
        public event Action<byte> CharReceived;

        /// <summary>Connect a UART device: what the MCU sends goes to it, what it sends goes to the MCU.</summary>
        public void AttachDevice(IUART device)
        {
            CharReceived += device.WriteChar;
            device.CharReceived += WriteChar;
        }

        public void Reset()
        {
            waveform.Cancel();
            TX.Set(true);
            queue.Clear();
            rxLevel = true;
            receiving = false;
        }

        public void WriteChar(byte value)
        {
            queue.Enqueue(value);
            if(!waveform.Running)
            {
                SendNext();
            }
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0 || value == rxLevel)
            {
                return;
            }
            rxLevel = value;
            var now = PartTime.Now(machine);
            if(!value && !receiving)
            {
                // start bit: sample the data bits in their middles
                receiving = true;
                frameStart = now;
                PartTime.After(machine, 9.5 / Baud, SampleFrame);
            }
            edges.Add((now, value));
        }

        private void SampleFrame()
        {
            var bit = 1.0 / Baud;
            byte b = 0;
            for(var i = 0; i < 8; i++)
            {
                if(LevelAt(frameStart + (1.5 + i) * bit))
                {
                    b |= (byte)(1 << i);
                }
            }
            edges.Clear();
            receiving = false;
            if(!rxLevel)
            {
                // the line is low again already: the next start bit began
                receiving = true;
                frameStart = PartTime.Now(machine);
                edges.Add((frameStart, false));
                PartTime.After(machine, 9.5 / Baud, SampleFrame);
            }
            CharReceived?.Invoke(b);
        }

        private bool LevelAt(double t)
        {
            var level = true;
            foreach(var (time, v) in edges)
            {
                if(time > t)
                {
                    break;
                }
                level = v;
            }
            return level;
        }

        private void SendNext()
        {
            if(queue.Count == 0)
            {
                return;
            }
            var b = queue.Dequeue();
            var bit = 1.0 / Baud;
            var s = new List<(double, bool)> { (bit, false) };
            for(var i = 0; i < 8; i++)
            {
                s.Add((bit, ((b >> i) & 1) != 0));
            }
            s.Add((bit, true));
            waveform.Play(s, SendNext);
        }

        private readonly IMachine machine;
        private readonly PinWaveform waveform;
        private readonly Queue<byte> queue = new Queue<byte>();
        private readonly List<(double, bool)> edges = new List<(double, bool)>();
        private bool rxLevel, receiving;
        private double frameStart;
    }
}
