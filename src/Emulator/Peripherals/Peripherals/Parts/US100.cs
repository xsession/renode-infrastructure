//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// US-100 (Y401 board) ultrasonic ranging module with a temperature sensor, 2-450 cm. The jumper on the back selects
    /// the mode (<c>mode</c> / <see cref="Mode"/>):
    /// <list type="bullet">
    /// <item>"trigger" (jumper off): HC-SR04 compatible. GPIO input 0 is Trig: a pulse of at least 10 us starts a
    /// measurement, <see cref="Echo"/> is high for the sound's round trip. The module does not compensate for temperature in
    /// this mode, so the pulse is the physical time, 2·<see cref="Distance"/> / c(<see cref="Temperature"/>).</item>
    /// <item>"serial" (jumper on): 9600 8N1 on the same two pins (Trig/TX, Echo/RX); pass the MCU UART (or a
    /// <see cref="PinUART"/>) as <c>uart</c>. 0x55 starts a measurement answered with the distance in mm, high byte first
    /// (temperature compensated: the true distance); 0x50 is answered with one byte, the temperature in °C + 45.</item>
    /// </list>
    /// Sources: protosupplies' US-100 page (modes, commands, answers, range, no compensation in pulse mode, the Echo
    /// timeout of about 200 ms they measured without an echo).
    /// Not in the sources, so chosen here: c = 331.3 + 0.606·T m/s, Echo rises 450 us after Trig's falling edge (the
    /// 40 kHz burst, as the tree's HC-SR04), the serial distance answer comes when the round trip is over, the temperature
    /// answer 1 ms after the command, a target nearer than 2 cm reads as 2 cm, beyond <see cref="MaxRange"/> (4.5 m) there
    /// is no echo (Echo high for 200 ms; the serial answer is 0 mm), a trigger during a measurement is ignored, the
    /// temperature byte is clamped to 0..255.
    /// </summary>
    public class US100 : IUART, IGPIOReceiver
    {
        public US100(IMachine machine, IUART uart = null, string mode = "trigger")
        {
            this.machine = machine;
            this.uart = uart;
            Echo = new GPIO();
            if(uart != null)
            {
                uart.CharReceived += WriteChar;
            }
            Mode = mode;
        }

        public GPIO Echo { get; }

        public uint BaudRate => 9600;
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.None;

        [field: Transient]
        public event Action<byte> CharReceived;

        /// <summary>"trigger" (jumper off) or "serial" (jumper on).</summary>
        public string Mode
        {
            get => mode;
            set
            {
                if(value != "trigger" && value != "serial")
                {
                    throw new ArgumentException("US-100 mode must be trigger or serial");
                }
                mode = value;
                Reset();
            }
        }

        /// <summary>Distance to the target, m.</summary>
        public double Distance { get; set; } = 1.0;

        /// <summary>Air (and module) temperature, °C.</summary>
        public double Temperature { get; set; } = 20;

        public double MinRange { get; set; } = 0.02;
        public double MaxRange { get; set; } = 4.5;

        public double SpeedOfSound => 331.3 + 0.606 * Temperature;

        public int Measurements { get; private set; }

        public void Reset()
        {
            generation++;
            Echo.Unset();
            highSince = -1;
            busy = false;
            Measurements = 0;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0 || mode != "trigger")
            {
                return;
            }
            var now = PartTime.Now(machine);
            if(value)
            {
                highSince = now;
                return;
            }
            if(highSince < 0)
            {
                return;
            }
            var width = now - highSince;
            highSince = -1;
            if(width < 10e-6 || busy)
            {
                return;
            }
            busy = true;
            var g = generation;
            var echo = RoundTrip(out var hit) ;
            PartTime.After(machine, 450e-6, () =>
            {
                if(g != generation)
                {
                    return;
                }
                Echo.Set(true);
                PartTime.After(machine, hit ? echo : 0.2, () =>
                {
                    if(g != generation)
                    {
                        return;
                    }
                    Echo.Set(false);
                    Measurements++;
                    busy = false;
                });
            });
        }

        public void WriteChar(byte value)
        {
            if(mode != "serial")
            {
                return;
            }
            var g = generation;
            if(value == 0x55 && !busy)
            {
                busy = true;
                var echo = RoundTrip(out var hit);
                var mm = hit ? (int)Math.Round(Math.Max(Distance, MinRange) * 1000) : 0;
                PartTime.After(machine, 450e-6 + (hit ? echo : 0.2), () =>
                {
                    if(g != generation)
                    {
                        return;
                    }
                    busy = false;
                    Measurements++;
                    Send((byte)(mm >> 8), (byte)mm);
                });
            }
            else if(value == 0x50)
            {
                var t = (int)Math.Max(0, Math.Min(255, Math.Round(Temperature + 45)));
                PartTime.After(machine, 0.001, () =>
                {
                    if(g == generation)
                    {
                        Send((byte)t);
                    }
                });
            }
        }

        private double RoundTrip(out bool hit)
        {
            hit = Distance > 0 && Distance <= MaxRange;
            return 2 * Math.Max(Distance, MinRange) / SpeedOfSound;
        }

        private void Send(params byte[] bytes)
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

        private readonly IMachine machine;
        private readonly IUART uart;
        private string mode;
        private double highSince;
        private bool busy;
        private int generation;
    }
}
