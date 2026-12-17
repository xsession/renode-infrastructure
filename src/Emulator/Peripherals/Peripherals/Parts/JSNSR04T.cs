//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// JSN-SR04T V3.0 (and the AJ-SR04M, same modes) waterproof ultrasonic ranging module, 20 - 600 cm. The mode is
    /// chosen on the board with the MODE pad (the V3.0 manual's mode list): <see cref="Mode"/>
    /// "trigger" (pad open, factory default; HC-SR04 compatible: a TRIG pulse of at least 10 us starts a measurement and
    /// ECHO is high for the sound's round trip at 348 m/s, or goes low after 40 ms without an echo),
    /// "serial-auto" (47 kOhm or M1 shorted: every 100 ms the TX pin sends FF, distance in mm high, low byte and
    /// SUM = low byte of FF + H + L, 9600 8N1),
    /// "serial-trigger" (120 kOhm or M2 shorted: each 0x55 received on RX starts a measurement answered with that frame;
    /// the manual asks for at least 60 ms between commands),
    /// "pwm-auto" (200 kOhm: an ECHO pulse as in trigger mode every 200 ms without a trigger),
    /// "low-power" (360 kOhm: like trigger mode) and
    /// "switch" (470 kOhm: every 200 ms; ECHO high when the target is nearer than <see cref="SwitchThreshold"/>
    /// (1.5 m) twice in a row, low otherwise).
    /// Wiring: input 0 is TRIG (= RX in the serial modes, from the MCU's TX pin), <see cref="Echo"/> is ECHO; in the
    /// serial modes pass the MCU UART (or a <see cref="PinUART"/> on the TRIG/ECHO pins) as <c>uart</c>; the bytes the
    /// MCU sends then arrive through it.
    /// Not in the manual, so chosen here: ECHO rises 450 us after the trigger's falling edge (the 40 kHz burst, as the
    /// tree's HC-SR04), a target nearer than <see cref="MinRange"/> (20 cm, the blind zone) reads as 20 cm, beyond
    /// <see cref="MaxRange"/> (6 m) there is no echo (the trigger modes hold ECHO high for the 40 ms timeout; the
    /// serial frames carry 0 mm), the serial answer comes when the round trip is over, and a new trigger during a
    /// measurement (or less than 60 ms after the last serial command) is ignored.
    /// </summary>
    public class JSNSR04T : IUART, IGPIOReceiver
    {
        public JSNSR04T(IMachine machine, IUART uart = null, string mode = "trigger")
        {
            this.machine = machine;
            this.uart = uart;
            Echo = new GPIO();
            if(uart != null)
            {
                uart.CharReceived += WriteChar;
            }
            this.mode = mode;
            Reset();
        }

        public GPIO Echo { get; }

        public uint BaudRate => 9600;
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.None;

        [field: Transient]
        public event Action<byte> CharReceived;

        /// <summary>trigger, serial-auto, serial-trigger, pwm-auto, low-power or switch (the MODE pad).</summary>
        public string Mode
        {
            get => mode;
            set
            {
                if(Array.IndexOf(Modes, value) < 0)
                {
                    throw new ArgumentException($"JSN-SR04T mode must be one of {string.Join(", ", Modes)}");
                }
                mode = value;
                Reset();
            }
        }

        /// <summary>Distance to the target in metres.</summary>
        public double Distance { get; set; } = 1.0;
        public double SpeedOfSound { get; set; } = 348.0;
        public double MinRange { get; set; } = 0.20;
        public double MaxRange { get; set; } = 6.0;
        public double MinTriggerPulse { get; set; } = 10e-6;
        public double SwitchThreshold { get; set; } = 1.5;

        public int Measurements { get; private set; }
        public int FramesSent { get; private set; }
        /// <summary>The distance the last measurement gave in millimetres (0: no echo).</summary>
        public int LastMillimetres { get; private set; }

        public void Reset()
        {
            generation++;
            Echo.Unset();
            highSince = -1;
            busy = false;
            switchCount = 0;
            Measurements = 0;
            FramesSent = 0;
            lastCommand = -1;
            switch(mode)
            {
            case "serial-auto":
                Every(0.1, () => Measure(() => SendFrame()));
                break;
            case "pwm-auto":
                Every(0.2, () => Pulse());
                break;
            case "switch":
                Every(0.2, () => Switch());
                break;
            }
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0 || (mode != "trigger" && mode != "low-power"))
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
            if(width < MinTriggerPulse || busy)
            {
                return;
            }
            Pulse();
        }

        public void WriteChar(byte value)
        {
            if(mode != "serial-trigger" || value != 0x55)
            {
                return;
            }
            var now = PartTime.Now(machine);
            if(busy || (lastCommand >= 0 && now - lastCommand < 0.060))
            {
                return;
            }
            lastCommand = now;
            Measure(() => SendFrame());
        }

        private double Measured()
        {
            if(Distance <= 0 || Distance > MaxRange)
            {
                return -1;
            }
            return Math.Max(Distance, MinRange);
        }

        // the burst and the sound's round trip; then done()
        private void Measure(Action done)
        {
            busy = true;
            var d = Measured();
            LastMillimetres = d < 0 ? 0 : (int)Math.Round(d * 1000);
            var trip = d < 0 ? 0.040 : 2 * d / SpeedOfSound;
            var g = generation;
            PartTime.After(machine, 450e-6 + trip, () =>
            {
                if(g != generation)
                {
                    return;
                }
                busy = false;
                Measurements++;
                done();
            });
        }

        private void Pulse()
        {
            busy = true;
            var d = Measured();
            LastMillimetres = d < 0 ? 0 : (int)Math.Round(d * 1000);
            var echo = d < 0 ? 0.040 : 2 * d / SpeedOfSound;
            var g = generation;
            PartTime.After(machine, 450e-6, () =>
            {
                if(g != generation)
                {
                    return;
                }
                Echo.Set(true);
                PartTime.After(machine, echo, () =>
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

        private void Switch()
        {
            var d = Measured();
            Measurements++;
            LastMillimetres = d < 0 ? 0 : (int)Math.Round(d * 1000);
            if(d >= 0 && d < SwitchThreshold)
            {
                switchCount++;
                if(switchCount >= 2)
                {
                    Echo.Set(true);
                }
            }
            else
            {
                switchCount = 0;
                Echo.Set(false);
            }
        }

        private void SendFrame()
        {
            var mm = Math.Min(0xFFFF, LastMillimetres);
            var f = new byte[] { 0xFF, (byte)(mm >> 8), (byte)mm, 0 };
            f[3] = (byte)(f[0] + f[1] + f[2]);
            FramesSent++;
            // a receiver at another baud rate sees garbage: nothing is delivered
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

        private void Every(double period, Action action)
        {
            var g = generation;
            Action tick = null;
            tick = () =>
            {
                if(g != generation)
                {
                    return;
                }
                action();
                PartTime.After(machine, period, tick);
            };
            PartTime.After(machine, period, tick);
        }

        private static readonly string[] Modes = { "trigger", "serial-auto", "serial-trigger", "pwm-auto", "low-power", "switch" };

        private readonly IMachine machine;
        private readonly IUART uart;
        private string mode;
        private double highSince;
        private bool busy;
        private int switchCount;
        private double lastCommand;
        private int generation;
    }
}
