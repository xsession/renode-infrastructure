//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Pololu Maestro USB servo controller (Micro Maestro 6, Mini Maestro 12 / 18 / 24: <c>channels</c>) on its TTL
    /// serial input (connect the MCU TX to RX; the replies go back on the UART), from the Pololu Maestro user's guide
    /// (sections 3.c, 4.b, 4.e, 5.b, 5.c, 5.e):
    /// <list type="bullet">
    /// <item>Compact protocol: 0x84 ch lo hi Set Target (quarter-microseconds, 7 bits a byte; 0 = stop pulses), 0x9F
    /// n ch (lo hi)xn Set Multiple Targets (Mini only), 0x87 ch lo hi Set Speed (0.25 us / 10 ms, 0 = unlimited),
    /// 0x89 ch lo hi Set Acceleration (0.25 us / 10 ms / 80 ms, 0-255, 0 = unlimited), 0x8A Set PWM (Mini only,
    /// stored), 0x90 ch Get Position (2 bytes, low first), 0x93 Get Moving State (Mini only: 1 while any channel is
    /// still moving), 0xA1 Get Errors (2 bytes, clears them), 0xA2 Go Home, 0xA4 / 0xA6 / 0xA7 / 0xA8 / 0xAE script
    /// commands (no script: Get Script Status 0xAE answers 1 = not running).</item>
    /// <item>Pololu protocol: 0xAA device (default 12) command-with-bit-7-cleared data..: the same commands for one
    /// device number. Mini SSC protocol: 0xFF ch value (0-254): 127 = neutral, 0 / 254 = neutral -/+ range.</item>
    /// <item>Errors (bits): 0 serial signal, 1 overrun, 2 RX buffer full, 3 CRC, 4 protocol, 5 timeout, 6 script
    /// stack, 7 call stack, 8 program counter. The model raises 4 (a data byte where a command was expected, a channel
    /// that does not exist, an unknown command) and 0 (a byte at a rate that does not match a fixed <c>baud</c>).
    /// Any error lights the red LED (GPIO output <c>channels</c>) until Get Errors, and channels go to their error
    /// setting (here: home = off).</item>
    /// <item>Pulses: each channel with a target sends a high pulse of target/4 us every <see cref="Period"/> (20 ms
    /// default) on GPIO output n (connect a <see cref="Servo"/>). The position moves to the target limited by speed and
    /// acceleration in 10 ms steps (the update rate the units imply).</item>
    /// </list>
    /// Default settings from the guide's section 3.c (factory settings): serial mode "UART, detect baud rate", device
    /// number 12, Mini SSC offset 0, every channel a servo with minimum 992 us and maximum 2000 us, 8-bit (Mini SSC)
    /// neutral 1500 us and range 476.25 us, servos off (no pulses) on start-up or error.
    /// Assumed (no source read): targets outside min..max are clipped, all channel pulses start at the same moment of
    /// the period, replies leave 100 us after the command (the guide gives no latency). <c>baud</c> 0 =
    /// "UART, detect baud rate": every byte is ignored until 0xAA arrives, then the MCU's rate is taken; a fixed rate
    /// otherwise (up to 200000). The Micro Maestro does not know 0x9F, 0x8A and 0x93 (protocol error).
    /// </summary>
    public class PololuMaestro : IPeripheral, INumberedGPIOOutput
    {
        public PololuMaestro(IMachine machine, IUART uart, int channels = 6, int deviceNumber = 12, uint baud = 0, double period = 0.02)
        {
            if(channels != 6 && channels != 12 && channels != 18 && channels != 24)
            {
                throw new Exceptions.ConstructionException("channels: 6 (Micro Maestro), 12, 18 or 24 (Mini Maestro)");
            }
            this.machine = machine;
            this.uart = uart;
            Channels = channels;
            DeviceNumber = deviceNumber;
            fixedBaud = baud;
            Period = period;
            link = new SerialLink(machine, uart, () => LineBaud);
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i <= channels; i++)
            {
                c[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            target = new int[channels];
            position = new double[channels];
            velocity = new double[channels];
            speed = new int[channels];
            accel = new int[channels];
            Minimum = 992 * 4;
            Maximum = 2000 * 4;
            if(uart != null)
            {
                uart.CharReceived += OnByte;
            }
            Reset();
            Tick();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public int Channels { get; }

        public int DeviceNumber { get; set; }

        public double Period { get; set; }

        /// <summary>Lower target limit, quarter-microseconds (all channels).</summary>
        public int Minimum { get; set; }

        public int Maximum { get; set; }

        public double MiniSscNeutral { get; set; } = 1500 * 4;

        public double MiniSscRange { get; set; } = 476.25 * 4;

        public uint LineBaud => fixedBaud != 0 ? fixedBaud : (detected != 0 ? detected : 9600);

        public bool BaudDetected => fixedBaud != 0 || detected != 0;

        public int Errors { get; private set; }

        public bool ErrorLed => Errors != 0;

        public int Commands { get; private set; }

        public int Target(int ch) => ch >= 0 && ch < Channels ? target[ch] : -1;

        /// <summary>The current position of channel <paramref name="ch"/> in quarter-microseconds (0 = off).</summary>
        public int Position(int ch)
        {
            Advance(PartTime.Now(machine));
            return ch >= 0 && ch < Channels ? (int)Math.Round(position[ch]) : -1;
        }

        public int Speed(int ch) => ch >= 0 && ch < Channels ? speed[ch] : -1;

        public int Acceleration(int ch) => ch >= 0 && ch < Channels ? accel[ch] : -1;

        public int Pulses { get; private set; }

        public void Reset()
        {
            for(var i = 0; i < Channels; i++)
            {
                target[i] = 0;
                position[i] = 0;
                velocity[i] = 0;
                speed[i] = 0;
                accel[i] = 0;
                Connections[i].Set(false);
            }
            Errors = 0;
            Connections[Channels].Set(false);
            detected = 0;
            cmd.Clear();
            link.Cancel();
            lastStep = PartTime.Now(machine);
        }

        private void OnByte(byte b)
        {
            if(fixedBaud != 0 && uart != null && uart.BaudRate != 0 && Math.Abs((double)uart.BaudRate - fixedBaud) > fixedBaud * 0.03)
            {
                SetError(0);
                return;
            }
            if(fixedBaud == 0 && detected == 0)
            {
                if(b != 0xAA)
                {
                    return;
                }
                detected = uart != null && uart.BaudRate != 0 ? uart.BaudRate : 9600;
                if(detected > 200000)
                {
                    this.Log(LogLevel.Warning, "baud rate {0} above the Maestro's 200000", detected);
                }
                return;
            }
            var miniSscData = cmd.Count > 0 && cmd[0] == 0xFF && !pololu;    // Mini SSC bytes may be 0x80-0xFE
            if((b & 0x80) != 0 && !miniSscData)
            {
                if(cmd.Count > 0 && !(pololu && cmd.Count == 1 && cmd[0] == 0xAA))
                {
                    SetError(4);    // a command byte inside an unfinished command
                }
                cmd.Clear();
                pololu = b == 0xAA;
                cmd.Add(b);
                if(!pololu)
                {
                    TryRun();
                }
                return;
            }
            if(cmd.Count == 0)
            {
                SetError(4);
                return;
            }
            cmd.Add(b);
            if(pololu)
            {
                if(cmd.Count == 2)
                {
                    return;
                }
                if(cmd.Count == 3)
                {
                    cmd[2] = (byte)(cmd[2] | 0x80);     // the command with bit 7 cleared
                }
            }
            TryRun();
        }

        private void TryRun()
        {
            var o = pololu ? 2 : 0;
            if(cmd.Count <= o)
            {
                return;
            }
            var c = cmd[o];
            var n = cmd.Count - o - 1;
            int need;
            switch(c)
            {
            case 0x84: case 0x87: case 0x89: case 0x8A: need = 3; break;
            case 0x90: need = 1; break;
            case 0x93: case 0xA1: case 0xA2: case 0xA4: case 0xA6: case 0xAE: need = 0; break;
            case 0xA7: need = 1; break;
            case 0xA8: need = 3; break;
            case 0xFF: need = 2; break;
            case 0x9F: need = n >= 1 ? 2 + 2 * cmd[o + 1] : 1; break;
            default:
                SetError(4);
                cmd.Clear();
                return;
            }
            if(n < need)
            {
                return;
            }
            var d = new byte[n];
            for(var i = 0; i < n; i++)
            {
                d[i] = cmd[o + 1 + i];
            }
            var forMe = !pololu || cmd[1] == DeviceNumber;
            cmd.Clear();
            if(forMe)
            {
                Run(c, d);
            }
        }

        private void Run(byte c, byte[] d)
        {
            var now = PartTime.Now(machine);
            Advance(now);
            Commands++;
            var mini = Channels > 6;
            int V(int i) => d[i] | d[i + 1] << 7;
            switch(c)
            {
            case 0x84:
                if(Check(d[0]))
                {
                    SetTarget(d[0], V(1));
                }
                break;
            case 0x9F:
                if(!mini)
                {
                    SetError(4);
                    break;
                }
                for(var i = 0; i < d[0]; i++)
                {
                    if(Check(d[1] + i))
                    {
                        SetTarget(d[1] + i, V(2 + 2 * i));
                    }
                }
                break;
            case 0x87:
                if(Check(d[0]))
                {
                    speed[d[0]] = V(1);
                }
                break;
            case 0x89:
                if(Check(d[0]))
                {
                    accel[d[0]] = Math.Min(255, V(1));
                }
                break;
            case 0x8A:
                if(!mini)
                {
                    SetError(4);
                }
                break;
            case 0x90:
                if(Check(d[0]))
                {
                    var p = (int)Math.Round(position[d[0]]);
                    link.Send(ReplyDelay, (byte)p, (byte)(p >> 8));
                }
                break;
            case 0x93:
                if(!mini)
                {
                    SetError(4);
                    break;
                }
                link.Send(ReplyDelay, (byte)(AnyMoving() ? 1 : 0));
                break;
            case 0xA1:
                link.Send(ReplyDelay, (byte)Errors, (byte)(Errors >> 8));
                Errors = 0;
                Connections[Channels].Set(false);
                break;
            case 0xA2:
                GoHome();
                break;
            case 0xAE:
                link.Send(ReplyDelay, 1);
                break;
            case 0xFF:
                if(Check(d[0]))
                {
                    var q = MiniSscNeutral + (d[1] - 127) / 127.0 * MiniSscRange;
                    SetTarget(d[0], (int)Math.Round(q));
                }
                break;
            default:
                // script commands: there is no script
                break;
            }
        }

        private const double ReplyDelay = 100e-6;

        private bool Check(int ch)
        {
            if(ch < Channels)
            {
                return true;
            }
            SetError(4);
            return false;
        }

        private void SetTarget(int ch, int t)
        {
            if(t != 0)
            {
                t = Math.Max(Minimum, Math.Min(Maximum, t));
            }
            target[ch] = t;
            if(t == 0)
            {
                position[ch] = 0;
                velocity[ch] = 0;
            }
            else if(position[ch] == 0 || (speed[ch] == 0 && accel[ch] == 0))
            {
                position[ch] = t;   // the first pulse, or no limits: straight to the target
                velocity[ch] = 0;
            }
        }

        private void GoHome()
        {
            for(var i = 0; i < Channels; i++)
            {
                SetTarget(i, 0);
            }
        }

        private void SetError(int bit)
        {
            Errors |= 1 << bit;
            Connections[Channels].Set(true);
            this.Log(LogLevel.Debug, "error bit {0}", bit);
            GoHome();
        }

        private bool AnyMoving()
        {
            for(var i = 0; i < Channels; i++)
            {
                if(target[i] != 0 && Math.Abs(position[i] - target[i]) > 0.5)
                {
                    return true;
                }
            }
            return false;
        }

        // 10 ms steps: speed in quarter-us per step, acceleration in quarter-us per step per 8 steps
        private void Advance(double now)
        {
            while(now - lastStep >= 0.01)
            {
                lastStep += 0.01;
                for(var i = 0; i < Channels; i++)
                {
                    Step(i);
                }
            }
        }

        private void Step(int i)
        {
            if(target[i] == 0)
            {
                return;
            }
            var dist = target[i] - position[i];
            if(Math.Abs(dist) < 1e-9)
            {
                velocity[i] = 0;
                return;
            }
            var dir = Math.Sign(dist);
            var vmax = speed[i] == 0 ? double.MaxValue : speed[i];
            double v;
            if(accel[i] == 0)
            {
                v = vmax;
            }
            else
            {
                var a = accel[i] / 8.0;
                var cur = Math.Abs(velocity[i]) * (Math.Sign(velocity[i]) == dir ? 1 : -1);
                // speed up by a, but no faster than allows stopping at the target
                v = Math.Min(Math.Min(cur + a, vmax), Math.Sqrt(2 * a * Math.Abs(dist)) + a / 2);
                v = Math.Max(v, a / 2);
            }
            if(v >= Math.Abs(dist))
            {
                position[i] = target[i];
                velocity[i] = 0;
                return;
            }
            position[i] += dir * v;
            velocity[i] = dir * v;
        }

        private void Tick()
        {
            var now = PartTime.Now(machine);
            Advance(now);
            for(var i = 0; i < Channels; i++)
            {
                var p = position[i];
                if(target[i] != 0 && p > 0)
                {
                    var ch = i;
                    Connections[ch].Set(true);
                    Pulses++;
                    PartTime.After(machine, p / 4e6, () => Connections[ch].Set(false));
                }
            }
            PartTime.After(machine, Period, Tick);
        }

        private readonly IMachine machine;
        private readonly IUART uart;
        private readonly SerialLink link;
        private readonly uint fixedBaud;
        private readonly int[] target, speed, accel;
        private readonly double[] position, velocity;
        private readonly List<byte> cmd = new List<byte>();
        private bool pololu;
        private uint detected;
        private double lastStep;
    }
}
