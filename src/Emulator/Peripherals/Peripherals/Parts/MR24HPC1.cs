//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Text;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Seeed MR24HPC1 24 GHz human static presence radar (lite), a UART device at 115200 8N1. Frames: 53 59, control word,
    /// command word, data length (16 bits, big-endian), data, checksum (low byte of the sum of all bytes before it), 54 43.
    /// A query is the command word with bit 7 set and one data byte 0x0F; the answer has the same control and command words.
    /// <list type="bullet">
    /// <item>Active reports (control 0x80): 0x01 presence (1 someone, 0 nobody) and 0x02 motion (0 none, 1 motionless,
    /// 2 active) when they change; 0x03 body movement parameter (0..100) and 0x0B approach (0 none, 1 close, 2 away) while
    /// someone is present.</item>
    /// <item>Underlying open function (control 0x08): 0x00 switches it (1 on, 0 off); while on, 0x01 reports five bytes:
    /// spatial static energy, static distance (0.5 m steps), spatial motion energy, motion distance (0.5 m steps), speed
    /// (10 + m/s / 0.5). Queries 0x80..0x85 (switch, static energy, motion energy, static distance, motion distance,
    /// speed).</item>
    /// <item>Control 0x01: 0x01 heartbeat (answer 0x01), 0x02 restart (answered, reports start again after
    /// <see cref="StartupTime"/>). Control 0x02: 0xA1..0xA4 product model, ID, hardware model, firmware version (strings).
    /// Control 0x05: 0x07 / 0x87 scene mode, 0x08 / 0x88 sensitivity (set answered with the new value), 0x01 initialisation
    /// complete (sent once after power-up).</item>
    /// </list>
    /// Sources: limengdu/Seeed_24GHz_Human_Static_Presence_Module_Lite (humanstaticLite.h/.cpp: header/tail, control and
    /// command words, value codes, 0.5 m unit, the reset frame), ESPHome seeed_mr24hpc1 (frame layout, big-endian length,
    /// checksum, every query frame, answers to queries keep the command word, the five-byte underlying report, speed =
    /// (raw - 10) x 0.5), Seeed's MR24HPC1 wiki (115200, reports when the state changes, body movement 0 nobody / 1-5
    /// static / 2-100 moving, S1/S2 pins).
    /// Not in the sources read, so chosen here: report periods (body movement 1 s, approach 2 s, underlying 0.5 s; the
    /// sibling MR24HPB1's manual gives 5 s and 2 s), the heartbeat answer 0x01, the product strings, start-up time
    /// 0.5 s, factory scene 1 and sensitivity 3, no answer to an unknown frame or a bad checksum. The library reads speeds
    /// below raw 10 as positive (approaching), ESPHome as negative: the model only encodes 10 + speed / 0.5.
    /// </summary>
    public class MR24HPC1 : IUART
    {
        public MR24HPC1(IMachine machine, IUART uart = null)
        {
            this.machine = machine;
            this.uart = uart;
            S1 = new GPIO();
            S2 = new GPIO();
            if(uart != null)
            {
                uart.CharReceived += WriteChar;
            }
            Reset();
        }

        public uint BaudRate => 115200;
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.None;

        [field: Transient]
        public event Action<byte> CharReceived;

        /// <summary>S1 pin: high while someone is present.</summary>
        public GPIO S1 { get; }
        /// <summary>S2 pin: high while the person moves.</summary>
        public GPIO S2 { get; }

        public double StartupTime { get; set; } = 0.5;
        public double BodyPeriod { get; set; } = 1.0;
        public double ApproachPeriod { get; set; } = 2.0;
        public double UnderlyingPeriod { get; set; } = 0.5;

        // the scene
        public bool Present { get => present; set { present = value; Changed(); } }
        public bool Moving { get => moving; set { moving = value; Changed(); } }
        /// <summary>Body movement parameter 0..100.</summary>
        public int BodyMovement { get; set; }
        /// <summary>0 none, 1 approaching (close), 2 going away.</summary>
        public int Approach { get; set; }
        public int StaticEnergy { get; set; }
        public int MotionEnergy { get; set; }
        /// <summary>Distance of the static target, m.</summary>
        public double StaticDistance { get; set; }
        /// <summary>Distance of the moving target, m.</summary>
        public double MotionDistance { get; set; }
        /// <summary>Speed of the moving target, m/s.</summary>
        public double Speed { get; set; }

        public bool Underlying { get; private set; }
        public int Scene { get; private set; } = 1;
        public int Sensitivity { get; private set; } = 3;
        public int Frames { get; private set; }
        public int Commands { get; private set; }

        public string ProductModel { get; set; } = "MR24HPC1";
        public string ProductId { get; set; } = "0000000001";
        public string HardwareModel { get; set; } = "MR24HPC1";
        public string FirmwareVersion { get; set; } = "G24VD1SYV001006";

        public void Reset()
        {
            rx.Clear();
            Underlying = false;
            Frames = 0;
            Commands = 0;
            Start(StartupTime, true);
        }

        public void WriteChar(byte value)
        {
            if(!running)
            {
                return;
            }
            rx.Add(value);
            if(rx.Count == 1 && value != 0x53 || rx.Count == 2 && value != 0x59)
            {
                rx.Clear();
                if(value == 0x53)
                {
                    rx.Add(value);
                }
                return;
            }
            if(rx.Count < 6)
            {
                return;
            }
            var length = (rx[4] << 8) | rx[5];
            if(length > 64)
            {
                rx.Clear();
                return;
            }
            if(rx.Count < 9 + length)
            {
                return;
            }
            var f = rx.ToArray();
            rx.Clear();
            byte sum = 0;
            for(var i = 0; i < 6 + length; i++)
            {
                sum += f[i];
            }
            if(f[6 + length] != sum || f[7 + length] != 0x54 || f[8 + length] != 0x43)
            {
                this.Log(LogLevel.Warning, "MR24HPC1: frame with a bad checksum or tail");
                return;
            }
            var data = new byte[length];
            Array.Copy(f, 6, data, 0, length);
            Commands++;
            Command(f[2], f[3], data);
        }

        private void Command(byte control, byte command, byte[] d)
        {
            var v = d.Length > 0 ? d[0] : (byte)0;
            switch((control << 8) | command)
            {
            case 0x0101:
                Answer(control, command, 0x01);
                break;
            case 0x0102:
                Answer(control, command, 0x0F);
                Start(0.002 + StartupTime, true);
                break;
            case 0x02A1: Answer(control, command, Encoding.ASCII.GetBytes(ProductModel)); break;
            case 0x02A2: Answer(control, command, Encoding.ASCII.GetBytes(ProductId)); break;
            case 0x02A3: Answer(control, command, Encoding.ASCII.GetBytes(HardwareModel)); break;
            case 0x02A4: Answer(control, command, Encoding.ASCII.GetBytes(FirmwareVersion)); break;
            case 0x0507:
                if(v >= 1 && v <= 4)
                {
                    Scene = v;
                }
                Answer(control, command, (byte)Scene);
                break;
            case 0x0587: Answer(control, command, (byte)Scene); break;
            case 0x0508:
                if(v >= 1 && v <= 3)
                {
                    Sensitivity = v;
                }
                Answer(control, command, (byte)Sensitivity);
                break;
            case 0x0588: Answer(control, command, (byte)Sensitivity); break;
            case 0x0800:
                Underlying = v == 1;
                Answer(control, command, (byte)(Underlying ? 1 : 0));
                break;
            case 0x0880: Answer(control, command, (byte)(Underlying ? 1 : 0)); break;
            case 0x0881: Answer(control, command, (byte)Clamp(StaticEnergy, 0, 255)); break;
            case 0x0882: Answer(control, command, (byte)Clamp(MotionEnergy, 0, 255)); break;
            case 0x0883: Answer(control, command, HalfMetres(StaticDistance)); break;
            case 0x0884: Answer(control, command, HalfMetres(MotionDistance)); break;
            case 0x0885: Answer(control, command, SpeedCode()); break;
            case 0x8081: Answer(control, command, (byte)(present ? 1 : 0)); break;
            case 0x8082: Answer(control, command, MotionCode()); break;
            case 0x8083: Answer(control, command, (byte)Clamp(BodyMovement, 0, 100)); break;
            case 0x808B: Answer(control, command, (byte)Clamp(Approach, 0, 2)); break;
            default:
                this.Log(LogLevel.Warning, "MR24HPC1: frame {0:X2} {1:X2} not modelled", control, command);
                break;
            }
        }

        private byte MotionCode() => (byte)(!present ? 0 : moving ? 2 : 1);

        private static byte HalfMetres(double m) => (byte)Clamp((int)Math.Round(m / 0.5), 0, 255);

        private byte SpeedCode() => (byte)Clamp(10 + (int)Math.Round(Speed / 0.5), 0, 255);

        private static int Clamp(int v, int lo, int hi) => Math.Max(lo, Math.Min(hi, v));

        private void Changed()
        {
            S1.Set(present);
            S2.Set(present && moving);
            if(!running)
            {
                return;
            }
            if(present != sentPresent)
            {
                sentPresent = present;
                Answer(0x80, 0x01, (byte)(present ? 1 : 0));
            }
            var m = MotionCode();
            if(m != sentMotion)
            {
                sentMotion = m;
                Answer(0x80, 0x02, m);
            }
        }

        private void Answer(byte control, byte command, params byte[] data)
        {
            var f = new List<byte> { 0x53, 0x59, control, command, (byte)(data.Length >> 8), (byte)data.Length };
            f.AddRange(data);
            byte sum = 0;
            foreach(var b in f)
            {
                sum += b;
            }
            f.Add(sum);
            f.Add(0x54);
            f.Add(0x43);
            Frames++;
            Send(f.ToArray());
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

        private void Start(double delay, bool powerUp)
        {
            var g = ++generation;
            running = false;
            PartTime.After(machine, delay, () =>
            {
                if(g != generation)
                {
                    return;
                }
                running = true;
                Answer(0x05, 0x01, 0x01);   // initialisation complete
                sentPresent = !present;
                sentMotion = 0xFF;
                Changed();
                Periodic(g, BodyPeriod, () => { if(present) Answer(0x80, 0x03, (byte)Clamp(BodyMovement, 0, 100)); });
                Periodic(g, ApproachPeriod, () => { if(present) Answer(0x80, 0x0B, (byte)Clamp(Approach, 0, 2)); });
                Periodic(g, UnderlyingPeriod, () =>
                {
                    if(Underlying)
                    {
                        Answer(0x08, 0x01, (byte)Clamp(StaticEnergy, 0, 255), HalfMetres(StaticDistance),
                               (byte)Clamp(MotionEnergy, 0, 255), HalfMetres(MotionDistance), SpeedCode());
                    }
                });
            });
        }

        private void Periodic(int g, double period, Action action)
        {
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

        private readonly IMachine machine;
        private readonly IUART uart;
        private readonly List<byte> rx = new List<byte>();
        private bool present, moving, running, sentPresent;
        private byte sentMotion;
        private int generation;
    }
}
