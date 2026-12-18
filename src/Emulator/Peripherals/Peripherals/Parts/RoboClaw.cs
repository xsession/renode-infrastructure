//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Basicmicro RoboClaw 2x15A dual DC motor controller in packet serial mode (connect the MCU TX to S1, S2 to the
    /// MCU RX), two brushed motors M1/M2 with quadrature encoders. From the RoboClaw user manual (packet serial chapter)
    /// and Basicmicro's roboclaw_3.py library:
    /// <list type="bullet">
    /// <item>Packets: address (0x80-0x87, <c>address</c>), command, data (values big-endian), CRC16 (polynomial 0x1021,
    /// initial 0, over address, command and data). Write commands are answered with 0xFF when the CRC is right, and not
    /// at all otherwise. Read commands are sent without CRC; the reply carries a CRC over the address, the command and
    /// the reply data. A gap of more than 10 ms between bytes drops the packet.</item>
    /// <item>Commands: 0/1 M1 forward/backward (0-127), 4/5 M2, 6/7 M1/M2 7-bit (0 full backward, 64 stop, 127 full
    /// forward), 16/17 read encoder (4-byte count + status: bit 0 underflow, bit 1 backward, bit 2 overflow), 18/19 read
    /// speed (pulses per second + direction byte 0 forward / 1 backward), 20 reset encoders, 21 read firmware version
    /// (text, 10, 0, CRC), 22/23 set encoder, 24 read main battery and 25 logic battery (0.1 V), 28/29 set velocity PID
    /// (D, P, I, QPPS: the QPPS is used), 32/33 duty (signed 16 bit, +-32767), 34 duty both, 35/36 speed (signed
    /// pulses per second), 37 speed both, 38/39 speed with acceleration (acceleration, speed), 40 both with acceleration
    /// (acceleration, speed M1, speed M2), 48 read PWMs (signed, +-32767), 49 read currents (10 mA), 82 read temperature
    /// (0.1 °C), 90 read status (<c>statusBytes</c>: 2 per the manual; newer libraries read 4).</item>
    /// </list>
    /// Motor model (documented placeholder: the motor is not part of the controller): the encoder speed approaches
    /// duty x <see cref="MaxQpps"/> (duty commands) or the commanded speed (speed commands, an ideal velocity loop,
    /// clamped to MaxQpps) as a first-order lag with time constant <see cref="TimeConstant"/> (0.1 s); commands with
    /// acceleration ramp linearly at that acceleration instead. 7-bit and 0-127 commands map to duty linearly.
    /// Assumed: the firmware version text (<see cref="Version"/>, a placeholder in the manual's format), speed replies
    /// carry the signed value (two's complement) plus the direction byte, currents and temperature are properties
    /// (0 A, 25 °C), the default serial rate 38400, the encoder count wraps at 32 bits (setting the status flags).
    /// Not modelled: mixed-mode commands 8-13, position commands, the serial timeout setting, error limits.
    /// GPIO outputs: 0 = M1 turning forward, 1 = M1 backward, 2/3 = M2 (as the board's direction LEDs would).
    /// </summary>
    public class RoboClaw : IPeripheral, INumberedGPIOOutput
    {
        public RoboClaw(IMachine machine, IUART uart, int address = 0x80, uint baud = 38400, double maxQpps = 3000,
            double timeConstant = 0.1, double battery = 12.0, int statusBytes = 2)
        {
            this.machine = machine;
            this.uart = uart;
            Address = address;
            Baud = baud;
            MaxQpps = maxQpps;
            TimeConstant = timeConstant;
            MainBattery = battery;
            this.statusBytes = statusBytes == 4 ? 4 : 2;
            link = new SerialLink(machine, uart, () => Baud);
            Connections = Enumerable.Range(0, 4).ToDictionary(i => i, i => (IGPIO)new GPIO());
            if(uart != null)
            {
                uart.CharReceived += OnByte;
            }
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public int Address { get; set; }

        public uint Baud { get; set; }

        public double MaxQpps { get; set; }

        public double TimeConstant { get; set; }

        public double MainBattery { get; set; }

        public double LogicBattery { get; set; } = 5.0;

        public double M1Current { get; set; }

        public double M2Current { get; set; }

        public double Temperature { get; set; } = 25.0;

        public string Version { get; set; } = "RoboClaw 2x15a v4.1.34";

        public int Packets { get; private set; }

        public int CrcErrors { get; private set; }

        public int Timeouts { get; private set; }

        /// <summary>Encoder count of motor 1 or 2.</summary>
        public long Encoder(int motor)
        {
            Update(PartTime.Now(machine));
            return Valid(motor) ? (long)Math.Floor(m[motor - 1].Count) : 0;
        }

        /// <summary>Speed in encoder counts per second.</summary>
        public double Speed(int motor)
        {
            Update(PartTime.Now(machine));
            return Valid(motor) ? m[motor - 1].Speed : 0;
        }

        /// <summary>Duty -1..1 (speed commands: the speed target / MaxQpps).</summary>
        public double Duty(int motor) => Valid(motor) ? m[motor - 1].Duty : 0;

        public double TargetSpeed(int motor) => Valid(motor) ? m[motor - 1].Target : 0;

        public void Reset()
        {
            m[0] = new Motor { Count = 0.5 };
            m[1] = new Motor { Count = 0.5 };
            rx.Clear();
            lastByte = -1;
            lastUpdate = PartTime.Now(machine);
            link.Cancel();
            UpdatePins();
        }

        private static bool Valid(int motor) => motor == 1 || motor == 2;

        private void OnByte(byte b)
        {
            var now = PartTime.Now(machine);
            if(!link.RateMatches)
            {
                return;
            }
            if(rx.Count > 0 && now - lastByte > 0.010)
            {
                Timeouts++;
                rx.Clear();
            }
            lastByte = now;
            rx.Add(b);
            if(rx[0] != Address)
            {
                // another controller's packet (or noise): wait for the line to go quiet
                if(rx.Count >= 2 && Reads.Contains(rx[1]))
                {
                    rx.Clear();
                }
                return;
            }
            if(rx.Count < 2)
            {
                return;
            }
            var cmd = rx[1];
            if(Reads.Contains(cmd))
            {
                rx.Clear();
                Packets++;
                Update(now);
                Read(cmd);
                return;
            }
            if(!WriteLength.TryGetValue(cmd, out var len))
            {
                this.Log(LogLevel.Warning, "RoboClaw: command {0} not modelled", cmd);
                rx.Clear();
                return;
            }
            if(rx.Count < 2 + len + 2)
            {
                return;
            }
            var packet = rx.ToArray();
            rx.Clear();
            var crc = Crc(packet, 2 + len);
            if((packet[2 + len] << 8 | packet[3 + len]) != crc)
            {
                CrcErrors++;
                return;
            }
            Packets++;
            Update(now);
            Write(cmd, packet.Skip(2).Take(len).ToArray());
            link.Send(Latency, 0xFF);
        }

        private const double Latency = 100e-6;    // assumed: the manual gives no reply latency

        private void Write(byte cmd, byte[] d)
        {
            int S32(int i) => d[i] << 24 | d[i + 1] << 16 | d[i + 2] << 8 | d[i + 3];
            uint U32(int i) => (uint)S32(i);
            short S16(int i) => (short)(d[i] << 8 | d[i + 1]);
            switch(cmd)
            {
            case 0: SetDuty(0, Math.Min(127, (int)d[0]) / 127.0); break;
            case 1: SetDuty(0, -Math.Min(127, (int)d[0]) / 127.0); break;
            case 4: SetDuty(1, Math.Min(127, (int)d[0]) / 127.0); break;
            case 5: SetDuty(1, -Math.Min(127, (int)d[0]) / 127.0); break;
            case 6: SetDuty(0, Math.Max(-1, (Math.Min(127, (int)d[0]) - 64) / 63.0 * (d[0] < 64 ? 63.0 / 64 : 1))); break;
            case 7: SetDuty(1, Math.Max(-1, (Math.Min(127, (int)d[0]) - 64) / 63.0 * (d[0] < 64 ? 63.0 / 64 : 1))); break;
            case 20: m[0].Count = 0.5; m[1].Count = 0.5; break;    // the middle of a count: no edge yet
            case 22: m[0].Count = S32(0) + 0.5; break;
            case 23: m[1].Count = S32(0) + 0.5; break;
            case 28: if(U32(12) > 0) { MaxQpps = U32(12); } break;
            case 29: if(U32(12) > 0) { MaxQpps = U32(12); } break;
            case 32: SetDuty(0, S16(0) / 32767.0); break;
            case 33: SetDuty(1, S16(0) / 32767.0); break;
            case 34: SetDuty(0, S16(0) / 32767.0); SetDuty(1, S16(2) / 32767.0); break;
            case 35: SetSpeed(0, S32(0), 0); break;
            case 36: SetSpeed(1, S32(0), 0); break;
            case 37: SetSpeed(0, S32(0), 0); SetSpeed(1, S32(4), 0); break;
            case 38: SetSpeed(0, S32(4), U32(0)); break;
            case 39: SetSpeed(1, S32(4), U32(0)); break;
            case 40: SetSpeed(0, S32(4), U32(0)); SetSpeed(1, S32(8), U32(0)); break;
            }
            UpdatePins();
        }

        private void Read(byte cmd)
        {
            var r = new List<byte>();
            void P32(long v) { r.Add((byte)(v >> 24)); r.Add((byte)(v >> 16)); r.Add((byte)(v >> 8)); r.Add((byte)v); }
            void P16(int v) { r.Add((byte)(v >> 8)); r.Add((byte)v); }
            switch(cmd)
            {
            case 16:
            case 17:
            {
                var mo = m[cmd - 16];
                P32((long)Math.Floor(mo.Count));
                r.Add((byte)(mo.Flags | (mo.Speed < 0 ? 2 : 0)));
                mo.Flags = 0;
                break;
            }
            case 18:
            case 19:
            {
                var s = (long)Math.Round(m[cmd - 18].Speed);
                P32(s);
                r.Add((byte)(s < 0 ? 1 : 0));
                break;
            }
            case 21:
                r.AddRange(Encoding.ASCII.GetBytes(Version));
                r.Add(10);
                r.Add(0);
                break;
            case 24: P16((int)Math.Round(MainBattery * 10)); break;
            case 25: P16((int)Math.Round(LogicBattery * 10)); break;
            case 48: P16((short)Math.Round(m[0].Duty * 32767)); P16((short)Math.Round(m[1].Duty * 32767)); break;
            case 49: P16((int)Math.Round(M1Current * 100)); P16((int)Math.Round(M2Current * 100)); break;
            case 82: P16((int)Math.Round(Temperature * 10)); break;
            case 90:
                for(var i = 0; i < statusBytes; i++)
                {
                    r.Add(0);
                }
                break;
            }
            var all = new List<byte> { (byte)Address, cmd };
            all.AddRange(r);
            var crc = Crc(all.ToArray(), all.Count);
            r.Add((byte)(crc >> 8));
            r.Add((byte)crc);
            link.Send(Latency, r.ToArray());
        }

        private void SetDuty(int i, double duty)
        {
            duty = Math.Max(-1, Math.Min(1, duty));
            m[i].Duty = duty;
            m[i].Target = duty * MaxQpps;
            m[i].Accel = 0;
        }

        private void SetSpeed(int i, long qpps, uint accel)
        {
            var t = Math.Max(-MaxQpps, Math.Min(MaxQpps, qpps));
            m[i].Target = t;
            m[i].Duty = MaxQpps > 0 ? t / MaxQpps : 0;
            m[i].Accel = accel;
        }

        private void Update(double now)
        {
            var dt = now - lastUpdate;
            if(dt <= 0)
            {
                return;
            }
            lastUpdate = now;
            foreach(var mo in m)
            {
                var s0 = mo.Speed;
                if(mo.Accel > 0)
                {
                    var tReach = Math.Abs(mo.Target - s0) / mo.Accel;
                    var dir = Math.Sign(mo.Target - s0);
                    if(dt >= tReach)
                    {
                        mo.Count += (s0 + mo.Target) / 2 * tReach + mo.Target * (dt - tReach);
                        mo.Speed = mo.Target;
                    }
                    else
                    {
                        mo.Speed = s0 + dir * mo.Accel * dt;
                        mo.Count += (s0 + mo.Speed) / 2 * dt;
                    }
                }
                else
                {
                    var tau = Math.Max(1e-6, TimeConstant);
                    var e = Math.Exp(-dt / tau);
                    mo.Count += mo.Target * dt + (s0 - mo.Target) * tau * (1 - e);
                    mo.Speed = mo.Target + (s0 - mo.Target) * e;
                }
                if(mo.Count > uint.MaxValue)
                {
                    mo.Count -= 4294967296.0;
                    mo.Flags |= 4;
                }
                else if(mo.Count < 0 && mo.Count < int.MinValue)
                {
                    mo.Count += 4294967296.0;
                    mo.Flags |= 1;
                }
            }
        }

        private void UpdatePins()
        {
            Connections[0].Set(m[0].Target > 0);
            Connections[1].Set(m[0].Target < 0);
            Connections[2].Set(m[1].Target > 0);
            Connections[3].Set(m[1].Target < 0);
        }

        private static ushort Crc(byte[] data, int count)
        {
            var crc = 0;
            for(var i = 0; i < count; i++)
            {
                crc ^= data[i] << 8;
                for(var b = 0; b < 8; b++)
                {
                    crc = (crc & 0x8000) != 0 ? (crc << 1) ^ 0x1021 : crc << 1;
                }
            }
            return (ushort)crc;
        }

        private static readonly HashSet<byte> Reads = new HashSet<byte> { 16, 17, 18, 19, 21, 24, 25, 48, 49, 82, 90 };

        private static readonly Dictionary<byte, int> WriteLength = new Dictionary<byte, int>
        {
            { 0, 1 }, { 1, 1 }, { 4, 1 }, { 5, 1 }, { 6, 1 }, { 7, 1 }, { 20, 0 }, { 22, 4 }, { 23, 4 }, { 28, 16 },
            { 29, 16 }, { 32, 2 }, { 33, 2 }, { 34, 4 }, { 35, 4 }, { 36, 4 }, { 37, 8 }, { 38, 8 }, { 39, 8 }, { 40, 12 },
        };

        private class Motor
        {
            public double Duty, Target, Speed, Count, Accel;
            public int Flags;
        }

        private readonly IMachine machine;
        private readonly IUART uart;
        private readonly SerialLink link;
        private readonly int statusBytes;
        private readonly Motor[] m = new Motor[2];
        private readonly List<byte> rx = new List<byte>();
        private double lastByte, lastUpdate;
    }
}
