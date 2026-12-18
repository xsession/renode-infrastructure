//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Hiwonder (LewanSoul) LX-16A serial bus servo on a <see cref="HalfDuplexServoBus"/> (115200 8N1). From the
    /// Hiwonder "Bus Servo Communication Protocol" document: frames 55 55 ID LEN CMD PARAM.. CHK with LEN = parameters
    /// + 3 and CHK = ~(ID + LEN + CMD + parameters) &amp; 0xFF, 16-bit values low byte first; ID 0-253 (factory 1),
    /// 254 = broadcast (no reply, except ID_READ). Replies use the same frame with the command number of the read.
    /// Commands (number, length): MOVE_TIME_WRITE 1 (7: angle 0-1000 = 0-240°, time 0-30000 ms; the servo turns at a
    /// uniform speed to arrive at that time), MOVE_TIME_READ 2, MOVE_TIME_WAIT_WRITE 7 (stored, started by MOVE_START
    /// 11), MOVE_TIME_WAIT_READ 8, MOVE_STOP 12, ID_WRITE 13 / ID_READ 14, ANGLE_OFFSET_ADJUST 17 (-125..125, ±30°,
    /// active at once, lost at power-off), ANGLE_OFFSET_WRITE 18 (keep it), ANGLE_OFFSET_READ 19, ANGLE_LIMIT_WRITE 20
    /// / READ 21 (0-1000, default 0/1000), VIN_LIMIT_WRITE 22 / READ 23 (4500-12000 mV), TEMP_MAX_LIMIT_WRITE 24 /
    /// READ 25 (50-100 °C, default 85), TEMP_READ 26 (1 byte °C), VIN_READ 27 (mV), POS_READ 28 (signed 16 bit),
    /// SERVO_OR_MOTOR_MODE_WRITE 29 (mode 0 servo / 1 motor, 0, speed -1000..1000) / READ 30, LOAD_OR_UNLOAD_WRITE 31
    /// (0 = unload: no torque, the default; 1 = load) / READ 32, LED_CTRL_WRITE 33 (0 = LED on, default) / READ 34,
    /// LED_ERROR_WRITE 35 (bit 0 over-temperature, bit 1 over-voltage, bit 2 locked rotor) / READ 36.
    /// Assumed (the protocol document does not say): a move command also loads the motor (as the servo does in
    /// practice); time 0 moves at the top speed <see cref="MaxSpeed"/> (Hiwonder's specification 0.16 s/60° at 7.4 V =
    /// 375°/s); motor mode turns at speed x <see cref="MotorDegreesPerUnit"/> °/s (default 1, a placeholder: no source
    /// gives the scale); the angle offset adds to the shaft angle (POS_READ reports the commanded frame); POS_READ and
    /// the other reads answer after <see cref="ReplyDelay"/> (200 µs, assumed); the factory angle offset and LED_ERROR
    /// value (0 and 7); flash writes are not timed.
    /// <see cref="Angle"/> is the shaft angle in degrees (0-240), <see cref="Position"/> the units POS_READ gives.
    /// </summary>
    public class LX16A : IPeripheral, IServoBusDevice
    {
        public LX16A(IMachine machine, HalfDuplexServoBus bus, int id = 1, int position = 500)
        {
            this.machine = machine;
            this.bus = bus;
            Id = id;
            shaft = position;
            Reset();
            bus.Attach(this);
        }

        public const uint Baud = 115200;

        public uint LineBaud => Baud;

        public int Id { get; private set; }

        /// <summary>Top speed for time-0 moves, degrees per second.</summary>
        public double MaxSpeed { get; set; } = 375;

        public double MotorDegreesPerUnit { get; set; } = 1.0;

        public double ReplyDelay { get; set; } = 200e-6;

        public double InputVoltage { get; set; } = 7.4;

        public double Temperature { get; set; } = 30;

        public bool Loaded { get; private set; }

        public bool MotorMode { get; private set; }

        public int MotorSpeed { get; private set; }

        public int Offset { get; private set; }

        public int SavedOffset { get; private set; }

        public int MinAngle { get; private set; }

        public int MaxAngle { get; private set; }

        public int MinVin { get; private set; }

        public int MaxVin { get; private set; }

        public int MaxTemperature { get; private set; }

        public bool LedOn { get; private set; }

        public int LedError { get; private set; }

        public int PacketsReceived { get; private set; }

        public int ChecksumErrors { get; private set; }

        public int Replies { get; private set; }

        /// <summary>The commanded target (0-1000 units) of the running move.</summary>
        public int Target => (int)Math.Round(toPos);

        /// <summary>The position in POS_READ units (0.24°), in the commanded frame.</summary>
        public int Position
        {
            get
            {
                Update(PartTime.Now(machine));
                return (int)Math.Round(shaft - Offset);
            }
        }

        /// <summary>The shaft angle in degrees (0-240 in servo mode).</summary>
        public double Angle
        {
            get
            {
                Update(PartTime.Now(machine));
                return shaft * 0.24;
            }
        }

        public bool Moving
        {
            get
            {
                var now = PartTime.Now(machine);
                Update(now);
                return Loaded && (MotorMode ? MotorSpeed != 0 : now < toTime);
            }
        }

        public void Reset()
        {
            Loaded = false;
            MotorMode = false;
            MotorSpeed = 0;
            Offset = SavedOffset;
            MinAngle = 0;
            MaxAngle = 1000;
            MinVin = 4500;
            MaxVin = 12000;
            MaxTemperature = 85;
            LedOn = true;
            LedError = 7;
            waitPos = -1;
            waitTime = 0;
            lastPos = lastTimeMs = 0;
            fromPos = toPos = shaft;
            fromTime = toTime = lastUpdate = 0;
            rx.Clear();
        }

        /// <summary>Turn the shaft by hand (unloaded only), in 0.24° units.</summary>
        public void SetShaftPosition(int units)
        {
            Update(PartTime.Now(machine));
            if(!Loaded)
            {
                shaft = units;
                fromPos = toPos = units;
            }
        }

        public void OnBusByte(byte value, double now)
        {
            rx.Add(value);
            while(rx.Count >= 2)
            {
                if(rx[0] != 0x55 || rx[1] != 0x55)
                {
                    rx.RemoveAt(0);
                    continue;
                }
                if(rx.Count < 4)
                {
                    return;
                }
                var len = rx[3];
                if(len < 3 || len > 7)
                {
                    rx.RemoveAt(0);
                    continue;
                }
                if(rx.Count < 3 + len)
                {
                    return;
                }
                var f = rx.Take(3 + len).ToArray();
                rx.RemoveRange(0, 3 + len);
                var sum = 0;
                for(var i = 2; i < f.Length - 1; i++)
                {
                    sum += f[i];
                }
                if((byte)~sum != f[f.Length - 1])
                {
                    ChecksumErrors++;
                    continue;
                }
                Handle(f, now);
            }
        }

        private void Handle(byte[] f, double now)
        {
            var id = f[2];
            var cmd = f[4];
            var p = f.Skip(5).Take(f[3] - 3).ToArray();
            var broadcast = id == 0xFE;
            if(id != Id && !broadcast)
            {
                return;
            }
            PacketsReceived++;
            Update(now);
            int U16(int i) => p.Length > i + 1 ? p[i] | p[i + 1] << 8 : 0;
            switch(cmd)
            {
            case 1:
                if(p.Length >= 4)
                {
                    StartMove(U16(0), U16(2), now);
                }
                break;
            case 7:
                if(p.Length >= 4)
                {
                    waitPos = U16(0);
                    waitTime = U16(2);
                }
                break;
            case 11:
                if(waitPos >= 0)
                {
                    StartMove(waitPos, waitTime, now);
                    waitPos = -1;
                }
                break;
            case 12:
                fromPos = toPos = shaft;
                fromTime = toTime = now;
                break;
            case 13:
                if(p.Length >= 1 && p[0] <= 253)
                {
                    Id = p[0];
                }
                break;
            case 17:
                if(p.Length >= 1)
                {
                    var o = (sbyte)p[0];
                    if(o >= -125 && o <= 125)
                    {
                        shaft += o - Offset;
                        fromPos += o - Offset;
                        toPos += o - Offset;
                        Offset = o;
                    }
                }
                break;
            case 18:
                SavedOffset = Offset;
                break;
            case 20:
                if(p.Length >= 4 && U16(0) < U16(2) && U16(2) <= 1000)
                {
                    MinAngle = U16(0);
                    MaxAngle = U16(2);
                }
                break;
            case 22:
                if(p.Length >= 4 && U16(0) < U16(2) && U16(0) >= 4500 && U16(2) <= 12000)
                {
                    MinVin = U16(0);
                    MaxVin = U16(2);
                }
                break;
            case 24:
                if(p.Length >= 1 && p[0] >= 50 && p[0] <= 100)
                {
                    MaxTemperature = p[0];
                }
                break;
            case 29:
                if(p.Length >= 4)
                {
                    MotorMode = p[0] == 1;
                    MotorSpeed = Math.Max(-1000, Math.Min(1000, (int)(short)U16(2)));
                    if(MotorMode)
                    {
                        Loaded = true;
                    }
                    else
                    {
                        fromPos = toPos = shaft;
                        fromTime = toTime = now;
                    }
                }
                break;
            case 31:
                if(p.Length >= 1)
                {
                    Loaded = p[0] == 1;
                    fromPos = toPos = shaft;
                    fromTime = toTime = now;
                }
                break;
            case 33:
                if(p.Length >= 1)
                {
                    LedOn = p[0] == 0;
                }
                break;
            case 35:
                if(p.Length >= 1)
                {
                    LedError = p[0] & 7;
                }
                break;
            case 2: Reply(cmd, broadcast, Le(lastPos), Le(lastTimeMs)); break;
            case 8: Reply(cmd, broadcast, Le(Math.Max(0, waitPos)), Le(waitTime)); break;
            case 14: Reply(cmd, false, (byte)Id); break;
            case 19: Reply(cmd, broadcast, (byte)(sbyte)Offset); break;
            case 21: Reply(cmd, broadcast, Le(MinAngle), Le(MaxAngle)); break;
            case 23: Reply(cmd, broadcast, Le(MinVin), Le(MaxVin)); break;
            case 25: Reply(cmd, broadcast, (byte)MaxTemperature); break;
            case 26: Reply(cmd, broadcast, (byte)Math.Round(Temperature)); break;
            case 27: Reply(cmd, broadcast, Le((int)Math.Round(InputVoltage * 1000))); break;
            case 28: Reply(cmd, broadcast, Le((int)Math.Round(shaft - Offset))); break;
            case 30: Reply(cmd, broadcast, new[] { (byte)(MotorMode ? 1 : 0), (byte)0 }.Concat(Le(MotorSpeed)).ToArray()); break;
            case 32: Reply(cmd, broadcast, (byte)(Loaded ? 1 : 0)); break;
            case 34: Reply(cmd, broadcast, (byte)(LedOn ? 0 : 1)); break;
            case 36: Reply(cmd, broadcast, (byte)LedError); break;
            default:
                this.Log(LogLevel.Warning, "LX-16A: unknown command {0}", cmd);
                break;
            }
        }

        private static byte[] Le(int v) => new[] { (byte)v, (byte)(v >> 8) };

        private void Reply(byte cmd, bool broadcast, params byte[] data) => Reply(cmd, broadcast, data, null);

        private void Reply(byte cmd, bool broadcast, byte[] a, byte[] b)
        {
            if(broadcast)
            {
                return;
            }
            var p = b == null ? a : a.Concat(b).ToArray();
            var f = new byte[6 + p.Length];
            f[0] = f[1] = 0x55;
            f[2] = (byte)Id;
            f[3] = (byte)(p.Length + 3);
            f[4] = cmd;
            Array.Copy(p, 0, f, 5, p.Length);
            var sum = 0;
            for(var i = 2; i < f.Length - 1; i++)
            {
                sum += f[i];
            }
            f[f.Length - 1] = (byte)~sum;
            Replies++;
            bus.QueueReply(this, f, ReplyDelay, 0);
        }

        private void StartMove(int pos, int timeMs, double now)
        {
            if(pos > 1000 || timeMs > 30000)
            {
                return;
            }
            lastPos = pos;
            lastTimeMs = timeMs;
            MotorMode = false;
            Loaded = true;
            var target = Math.Max(MinAngle, Math.Min(MaxAngle, pos)) + Offset;
            fromPos = shaft;
            toPos = target;
            fromTime = now;
            var fastest = Math.Abs(target - shaft) * 0.24 / MaxSpeed;
            toTime = now + Math.Max(timeMs / 1000.0, fastest);
        }

        private void Update(double now)
        {
            if(now <= lastUpdate)
            {
                return;
            }
            if(Loaded && MotorMode)
            {
                shaft += MotorSpeed * MotorDegreesPerUnit / 0.24 * (now - lastUpdate);
            }
            else if(Loaded)
            {
                shaft = now >= toTime || toTime <= fromTime ? toPos : fromPos + (toPos - fromPos) * (now - fromTime) / (toTime - fromTime);
            }
            lastUpdate = now;
        }

        private readonly IMachine machine;
        private readonly HalfDuplexServoBus bus;
        private readonly List<byte> rx = new List<byte>();
        private double shaft, fromPos, toPos, fromTime, toTime, lastUpdate;
        private int waitPos, waitTime, lastPos, lastTimeMs;
    }
}
