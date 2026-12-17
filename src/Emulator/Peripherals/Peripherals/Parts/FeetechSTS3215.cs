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
    /// Feetech STS3215 smart servo (model number 777, 12-bit magnetic encoder, 4096 steps a turn) on a
    /// <see cref="HalfDuplexServoBus"/>, Feetech SCS/STS protocol ("protocol 0", 16-bit values low byte first):
    /// instruction packets FF FF ID LEN INST PARAM.. CHK with LEN = parameters + 2 and CHK = ~(ID + LEN + INST +
    /// parameters) &amp; 0xFF; status packets FF FF ID LEN ERR DATA.. CHK. Instructions (Feetech INST.h): PING 0x01,
    /// READ 0x02 (address, length), WRITE 0x03, REG_WRITE 0x04, ACTION 0x05, SYNC_READ 0x82 (broadcast: address,
    /// length, IDs; replies in list order), SYNC_WRITE 0x83 (broadcast: address, length, then ID + data each).
    /// Broadcast ID 0xFE: only PING and SYNC_READ are answered. Response Status Level 8: 0 = only PING and READ
    /// answer, 1 = every instruction (default). Replies wait Return Delay Time 7 × 2 µs (default 250 = 500 µs,
    /// as LeRobot's driver documents). Status error byte: 0 (no fault is simulated) unless
    /// <see cref="InputVoltage"/> / <see cref="Temperature"/> leave the limits (bit 0 voltage, bit 2 temperature,
    /// as in Feetech's SDK error bits).
    /// Memory table (Waveshare / Feetech ST memory map): 0-1 firmware version, 3-4 model 777, 5 ID (1), 6 baud
    /// index (0: 1 Mbps, 1 500 k, 2 250 k, 3 128 k, 4 115200, 5 76800, 6 57600, 7 38400 - Feetech INST.h), 7 return
    /// delay, 8 response level, 9/11 angle limits (0/4095), 13 max temperature (70), 14/15 voltage limits,
    /// 16 max torque (1000), 31 position offset (sign bit 11), 33 mode (0 position, 1 constant speed), 40 torque
    /// switch (0 off, 1 on, 128 = make the present position 2048 by setting the offset), 41 acceleration (100
    /// step/s² units, 0 = no limit), 42 goal position (sign bit 15), 44 goal time, 46 goal speed (step/s, sign bit
    /// 15, 0 = the motor's top speed), 48 torque limit, 55 lock, 56 present position, 58 present speed (sign bit
    /// 15), 60 present load (0.1 %, sign bit 10), 62 voltage (0.1 V), 63 temperature, 64 async-write flag,
    /// 65 status, 66 moving, 69 present current (6.5 mA).
    /// Motion (a documented simple model): with torque on, the shaft follows the goal at the goal speed (or
    /// <see cref="MaxSpeedRpm"/>, 45 rpm for the 12 V ST3215 per Waveshare) with the acceleration ramp, exactly,
    /// no load (load and current read 0 unless <see cref="Load"/> / <see cref="Current"/> are set). Mode 1 turns
    /// at the signed goal speed. Modes 2 (PWM) and 3 (stepper) keep the shaft still (not modelled).
    /// Not given by any source used: the firmware version bytes (<see cref="FirmwareMajor"/>/<see cref="FirmwareMinor"/>
    /// are placeholders), the factory voltage limits and PID defaults (placeholders), EEPROM persistence (the
    /// lock flag is stored only).
    /// </summary>
    public class FeetechSTS3215 : IPeripheral, IServoBusDevice
    {
        public FeetechSTS3215(IMachine machine, HalfDuplexServoBus bus, int id = 1, int baudIndex = 0, int position = 2048)
        {
            this.machine = machine;
            this.bus = bus;
            Defaults();
            table[5] = (byte)id;
            table[6] = (byte)baudIndex;
            raw = position;
            ResetRam();
            bus.Attach(this);
        }

        public const int ModelNumber = 777;
        public int FirmwareMajor { get; set; } = 3;
        public int FirmwareMinor { get; set; } = 10;
        public double MaxSpeedRpm { get; set; } = 45;
        public double InputVoltage { get; set; } = 12.0;
        public double Temperature { get; set; } = 30;
        public int Load { get; set; }
        public int Current { get; set; }

        public int Id => table[5];
        public uint LineBaud => BaudFor(table[6]);
        public bool TorqueEnabled => table[40] == 1;
        public int Mode => table[33];
        public int GoalPosition => SignMag(Get2(42), 15);
        public int PresentPosition
        {
            get
            {
                Update(PartTime.Now(machine));
                return Present();
            }
        }
        public int PacketsReceived { get; private set; }
        public int ChecksumErrors { get; private set; }

        public void Reset()
        {
            ResetRam();
        }

        /// <summary>Turn the shaft by hand (torque off).</summary>
        public void SetShaftPosition(int steps)
        {
            if(!TorqueEnabled)
            {
                raw = steps;
                velocity = 0;
            }
        }

        public void OnBusByte(byte value, double now)
        {
            rx.Add(value);
            while(rx.Count >= 4)
            {
                var start = -1;
                for(var i = 0; i + 2 < rx.Count; i++)
                {
                    if(rx[i] == 0xFF && rx[i + 1] == 0xFF && rx[i + 2] != 0xFF)
                    {
                        start = i;
                        break;
                    }
                }
                if(start < 0)
                {
                    if(rx.Count > 2)
                    {
                        rx.RemoveRange(0, rx.Count - 2);
                    }
                    return;
                }
                rx.RemoveRange(0, start);
                if(rx.Count < 4)
                {
                    return;
                }
                var len = rx[3];
                if(len < 2)
                {
                    rx.RemoveRange(0, 2);
                    continue;
                }
                if(rx.Count < 4 + len)
                {
                    return;
                }
                var packet = rx.Take(4 + len).ToArray();
                rx.RemoveRange(0, 4 + len);
                Handle(packet, now);
            }
        }

        private void Handle(byte[] f, double now)
        {
            var id = f[2];
            var len = f[3];
            if(id != Id && id != Broadcast)
            {
                return;
            }
            var sum = 0;
            for(var i = 2; i < f.Length - 1; i++)
            {
                sum += f[i];
            }
            if((byte)~sum != f[f.Length - 1])
            {
                ChecksumErrors++;
                return;     // no reply: the master times out
            }
            PacketsReceived++;
            var inst = f[4];
            var p = f.Skip(5).Take(len - 2).ToArray();
            Update(now);
            var broadcast = id == Broadcast;
            switch(inst)
            {
            case 0x01:  // PING
                Reply(null, broadcast ? Id : 0, true);
                break;
            case 0x02:  // READ
                if(!broadcast && p.Length >= 2)
                {
                    Reply(ReadBlock(p[0], p[1]), 0, true);
                }
                break;
            case 0x03:  // WRITE
                if(p.Length >= 2)
                {
                    Write(p[0], p.Skip(1).ToArray(), now);
                }
                if(!broadcast)
                {
                    Reply(null, 0, false);
                }
                break;
            case 0x04:  // REG_WRITE
                if(p.Length >= 2)
                {
                    registered = p;
                }
                if(!broadcast)
                {
                    Reply(null, 0, false);
                }
                break;
            case 0x05:  // ACTION
                if(registered != null)
                {
                    Write(registered[0], registered.Skip(1).ToArray(), now);
                    registered = null;
                }
                if(!broadcast)
                {
                    Reply(null, 0, false);
                }
                break;
            case 0x82:  // SYNC_READ
                if(broadcast && p.Length >= 3)
                {
                    var index = Array.IndexOf(p, (byte)Id, 2) - 2;
                    if(index >= 0)
                    {
                        Reply(ReadBlock(p[0], p[1]), index, true);
                    }
                }
                break;
            case 0x83:  // SYNC_WRITE
                if(broadcast && p.Length >= 2)
                {
                    var n = p[1];
                    for(var i = 2; i + 1 + n <= p.Length; i += 1 + n)
                    {
                        if(p[i] == Id)
                        {
                            Write(p[0], p.Skip(i + 1).Take(n).ToArray(), now);
                        }
                    }
                }
                break;
            default:
                this.Log(LogLevel.Debug, "Unknown instruction 0x{0:X2}", inst);
                break;
            }
        }

        private void Reply(byte[] data, int order, bool readOrPing)
        {
            if(!readOrPing && table[8] == 0)
            {
                return;
            }
            var err = 0;
            var volts = InputVoltage * 10;
            if(volts > table[14] || volts < table[15])
            {
                err |= 0x01;
            }
            if(Temperature > table[13])
            {
                err |= 0x04;
            }
            var body = new List<byte> { (byte)Id, (byte)((data?.Length ?? 0) + 2), (byte)err };
            if(data != null)
            {
                body.AddRange(data);
            }
            var sum = body.Aggregate(0, (a, b) => a + b);
            var f = new List<byte> { 0xFF, 0xFF };
            f.AddRange(body);
            f.Add((byte)~sum);
            bus.QueueReply(this, f.ToArray(), table[7] * 2e-6, order);
        }

        private byte[] ReadBlock(int addr, int count)
        {
            Refresh();
            var d = new byte[count];
            for(var i = 0; i < count; i++)
            {
                d[i] = addr + i < TableSize ? table[addr + i] : (byte)0;
            }
            return d;
        }

        private void Refresh()
        {
            table[0] = (byte)FirmwareMajor;
            table[1] = (byte)FirmwareMinor;
            Set2(56, ToSignMag(Present(), 15));
            Set2(58, ToSignMag((int)Math.Round(velocity), 15));
            Set2(60, ToSignMag(Load, 10));
            table[62] = (byte)Math.Round(InputVoltage * 10);
            table[63] = (byte)Math.Round(Temperature);
            table[64] = (byte)(registered != null ? 1 : 0);
            var st = 0;
            var volts = InputVoltage * 10;
            if(volts > table[14] || volts < table[15])
            {
                st |= 0x01;
            }
            if(Temperature > table[13])
            {
                st |= 0x04;
            }
            table[65] = (byte)st;
            table[66] = (byte)(Math.Abs(velocity) > 0 ? 1 : 0);
            Set2(67, Get2(42));
            Set2(69, ToSignMag(Current, 15));
        }

        private void Write(int addr, byte[] data, double now)
        {
            for(var i = 0; i < data.Length; i++)
            {
                var a = addr + i;
                if(a >= TableSize || !IsWritable(a))
                {
                    continue;
                }
                table[a] = data[i];
            }
            var end = addr + data.Length;
            bool Touches(int a) => addr <= a && a < end;
            if(Touches(40))
            {
                if(table[40] == 128)
                {
                    // calibrate: the present position becomes 2048
                    var ofs = (int)Math.Round(raw) - 2048;
                    Set2(31, ToSignMag(ofs, 11));
                    table[40] = 0;
                    this.Log(LogLevel.Info, "ID {0}: middle calibrated, offset {1}", Id, ofs);
                }
                else if(table[40] == 1)
                {
                    velocity = 0;
                }
                this.Log(LogLevel.Info, "ID {0}: torque {1}", Id, table[40] == 1 ? "on" : table[40] == 2 ? "damping" : "off");
            }
            if(Touches(42) || Touches(43) || Touches(46) || Touches(41))
            {
                if(table[40] == 0 && Touches(42))
                {
                    // writing a goal enables the torque on STS servos (assumed from Feetech's examples, which never
                    // call EnableTorque before WritePosEx)
                    table[40] = 1;
                }
            }
            if(Touches(5))
            {
                this.Log(LogLevel.Info, "ID changed to {0}", table[5]);
            }
        }

        // EPROM configuration (5-39) and SRAM control (40-55) are writable; versions, model and feedback are not
        private static bool IsWritable(int a)
        {
            return a >= 5 && a <= 55;
        }

        private int Present()
        {
            var ofs = SignMag(Get2(31), 11);
            var p = (int)Math.Round(raw) - ofs;
            return ((p % 4096) + 4096) % 4096;
        }

        private void Update(double now)
        {
            var dt = now - lastUpdate;
            if(dt <= 0)
            {
                return;
            }
            lastUpdate = now;
            if(!TorqueEnabled)
            {
                velocity = 0;
                return;
            }
            const double step = 1e-4;
            while(dt > 0)
            {
                var h = Math.Min(step, dt);
                dt -= h;
                Step(h);
            }
        }

        private void Step(double h)
        {
            var top = MaxSpeedRpm / 60 * 4096;
            var speed = SignMag(Get2(46), 15);
            var acc = table[41] == 0 ? double.PositiveInfinity : table[41] * 100.0;
            if(table[33] == 0)
            {
                var vmax = speed == 0 ? top : Math.Min(Math.Abs(speed), top);
                var ofs = SignMag(Get2(31), 11);
                var goal = GoalPosition;
                var min = Get2(9);
                var max = Get2(11);
                if(min != 0 || max != 0)
                {
                    goal = Math.Max(min, Math.Min(max, goal));
                }
                var d = goal + ofs - raw;
                if(Math.Abs(d) < 1e-9 && velocity == 0)
                {
                    return;
                }
                var target = Math.Sign(d) * (double.IsInfinity(acc) ? vmax : Math.Min(vmax, Math.Sqrt(2 * acc * Math.Abs(d))));
                velocity = Approach(velocity, target, acc, h);
                var move = velocity * h;
                if(Math.Abs(move) >= Math.Abs(d))
                {
                    raw = goal + ofs;
                    velocity = 0;
                    return;
                }
                raw += move;
            }
            else if(table[33] == 1)
            {
                var target = Math.Max(-top, Math.Min(top, speed));
                velocity = Approach(velocity, target, acc, h);
                raw += velocity * h;
            }
            else
            {
                velocity = 0;
            }
        }

        private static double Approach(double v, double target, double accel, double h)
        {
            if(double.IsInfinity(accel))
            {
                return target;
            }
            var dv = target - v;
            var max = accel * h;
            return Math.Abs(dv) <= max ? target : v + Math.Sign(dv) * max;
        }

        private void Defaults()
        {
            table = new byte[TableSize];
            table[3] = ModelNumber & 0xFF;
            table[4] = ModelNumber >> 8;
            table[5] = 1;
            table[6] = 0;
            table[7] = 250;
            table[8] = 1;
            Set2(9, 0);
            Set2(11, 4095);
            table[13] = 70;
            table[14] = 140;    // placeholder: 14.0 V (no source gives the factory value)
            table[15] = 40;
            Set2(16, 1000);
            table[21] = 32;     // PID placeholders
            table[22] = 32;
            table[26] = 1;
            table[27] = 1;
            Set2(28, 511);
            table[30] = 1;
            table[34] = 20;
            table[35] = 200;
            table[36] = 80;
            table[38] = 200;
        }

        private void ResetRam()
        {
            table[40] = 0;
            table[41] = 0;
            Set2(42, ToSignMag(Present(), 15));
            Set2(44, 0);
            Set2(46, 0);
            Set2(48, 1000);
            table[55] = 1;
            registered = null;
            velocity = 0;
            lastUpdate = PartTime.Now(machine);
            rx.Clear();
        }

        public static uint BaudFor(int index)
        {
            switch(index)
            {
            case 0: return 1000000;
            case 1: return 500000;
            case 2: return 250000;
            case 3: return 128000;
            case 4: return 115200;
            case 5: return 76800;
            case 6: return 57600;
            case 7: return 38400;
            default: return 1000000;
            }
        }

        private static int SignMag(int v, int bit)
        {
            return (v & (1 << bit)) != 0 ? -(v & ((1 << bit) - 1)) : v;
        }

        private static int ToSignMag(int v, int bit)
        {
            return v < 0 ? (-v & ((1 << bit) - 1)) | (1 << bit) : v & ((1 << bit) - 1);
        }

        private int Get2(int a) => table[a] | table[a + 1] << 8;

        private void Set2(int a, int v)
        {
            table[a] = (byte)v;
            table[a + 1] = (byte)(v >> 8);
        }

        private const int TableSize = 87;
        private const byte Broadcast = 0xFE;

        private byte[] table;
        private byte[] registered;
        private double raw, velocity, lastUpdate;
        private readonly List<byte> rx = new List<byte>();
        private readonly IMachine machine;
        private readonly HalfDuplexServoBus bus;
    }
}
