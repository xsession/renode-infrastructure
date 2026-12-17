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
    /// ROBOTIS DYNAMIXEL XL430-W250 smart servo (model number 1060) on a <see cref="HalfDuplexServoBus"/>,
    /// DYNAMIXEL Protocol 2.0: packets FF FF FD 00 ID LEN_L LEN_H INST PARAM.. CRC_L CRC_H (CRC-16, polynomial
    /// 0x8005, initial 0, the header included), byte stuffing (FF FF FD -> FF FF FD FD), status packets with
    /// instruction 0x55 and an error byte (bit 7 alert, 1 result fail, 2 instruction, 3 CRC, 4 data range,
    /// 5 data length, 6 data limit, 7 access). Instructions: PING, READ, WRITE, REG_WRITE, ACTION, FACTORY_RESET
    /// (0xFF / 0x01 keep ID / 0x02 keep ID and baud; not executed for broadcast 0xFF), REBOOT, CLEAR (multi-turn),
    /// SYNC_READ, SYNC_WRITE, BULK_READ, BULK_WRITE (broadcast only). FAST_SYNC_READ / FAST_BULK_READ and
    /// CONTROL_TABLE_BACKUP (firmware 45+) are answered with an instruction error, as on firmware 44, the version
    /// this model reports (<see cref="FirmwareVersion"/>; no source gives the shipping version).
    /// Status packets follow Status Return Level (68: 0 PING only, 1 PING+READ, 2 all), never for broadcast
    /// except PING / SYNC_READ / BULK_READ, after Return Delay Time (9, 2 µs units). Broadcast PING replies go
    /// out in ID order (the e-manual's example order; the rule itself is not documented).
    /// Control table (e-manual XL430-W250): EEPROM 0-63 (writable only with Torque Enable 0, else access error),
    /// RAM 64-147, indirect address/data 1-56. Baud Rate 8: 0 9600, 1 57600 (default), 2 115200, 3 1M, 4 2M,
    /// 5 3M, 6 4M, 7 4.5M. Operating Mode 11: 1 velocity, 3 position (default, 0-4095 within the position
    /// limits), 4 extended position (±1,048,575), 16 PWM.
    /// Motion (a documented simple model, not the motor's dynamics): with torque on, the shaft follows Goal
    /// Position with a trapezoidal velocity profile - Profile Velocity 112 (0.229 rev/min, capped by Velocity
    /// Limit 44; 0 = Velocity Limit) and Profile Acceleration 108 (214.577 rev/min², 0 = instantaneous), or with
    /// Drive Mode bit 2 the time-based profile (112 = total time, 108 = acceleration time, ms). Velocity mode
    /// follows Goal Velocity at Profile Acceleration; PWM mode turns at Goal PWM / 885 × Velocity Limit (assumed).
    /// The servo gets there exactly: no load, no overshoot, Present Load and PWM read 0 unless <see cref="Load"/>
    /// is set. Moving 122 / Moving Status 123 (bit 0 in position, bit 1 profile ongoing, bits 5-4 profile type).
    /// Goal Position starts at, and on Torque On is set to, the present position (assumed, keeps the shaft still).
    /// Hardware Error Status 70: <see cref="InputVoltage"/> outside the voltage limits sets bit 0 (input voltage),
    /// <see cref="Temperature"/> above Temperature Limit 31 sets bit 2 (overheating); errors whose bit is set in
    /// Shutdown 63 (default 0x34) turn the torque off; every status packet then has the alert bit, until REBOOT.
    /// Not modelled: Bus Watchdog, PID gains (stored only), Startup Configuration, Drive Mode reverse direction
    /// (stored; <see cref="ShaftDegrees"/> shows it), persistent EEPROM across Renode runs.
    /// </summary>
    public class DynamixelXL430 : IPeripheral, IServoBusDevice
    {
        public DynamixelXL430(IMachine machine, HalfDuplexServoBus bus, int id = 1, int baudIndex = 1, int position = 2048)
        {
            this.machine = machine;
            this.bus = bus;
            startPosition = position;
            DefineTable();
            FactoryDefaults(0xFF);
            table[7] = (byte)id;
            table[8] = (byte)baudIndex;
            ResetRam();
            bus.Attach(this);
        }

        public const int ModelNumber = 1060;
        public int FirmwareVersion { get; set; } = 44;

        public double InputVoltage { get; set; } = 12.0;
        public double Temperature { get; set; } = 30.0;
        /// <summary>Present Load (126), 0.1 % units (the model has no mechanical load).</summary>
        public int Load { get; set; }

        public int Id => table[7];
        public uint LineBaud => BaudFor(table[8]);
        public bool TorqueEnabled => table[64] != 0;
        public bool Led => table[65] != 0;
        public int OperatingMode => table[11];
        public int GoalPosition => Get4(116);
        public int PresentPosition
        {
            get
            {
                Update(PartTime.Now(machine));
                return (int)Math.Round(position) + Get4(20);
            }
        }
        public int HardwareErrorStatus => table[70];
        public int PacketsReceived { get; private set; }
        public int StatusPacketsSent { get; private set; }
        public int CrcErrors { get; private set; }

        /// <summary>Shaft angle in degrees (0.088°/pulse, Drive Mode bit 0 reverses it).</summary>
        public double ShaftDegrees
        {
            get
            {
                Update(PartTime.Now(machine));
                var deg = position * 360.0 / 4096;
                return (table[10] & 1) != 0 ? -deg : deg;
            }
        }

        /// <summary>Turn the shaft by hand (only with torque off).</summary>
        public void SetShaftPosition(int pulses)
        {
            if(!TorqueEnabled)
            {
                Update(PartTime.Now(machine));
                position = pulses;
                velocity = 0;
            }
        }

        /// <summary>Power cycle: RAM back to defaults, EEPROM kept.</summary>
        public void Reset()
        {
            ResetRam();
        }

        public void Reboot()
        {
            ResetRam();
        }

        public void OnBusByte(byte value, double now)
        {
            // more than 1.5 ms between the bytes of a packet: the device drops it (Protocol 2.0)
            if(rx.Count > 0 && now - lastByte > 1.5e-3)
            {
                rx.Clear();
            }
            lastByte = now;
            rx.Add(value);
            Parse(now);
        }

        private void Parse(double now)
        {
            while(rx.Count >= 4)
            {
                var start = FindHeader();
                if(start < 0)
                {
                    rx.RemoveRange(0, rx.Count - 3);
                    return;
                }
                if(start > 0)
                {
                    rx.RemoveRange(0, start);
                }
                if(rx.Count < 7)
                {
                    return;
                }
                var len = rx[5] | rx[6] << 8;
                if(len < 3 || len > 1024)
                {
                    rx.RemoveRange(0, 3);
                    continue;
                }
                if(rx.Count < 7 + len)
                {
                    return;
                }
                var packet = rx.Take(7 + len).ToArray();
                rx.RemoveRange(0, 7 + len);
                Handle(packet, now);
            }
        }

        private int FindHeader()
        {
            for(var i = 0; i + 3 < rx.Count; i++)
            {
                if(rx[i] == 0xFF && rx[i + 1] == 0xFF && rx[i + 2] == 0xFD && rx[i + 3] == 0x00)
                {
                    return i;
                }
            }
            return -1;
        }

        private void Handle(byte[] packet, double now)
        {
            var id = packet[4];
            var len = packet.Length - 7;
            var crc = Crc(packet, packet.Length - 2);
            var inst = packet[7];
            if(inst == 0x55)
            {
                return;     // another servo's status packet
            }
            if(id != Id && id != Broadcast)
            {
                return;
            }
            PacketsReceived++;
            if(crc != (packet[packet.Length - 2] | packet[packet.Length - 1] << 8))
            {
                CrcErrors++;
                if(id == Id)
                {
                    Status(ErrCrc, null);
                }
                return;
            }
            var p = Unstuff(packet.Skip(8).Take(len - 3).ToList());
            Update(now);
            CheckErrors();
            var broadcast = id == Broadcast;
            switch(inst)
            {
            case 0x01:  // PING: always answered, broadcast replies in ID order
                Status(0, new byte[] { ModelNumber & 0xFF, ModelNumber >> 8, (byte)FirmwareVersion }, broadcast ? Id : 0, always: true);
                break;
            case 0x02:  // READ
                if(broadcast)
                {
                    break;
                }
                if(p.Length != 4)
                {
                    ReadStatus(ErrLength, null);
                    break;
                }
                ReadStatus(ReadBlock(p[0] | p[1] << 8, p[2] | p[3] << 8, out var data), data);
                break;
            case 0x03:  // WRITE
            {
                var e = p.Length < 3 ? ErrLength : Write(p[0] | p[1] << 8, p.Skip(2).ToArray(), now);
                if(!broadcast)
                {
                    Status(e, null);
                }
                break;
            }
            case 0x04:  // REG_WRITE
            {
                var e = p.Length < 3 ? ErrLength : Check(p[0] | p[1] << 8, p.Skip(2).ToArray());
                if(e == 0)
                {
                    registered = p;
                    table[69] = 1;
                }
                if(!broadcast)
                {
                    Status(e, null);
                }
                break;
            }
            case 0x05:  // ACTION
            {
                var e = ErrInstruction;
                if(registered != null)
                {
                    e = Write(registered[0] | registered[1] << 8, registered.Skip(2).ToArray(), now);
                    registered = null;
                    table[69] = 0;
                }
                if(!broadcast)
                {
                    Status(e, null);
                }
                break;
            }
            case 0x06:  // FACTORY_RESET
            {
                var opt = p.Length > 0 ? p[0] : 0xFF;
                if(broadcast && opt == 0xFF)
                {
                    break;
                }
                if(opt != 0xFF && opt != 0x01 && opt != 0x02)
                {
                    Status(ErrRange, null);
                    break;
                }
                if(!broadcast)
                {
                    Status(0, null);
                }
                FactoryDefaults(opt);
                ResetRam();
                break;
            }
            case 0x08:  // REBOOT
                if(!broadcast)
                {
                    Status(0, null);
                }
                ResetRam();
                break;
            case 0x10:  // CLEAR
            {
                var e = 0;
                if(p.Length != 5 || p[1] != 0x44 || p[2] != 0x58 || p[3] != 0x4C || p[4] != 0x22 || p[0] != 0x01)
                {
                    e = ErrRange;
                }
                else if(Math.Abs(velocity) > 0)
                {
                    e = ErrFail;
                }
                else
                {
                    position = Mod(Math.Round(position), 4096);
                }
                if(!broadcast)
                {
                    Status(e, null);
                }
                break;
            }
            case 0x82:  // SYNC_READ
            {
                if(!broadcast || p.Length < 5)
                {
                    break;
                }
                var addr = p[0] | p[1] << 8;
                var n = p[2] | p[3] << 8;
                var index = Array.IndexOf(p, (byte)Id, 4) - 4;
                if(index >= 0)
                {
                    var e = ReadBlock(addr, n, out var block);
                    if(table[68] >= 1)
                    {
                        Status(e, block, index, always: true);
                    }
                }
                break;
            }
            case 0x83:  // SYNC_WRITE
            {
                if(!broadcast || p.Length < 5)
                {
                    break;
                }
                var addr = p[0] | p[1] << 8;
                var n = p[2] | p[3] << 8;
                for(var i = 4; i + 1 + n <= p.Length; i += 1 + n)
                {
                    if(p[i] == Id)
                    {
                        Write(addr, p.Skip(i + 1).Take(n).ToArray(), now);
                    }
                }
                break;
            }
            case 0x92:  // BULK_READ
            {
                if(!broadcast)
                {
                    break;
                }
                for(int i = 0, k = 0; i + 5 <= p.Length; i += 5, k++)
                {
                    if(p[i] == Id)
                    {
                        var e = ReadBlock(p[i + 1] | p[i + 2] << 8, p[i + 3] | p[i + 4] << 8, out var block);
                        if(table[68] >= 1)
                        {
                            Status(e, block, k, always: true);
                        }
                    }
                }
                break;
            }
            case 0x93:  // BULK_WRITE
            {
                if(!broadcast)
                {
                    break;
                }
                for(var i = 0; i + 5 <= p.Length;)
                {
                    var n = p[i + 3] | p[i + 4] << 8;
                    if(p[i] == Id && i + 5 + n <= p.Length)
                    {
                        Write(p[i + 1] | p[i + 2] << 8, p.Skip(i + 5).Take(n).ToArray(), now);
                    }
                    i += 5 + n;
                }
                break;
            }
            default:
                if(!broadcast)
                {
                    Status(ErrInstruction, null);
                }
                break;
            }
        }

        private static byte[] Unstuff(List<byte> s)
        {
            for(var i = 0; i + 3 < s.Count; i++)
            {
                if(s[i] == 0xFF && s[i + 1] == 0xFF && s[i + 2] == 0xFD && s[i + 3] == 0xFD)
                {
                    s.RemoveAt(i + 3);
                }
            }
            return s.ToArray();
        }

        private void ReadStatus(int error, byte[] data)
        {
            if(table[68] >= 1)
            {
                Status(error, data, 0, always: true);
            }
        }

        private void Status(int error, byte[] data, int order = 0, bool always = false)
        {
            if(!always && table[68] < 2)
            {
                return;
            }
            if(table[70] != 0)
            {
                error |= 0x80;
            }
            var body = new List<byte> { 0x55, (byte)error };
            if(data != null)
            {
                body.AddRange(data);
            }
            // byte stuffing over instruction..parameters
            var stuffed = new List<byte>();
            for(var i = 0; i < body.Count; i++)
            {
                stuffed.Add(body[i]);
                var n = stuffed.Count;
                if(n >= 3 && stuffed[n - 3] == 0xFF && stuffed[n - 2] == 0xFF && stuffed[n - 1] == 0xFD)
                {
                    stuffed.Add(0xFD);
                }
            }
            var len = stuffed.Count + 2;
            var f = new List<byte> { 0xFF, 0xFF, 0xFD, 0x00, (byte)Id, (byte)len, (byte)(len >> 8) };
            f.AddRange(stuffed);
            var crc = Crc(f.ToArray(), f.Count);
            f.Add((byte)crc);
            f.Add((byte)(crc >> 8));
            StatusPacketsSent++;
            bus.QueueReply(this, f.ToArray(), table[9] * 2e-6, order);
        }

        private int ReadBlock(int addr, int count, out byte[] data)
        {
            data = null;
            if(count == 0 || addr + count > TableSize)
            {
                return ErrAccess;
            }
            data = new byte[count];
            for(var i = 0; i < count; i++)
            {
                data[i] = ReadByte(addr + i);
            }
            return 0;
        }

        private byte ReadByte(int addr)
        {
            if(addr == 6)
            {
                return (byte)FirmwareVersion;
            }
            var target = IndirectTarget(addr);
            if(target >= 0)
            {
                return target == addr ? (byte)0 : ReadByte(target);
            }
            RefreshLive(addr);
            return table[addr];
        }

        private int IndirectTarget(int addr)
        {
            int n;
            if(addr >= 224 && addr <= 251)
            {
                n = addr - 224;
                return Get2(168 + 2 * n);
            }
            if(addr >= 634 && addr <= 661)
            {
                n = addr - 634;
                return Get2(578 + 2 * n);
            }
            return -1;
        }

        private void RefreshLive(int addr)
        {
            if(addr < 120 || addr > 147)
            {
                return;
            }
            var t = PartTime.Now(machine);
            Update(t);
            Set2(120, (int)((t - powerOn) * 1000) % 32768);
            var v = (int)Math.Round(velocity * 60 / 4096 / 0.229);
            table[122] = (byte)(Moving ? 1 : 0);
            table[123] = (byte)MovingStatus();
            Set2(124, 0);
            Set2(126, Load);
            Set4(128, v);
            Set4(132, (int)Math.Round(position) + Get4(20));
            Set4(136, v);
            Set4(140, Get4(116));
            Set2(144, (int)Math.Round(InputVoltage * 10));
            table[146] = (byte)Math.Round(Temperature);
            CheckErrors();
        }

        private bool Moving => Math.Abs(velocity * 60 / 4096 / 0.229) > Get4(24) || profileOngoing;

        private int MovingStatus()
        {
            var s = 0;
            if(OperatingModeIsPosition && Math.Abs(GoalPosition - (Math.Round(position) + Get4(20))) <= 0)
            {
                s |= 1;
            }
            if(profileOngoing)
            {
                s |= 2;
            }
            var pv = Get4(112);
            var pa = Get4(108);
            s |= pv == 0 ? 0x00 : pa == 0 ? 0x10 : (triangular ? 0x20 : 0x30);
            return s;
        }

        private bool OperatingModeIsPosition => table[11] == 3 || table[11] == 4;

        /// <summary>Validate a write without doing it: error code or 0.</summary>
        private int Check(int addr, byte[] data)
        {
            if(addr + data.Length > TableSize)
            {
                return ErrAccess;
            }
            for(var i = 0; i < data.Length; i++)
            {
                var a = addr + i;
                if(IndirectTarget(a) >= 0)
                {
                    continue;
                }
                var item = items[a];
                if(item == null || !item.Writable)
                {
                    return ErrAccess;
                }
                if(a < 64 && TorqueEnabled)
                {
                    return ErrAccess;
                }
                if(item.Address == a && a + item.Size > addr + data.Length)
                {
                    return ErrLength;
                }
                if(item.Address < addr && i == 0)
                {
                    return ErrLength;
                }
            }
            // range checks on the new values
            var copy = (byte[])table.Clone();
            Array.Copy(data, 0, copy, addr, data.Length);
            foreach(var item in data.Select((d, i) => items[addr + i]).Where(x => x != null).Distinct())
            {
                var v = item.Value(copy);
                if(item.Address == 116 && table[11] == 3)
                {
                    if(v < Get4(52, copy) || v > Get4(48, copy))
                    {
                        return ErrLimit;
                    }
                    continue;
                }
                if(item.Address == 104 && Math.Abs(v) > Get4(44, copy))
                {
                    return ErrLimit;
                }
                if(item.Address == 100 && Math.Abs(v) > Get2(36, copy))
                {
                    return ErrLimit;
                }
                if(item.Address == 11 && v != 1 && v != 3 && v != 4 && v != 16)
                {
                    return ErrRange;
                }
                if(item.Address == 108 && (table[10] & 4) != 0 && v > Get4(112, copy) / 2)
                {
                    return ErrLimit;
                }
                if(v < item.Min || v > item.Max)
                {
                    return ErrRange;
                }
            }
            return 0;
        }

        private int Write(int addr, byte[] data, double now)
        {
            var e = Check(addr, data);
            if(e != 0)
            {
                return e;
            }
            Update(now);
            var touched = new HashSet<int>();
            for(var i = 0; i < data.Length; i++)
            {
                var a = addr + i;
                var target = IndirectTarget(a);
                if(target >= 0)
                {
                    if(target != a && target < TableSize && items[target] != null && items[target].Writable)
                    {
                        table[target] = data[i];
                        touched.Add(items[target].Address);
                    }
                    continue;
                }
                table[a] = data[i];
                touched.Add(items[a].Address);
            }
            foreach(var t in touched)
            {
                Applied(t, now);
            }
            return 0;
        }

        private void Applied(int addr, double now)
        {
            switch(addr)
            {
            case 64:
                if(table[64] != 0)
                {
                    if(table[70] != 0 && (table[70] & table[63]) != 0)
                    {
                        table[64] = 0;  // shut down: only REBOOT restores the torque
                        return;
                    }
                    Set4(116, (int)Math.Round(position) + Get4(20));
                    velocity = 0;
                    profileOngoing = false;
                    analytic = false;
                }
                else
                {
                    velocity = 0;
                    profileOngoing = false;
                }
                this.Log(LogLevel.Info, "ID {0}: torque {1}", Id, table[64] != 0 ? "on" : "off");
                break;
            case 65:
                this.Log(LogLevel.Info, "ID {0}: LED {1}", Id, table[65] != 0 ? "on" : "off");
                break;
            case 116:
                StartProfile();
                break;
            case 7:
                this.Log(LogLevel.Info, "ID changed to {0}", table[7]);
                break;
            case 8:
                this.Log(LogLevel.Info, "ID {0}: baud rate {1}", Id, LineBaud);
                break;
            }
        }

        private void StartProfile()
        {
            profileOngoing = true;
            var pv = Get4(112);
            var pa = Get4(108);
            var limit = Get4(44) * Pps;
            triangular = false;
            if((table[10] & 4) != 0 && pv > 0)
            {
                // time-based profile: pv = total time, pa = acceleration time (ms)
                var d = Math.Abs(GoalPosition - Get4(20) - position);
                var ta = pa / 1000.0;
                var tt = pv / 1000.0;
                profileVmax = tt - ta > 0 ? d / (tt - ta) : d / Math.Max(tt, 1e-3);
                profileAccel = ta > 0 ? profileVmax / ta : double.PositiveInfinity;
                PlanFromRest();
                return;
            }
            profileVmax = pv == 0 ? limit : Math.Min(pv * Pps, limit);
            profileAccel = pa == 0 ? double.PositiveInfinity : pa * Ppss;
            var dist = Math.Abs(GoalPosition - Get4(20) - position);
            if(!double.IsInfinity(profileAccel))
            {
                triangular = profileVmax * profileVmax / profileAccel > dist;
            }
            PlanFromRest();
        }

        /// <summary>From rest the trapezoid (or triangle) is exact: position as a function of time.</summary>
        private void PlanFromRest()
        {
            analytic = false;
            if(Math.Abs(velocity) > 1e-9)
            {
                return;     // goal changed in motion: integrated step by step
            }
            var d = GoalPosition - Get4(20) - position;
            planStart = lastUpdate;
            planFrom = position;
            planDir = Math.Sign(d);
            d = Math.Abs(d);
            if(d < 1e-9 || profileVmax <= 0)
            {
                return;
            }
            if(double.IsInfinity(profileAccel))
            {
                planPeak = profileVmax;
                planAccelTime = 0;
                planTotal = d / profileVmax;
            }
            else if(profileVmax * profileVmax / profileAccel >= d)
            {
                planPeak = Math.Sqrt(profileAccel * d);
                planAccelTime = planPeak / profileAccel;
                planTotal = 2 * planAccelTime;
            }
            else
            {
                planPeak = profileVmax;
                planAccelTime = profileVmax / profileAccel;
                planTotal = 2 * planAccelTime + (d - profileVmax * planAccelTime) / profileVmax;
            }
            planDistance = d;
            analytic = true;
        }

        private void FollowPlan(double now)
        {
            var t = now - planStart;
            if(t >= planTotal)
            {
                position = GoalPosition - Get4(20);
                velocity = 0;
                profileOngoing = false;
                analytic = false;
                return;
            }
            double s, v;
            var a = planAccelTime > 0 ? planPeak / planAccelTime : 0;
            if(t < planAccelTime)
            {
                s = 0.5 * a * t * t;
                v = a * t;
            }
            else if(t < planTotal - planAccelTime)
            {
                s = 0.5 * planPeak * planAccelTime + planPeak * (t - planAccelTime);
                v = planPeak;
            }
            else
            {
                var r = planTotal - t;
                s = planDistance - 0.5 * a * r * r;
                v = a * r;
            }
            position = planFrom + planDir * s;
            velocity = planDir * v;
        }

        /// <summary>Advance the motion to virtual time <paramref name="now"/> (seconds).</summary>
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
                profileOngoing = false;
                return;
            }
            if(analytic && (table[11] == 3 || table[11] == 4))
            {
                FollowPlan(now);
                return;
            }
            analytic = false;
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
            var mode = table[11];
            var limit = Get4(44) * Pps;
            double target;
            var accel = Get4(108) == 0 ? double.PositiveInfinity : Get4(108) * Ppss;
            if(mode == 3 || mode == 4)
            {
                accel = profileAccel;
                var d = GoalPosition - Get4(20) - position;
                if(Math.Abs(d) < 1e-6 && Math.Abs(velocity) < 1e-9)
                {
                    velocity = 0;
                    profileOngoing = false;
                    return;
                }
                var vmax = profileVmax;
                target = Math.Sign(d) * (double.IsInfinity(accel) ? vmax : Math.Min(vmax, Math.Sqrt(2 * accel * Math.Abs(d))));
                velocity = Approach(velocity, target, accel, h);
                var move = velocity * h;
                if(Math.Abs(move) >= Math.Abs(d) || Math.Sign(move) != Math.Sign(d) && Math.Abs(d) < 1)
                {
                    position = GoalPosition - Get4(20);
                    velocity = 0;
                    profileOngoing = false;
                    return;
                }
                position += move;
                return;
            }
            if(mode == 1)
            {
                target = Math.Max(-limit, Math.Min(limit, Get4(104) * Pps));
            }
            else if(mode == 16)
            {
                target = (short)Get2(100) / 885.0 * limit;
            }
            else
            {
                return;
            }
            velocity = Approach(velocity, target, accel, h);
            profileOngoing = Math.Abs(velocity - target) > 1e-9;
            position += velocity * h;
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

        private void CheckErrors()
        {
            var e = table[70];
            var volts = InputVoltage * 10;
            if(volts < Get2(34) || volts > Get2(32))
            {
                e |= 0x01;
            }
            if(Temperature > table[31])
            {
                e |= 0x04;
            }
            if(e != table[70])
            {
                table[70] = (byte)e;
                this.Log(LogLevel.Warning, "ID {0}: hardware error 0x{1:X2}", Id, e);
                if((e & table[63]) != 0 && TorqueEnabled)
                {
                    table[64] = 0;
                    velocity = 0;
                    profileOngoing = false;
                    this.Log(LogLevel.Warning, "ID {0}: shutdown, torque off", Id);
                }
            }
        }

        private void FactoryDefaults(int option)
        {
            // 0xFF: everything (ID 1, 57600 bps), 0x01: all but the ID, 0x02: all but the ID and the baud rate
            var id = table == null ? 1 : table[7];
            var baud = table == null ? 1 : table[8];
            table = new byte[TableSize];
            foreach(var item in items.Where(x => x != null).Distinct())
            {
                item.Store(table, item.Default);
            }
            table[7] = (byte)(option == 0xFF ? 1 : id);
            table[8] = (byte)(option == 0x02 ? baud : 1);
        }

        private void ResetRam()
        {
            foreach(var item in items.Where(x => x != null && x.Address >= 64 && x.Address < 168).Distinct())
            {
                item.Store(table, item.Default);
            }
            for(var a = 224; a <= 251; a++)
            {
                table[a] = 0;
            }
            for(var a = 634; a <= 661; a++)
            {
                table[a] = 0;
            }
            registered = null;
            powerOn = lastUpdate = PartTime.Now(machine);
            if(!started)
            {
                position = startPosition;
                started = true;
            }
            velocity = 0;
            profileOngoing = false;
            Set4(116, (int)Math.Round(position) + Get4(20));
            rx.Clear();
        }

        private void DefineTable()
        {
            items = new Item[TableSize];
            void Add(int addr, int size, bool rw, long def, long min, long max)
            {
                var it = new Item { Address = addr, Size = size, Writable = rw, Default = def, Min = min, Max = max };
                for(var i = 0; i < size; i++)
                {
                    items[addr + i] = it;
                }
            }
            Add(0, 2, false, ModelNumber, 0, 65535);
            Add(2, 4, false, 0, 0, uint.MaxValue);
            Add(6, 1, false, 44, 0, 255);
            Add(7, 1, true, 1, 0, 252);
            Add(8, 1, true, 1, 0, 7);
            Add(9, 1, true, 250, 0, 254);
            Add(10, 1, true, 0, 0, 13);
            Add(11, 1, true, 3, 0, 16);
            Add(12, 1, true, 255, 0, 255);
            Add(13, 1, true, 2, 1, 2);
            Add(20, 4, true, 0, -1044479, 1044479);
            Add(24, 4, true, 10, 0, 1023);
            Add(31, 1, true, 72, 0, 100);
            Add(32, 2, true, 140, 60, 140);
            Add(34, 2, true, 60, 60, 140);
            Add(36, 2, true, 885, 0, 885);
            Add(44, 4, true, 265, 0, 1023);
            Add(48, 4, true, 4095, 0, 4095);
            Add(52, 4, true, 0, 0, 4095);
            Add(60, 1, true, 0, 0, 3);
            Add(63, 1, true, 52, 0, 255);
            Add(64, 1, true, 0, 0, 1);
            Add(65, 1, true, 0, 0, 1);
            Add(68, 1, true, 2, 0, 2);
            Add(69, 1, false, 0, 0, 1);
            Add(70, 1, false, 0, 0, 255);
            Add(76, 2, true, 1000, 0, 16383);
            Add(78, 2, true, 100, 0, 16383);
            Add(80, 2, true, 4000, 0, 16383);
            Add(82, 2, true, 0, 0, 16383);
            Add(84, 2, true, 640, 0, 16383);
            Add(88, 2, true, 0, 0, 16383);
            Add(90, 2, true, 0, 0, 16383);
            Add(98, 1, true, 0, 0, 127);
            Add(100, 2, true, 0, -885, 885);
            Add(104, 4, true, 0, -1023, 1023);
            Add(108, 4, true, 0, 0, 32767);
            Add(112, 4, true, 0, 0, 32767);
            Add(116, 4, true, 0, -1048575, 1048575);
            Add(120, 2, false, 0, 0, 32767);
            Add(122, 1, false, 0, 0, 1);
            Add(123, 1, false, 0, 0, 255);
            Add(124, 2, false, 0, short.MinValue, short.MaxValue);
            Add(126, 2, false, 0, -1000, 1000);
            Add(128, 4, false, 0, int.MinValue, int.MaxValue);
            Add(132, 4, false, 0, int.MinValue, int.MaxValue);
            Add(136, 4, false, 0, int.MinValue, int.MaxValue);
            Add(140, 4, false, 0, int.MinValue, int.MaxValue);
            Add(144, 2, false, 0, 0, 65535);
            Add(146, 1, false, 0, 0, 255);
            Add(147, 1, false, 0, 0, 1);
            for(var n = 0; n < 28; n++)
            {
                Add(168 + 2 * n, 2, true, 224 + n, 64, 661);
                Add(578 + 2 * n, 2, true, 634 + n, 64, 661);
            }
        }

        private class Item
        {
            public int Address;
            public int Size;
            public bool Writable;
            public long Default;
            public long Min;
            public long Max;

            public long Value(byte[] t)
            {
                long v = 0;
                for(var i = Size - 1; i >= 0; i--)
                {
                    v = v << 8 | t[Address + i];
                }
                if(Min < 0)
                {
                    var bits = 8 * Size;
                    if((v & (1L << (bits - 1))) != 0)
                    {
                        v -= 1L << bits;
                    }
                }
                return v;
            }

            public void Store(byte[] t, long v)
            {
                for(var i = 0; i < Size; i++)
                {
                    t[Address + i] = (byte)(v >> (8 * i));
                }
            }
        }

        private int Get2(int a, byte[] t = null)
        {
            t = t ?? table;
            return t[a] | t[a + 1] << 8;
        }

        private int Get4(int a, byte[] t = null)
        {
            t = t ?? table;
            return t[a] | t[a + 1] << 8 | t[a + 2] << 16 | t[a + 3] << 24;
        }

        private void Set2(int a, int v)
        {
            table[a] = (byte)v;
            table[a + 1] = (byte)(v >> 8);
        }

        private void Set4(int a, int v)
        {
            table[a] = (byte)v;
            table[a + 1] = (byte)(v >> 8);
            table[a + 2] = (byte)(v >> 16);
            table[a + 3] = (byte)(v >> 24);
        }

        private static double Mod(double a, double m) => ((a % m) + m) % m;

        public static uint BaudFor(int index)
        {
            switch(index)
            {
            case 0: return 9600;
            case 1: return 57600;
            case 2: return 115200;
            case 3: return 1000000;
            case 4: return 2000000;
            case 5: return 3000000;
            case 6: return 4000000;
            case 7: return 4500000;
            default: return 57600;
            }
        }

        public static ushort Crc(byte[] data, int count)
        {
            ushort crc = 0;
            for(var i = 0; i < count; i++)
            {
                crc ^= (ushort)(data[i] << 8);
                for(var b = 0; b < 8; b++)
                {
                    crc = (crc & 0x8000) != 0 ? (ushort)((crc << 1) ^ 0x8005) : (ushort)(crc << 1);
                }
            }
            return crc;
        }

        // pulses per second per 0.229 rev/min, pulses per s² per 214.577 rev/min²
        private const double Pps = 0.229 / 60 * 4096;
        private const double Ppss = 214.577 / 3600 * 4096;
        private const int TableSize = 662;
        private const byte Broadcast = 0xFE;
        private const int ErrFail = 1, ErrInstruction = 2, ErrCrc = 3, ErrRange = 4, ErrLength = 5, ErrLimit = 6, ErrAccess = 7;

        private byte[] table;
        private Item[] items;
        private byte[] registered;
        private double position, velocity, lastUpdate, powerOn, lastByte;
        private double profileVmax, profileAccel = double.PositiveInfinity;
        private bool profileOngoing, triangular, started, analytic;
        private double planStart, planFrom, planPeak, planAccelTime, planTotal, planDistance;
        private int planDir;
        private readonly List<byte> rx = new List<byte>();
        private readonly int startPosition;
        private readonly IMachine machine;
        private readonly HalfDuplexServoBus bus;
    }
}
