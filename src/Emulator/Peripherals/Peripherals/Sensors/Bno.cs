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

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Bosch BNO055 orientation sensor, I2C 0x28 (COM3 low) or 0x29. It does not fuse: the orientation is set (heading,
    /// roll, pitch) and the quaternion, gravity and linear acceleration (acceleration less gravity) are worked out of it.
    /// <list type="bullet">
    /// <item>Page 0: CHIP_ID 00 = 0xA0, ACC_ID 0xFB, MAG_ID 0x32, GYR_ID 0x0F, SW_REV 04-05 (3.11 here), PAGE_ID 07.
    /// Data, low byte first: ACC 08, MAG 0E, GYR 14, EUL 1A (heading, roll, pitch), QUA 20 (w, x, y, z; 2^14), LIA 28,
    /// GRV 2E, TEMP 34, CALIB_STAT 35, ST_RESULT 36, SYS_CLK_STATUS 38, SYS_STATUS 39, SYS_ERR 3A.</item>
    /// <item>UNIT_SEL 3B: m/s² (100 digits) or mg, °/s (16) or rad/s (900), degrees (16) or radians (900), °C (1) or °F (2),
    /// the Android or Windows sign of pitch. OPR_MODE 3D: CONFIG after power-on, the sensors alone or together, IMU, COMPASS,
    /// M4G, NDOF_FMC_OFF, NDOF; only the outputs of what the mode runs change, fusion outputs need a fusion mode. PWR_MODE 3E,
    /// SYS_TRIGGER 3F (RST_SYS, SELF_TEST), AXIS_MAP 41-42, offsets and radii 55-6A. Most settings take writes in CONFIG only.</item>
    /// <item>650 ms from power-on and reset until the chip answers; 7 ms from CONFIG to another mode, 19 ms back. Outputs at
    /// 100 Hz.</item>
    /// </list>
    /// Assumed, because the sources at hand do not say it: heading turns about Z clockwise, roll about Y (±90°), pitch about X,
    /// applied in that order; the calibration status is <see cref="Calibration"/> for every sensor the mode runs. AXIS_MAP,
    /// the interrupts, page 1's sensor settings and the low-power modes are only storage.
    /// </summary>
    [Chip("BNO055", 0x28)]
    public class BNO055 : RegisterChip
    {
        public BNO055(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("g", -16, 16)] public double AccelerationX { get; set; }
        [Measures("g", -16, 16)] public double AccelerationY { get; set; }
        [Measures("g", -16, 16)] public double AccelerationZ { get; set; } = 1;
        [Measures("deg/s", -2000, 2000)] public double AngularRateX { get; set; }
        [Measures("deg/s", -2000, 2000)] public double AngularRateY { get; set; }
        [Measures("deg/s", -2000, 2000)] public double AngularRateZ { get; set; }
        [Measures("uT", -1300, 1300)] public double MagneticFieldX { get; set; } = 20;
        [Measures("uT", -1300, 1300)] public double MagneticFieldY { get; set; }
        [Measures("uT", -1300, 1300)] public double MagneticFieldZ { get; set; } = -40;
        [Measures("deg", 0, 360)] public double Heading { get; set; }
        [Measures("deg", -90, 90)] public double Roll { get; set; }
        [Measures("deg", -180, 180)] public double Pitch { get; set; }
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        /// <summary>0 (not calibrated) to 3, for every sensor the mode runs.</summary>
        public int Calibration { get; set; } = 3;

        protected override void PowerOn()
        {
            Array.Clear(secondPage, 0, secondPage.Length);
            readyAt = Now + 0.65;
            Registers[0x00] = 0xA0;
            Registers[0x01] = 0xFB;
            Registers[0x02] = 0x32;
            Registers[0x03] = 0x0F;
            Registers[0x04] = 0x11;
            Registers[0x05] = 0x03;
            Registers[0x06] = 0x15;
            Registers[0x36] = 0x0F;
            Registers[UnitSelect] = 0x80;
            Registers[Mode] = 0x1C;
            Registers[0x41] = 0x24;
            Registers[0x67] = 0xE0;                                     // accelerometer radius 1000, magnetometer 480 (radius registers)
            Registers[0x68] = 0x03;
            Registers[0x69] = 0xE0;
            Registers[0x6A] = 0x01;
            secondPage[0x08] = 0x0D;
            secondPage[0x09] = 0x6D;
            secondPage[0x0A] = 0x38;
            secondPage[0x0B] = 0x00;
            Continuous(0.01);
        }

        public override byte[] Read(int count = 1)
        {
            if(Now < readyAt)
            {
                return Enumerable.Repeat((byte)0xFF, count).ToArray();     // not acknowledged while it boots
            }
            return base.Read(count);
        }

        public override void Write(byte[] data)
        {
            if(Now >= readyAt)
            {
                base.Write(data);
            }
        }

        protected override byte ReadRegister(int register)
        {
            if(register == 0x39)
            {
                return (byte)(Now < switchedAt ? 0x00 : Running == 0 ? 0x00 : Running >= 8 ? 0x05 : 0x06);
            }
            return Bit(Page, 0) && register != Page ? secondPage[register] : Registers[register];
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register == Page)
            {
                Registers[Page] = (byte)(value & 1);
                return;
            }
            if(Bit(Page, 0))
            {
                if(register >= 0x08 && register <= 0x1F)
                {
                    secondPage[register] = value;
                }
                return;
            }
            if(register == Trigger)
            {
                if((value & 0x20) != 0)
                {
                    Array.Clear(Registers, 0, Registers.Length);
                    PowerOn();
                    return;
                }
                Registers[Trigger] = (byte)(value & 0xC0);
                return;
            }
            if(register == Mode)
            {
                var running = Running;
                Registers[Mode] = (byte)(value & 0x0F);
                switchedAt = Now + (Running == 0 ? 0.019 : running == 0 ? 0.007 : 0.019);
                return;
            }
            if(register < UnitSelect || register == 0x3C || register > 0x42 && register < 0x55 || register > 0x6A)
            {
                return;
            }
            if(Running != 0)
            {
                this.Log(LogLevel.Warning, "Register 0x{0:X2} is written outside CONFIG mode: ignored", register);
                return;
            }
            Registers[register] = value;
        }

        protected override void Sample()
        {
            var mode = Now < switchedAt ? 0 : Running;
            if(mode == 0)
            {
                return;
            }
            var acceleration = new[] { 1, 4, 5, 7, 8, 9, 10, 11, 12 }.Contains(mode);
            var magnetic = new[] { 2, 4, 6, 7, 9, 10, 11, 12 }.Contains(mode);
            var gyroscope = new[] { 3, 5, 6, 7, 8, 11, 12 }.Contains(mode);
            var perMeter = Bit(UnitSelect, 0) ? 1 / 9.80665 * 1000 : 100;     // digits per m/s²
            if(acceleration)
            {
                Vector(0x08, new[] { AccelerationX, AccelerationY, AccelerationZ }, 9.80665 * perMeter);
            }
            if(magnetic)
            {
                Vector(0x0E, new[] { MagneticFieldX, MagneticFieldY, MagneticFieldZ }, 16);
            }
            if(gyroscope)
            {
                Vector(0x14, new[] { AngularRateX, AngularRateY, AngularRateZ }, Bit(UnitSelect, 1) ? 900 * Math.PI / 180 : 16);
            }
            if(mode >= 8)
            {
                var angle = Bit(UnitSelect, 2) ? 900 * Math.PI / 180 : 16;
                Vector(0x1A, new[] { (Heading % 360 + 360) % 360, Roll, Bit(UnitSelect, 7) ? -Pitch : Pitch }, angle);
                double h = -Heading * Math.PI / 360, r = Roll * Math.PI / 360, p = Pitch * Math.PI / 360;
                var w = Math.Cos(h) * Math.Cos(r) * Math.Cos(p) + Math.Sin(h) * Math.Sin(r) * Math.Sin(p);
                var x = Math.Cos(h) * Math.Cos(r) * Math.Sin(p) - Math.Sin(h) * Math.Sin(r) * Math.Cos(p);
                var y = Math.Cos(h) * Math.Sin(r) * Math.Cos(p) + Math.Sin(h) * Math.Cos(r) * Math.Sin(p);
                var z = Math.Sin(h) * Math.Cos(r) * Math.Cos(p) - Math.Cos(h) * Math.Sin(r) * Math.Sin(p);
                Vector(0x20, new[] { w, x, y, z }, 16384);
                double roll = Roll * Math.PI / 180, pitch = Pitch * Math.PI / 180;
                var gravity = new[] { -Math.Sin(roll), Math.Cos(roll) * Math.Sin(pitch), Math.Cos(roll) * Math.Cos(pitch) };
                Vector(0x2E, gravity, 9.80665 * perMeter);
                Vector(0x28, new[] { AccelerationX - gravity[0], AccelerationY - gravity[1], AccelerationZ - gravity[2] }, 9.80665 * perMeter);
            }
            Registers[0x34] = (byte)Signed(Bit(UnitSelect, 4) ? (Temperature * 1.8 + 32) * 2 : Temperature, 8);
            var level = Math.Max(0, Math.Min(3, Calibration));
            Registers[0x35] = (byte)((mode >= 8 ? level << 6 : 0) | (gyroscope ? level << 4 : 0) | (acceleration ? level << 2 : 0) | (magnetic ? level : 0));
        }

        private void Vector(int register, double[] values, double scale)
        {
            for(var i = 0; i < values.Length; i++)
            {
                Little(register + 2 * i, Signed(values[i] * scale, 16));
            }
        }

        private int Running => Registers[Mode] & 0x0F;

        private readonly byte[] secondPage = new byte[128];
        private double readyAt, switchedAt;

        private const int Page = 0x07;
        private const int UnitSelect = 0x3B;
        private const int Mode = 0x3D;
        private const int Trigger = 0x3F;
    }

    /// <summary>
    /// CEVA (Hillcrest) BNO085 and BNO080 sensor hub, I2C 0x4A (SA0 low) or 0x4B, speaking SHTP: every transfer begins with a
    /// header of length (low byte first, bit 15 for a continuation), channel and the channel's sequence number. A read
    /// gives the next waiting cargo; one that reads no more than the header takes nothing away, one that ends early
    /// leaves the rest for a continuation. Nothing waiting: a header of length 0.
    /// <list type="bullet">
    /// <item>After power-on and after a reset through channel 1 ({1}): the advertisement on channel 0 (apps SHTP, executable,
    /// sensorhub; channels command 0, device 1, control 2, inputNormal 3, inputWake 4, inputGyroRv 5; report lengths), then
    /// reset complete {1} on channel 1 and the unsolicited initialize response 0xF1 on channel 2. {0, 1} on channel 0 asks
    /// for the advertisement again.</item>
    /// <item>Control (channel 2): product ID request 0xF9 (four answers 0xF8), Set Feature 0xFD (answered by 0xFC), Get
    /// Feature 0xFE, commands 0xF2 (answered 0xF1 with success, but they do nothing), flush 0xF0.</item>
    /// <item>Reports on channel 3 behind a base timestamp 0xFB: accelerometer 01, linear acceleration 04 and gravity 06 (Q8
    /// m/s²), gyroscope 02 (Q9 rad/s), magnetic field 03 (Q4 uT), rotation vector 05 and geomagnetic rotation vector 09 (Q14,
    /// accuracy Q12 rad), game rotation vector 08, at the interval of Set Feature.</item>
    /// <item>H_INTN (<see cref="SensorChip.Interrupt"/>) is low while something waits.</item>
    /// </list>
    /// No fusion: the orientation is set as yaw, pitch and roll (Z, Y, X), and gravity and linear acceleration follow from it.
    /// The FRS records, calibration, tare, batching, the other sensors and channels 4-5 are not modelled. The names the
    /// advertisement gives channel 0, and the time the boot takes (0.1 s here), are not confirmed by a source.
    /// </summary>
    [Chip("BNO085", 0x4A)]
    [Chip("BNO080", 0x4A)]
    public class BNO08x : SensorChip
    {
        public BNO08x(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("g", -8, 8)] public double AccelerationX { get; set; }
        [Measures("g", -8, 8)] public double AccelerationY { get; set; }
        [Measures("g", -8, 8)] public double AccelerationZ { get; set; } = 1;
        [Measures("deg/s", -2000, 2000)] public double AngularRateX { get; set; }
        [Measures("deg/s", -2000, 2000)] public double AngularRateY { get; set; }
        [Measures("deg/s", -2000, 2000)] public double AngularRateZ { get; set; }
        [Measures("uT", -1300, 1300)] public double MagneticFieldX { get; set; } = 20;
        [Measures("uT", -1300, 1300)] public double MagneticFieldY { get; set; }
        [Measures("uT", -1300, 1300)] public double MagneticFieldZ { get; set; } = -40;
        [Measures("deg", -180, 180)] public double Yaw { get; set; }
        [Measures("deg", -90, 90)] public double Pitch { get; set; }
        [Measures("deg", -180, 180)] public double Roll { get; set; }

        public override void Write(byte[] data)
        {
            Update();
            incoming.AddRange(data);
        }

        public override byte[] Read(int count = 1)
        {
            Update();
            Arrive();
            if(transfer == null)
            {
                transfer = NextTransfer();
            }
            var answer = new byte[count];
            for(var i = 0; i < count; i++)
            {
                answer[i] = position < transfer.Length ? transfer[position] : (byte)0;
                position++;
            }
            return answer;
        }

        public override void FinishTransmission()
        {
            Update();
            if(transfer != null)
            {
                var taken = Math.Min(position, transfer.Length) - 4;
                if(taken > 0 && waiting.Count > 0)
                {
                    var (channel, payload) = waiting.Peek();
                    sequence[channel]++;
                    sent += taken;
                    if(sent >= payload.Length)
                    {
                        waiting.Dequeue();
                        sent = 0;
                    }
                }
                transfer = null;
                position = 0;
                Pin();
            }
            if(incoming.Count > 0)
            {
                Receive(incoming.ToArray());
                incoming.Clear();
            }
        }

        protected override bool InterruptUsed => Interrupt.IsConnected;

        protected override void PowerOn()
        {
            waiting.Clear();
            incoming.Clear();
            transfer = null;
            position = sent = 0;
            Array.Clear(sequence, 0, sequence.Length);
            Array.Clear(intervals, 0, intervals.Length);
            clock.Stop();
            booted = false;
            bootAt = Now + 0.1;
            Interrupt.Set();
            Single(0.1);
        }

        protected override void Sample()
        {
            if(!booted)
            {
                Arrive();
                return;
            }
            var cargo = new List<byte> { 0xFB, 0, 0, 0, 0 };
            for(var id = 1; id < intervals.Length; id++)
            {
                if(clock.Due(id))
                {
                    cargo.AddRange(SensorReport(id));
                }
            }
            if(cargo.Count > 5)
            {
                if(waiting.Count(c => c.Item1 == 3) >= MostWaiting)
                {
                    return;                                             // the host does not keep up: newer data are dropped
                }
                Send(3, cargo.ToArray());
            }
        }

        private void Arrive()
        {
            if(booted || Now < bootAt)
            {
                return;
            }
            booted = true;
            Send(0, Advertisement());
            Send(1, 1);
            Send(2, Response(0xF1, 0, 0x84, 0, 0, 0));                 // initialize, unsolicited: status 0
        }

        private byte[] NextTransfer()
        {
            if(waiting.Count == 0)
            {
                return new byte[4];
            }
            var (channel, payload) = waiting.Peek();
            var rest = payload.Length - sent;
            var frame = new byte[rest + 4];
            var length = rest + 4 | (sent > 0 ? 0x8000 : 0);
            frame[0] = (byte)length;
            frame[1] = (byte)(length >> 8);
            frame[2] = (byte)channel;
            frame[3] = sequence[channel];
            Array.Copy(payload, sent, frame, 4, rest);
            return frame;
        }

        private void Receive(byte[] data)
        {
            if(data.Length < 4)
            {
                return;
            }
            var channel = data[2];
            var payload = data.Skip(4).Take(Math.Max(0, (data[0] | data[1] << 8 & 0x7F00) - 4)).ToArray();
            if(payload.Length == 0)
            {
                return;
            }
            if(channel == 1 && payload[0] == 1)
            {
                StopSampling();
                PowerOn();
                return;
            }
            if(!booted)
            {
                return;
            }
            if(channel == 0 && payload[0] == 0)
            {
                Send(0, Advertisement());
                return;
            }
            if(channel != 2)
            {
                return;
            }
            switch(payload[0])
            {
            case 0xF9:
                for(var i = 0; i < 4; i++)
                {
                    // reset cause 1 (power-on), version 3.2, part number 10003608, build 324, patch 7: example numbers
                    Send(2, Response(0xF8, i == 0 ? 1 : 0, 3, 2, 0x98, 0xA4, 0x98, 0x00, 0x44, 0x01, 0, 0, 7, 0, 0, 0));
                }
                break;
            case 0xFD:
                if(payload.Length >= 17 && payload[1] > 0 && payload[1] < intervals.Length)
                {
                    var id = payload[1];
                    intervals[id] = BitConverter.ToUInt32(payload, 5);
                    clock[id] = intervals[id] == 0 ? 0 : 1e6 / Math.Max(intervals[id], Fastest);
                    if(clock.Fastest > 0)
                    {
                        Continuous(1 / clock.Fastest);
                    }
                    else
                    {
                        StopSampling();
                    }
                    Send(2, Feature(id));
                }
                break;
            case 0xFE:
                if(payload.Length >= 2 && payload[1] < intervals.Length)
                {
                    Send(2, Feature(payload[1]));
                }
                break;
            case 0xF2:
                if(payload.Length >= 3)
                {
                    Send(2, Response(0xF1, payload[1], payload[2], payload[1], 0, 0));
                }
                break;
            case 0xF0:
                if(payload.Length >= 2)
                {
                    Send(3, 0xEF, payload[1]);
                }
                break;
            }
        }

        private byte[] Feature(int id)
        {
            var interval = id < intervals.Length ? intervals[id] : 0;
            return Response(0xFC, id, 0, 0, 0, (int)interval, (int)(interval >> 8), (int)(interval >> 16), (int)(interval >> 24), 0, 0, 0, 0, 0, 0, 0, 0);
        }

        private static byte[] Response(int id, params int[] bytes)
        {
            var length = Lengths.First(pair => pair.Item1 == id).Item2;
            var answer = new byte[length];
            answer[0] = (byte)id;
            for(var i = 0; i < bytes.Length && i + 1 < length; i++)
            {
                answer[i + 1] = (byte)bytes[i];
            }
            return answer;
        }

        private byte[] SensorReport(int id)
        {
            var report = new List<byte> { (byte)id, reportNumber[id]++, 3, 0 };
            double yaw = Yaw * Math.PI / 360, pitch = Pitch * Math.PI / 360, roll = Roll * Math.PI / 360;
            var real = Math.Cos(yaw) * Math.Cos(pitch) * Math.Cos(roll) + Math.Sin(yaw) * Math.Sin(pitch) * Math.Sin(roll);
            var i = Math.Cos(yaw) * Math.Cos(pitch) * Math.Sin(roll) - Math.Sin(yaw) * Math.Sin(pitch) * Math.Cos(roll);
            var j = Math.Cos(yaw) * Math.Sin(pitch) * Math.Cos(roll) + Math.Sin(yaw) * Math.Cos(pitch) * Math.Sin(roll);
            var k = Math.Sin(yaw) * Math.Cos(pitch) * Math.Cos(roll) - Math.Cos(yaw) * Math.Sin(pitch) * Math.Sin(roll);
            double p = Pitch * Math.PI / 180, r = Roll * Math.PI / 180;
            var gravity = new[] { -Math.Sin(p), Math.Cos(p) * Math.Sin(r), Math.Cos(p) * Math.Cos(r) };
            switch(id)
            {
            case 1:
                Add(report, 256 * 9.80665, AccelerationX, AccelerationY, AccelerationZ);
                break;
            case 2:
                Add(report, 512 * Math.PI / 180, AngularRateX, AngularRateY, AngularRateZ);
                break;
            case 3:
                Add(report, 16, MagneticFieldX, MagneticFieldY, MagneticFieldZ);
                break;
            case 4:
                Add(report, 256 * 9.80665, AccelerationX - gravity[0], AccelerationY - gravity[1], AccelerationZ - gravity[2]);
                break;
            case 6:
                Add(report, 256 * 9.80665, gravity);
                break;
            case 5:
            case 9:
                Add(report, 16384, i, j, k, real);
                Add(report, 4096, 0.05);                                // accuracy estimate in radians, an example
                break;
            case 8:
                Add(report, 16384, i, j, k, real);
                break;
            default:
                return new byte[0];
            }
            return report.ToArray();
        }

        private static void Add(List<byte> report, double scale, params double[] values)
        {
            foreach(var value in values)
            {
                var word = Signed(value * scale, 16);
                report.Add((byte)word);
                report.Add((byte)(word >> 8));
            }
        }

        private byte[] Advertisement()
        {
            var advert = new List<byte> { 0 };
            void Tag(int tag, params byte[] value)
            {
                advert.Add((byte)tag);
                advert.Add((byte)value.Length);
                advert.AddRange(value);
            }
            byte[] Text(string text) => Encoding.ASCII.GetBytes(text + "\0");
            Tag(1, 0, 0, 0, 0);
            Tag(2, 0x00, 0x01);
            Tag(3, 0xFF, 0x7F);
            Tag(4, 0x00, 0x01);
            Tag(5, 0xFF, 0x7F);
            Tag(8, Text("SHTP"));
            Tag(6, 0);
            Tag(9, Text("command"));
            Tag(1, 1, 0, 0, 0);
            Tag(8, Text("executable"));
            Tag(6, 1);
            Tag(9, Text("device"));
            Tag(1, 2, 0, 0, 0);
            Tag(8, Text("sensorhub"));
            Tag(0x80, Text("1.0.0"));
            Tag(0x81, Lengths.SelectMany(pair => new[] { (byte)pair.Item1, (byte)pair.Item2 }).ToArray());
            Tag(6, 2);
            Tag(9, Text("control"));
            Tag(6, 3);
            Tag(9, Text("inputNormal"));
            Tag(7, 4);
            Tag(9, Text("inputWake"));
            Tag(6, 5);
            Tag(9, Text("inputGyroRv"));
            return advert.ToArray();
        }

        private void Send(int channel, params byte[] payload)
        {
            waiting.Enqueue((channel, payload));
            Pin();
        }

        private void Pin()
        {
            Interrupt.Set(waiting.Count == 0);
        }

        // report id and length: control, timestamps, sensors
        private static readonly (int, int)[] Lengths =
        {
            (0xF1, 16), (0xF3, 16), (0xF4, 4), (0xF8, 16), (0xFC, 17), (0xEF, 2), (0xFB, 5), (0xFA, 5),
            (0x01, 10), (0x02, 10), (0x03, 10), (0x04, 10), (0x05, 14), (0x06, 10), (0x08, 12), (0x09, 14),
        };

        private readonly Queue<(int, byte[])> waiting = new Queue<(int, byte[])>();
        private readonly List<byte> incoming = new List<byte>();
        private readonly byte[] sequence = new byte[6];
        private readonly byte[] reportNumber = new byte[10];
        private readonly uint[] intervals = new uint[10];
        private readonly SampleClock clock = new SampleClock(10);
        private byte[] transfer;
        private int position, sent;
        private bool booted;
        private double bootAt;

        private const double Fastest = 2500;                            // us, 400 Hz
        private const int MostWaiting = 16;
    }
}
