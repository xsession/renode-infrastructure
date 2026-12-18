//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// WitMotion WT901 9-axis attitude sensor (the "Wit standard protocol"), UART and I2C at the same time: attach the UART
    /// with <c>uart</c> and/or register the part on the I2C bus at 0x50 (the IICADDR register's default).
    /// <para>UART output (9600 8N1 by default): 11-byte packets 0x55, type, eight data bytes (16-bit values, low byte first),
    /// checksum (low byte of the sum of the ten bytes before it), at the RRATE register's rate (default 0x06 = 10 Hz) with
    /// the RSW register's contents (default 0x1E: 0x51 acceleration (raw/32768 x 16 g) + temperature (raw/100 C), 0x52
    /// angular velocity (raw/32768 x 2000 deg/s) + voltage, 0x53 roll, pitch, yaw (raw/32768 x 180 deg) + version, 0x54
    /// magnetic field + temperature; bit 0 adds 0x50 time, bit 9 0x59 quaternion).</para>
    /// <para>Commands: FF AA addr dataL dataH writes register addr; FF AA 69 88 B5 unlocks writes for 10 s; FF AA 00 00 00
    /// saves the settings; FF AA 27 addr 00 (READADDR) answers 0x55 0x5F with four registers from addr. RRATE 0x0C: one
    /// packet set per write of RRATE, 0x0D: none. BAUD (0x04) 1..7 = 4800..230400 takes effect after the answer.</para>
    /// <para>I2C: registers of 16 bits sent low byte first; a write is the register address and pairs of bytes; a read
    /// returns registers from the address, auto-incrementing (as WitMotion's JY901 Arduino driver reads them).</para>
    /// Sources: WitMotion "Wit standard communication protocol" (packet types and scalings, checksum, write/unlock/save,
    /// READADDR and the 0x55 0x5F answer, register table 0x00..0x50, RSW / RRATE / BAUD defaults and values, IICADDR
    /// default 0x50, the 10 s unlock window).
    /// Not in the source read, so chosen here: the I2C transfer format (WitMotion's JY901 driver form), the voltage word
    /// (0) and version (0x1234), writes without unlock ignored, the effect of a written register at once, CALSW not
    /// modelled (writes kept), the magnetic field in raw units, the quaternion from roll/pitch/yaw (ZYX order), time
    /// registers from virtual time since 2026-01-01.
    /// </summary>
    public class WT901 : IUART, II2CPeripheral
    {
        public WT901(IMachine machine, IUART uart = null)
        {
            this.machine = machine;
            this.uart = uart;
            if(uart != null)
            {
                uart.CharReceived += WriteChar;
            }
            Factory();
            saved = (ushort[])regs.Clone();
            Reset();
        }

        public uint BaudRate => Bauds[Math.Max(1, Math.Min(7, (int)regs[0x04]))];
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.None;

        [field: Transient]
        public event Action<byte> CharReceived;

        // the scene
        public double AccX { get; set; }
        public double AccY { get; set; }
        public double AccZ { get; set; } = 1.0;
        public double GyroX { get; set; }
        public double GyroY { get; set; }
        public double GyroZ { get; set; }
        public double Roll { get; set; }
        public double Pitch { get; set; }
        public double Yaw { get; set; }
        public int MagX { get; set; } = 200;
        public int MagY { get; set; } = -100;
        public int MagZ { get; set; } = 400;
        public double Temperature { get; set; } = 25.0;

        public int Packets { get; private set; }
        public int Rsw => regs[0x02];
        public int Rrate => regs[0x03];
        public bool Unlocked => PartTime.Now(machine) < unlockUntil;

        public void Reset()
        {
            rx.Clear();
            Array.Copy(saved, regs, regs.Length);
            Packets = 0;
            unlockUntil = -1;
            i2cReg = 0;
            Restart();
        }

        public void WriteChar(byte value)
        {
            rx.Add(value);
            if(rx.Count == 1 && value != 0xFF || rx.Count == 2 && value != 0xAA)
            {
                rx.Clear();
                if(value == 0xFF)
                {
                    rx.Add(value);
                }
                return;
            }
            if(rx.Count < 5)
            {
                return;
            }
            var addr = rx[2];
            var v = (ushort)(rx[3] | (rx[4] << 8));
            rx.Clear();
            Command(addr, v);
        }

        private void Command(int addr, ushort v)
        {
            if(addr == 0x69)
            {
                if(v == 0xB588)
                {
                    unlockUntil = PartTime.Now(machine) + 10;
                }
                return;
            }
            if(addr == 0x27)
            {
                var a = v & 0xFF;
                var d = new byte[8];
                for(var i = 0; i < 4; i++)
                {
                    var r = Reg(a + i);
                    d[2 * i] = (byte)r;
                    d[2 * i + 1] = (byte)(r >> 8);
                }
                Send(Packet(0x5F, d));
                return;
            }
            if(!Unlocked)
            {
                this.Log(LogLevel.Warning, "WT901: write to 0x{0:X2} while locked", addr);
                return;
            }
            WriteRegister(addr, v);
        }

        private void WriteRegister(int addr, ushort v)
        {
            if(addr == 0x00)
            {
                if(v == 0)
                {
                    saved = (ushort[])regs.Clone();
                }
                else if(v == 1)
                {
                    Factory();
                    Restart();
                }
                return;
            }
            if(addr < 0 || addr >= 0x30)
            {
                return;
            }
            regs[addr] = v;
            if(addr == 0x03)
            {
                Restart();
            }
        }

        // ---- I2C ----
        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            i2cReg = data[0];
            i2cByte = 0;
            for(var i = 1; i + 1 < data.Length; i += 2)
            {
                Command(i2cReg, (ushort)(data[i] | (data[i + 1] << 8)));
                i2cReg++;
            }
            if(data.Length > 1)
            {
                i2cReg = data[0];
            }
        }

        public byte[] Read(int count = 1)
        {
            // reads may come a byte at a time: the byte position runs on until the next write
            var r = new byte[count];
            for(var i = 0; i < count; i++, i2cByte++)
            {
                var w = Reg(i2cReg + i2cByte / 2);
                r[i] = (byte)(i2cByte % 2 == 0 ? w : w >> 8);
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        // ---- data ----
        private ushort Reg(int a)
        {
            switch(a)
            {
            case 0x30: case 0x31: case 0x32: case 0x33: return Time()[a - 0x30];
            case 0x34: return S(AccX / 16 * 32768);
            case 0x35: return S(AccY / 16 * 32768);
            case 0x36: return S(AccZ / 16 * 32768);
            case 0x37: return S(GyroX / 2000 * 32768);
            case 0x38: return S(GyroY / 2000 * 32768);
            case 0x39: return S(GyroZ / 2000 * 32768);
            case 0x3A: return S(MagX);
            case 0x3B: return S(MagY);
            case 0x3C: return S(MagZ);
            case 0x3D: return S(Roll / 180 * 32768);
            case 0x3E: return S(Pitch / 180 * 32768);
            case 0x3F: return S(Yaw / 180 * 32768);
            case 0x40: return S(Temperature * 100);
            case 0x51: case 0x52: case 0x53: case 0x54: return S(Quaternion()[a - 0x51] * 32768);
            }
            return a >= 0 && a < regs.Length ? regs[a] : (ushort)0;
        }

        private static ushort S(double v) => (ushort)(short)Math.Max(-32768, Math.Min(32767, Math.Round(v)));

        private ushort[] Time()
        {
            var t = new DateTime(2026, 1, 1).AddSeconds(PartTime.Now(machine));
            return new[] { (ushort)((t.Year - 2000) | (t.Month << 8)), (ushort)(t.Day | (t.Hour << 8)),
                           (ushort)(t.Minute | (t.Second << 8)), (ushort)t.Millisecond };
        }

        private double[] Quaternion()
        {
            double r = Roll * Math.PI / 360, p = Pitch * Math.PI / 360, y = Yaw * Math.PI / 360;
            double cr = Math.Cos(r), sr = Math.Sin(r), cp = Math.Cos(p), sp = Math.Sin(p), cy = Math.Cos(y), sy = Math.Sin(y);
            return new[] { cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy };
        }

        private byte[] Words(params int[] regsToSend)
        {
            var d = new byte[8];
            for(var i = 0; i < 4; i++)
            {
                var w = regsToSend[i] < 0 ? (ushort)(-regsToSend[i] - 1) : Reg(regsToSend[i]);
                d[2 * i] = (byte)w;
                d[2 * i + 1] = (byte)(w >> 8);
            }
            return d;
        }

        private void Output()
        {
            var rsw = regs[0x02];
            var list = new List<byte>();
            if((rsw & 0x001) != 0)
            {
                var t = Time();
                var d = new byte[] { (byte)t[0], (byte)(t[0] >> 8), (byte)t[1], (byte)(t[1] >> 8), (byte)t[2], (byte)(t[2] >> 8), (byte)t[3], (byte)(t[3] >> 8) };
                list.AddRange(Packet(0x50, d));
            }
            if((rsw & 0x002) != 0) list.AddRange(Packet(0x51, Words(0x34, 0x35, 0x36, 0x40)));
            if((rsw & 0x004) != 0) list.AddRange(Packet(0x52, Words(0x37, 0x38, 0x39, -1)));
            if((rsw & 0x008) != 0) list.AddRange(Packet(0x53, Words(0x3D, 0x3E, 0x3F, -1 - Version)));
            if((rsw & 0x010) != 0) list.AddRange(Packet(0x54, Words(0x3A, 0x3B, 0x3C, 0x40)));
            if((rsw & 0x200) != 0) list.AddRange(Packet(0x59, Words(0x51, 0x52, 0x53, 0x54)));
            if(list.Count > 0)
            {
                Packets++;
                Send(list.ToArray());
            }
        }

        private static byte[] Packet(byte type, byte[] d)
        {
            var p = new byte[11];
            p[0] = 0x55;
            p[1] = type;
            Array.Copy(d, 0, p, 2, 8);
            byte sum = 0;
            for(var i = 0; i < 10; i++)
            {
                sum += p[i];
            }
            p[10] = sum;
            return p;
        }

        private void Restart()
        {
            var g = ++generation;
            var rate = regs[0x03];
            if(rate == 0x0C)
            {
                PartTime.After(machine, 0.002, () => { if(g == generation) Output(); });
                return;
            }
            if(rate == 0x0D || rate < 1 || rate > 0x0B || rate == 0x0A)
            {
                return;
            }
            var period = 1.0 / Rates[rate];
            Action tick = null;
            tick = () =>
            {
                if(g != generation)
                {
                    return;
                }
                Output();
                PartTime.After(machine, period, tick);
            };
            PartTime.After(machine, period, tick);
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

        private void Factory()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[0x02] = 0x001E;
            regs[0x03] = 0x0006;
            regs[0x04] = 0x0002;
            regs[0x1A] = 0x0050;
        }

        private const int Version = 0x1234;
        private static readonly uint[] Bauds = { 9600, 4800, 9600, 19200, 38400, 57600, 115200, 230400 };
        private static readonly double[] Rates = { 0, 0.2, 0.5, 1, 2, 5, 10, 20, 50, 100, 0, 200 };

        private readonly IMachine machine;
        private readonly IUART uart;
        private readonly List<byte> rx = new List<byte>();
        private readonly ushort[] regs = new ushort[0x80];
        private ushort[] saved;
        private double unlockUntil;
        private int i2cReg, i2cByte, generation;
    }
}
