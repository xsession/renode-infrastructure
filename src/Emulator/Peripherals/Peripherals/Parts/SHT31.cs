//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.Sensors;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Sensirion SHT30/SHT31/SHT35 humidity and temperature sensor, I2C 0x44 (ADDR low) or 0x45. 16-bit commands:
    /// single shot 2400/240B/2416 (no clock stretching) and 2C06/2C0D/2C10 (stretching), periodic 2032-2737 with
    /// fetch E000, break 3093, soft reset 30A2, heater 306D/3066, status F32D, clear status 3041. A measurement
    /// takes 15 ms (high repeatability), then six bytes: T MSB, LSB, CRC, RH MSB, LSB, CRC with CRC-8 (0x31,
    /// init 0xFF). T = -45 + 175·raw/65535 °C, RH = 100·raw/65535 %. Before data are ready reads are not
    /// acknowledged in the real part; here they return 0xFF.
    /// </summary>
    [Chip("SHT30", 0x44)]
    [Chip("SHT31", 0x44)]
    [Chip("SHT35", 0x44)]
    public class SHT31 : II2CPeripheral
    {
        public SHT31(IMachine machine)
        {
            this.machine = machine;
            Reset();
        }

        [Measures("degC", -40, 125)] public double Temperature { get; set; } = 24.0;
        [Measures("%", 0, 100)] public double Humidity { get; set; } = 40.0;
        public bool Heater => (status & 0x2000) != 0;

        public void Reset()
        {
            output.Clear();
            status = 0x8010;
            readyAt = -1;
            periodic = false;
        }

        public void Write(byte[] data)
        {
            if(data.Length < 2)
            {
                return;
            }
            var cmd = (data[0] << 8) | data[1];
            var now = PartTime.Now(machine);
            output.Clear();
            switch(cmd)
            {
            case 0x2400: case 0x240B: case 0x2416: case 0x2C06: case 0x2C0D: case 0x2C10:
                readyAt = now + 0.0155;
                periodic = false;
                break;
            case 0xE000:
                if(periodic)
                {
                    Measure();
                }
                break;
            case 0x3093: periodic = false; break;
            case 0x30A2: Reset(); break;
            case 0x306D: status |= 0x2000; break;
            case 0x3066: status &= 0xDFFF; break;
            case 0xF32D: Put((ushort)status); break;
            case 0x3041: status &= 0x6000; break;
            default:
                if((cmd & 0xF000) == 0x2000)
                {
                    periodic = true;    // periodic acquisition: data are always fresh
                }
                break;
            }
        }

        public byte[] Read(int count = 1)
        {
            if(readyAt >= 0 && output.Count == 0)
            {
                if(PartTime.Now(machine) >= readyAt)
                {
                    Measure();
                    readyAt = -1;
                }
            }
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = output.Count > 0 ? output.Dequeue() : (byte)0xFF;
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        private void Measure()
        {
            var t = (ushort)Math.Round(Math.Max(0, Math.Min(65535, (Temperature + 45) / 175 * 65535)));
            var h = (ushort)Math.Round(Math.Max(0, Math.Min(65535, Humidity / 100 * 65535)));
            output.Clear();
            Put(t);
            Put(h);
        }

        private void Put(ushort v)
        {
            var b = new[] { (byte)(v >> 8), (byte)v };
            output.Enqueue(b[0]);
            output.Enqueue(b[1]);
            output.Enqueue(Crc(b));
        }

        private static byte Crc(byte[] data)
        {
            byte crc = 0xFF;
            foreach(var b in data)
            {
                crc ^= b;
                for(var i = 0; i < 8; i++)
                {
                    crc = (byte)((crc & 0x80) != 0 ? (crc << 1) ^ 0x31 : crc << 1);
                }
            }
            return crc;
        }

        private readonly IMachine machine;
        private readonly Queue<byte> output = new Queue<byte>();
        private int status;
        private double readyAt;
        private bool periodic;
    }
}
