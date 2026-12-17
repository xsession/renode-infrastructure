//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.Sensors;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// QST QMC5883L 3-axis magnetometer (I2C 0x0D; sold as "GY-271 HMC5883L" modules). Registers: data X, Y, Z
    /// 00-05 (LSB first), status 06 (DRDY, OVL, DOR; reading data clears DRDY), temperature 07-08, control 1 09
    /// (mode standby/continuous, ODR, RNG ±2/±8 G, OSR), control 2 0A (SOFT_RST, ROL_PNT, INT_ENB), SET/RESET
    /// period 0B, chip ID 0D = 0xFF. Sensitivity 12000 LSB/G (±2 G) or 3000 LSB/G (±8 G); the field is
    /// <see cref="FieldX"/>.. in gauss.
    /// </summary>
    [Chip("QMC5883L", 0x0D)]
    public class QMC5883L : II2CPeripheral
    {
        public QMC5883L(IMachine machine)
        {
            Reset();
        }

        [Measures("G", -8, 8)] public double FieldX { get; set; } = 0.2;
        [Measures("G", -8, 8)] public double FieldY { get; set; }
        [Measures("G", -8, 8)] public double FieldZ { get; set; } = -0.4;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[0x0D] = 0xFF;
            pointer = 0;
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            pointer = data[0];
            for(var i = 1; i < data.Length; i++)
            {
                var r = pointer++;
                if(r == 0x0A && (data[i] & 0x80) != 0)
                {
                    Reset();
                    continue;
                }
                if(r >= 0x09 && r <= 0x0B)
                {
                    regs[r] = data[i];
                }
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                if(pointer == 0x00)
                {
                    Sample();
                }
                r[i] = pointer == 0x06 ? Status() : regs[pointer];
                if(pointer <= 0x05 && pointer == 0x05)
                {
                    regs[0x06] = 0;     // DRDY cleared once the data were read
                }
                pointer = (byte)((regs[0x0A] & 0x40) != 0 && pointer >= 0x06 ? 0 : pointer + 1);
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        private byte Status() => (byte)((regs[0x09] & 3) == 1 ? 0x01 : 0x00);

        private void Sample()
        {
            var scale = ((regs[0x09] >> 4) & 3) == 1 ? 3000.0 : 12000.0;
            void Put(int a, double v)
            {
                var raw = (short)Math.Max(short.MinValue, Math.Min(short.MaxValue, Math.Round(v * scale)));
                regs[a] = (byte)raw;
                regs[a + 1] = (byte)(raw >> 8);
            }
            if((regs[0x09] & 3) != 1)
            {
                return;     // standby: data registers hold the last sample
            }
            Put(0, FieldX);
            Put(2, FieldY);
            Put(4, FieldZ);
            var t = (short)Math.Round(Temperature * 100);
            regs[7] = (byte)t;
            regs[8] = (byte)(t >> 8);
        }

        private readonly byte[] regs = new byte[16];
        private byte pointer;
    }

    /// <summary>
    /// Honeywell HMC5883L 3-axis magnetometer (I2C 0x1E). Registers: configuration A 00 (averaging, rate,
    /// measurement mode), B 01 (gain: 1370/1090/820/660/440/390/330/230 LSB/G), mode 02 (continuous, single,
    /// idle), data X, Z, Y 03-08 (big-endian; -4096 on overflow), status 09 (RDY), identification 0A-0C = "H43".
    /// The register pointer auto-increments and wraps from 0x0C to 0x00 (and from 0x08 to 0x03 when reading
    /// data). The field is <see cref="FieldX"/>.. in gauss.
    /// </summary>
    [Chip("HMC5883L", 0x1E)]
    public class HMC5883L : II2CPeripheral
    {
        public HMC5883L(IMachine machine)
        {
            Reset();
        }

        [Measures("G", -8, 8)] public double FieldX { get; set; } = 0.2;
        [Measures("G", -8, 8)] public double FieldY { get; set; }
        [Measures("G", -8, 8)] public double FieldZ { get; set; } = -0.4;

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[0] = 0x10;
            regs[1] = 0x20;
            regs[2] = 0x01;
            regs[9] = 0x00;
            regs[10] = (byte)'H';
            regs[11] = (byte)'4';
            regs[12] = (byte)'3';
            pointer = 0;
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            pointer = data[0];
            for(var i = 1; i < data.Length; i++)
            {
                var r = pointer;
                pointer = (byte)(pointer >= 12 ? 0 : pointer + 1);
                if(r <= 2)
                {
                    regs[r] = data[i];
                }
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                if(pointer == 3)
                {
                    Sample();
                }
                r[i] = pointer == 9 ? (byte)((regs[2] & 3) <= 1 ? 1 : 0) : regs[pointer];
                pointer = (byte)(pointer == 8 ? 3 : pointer >= 12 ? 0 : pointer + 1);
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        private void Sample()
        {
            var gains = new[] { 1370.0, 1090, 820, 660, 440, 390, 330, 230 };
            var gain = gains[(regs[1] >> 5) & 7];
            void Put(int a, double v)
            {
                var raw = (int)Math.Round(v * gain);
                if(raw < -2048 || raw > 2047)
                {
                    raw = -4096;
                }
                regs[a] = (byte)(raw >> 8);
                regs[a + 1] = (byte)raw;
            }
            Put(3, FieldX);
            Put(5, FieldZ);
            Put(7, FieldY);
            if((regs[2] & 3) == 1)
            {
                regs[2] = (byte)((regs[2] & ~3) | 3);   // single measurement done: idle
            }
        }

        private readonly byte[] regs = new byte[13];
        private byte pointer;
    }
}
