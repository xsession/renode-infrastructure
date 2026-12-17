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
    /// InvenSense MPU-6050 6-axis IMU (GY-521 module) on I2C at 0x68 (AD0 low) or 0x69. Register file as in the
    /// register map rev 4.2: SMPLRT_DIV 19, CONFIG 1A, GYRO_CONFIG 1B (FS_SEL ±250/500/1000/2000 °/s), ACCEL_CONFIG
    /// 1C (AFS_SEL ±2/4/8/16 g), INT_PIN_CFG 37, INT_ENABLE 38, INT_STATUS 3A (DATA_RDY), ACCEL/TEMP/GYRO data
    /// 3B-48 (big-endian), SIGNAL_PATH_RESET 68, USER_CTRL 6A, PWR_MGMT_1 6B (DEVICE_RESET self-clears, SLEEP
    /// set after reset: data read 0 while asleep), PWR_MGMT_2 6C, WHO_AM_I 75 = 0x68. Data come from
    /// <see cref="AccelX"/>.. (g), <see cref="GyroX"/>.. (°/s) and <see cref="Temperature"/> (°C, raw = (T - 36.53)·340).
    /// </summary>
    [Chip("MPU6050", 0x68)]
    public class MPU6050 : II2CPeripheral
    {
        public MPU6050(IMachine machine)
        {
            Reset();
        }

        [Measures("g", -16, 16)] public double AccelX { get; set; }
        [Measures("g", -16, 16)] public double AccelY { get; set; }
        [Measures("g", -16, 16)] public double AccelZ { get; set; } = 1.0;
        [Measures("deg/s", -2000, 2000)] public double GyroX { get; set; }
        [Measures("deg/s", -2000, 2000)] public double GyroY { get; set; }
        [Measures("deg/s", -2000, 2000)] public double GyroZ { get; set; }
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25.0;

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[0x6B] = 0x40;  // SLEEP
            regs[0x75] = 0x68;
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
                WriteRegister(pointer++, data[i]);
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = ReadRegister(pointer++);
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        private void WriteRegister(byte reg, byte value)
        {
            switch(reg)
            {
            case 0x6B:
                if((value & 0x80) != 0)
                {
                    Reset();    // DEVICE_RESET: registers to defaults, the bit reads back 0
                    return;
                }
                regs[0x6B] = value;
                break;
            case 0x68:
            case 0x3A:
            case 0x75:
                break;      // SIGNAL_PATH_RESET is write-only; status and ID read-only
            default:
                if(reg < 0x3B || reg > 0x60)
                {
                    regs[reg] = value;
                }
                break;
            }
        }

        private byte ReadRegister(byte reg)
        {
            if(reg == 0x3A)
            {
                return (byte)((regs[0x6B] & 0x40) == 0 ? 0x01 : 0x00);
            }
            if(reg >= 0x3B && reg <= 0x48)
            {
                if(reg == 0x3B || reg == 0x41 || reg == 0x43 || reg == 0x45 || reg == 0x47)
                {
                    Latch();
                }
                return sample[reg - 0x3B];
            }
            return regs[reg];
        }

        // data registers are latched together when the burst read starts at ACCEL_XOUT_H
        private void Latch()
        {
            if((regs[0x6B] & 0x40) != 0)
            {
                Array.Clear(sample, 0, sample.Length);
                return;
            }
            var aScale = 16384.0 / (1 << ((regs[0x1C] >> 3) & 3));
            var gScale = 131.0 / (1 << ((regs[0x1B] >> 3) & 3));
            Put(0, AccelX * aScale);
            Put(2, AccelY * aScale);
            Put(4, AccelZ * aScale);
            Put(6, (Temperature - 36.53) * 340);
            Put(8, GyroX * gScale);
            Put(10, GyroY * gScale);
            Put(12, GyroZ * gScale);
        }

        private void Put(int offset, double v)
        {
            var raw = (short)Math.Max(short.MinValue, Math.Min(short.MaxValue, Math.Round(v)));
            sample[offset] = (byte)(raw >> 8);
            sample[offset + 1] = (byte)raw;
        }

        private readonly byte[] regs = new byte[256];
        private readonly byte[] sample = new byte[14];
        private byte pointer;
    }
}
