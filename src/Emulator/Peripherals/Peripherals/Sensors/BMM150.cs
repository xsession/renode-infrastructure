//
// Copyright (c) 2010-2025 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;

using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.Sensor;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Bosch BMM150 3-axis magnetometer on I2C, as Bosch's BMM150 SensorAPI drives it (Arduino_BMI270_BMM150, Zephyr):
    /// CHIP_ID 0x40 = 0x32, DATA 0x42-0x49 (13-bit X/Y, 15-bit Z, 14-bit RHALL with the data-ready bit), power control
    /// 0x4B (soft reset bits self-clear), operation mode 0x4C, the interrupt and repetition registers, and the trim
    /// registers 0x5D-0x71. The trims are chosen so that the SensorAPI compensation (float or fixed point) gives back
    /// <see cref="MagneticFieldX"/>, <see cref="MagneticFieldY"/> and <see cref="MagneticFieldZ"/> in µT: RHALL equals
    /// dig_xyz1, dig_x2 = dig_y2 = -128, dig_z1 = 32768, dig_z2 = 24576, the rest 0; the raw outputs are 16 LSB/µT.
    /// </summary>
    public class BMM150 : II2CPeripheral, ITemperatureSensor
    {
        public BMM150()
        {
            Reset();
        }

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[0x4C] = 0x06;          // sleep mode
            regs[0x51] = 0x04;
            regs[0x52] = 0x0E;
            // trims
            regs[0x64] = unchecked((byte)-128);     // dig_x2
            regs[0x65] = unchecked((byte)-128);     // dig_y2
            Put16(0x68, 24576);                     // dig_z2
            Put16(0x6A, 32768);                     // dig_z1
            Put16(0x6C, Rhall);                     // dig_xyz1
            registerAddress = 0;
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            registerAddress = data[0] & 0x7F;
            for(var i = 1; i < data.Length; i++)
            {
                WriteRegister(registerAddress, data[i]);
                registerAddress = (registerAddress + 1) & 0x7F;
            }
        }

        public byte[] Read(int count)
        {
            var result = new byte[count];
            for(var i = 0; i < count; i++)
            {
                result[i] = ReadRegister(registerAddress);
                registerAddress = (registerAddress + 1) & 0x7F;
            }
            return result;
        }

        public void FinishTransmission()
        {
        }

        public decimal Temperature { get; set; } = 25.0m;

        /// <summary>Field along X in µT.</summary>
        public decimal MagneticFieldX { get; set; } = 20m;

        public decimal MagneticFieldY { get; set; }

        public decimal MagneticFieldZ { get; set; } = -40m;

        private void WriteRegister(int reg, byte value)
        {
            switch(reg)
            {
            case 0x4B:      // power control; soft reset bits 7 and 1
                if((value & 0x82) != 0)
                {
                    Reset();
                    regs[0x4B] = (byte)(value & 0x01);
                    return;
                }
                regs[reg] = (byte)(value & 0x01);
                return;
            case 0x4C:      // op mode: a forced measurement completes at once and returns to sleep
                regs[reg] = (byte)((value & 0x06) == 0x02 ? (value & ~0x06) | 0x06 : value);
                return;
            }
            if(reg >= 0x40 && reg <= 0x4A || reg >= 0x5D)
            {
                return;     // read-only
            }
            regs[reg] = value;
        }

        private byte ReadRegister(int reg)
        {
            switch(reg)
            {
            case 0x40:
                return 0x32;
            case 0x42: return (byte)((Raw(MagneticFieldX, 4095) & 0x1F) << 3);
            case 0x43: return (byte)(Raw(MagneticFieldX, 4095) >> 5);
            case 0x44: return (byte)((Raw(MagneticFieldY, 4095) & 0x1F) << 3);
            case 0x45: return (byte)(Raw(MagneticFieldY, 4095) >> 5);
            case 0x46: return (byte)((Raw(MagneticFieldZ, 16383) & 0x7F) << 1);
            case 0x47: return (byte)(Raw(MagneticFieldZ, 16383) >> 7);
            case 0x48: return (byte)(((Rhall & 0x3F) << 2) | 0x01);    // data ready
            case 0x49: return (byte)(Rhall >> 6);
            }
            return regs[reg];
        }

        // 16 LSB/µT, clamped short of the overflow codes (-4096 for X/Y, -16384 for Z)
        private static int Raw(decimal microtesla, int limit) =>
            (int)Math.Max(-limit, Math.Min(limit, Math.Round(microtesla * 16m)));

        private void Put16(int reg, int value)
        {
            regs[reg] = (byte)value;
            regs[reg + 1] = (byte)(value >> 8);
        }

        private const int Rhall = 8192;

        private readonly byte[] regs = new byte[0x80];
        private int registerAddress;
    }
}
