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
    /// ST LSM303AGR accelerometer half, on I2C at 0x19 (X-NUCLEO-IKS01A2): WHO_AM_I_A 0x0F = 0x33, TEMP_CFG_REG_A 0x1F,
    /// CTRL_REG1-6_A 0x20-0x25 (ODR, LPen; CTRL_REG4_A FS ±2/4/8/16 g and HR), STATUS_REG_A 0x27 (ZYXDA while running),
    /// OUT_X/Y/Z 0x28-0x2D left-justified: 8 bits in low-power mode (16/32/64/192 mg per digit), 10 bits in normal mode
    /// (4/8/16/48 mg), 12 bits in high-resolution mode (1/2/4/12 mg), and OUT_TEMP_A 0x0C-0x0D (the difference from
    /// 25 °C, 8 bits in the high byte). The outputs follow <see cref="AccelX"/>.. (g) and <see cref="Temperature"/>
    /// (°C) when read. A sub-address with bit 7 set auto-increments.
    /// </summary>
    [Chip("LSM303AGR_Accelerometer", 0x19)]
    public class LSM303AGR_Accel : II2CPeripheral
    {
        public LSM303AGR_Accel(IMachine machine)
        {
            Reset();
        }

        [Measures("g", -16, 16)] public double AccelX { get; set; }

        [Measures("g", -16, 16)] public double AccelY { get; set; }

        [Measures("g", -16, 16)] public double AccelZ { get; set; } = 1.0;

        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[0x20] = 0x07;                  // CTRL_REG1_A: power-down, X/Y/Z enabled
            pointer = 0;
            increment = false;
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            pointer = (byte)(data[0] & 0x7F);
            increment = (data[0] & 0x80) != 0;
            for(var i = 1; i < data.Length; i++)
            {
                WriteRegister(pointer, data[i]);
                Next();
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = ReadRegister(pointer);
                Next();
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        private void Next()
        {
            if(increment)
            {
                pointer = (byte)((pointer + 1) & 0x7F);
            }
        }

        private bool Running => (regs[0x20] >> 4) != 0;

        private void WriteRegister(byte reg, byte value)
        {
            switch(reg)
            {
            case 0x1E: case 0x1F: case 0x20: case 0x21: case 0x22: case 0x23: case 0x24: case 0x25:
            case 0x2E: case 0x30: case 0x32: case 0x33: case 0x34: case 0x36: case 0x37:
            case 0x38: case 0x3A: case 0x3B: case 0x3C: case 0x3D: case 0x3E: case 0x3F:
                regs[reg] = reg == 0x24 ? (byte)(value & 0x7F) : value;     // BOOT completes at once
                break;
            }
        }

        private byte ReadRegister(byte reg)
        {
            switch(reg)
            {
            case 0x0F:
                return 0x33;
            case 0x07:                          // STATUS_REG_AUX_A: TDA
                return (byte)((regs[0x1F] & 0xC0) == 0xC0 ? 0x04 : 0x00);
            case 0x0C:
                return 0;
            case 0x0D:
                return (byte)(sbyte)Math.Max(-128, Math.Min(127, Math.Round(Temperature - 25)));
            case 0x27:
                return (byte)(Running ? 0x0F : 0x00);
            case 0x28: case 0x29: case 0x2A: case 0x2B: case 0x2C: case 0x2D:
            {
                var g = reg < 0x2A ? AccelX : reg < 0x2C ? AccelY : AccelZ;
                var raw = Output(g);
                return (byte)((reg & 1) == 0 ? raw : raw >> 8);
            }
            }
            return regs[reg];
        }

        /// <summary>The left-justified 16-bit output for <paramref name="g"/> in the current mode and range.</summary>
        private int Output(double g)
        {
            var fs = (regs[0x23] >> 4) & 3;
            var lowPower = (regs[0x20] & 0x08) != 0;
            var highResolution = (regs[0x23] & 0x08) != 0 && !lowPower;
            int bits;
            double mgPerDigit;
            var lp = new[] { 16.0, 32.0, 64.0, 192.0 };
            var normal = new[] { 4.0, 8.0, 16.0, 48.0 };
            var hr = new[] { 1.0, 2.0, 4.0, 12.0 };
            if(lowPower)
            {
                bits = 8;
                mgPerDigit = lp[fs];
            }
            else if(highResolution)
            {
                bits = 12;
                mgPerDigit = hr[fs];
            }
            else
            {
                bits = 10;
                mgPerDigit = normal[fs];
            }
            var limit = (1 << (bits - 1)) - 1;
            var digits = (int)Math.Max(-limit - 1, Math.Min(limit, Math.Round(g * 1000 / mgPerDigit)));
            return (digits << (16 - bits)) & 0xFFFF;
        }

        private readonly byte[] regs = new byte[0x80];
        private byte pointer;
        private bool increment;
    }

    /// <summary>
    /// ST LSM303AGR magnetometer half, on I2C at 0x1E: WHO_AM_I_M 0x4F = 0x40, OFFSET 0x45-0x4A, CFG_REG_A/B/C_M
    /// 0x60-0x62 (MD: continuous, single, idle), INT_CTRL 0x63, STATUS_REG_M 0x67 (Zyxda once measuring), OUTX/Y/Z
    /// 0x68-0x6D at 1.5 mgauss per digit, minus the hard-iron offsets. The outputs follow <see cref="FieldX"/>.. (gauss)
    /// when read; a single measurement returns to idle. The address auto-increments.
    /// </summary>
    [Chip("LSM303AGR_Magnetic", 0x1E)]
    public class LSM303AGR_Mag : II2CPeripheral
    {
        public LSM303AGR_Mag(IMachine machine)
        {
            Reset();
        }

        [Measures("G", -49, 49)] public double FieldX { get; set; } = 0.2;

        [Measures("G", -49, 49)] public double FieldY { get; set; }

        [Measures("G", -49, 49)] public double FieldZ { get; set; } = -0.4;

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[0x60] = 0x03;                  // CFG_REG_A_M: idle
            pointer = 0;
            measured = false;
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
                WriteRegister(pointer, data[i]);
                pointer++;
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = ReadRegister(pointer);
                pointer++;
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        private void WriteRegister(byte reg, byte value)
        {
            if(reg >= 0x45 && reg <= 0x4A || reg >= 0x60 && reg <= 0x64)
            {
                if(reg == 0x60)
                {
                    value &= 0x9F;              // SOFT_RST and REBOOT complete at once
                    if((value & 3) == 1)
                    {
                        measured = true;        // single measurement: done at once, then idle
                        value |= 3;
                    }
                    else if((value & 3) == 0)
                    {
                        measured = true;
                    }
                }
                regs[reg] = value;
            }
        }

        private byte ReadRegister(byte reg)
        {
            switch(reg)
            {
            case 0x4F:
                return 0x40;
            case 0x67:
                return (byte)(measured ? 0x0F : 0x00);
            case 0x68: case 0x69: case 0x6A: case 0x6B: case 0x6C: case 0x6D:
            {
                var axis = (reg - 0x68) / 2;
                var field = axis == 0 ? FieldX : axis == 1 ? FieldY : FieldZ;
                var offset = (short)(regs[0x45 + 2 * axis] | regs[0x46 + 2 * axis] << 8);
                var raw = (int)Math.Max(short.MinValue, Math.Min(short.MaxValue, Math.Round(field * 1000 / 1.5) - offset));
                return (byte)((reg & 1) == 0 ? raw : raw >> 8);
            }
            }
            return regs[reg];
        }

        private readonly byte[] regs = new byte[0x100];
        private byte pointer;
        private bool measured;
    }

    /// <summary>
    /// ST LPS22HB pressure sensor on I2C at 0x5D (0x5C with SA0 low): WHO_AM_I 0x0F = 0xB1, CTRL_REG1-3 0x10-0x12
    /// (ODR; IF_ADD_INC, set from reset; ONE_SHOT and SWRESET complete at once), STATUS 0x27 (P_DA, T_DA after a
    /// measurement or while running), PRESS_OUT 0x28-0x2A (4096 LSB/hPa) and TEMP_OUT 0x2B-0x2C (100 LSB/°C), following
    /// <see cref="Pressure"/> (hPa) and <see cref="Temperature"/> (°C) when read.
    /// </summary>
    public class LPS22HB : II2CPeripheral
    {
        public LPS22HB(IMachine machine)
        {
            Reset();
        }

        public double Pressure { get; set; } = 1013.25;

        public double Temperature { get; set; } = 25;

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[0x11] = 0x10;                  // CTRL_REG2: IF_ADD_INC
            pointer = 0;
            measured = false;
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
                WriteRegister(pointer, data[i]);
                Next();
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = ReadRegister(pointer);
                Next();
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        private void Next()
        {
            if((regs[0x11] & 0x10) != 0)
            {
                pointer++;
            }
        }

        private void WriteRegister(byte reg, byte value)
        {
            switch(reg)
            {
            case 0x0B: case 0x0C: case 0x0D: case 0x10: case 0x12: case 0x14: case 0x15: case 0x16:
            case 0x18: case 0x19:
                regs[reg] = value;
                break;
            case 0x11:
                if((value & 0x04) != 0)
                {
                    Reset();
                    return;
                }
                if((value & 0x01) != 0)
                {
                    measured = true;
                }
                regs[reg] = (byte)(value & 0xFA);
                break;
            }
        }

        private byte ReadRegister(byte reg)
        {
            switch(reg)
            {
            case 0x0F:
                return 0xB1;
            case 0x27:
                return (byte)(measured || (regs[0x10] & 0x70) != 0 ? 0x03 : 0x00);
            case 0x28: case 0x29: case 0x2A:
            {
                var raw = (int)Math.Round(Pressure * 4096);
                return (byte)(raw >> (8 * (reg - 0x28)));
            }
            case 0x2B: case 0x2C:
            {
                var raw = (int)Math.Max(short.MinValue, Math.Min(short.MaxValue, Math.Round(Temperature * 100)));
                return (byte)(reg == 0x2B ? raw : raw >> 8);
            }
            }
            return regs[reg];
        }

        private readonly byte[] regs = new byte[0x100];
        private byte pointer;
        private bool measured;
    }
}
