//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Peripherals.Sensors;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// ST LSM6DS-family 6-axis IMU on I2C at 0x6A (SA0 low) or 0x6B, or on SPI (Uno WiFi Rev2): <c>model</c> "LSM6DSOX" (Nano RP2040 Connect,
    /// WHO_AM_I 0x6C), "LSM6DS3" (Nano 33 IoT, 0x69), "LSM6DSL" (0x6A) or "LSM6DSO" (0x6C). The register map the
    /// three share: WHO_AM_I 0F, CTRL1_XL 10 (ODR_XL, FS_XL ±2/16/4/8 g), CTRL2_G 11 (ODR_G, FS_G 250-2000 dps,
    /// FS_125), CTRL3_C 12 (BOOT, BDU, IF_INC: register auto-increment, on after reset; SW_RESET self-clears),
    /// CTRL4_C-CTRL10_C storage, STATUS_REG 1E (XLDA, GDA, TDA while the sensor's ODR is not 0), OUT_TEMP 20-21,
    /// gyro 22-27 and accelerometer 28-2D (little-endian). Data come from <see cref="AccelX"/>.. (g),
    /// <see cref="GyroX"/>.. (dps) and <see cref="Temperature"/> (°C; 256 LSB/°C from 25 °C, 16 LSB/°C on the
    /// LSM6DS3); a sensor powered down (ODR 0) reads 0. Other registers (FIFO, interrupts, embedded functions) are
    /// storage.
    /// </summary>
    [Chip("LSM6DSOX", 0x6A, "model=LSM6DSOX")]
    [Chip("LSM6DS3", 0x6A, "model=LSM6DS3")]
    [Chip("LSM6DSL", 0x6A, "model=LSM6DSL")]
    [Chip("LSM6DSO", 0x6A, "model=LSM6DSO")]
    public class LSM6DS : II2CPeripheral, ISPIPeripheral
    {
        public LSM6DS(IMachine machine, string model = "LSM6DSOX")
        {
            this.model = model.ToUpperInvariant();
            switch(this.model)
            {
            case "LSM6DS3":
                whoAmI = 0x69;
                break;
            case "LSM6DSL":
                whoAmI = 0x6A;
                break;
            case "LSM6DSO":
            case "LSM6DSOX":
                whoAmI = 0x6C;
                break;
            default:
                throw new ArgumentException("model must be LSM6DSOX, LSM6DSO, LSM6DSL or LSM6DS3");
            }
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
            regs[0x12] = 0x04;      // CTRL3_C: IF_INC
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

        /// <summary>SPI (4-wire, as on the Uno WiFi Rev2): the first byte is the register address with bit 7 set for a
        /// read; the following bytes are read or written with the address advancing as over I2C.</summary>
        public byte Transmit(byte data)
        {
            if(!spiAddressed)
            {
                spiAddressed = true;
                spiRead = (data & 0x80) != 0;
                pointer = (byte)(data & 0x7F);
                return 0xFF;
            }
            if(spiRead)
            {
                var r = ReadRegister(pointer);
                Next();
                return r;
            }
            WriteRegister(pointer, data);
            Next();
            return 0xFF;
        }

        public void FinishTransmission()
        {
            spiAddressed = false;
        }

        private void Next()
        {
            if((regs[0x12] & 0x04) != 0)
            {
                pointer++;
            }
        }

        private void WriteRegister(byte reg, byte value)
        {
            switch(reg)
            {
            case 0x12:
                if((value & 0x01) != 0)
                {
                    Reset();        // SW_RESET: back to defaults, the bit reads 0
                    return;
                }
                regs[reg] = (byte)(value & 0x7F);       // BOOT completes at once
                return;
            case 0x0F:
            case 0x1E:
                return;     // read-only
            }
            if(reg >= 0x20 && reg <= 0x2D)
            {
                return;     // output registers
            }
            regs[reg] = value;
        }

        private byte ReadRegister(byte reg)
        {
            if(reg == 0x0F)
            {
                return whoAmI;
            }
            if(reg == 0x1E)
            {
                var s = 0;
                if(AccelOn)
                {
                    s |= 0x05;      // XLDA, TDA
                }
                if(GyroOn)
                {
                    s |= 0x06;      // GDA, TDA
                }
                return (byte)s;
            }
            if(reg >= 0x20 && reg <= 0x2D)
            {
                if(reg == 0x20 || reg == 0x22 || reg == 0x28)
                {
                    Latch();
                }
                return sample[reg - 0x20];
            }
            return regs[reg];
        }

        private bool AccelOn => (regs[0x10] & 0xF0) != 0;

        private bool GyroOn => (regs[0x11] & 0xF0) != 0;

        // the output registers are latched when a read starts at the first byte of a block
        private void Latch()
        {
            Array.Clear(sample, 0, sample.Length);
            if(AccelOn || GyroOn)
            {
                var perDegree = model == "LSM6DS3" ? 16.0 : 256.0;
                Put(0, (Temperature - 25.0) * perDegree);
            }
            if(GyroOn)
            {
                var fs = (regs[0x11] >> 2) & 3;
                var mdps = new[] { 8.75, 17.5, 35.0, 70.0 }[fs];
                if((regs[0x11] & 0x02) != 0)
                {
                    mdps = 4.375;       // FS_125
                }
                Put(2, GyroX * 1000 / mdps);
                Put(4, GyroY * 1000 / mdps);
                Put(6, GyroZ * 1000 / mdps);
            }
            if(AccelOn)
            {
                var fs = (regs[0x10] >> 2) & 3;
                var mg = new[] { 0.061, 0.488, 0.122, 0.244 }[fs];
                Put(8, AccelX * 1000 / mg);
                Put(10, AccelY * 1000 / mg);
                Put(12, AccelZ * 1000 / mg);
            }
        }

        private void Put(int offset, double v)
        {
            var raw = (short)Math.Max(short.MinValue, Math.Min(short.MaxValue, Math.Round(v)));
            sample[offset] = (byte)raw;
            sample[offset + 1] = (byte)(raw >> 8);
        }

        private readonly string model;
        private readonly byte whoAmI;
        private readonly byte[] regs = new byte[256];
        private readonly byte[] sample = new byte[14];
        private byte pointer;
        private bool spiAddressed, spiRead;
    }
}
