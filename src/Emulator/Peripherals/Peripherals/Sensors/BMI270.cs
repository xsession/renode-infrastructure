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
    /// Bosch BMI270 6-axis IMU on I2C (chip ID 0x24), as Bosch's BMI270 SensorAPI drives it (Arduino_BMI270_BMM150,
    /// Zephyr): STATUS 0x03 (command ready, data ready), accelerometer 0x0C-0x11 and gyroscope 0x12-0x17 following
    /// <see cref="AccelerationX"/>... (g) and <see cref="AngularRateX"/>... (°/s) at the ranges in ACC_RANGE 0x41 and
    /// GYR_RANGE 0x43, SENSORTIME 0x18-0x1A, INT_STATUS_1 0x1D (data ready), INTERNAL_STATUS 0x21 (initialised once
    /// INIT_CTRL 0x59 is set after the configuration upload), TEMPERATURE 0x22-0x23 (<see cref="Temperature"/>, °C).
    /// The configuration file written in bursts to INIT_DATA 0x5E is accepted (the address does not advance there);
    /// CMD 0x7E = 0xB6 is the soft reset. Other registers read back what was written; a burst auto-increments.
    /// </summary>
    public class BMI270 : II2CPeripheral, ITemperatureSensor
    {
        public BMI270()
        {
            Reset();
        }

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[0x00] = 0x24;
            regs[0x40] = 0xA8;      // ACC_CONF
            regs[0x41] = 0x02;      // ACC_RANGE ±8 g
            regs[0x42] = 0xA9;      // GYR_CONF
            regs[0x43] = 0x00;      // GYR_RANGE ±2000 °/s
            regs[0x7C] = 0x03;      // PWR_CONF: advanced power save
            registerAddress = 0;
            configBytes = 0;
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
                if(registerAddress != InitData)
                {
                    registerAddress = (registerAddress + 1) & 0x7F;
                }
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

        public decimal AccelerationX { get; set; }

        public decimal AccelerationY { get; set; }

        public decimal AccelerationZ { get; set; } = 1.0m;

        public decimal AngularRateX { get; set; }

        public decimal AngularRateY { get; set; }

        public decimal AngularRateZ { get; set; }

        /// <summary>Bytes of the configuration file uploaded through INIT_DATA.</summary>
        public int ConfigBytes => configBytes;

        private void WriteRegister(int reg, byte value)
        {
            switch(reg)
            {
            case 0x7E:      // CMD
                if(value == 0xB6)
                {
                    Reset();
                }
                return;
            case InitData:
                configBytes++;
                return;
            case 0x59:      // INIT_CTRL: 1 after the upload starts the feature engine
                regs[reg] = value;
                if((value & 1) != 0)
                {
                    regs[0x21] = 0x01;      // INTERNAL_STATUS: init_ok
                }
                return;
            case 0x00: case 0x02: case 0x03: case 0x21:
                return;     // read-only
            }
            regs[reg] = value;
        }

        private byte ReadRegister(int reg)
        {
            switch(reg)
            {
            case 0x03:      // STATUS: drdy_acc, drdy_gyr, cmd_rdy
                return 0xD0;
            case 0x1D:      // INT_STATUS_1: acc and gyr data ready
                return 0xC0;
            case 0x18: case 0x19: case 0x1A:
            {
                sensorTime += 1;
                return (byte)(sensorTime >> (8 * (reg - 0x18)));
            }
            case 0x22: case 0x23:
            {
                var raw = Clamp((Temperature - 23m) * 512m);
                return (byte)(reg == 0x22 ? raw : raw >> 8);
            }
            }
            if(reg >= 0x0C && reg <= 0x17)
            {
                var axis = (reg - 0x0C) / 2 % 3;
                int raw;
                if(reg < 0x12)
                {
                    var lsbPerG = 16384m / (1 << (regs[0x41] & 3));
                    raw = Clamp((axis == 0 ? AccelerationX : axis == 1 ? AccelerationY : AccelerationZ) * lsbPerG);
                }
                else
                {
                    var lsbPerDps = 32768m / (2000m / (1 << Math.Min(regs[0x43] & 7, 4)));
                    raw = Clamp((axis == 0 ? AngularRateX : axis == 1 ? AngularRateY : AngularRateZ) * lsbPerDps);
                }
                return (byte)((reg & 1) == 0 ? raw : raw >> 8);
            }
            return regs[reg];
        }

        private static int Clamp(decimal v) => (int)Math.Max(short.MinValue, Math.Min(short.MaxValue, Math.Round(v)));

        private const int InitData = 0x5E;

        private readonly byte[] regs = new byte[0x80];
        private int registerAddress;
        private int configBytes;
        private uint sensorTime;
    }
}
