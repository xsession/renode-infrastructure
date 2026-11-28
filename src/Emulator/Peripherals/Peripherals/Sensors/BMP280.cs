//
// Copyright (c) 2010-2025 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;

using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Peripherals.Sensor;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Bosch BMP280 pressure/temperature sensor (BST-BMP280-DS001) on I2C or SPI (4-wire; address byte bit 7 = read,
    /// writes address the register with bit 7 cleared). Chip ID 0x58, soft reset 0xB6, trimming parameters
    /// (the datasheet's example set) at 0x88-0x9F, ctrl_meas/config/status, and pressure/temperature results that
    /// the datasheet's compensation formulas turn back into <see cref="Pressure"/> (Pa) and
    /// <see cref="Temperature"/> (°C): the raw values are found by inverting those formulas. Results update in normal
    /// and forced mode; sleep mode keeps the last ones.
    /// </summary>
    public class BMP280 : II2CPeripheral, ISPIPeripheral, ITemperatureSensor
    {
        public BMP280()
        {
            Reset();
        }

        public void Reset()
        {
            Array.Clear(registers, 0, registers.Length);
            registers[ChipId] = 0x58;
            var trim = new int[] { T1, T2, T3, P1, P2, P3, P4, P5, P6, P7, P8, P9 };
            for(var i = 0; i < trim.Length; i++)
            {
                registers[0x88 + 2 * i] = (byte)(trim[i] & 0xFF);
                registers[0x89 + 2 * i] = (byte)((trim[i] >> 8) & 0xFF);
            }
            // results read 0x80000 until the first measurement
            registers[PressMsb] = 0x80;
            registers[TempMsb] = 0x80;
            address = 0;
            spiPhase = 0;
        }

        public decimal Temperature { get; set; } = 25.0m;

        /// <summary>Pressure in Pa.</summary>
        public decimal Pressure { get; set; } = 101325m;

        // I2C
        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            address = data[0];
            for(var i = 1; i < data.Length; i++)
            {
                WriteRegister(address++, data[i]);
            }
        }

        public byte[] Read(int count = 1)
        {
            var result = new byte[count];
            for(var i = 0; i < count; i++)
            {
                result[i] = ReadRegister(address++);
            }
            return result;
        }

        // SPI
        public byte Transmit(byte data)
        {
            if(spiPhase == 0)
            {
                spiReading = (data & 0x80) != 0;
                address = data | 0x80;
                spiPhase = 1;
                return 0xFF;
            }
            if(spiReading)
            {
                return ReadRegister(address++);
            }
            // multi-byte SPI writes are pairs of (address with bit 7 clear, data)
            if(spiPhase == 1)
            {
                WriteRegister(address, data);
                spiPhase = 2;
            }
            else
            {
                address = data | 0x80;
                spiPhase = 1;
            }
            return 0xFF;
        }

        public void FinishTransmission()
        {
            spiPhase = 0;
        }

        private byte ReadRegister(int register)
        {
            register &= 0xFF;
            if(register == PressMsb && (registers[CtrlMeas] & 0x03) != 0)
            {
                Measure();
                if((registers[CtrlMeas] & 0x03) != 3)
                {
                    // forced mode: one measurement, then back to sleep
                    registers[CtrlMeas] &= 0xFC;
                }
            }
            return registers[register];
        }

        private void WriteRegister(int register, byte value)
        {
            register &= 0xFF;
            switch(register)
            {
            case ResetRegister:
                if(value == 0xB6)
                {
                    Reset();
                }
                break;
            case CtrlMeas:
                registers[CtrlMeas] = value;
                if((value & 0x03) != 0)
                {
                    Measure();
                }
                break;
            case Config:
                registers[Config] = value;
                break;
            default:
                this.Log(LogLevel.Debug, "Write 0x{0:X2} to read-only register 0x{1:X2}", value, register);
                break;
            }
        }

        private void Measure()
        {
            var adcT = FindTemperatureRaw((double)Temperature, out var tFine);
            var adcP = FindPressureRaw((double)Pressure, tFine);
            // an oversampling setting of 0 skips the measurement (output 0x80000)
            if(((registers[CtrlMeas] >> 5) & 0x07) == 0)
            {
                adcT = 0x80000;
            }
            if(((registers[CtrlMeas] >> 2) & 0x07) == 0)
            {
                adcP = 0x80000;
            }
            Put20(TempMsb, adcT);
            Put20(PressMsb, adcP);
        }

        private void Put20(int register, int value)
        {
            registers[register] = (byte)((value >> 12) & 0xFF);
            registers[register + 1] = (byte)((value >> 4) & 0xFF);
            registers[register + 2] = (byte)((value & 0x0F) << 4);
        }

        // datasheet 3.11.3, 32-bit integer temperature
        private static int CompensateTemperature(int adcT, out int tFine)
        {
            var var1 = (((adcT >> 3) - (T1 << 1)) * T2) >> 11;
            var var2 = (((((adcT >> 4) - T1) * ((adcT >> 4) - T1)) >> 12) * T3) >> 14;
            tFine = var1 + var2;
            return (tFine * 5 + 128) >> 8; // 0.01 °C
        }

        // datasheet 3.11.3, 64-bit integer pressure, Q24.8 Pa
        private static long CompensatePressure(int adcP, int tFine)
        {
            long var1 = (long)tFine - 128000;
            long var2 = var1 * var1 * P6;
            var2 = var2 + ((var1 * P5) << 17);
            var2 = var2 + ((long)P4 << 35);
            var1 = ((var1 * var1 * P3) >> 8) + ((var1 * P2) << 12);
            var1 = ((((long)1) << 47) + var1) * P1 >> 33;
            if(var1 == 0)
            {
                return 0;
            }
            long p = 1048576 - adcP;
            p = (((p << 31) - var2) * 3125) / var1;
            var1 = ((long)P9 * (p >> 13) * (p >> 13)) >> 25;
            var2 = ((long)P8 * p) >> 19;
            p = ((p + var1 + var2) >> 8) + ((long)P7 << 4);
            return p;
        }

        private static int FindTemperatureRaw(double celsius, out int tFine)
        {
            // the compensated temperature grows with adc_T: bisect over the 20-bit range
            var target = (int)Math.Round(celsius * 100.0);
            int low = 0, high = 0xFFFFF;
            while(low < high)
            {
                var mid = (low + high) / 2;
                if(CompensateTemperature(mid, out _) < target)
                {
                    low = mid + 1;
                }
                else
                {
                    high = mid;
                }
            }
            CompensateTemperature(low, out tFine);
            return low;
        }

        private static int FindPressureRaw(double pascal, int tFine)
        {
            // the compensated pressure falls as adc_P grows
            var target = (long)Math.Round(pascal * 256.0);
            int low = 0, high = 0xFFFFF;
            while(low < high)
            {
                var mid = (low + high) / 2;
                if(CompensatePressure(mid, tFine) > target)
                {
                    low = mid + 1;
                }
                else
                {
                    high = mid;
                }
            }
            return low;
        }

        private readonly byte[] registers = new byte[0x100];
        private int address;
        private int spiPhase;
        private bool spiReading;

        // trimming parameters: the example set of the datasheet (section 3.12)
        private const int T1 = 27504;
        private const int T2 = 26435;
        private const int T3 = -1000;
        private const int P1 = 36477;
        private const int P2 = -10685;
        private const int P3 = 3024;
        private const int P4 = 2855;
        private const int P5 = 140;
        private const int P6 = -7;
        private const int P7 = 15500;
        private const int P8 = -14600;
        private const int P9 = 6000;

        private const int ChipId = 0xD0;
        private const int ResetRegister = 0xE0;
        private const int CtrlMeas = 0xF4;
        private const int Config = 0xF5;
        private const int PressMsb = 0xF7;
        private const int TempMsb = 0xFA;
    }
}
