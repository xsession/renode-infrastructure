//
// Copyright (c) 2026 embeddyn contributors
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
    /// Goertek SPL06-001 digital barometer on I2C or SPI (address byte bit 7 = read, auto-increment). Product ID
    /// 0x10, soft reset (RESET = 0x09), calibration coefficients at 0x10-0x21 (a fixed, typical set), PRS_CFG /
    /// TMP_CFG / MEAS_CFG / CFG_REG, and 24-bit pressure and temperature results that the datasheet's
    /// compensation (scaled raw values, kP/kT per oversampling rate) turns back into <see cref="Pressure"/> (Pa)
    /// and <see cref="Temperature"/> (°C). Results follow the inputs whenever a measurement mode is active;
    /// COEF_RDY and SENSOR_RDY are set at once. The FIFO and the interrupt pin are not modelled.
    /// </summary>
    public class SPL06_001 : II2CPeripheral, ISPIPeripheral, ITemperatureSensor
    {
        public SPL06_001()
        {
            Reset();
        }

        public void Reset()
        {
            Array.Clear(registers, 0, registers.Length);
            registers[ProductId] = 0x10;
            registers[MeasCfg] = 0xC0; // COEF_RDY | SENSOR_RDY
            // coefficients: c0 (12 bit), c1 (12), c00 (20), c10 (20), c01, c11, c20, c21, c30 (16 each)
            registers[0x10] = (byte)((C0 >> 4) & 0xFF);
            registers[0x11] = (byte)(((C0 & 0x0F) << 4) | ((C1 >> 8) & 0x0F));
            registers[0x12] = (byte)(C1 & 0xFF);
            registers[0x13] = (byte)((C00 >> 12) & 0xFF);
            registers[0x14] = (byte)((C00 >> 4) & 0xFF);
            registers[0x15] = (byte)(((C00 & 0x0F) << 4) | ((C10 >> 16) & 0x0F));
            registers[0x16] = (byte)((C10 >> 8) & 0xFF);
            registers[0x17] = (byte)(C10 & 0xFF);
            Put16(0x18, C01);
            Put16(0x1A, C11);
            Put16(0x1C, C20);
            Put16(0x1E, C21);
            Put16(0x20, C30);
            address = 0;
            spiPhase = 0;
        }

        public decimal Temperature { get; set; } = 25.0m;

        /// <summary>Pressure in Pa.</summary>
        public decimal Pressure { get; set; } = 101325m;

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

        public byte Transmit(byte data)
        {
            if(spiPhase == 0)
            {
                spiReading = (data & 0x80) != 0;
                address = data & 0x7F;
                spiPhase = 1;
                return 0xFF;
            }
            if(spiReading)
            {
                return ReadRegister(address++);
            }
            WriteRegister(address++, data);
            return 0xFF;
        }

        public void FinishTransmission()
        {
            spiPhase = 0;
        }

        private byte ReadRegister(int register)
        {
            register &= 0x7F;
            if(register == PsrB2 || register == TmpB2)
            {
                Measure();
            }
            return registers[register];
        }

        private void WriteRegister(int register, byte value)
        {
            register &= 0x7F;
            switch(register)
            {
            case PrsCfg:
            case TmpCfg:
            case CfgReg:
                registers[register] = value;
                break;
            case MeasCfg:
                registers[MeasCfg] = (byte)((registers[MeasCfg] & 0xF8) | (value & 0x07));
                Measure();
                break;
            case ResetRegister:
                if((value & 0x0F) == 0x09)
                {
                    Reset();
                }
                break;
            default:
                this.Log(LogLevel.Debug, "Write 0x{0:X2} to read-only or unmodelled register 0x{1:X2}", value, register);
                break;
            }
        }

        private void Measure()
        {
            var control = registers[MeasCfg] & 0x07;
            if(control == 0 || control == 3 || control == 4)
            {
                return;
            }
            var kT = ScaleFactor(registers[TmpCfg] & 0x0F);
            var kP = ScaleFactor(registers[PrsCfg] & 0x0F);
            // Tcomp = c0 / 2 + c1 * Traw_sc
            var tRawSc = ((double)Temperature - C0 * 0.5) / C1;
            var pRawSc = SolvePressure((double)Pressure, tRawSc);
            if(control == 2 || control == 6 || control == 7)
            {
                Put24(TmpB2, (int)Math.Round(tRawSc * kT));
                registers[MeasCfg] |= 0x20;
            }
            if(control == 1 || control == 5 || control == 7)
            {
                Put24(PsrB2, (int)Math.Round(pRawSc * kP));
                registers[MeasCfg] |= 0x10;
            }
        }

        private static double CompensatedPressure(double pRawSc, double tRawSc)
        {
            return C00 + pRawSc * (C10 + pRawSc * (C20 + pRawSc * C30)) + tRawSc * C01 + tRawSc * pRawSc * (C11 + pRawSc * C21);
        }

        private static double SolvePressure(double pascal, double tRawSc)
        {
            // the compensated pressure falls monotonically as Praw_sc grows over the valid range [-1, 1)
            double low = -1.0, high = 1.0;
            for(var i = 0; i < 60; i++)
            {
                var mid = 0.5 * (low + high);
                if(CompensatedPressure(mid, tRawSc) > pascal)
                {
                    low = mid;
                }
                else
                {
                    high = mid;
                }
            }
            return 0.5 * (low + high);
        }

        private static double ScaleFactor(int oversampling)
        {
            switch(oversampling)
            {
            case 0: return 524288;
            case 1: return 1572864;
            case 2: return 3670016;
            case 3: return 7864320;
            case 4: return 253952;
            case 5: return 516096;
            case 6: return 1040384;
            default: return 2088960;
            }
        }

        private void Put16(int register, int value)
        {
            registers[register] = (byte)((value >> 8) & 0xFF);
            registers[register + 1] = (byte)(value & 0xFF);
        }

        private void Put24(int register, int value)
        {
            value = Math.Max(-0x800000, Math.Min(0x7FFFFF, value));
            registers[register] = (byte)((value >> 16) & 0xFF);
            registers[register + 1] = (byte)((value >> 8) & 0xFF);
            registers[register + 2] = (byte)(value & 0xFF);
        }

        private readonly byte[] registers = new byte[0x80];
        private int address;
        private int spiPhase;
        private bool spiReading;

        // a typical coefficient set (the compensated pressure falls with the raw value)
        private const int C0 = 204;
        private const int C1 = -261;
        private const int C00 = 80469;
        private const int C10 = -54769;
        private const int C01 = -2721;
        private const int C11 = 1238;
        private const int C20 = -10197;
        private const int C21 = 227;
        private const int C30 = -1307;

        private const int PsrB2 = 0x00;
        private const int TmpB2 = 0x03;
        private const int PrsCfg = 0x06;
        private const int TmpCfg = 0x07;
        private const int MeasCfg = 0x08;
        private const int CfgReg = 0x09;
        private const int ResetRegister = 0x0C;
        private const int ProductId = 0x0D;
    }
}
