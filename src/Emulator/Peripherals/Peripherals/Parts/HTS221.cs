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
    /// ST HTS221 humidity and temperature sensor on I2C at 0x5F (Arduino Nano 33 BLE Sense rev1): WHO_AM_I 0x0F = 0xBC,
    /// AV_CONF 0x10, CTRL_REG1-3 0x20-0x22 (PD, BDU, ODR; ONE_SHOT and BOOT self-clear), STATUS_REG 0x27 (T_DA, H_DA
    /// while powered), HUMIDITY_OUT 0x28-0x29, TEMP_OUT 0x2A-0x2B and the factory calibration 0x30-0x3F
    /// (H0 = 20 %rH, H1 = 80 %rH at raw 0 / 12000; T0 = 10 °C, T1 = 40 °C at raw 0 / 12000). The outputs follow
    /// <see cref="Humidity"/> (%rH) and <see cref="Temperature"/> (°C) through that calibration, as a library
    /// interpolates them. A sub-address with bit 7 set auto-increments.
    /// </summary>
    [Chip("HTS221", 0x5F)]
    public class HTS221 : II2CPeripheral
    {
        public HTS221(IMachine machine)
        {
            Reset();
        }

        [Measures("%", 0, 100)] public double Humidity { get; set; } = 50;

        [Measures("degC", -40, 120)] public double Temperature { get; set; } = 25;

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[0x10] = 0x1B;
            // calibration: H0_rH_x2, H1_rH_x2, T0_degC_x8, T1_degC_x8, T1/T0 msb, H0_T0_OUT, H1_T0_OUT, T0_OUT, T1_OUT
            regs[0x30] = 40;
            regs[0x31] = 160;
            regs[0x32] = 80;
            regs[0x33] = 320 & 0xFF;
            regs[0x35] = (byte)((320 >> 8) << 2 | (80 >> 8));
            Put16(0x36, 0);
            Put16(0x3A, 12000);
            Put16(0x3C, 0);
            Put16(0x3E, 12000);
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

        private bool PoweredUp => (regs[0x20] & 0x80) != 0;

        private void WriteRegister(byte reg, byte value)
        {
            switch(reg)
            {
            case 0x10:
            case 0x20:
            case 0x22:
                regs[reg] = value;
                break;
            case 0x21:
                regs[reg] = (byte)(value & 0x7C);   // BOOT and ONE_SHOT complete at once
                break;
            }
        }

        private byte ReadRegister(byte reg)
        {
            switch(reg)
            {
            case 0x0F:
                return 0xBC;
            case 0x27:
                return (byte)(PoweredUp ? 0x03 : 0x00);
            case 0x28:
            case 0x29:
            {
                var raw = Clamp((Humidity - 20) / 60 * 12000);
                return (byte)(reg == 0x28 ? raw : raw >> 8);
            }
            case 0x2A:
            case 0x2B:
            {
                var raw = Clamp((Temperature - 10) / 30 * 12000);
                return (byte)(reg == 0x2A ? raw : raw >> 8);
            }
            }
            return regs[reg];
        }

        private static int Clamp(double v) => (int)Math.Max(short.MinValue, Math.Min(short.MaxValue, Math.Round(v)));

        private void Put16(int reg, int value)
        {
            regs[reg] = (byte)value;
            regs[reg + 1] = (byte)(value >> 8);
        }

        private readonly byte[] regs = new byte[0x80];
        private byte pointer;
        private bool increment;
    }
}
