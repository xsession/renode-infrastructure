//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Peripherals.Sensors;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Bosch BME280 (humidity, pressure, temperature; chip ID 0x60) or BMP280 (<c>bmp280: true</c>: pressure and
    /// temperature, ID 0x58) on I2C (0x76/0x77) or 4-wire SPI (register | 0x80 reads). The device carries
    /// factory-style trimming coefficients (0x88-0xA1, 0xE1-0xE7) and produces raw ADC values that the
    /// datasheet's compensation formulas (as Adafruit_BME280/BMP280 and Bosch's driver implement them) turn into
    /// <see cref="Temperature"/> (°C), <see cref="Pressure"/> (Pa) and <see cref="Humidity"/> (%RH). Soft reset
    /// (0xB6 to 0xE0), ctrl_hum (F2), status (F3: measuring), ctrl_meas (F4: oversampling, sleep/forced/normal
    /// mode; a forced measurement takes its datasheet time, then the chip sleeps), config (F5), data F7-FE
    /// (0x80000 for a skipped measurement).
    /// </summary>
    [Chip("BME280", 0x76)]
    [Chip("BMP280", 0x76, "bmp280=true")]
    public class BME280 : II2CPeripheral, ISPIPeripheral
    {
        public BME280(IMachine machine, bool bmp280 = false)
        {
            this.machine = machine;
            IsBmp280 = bmp280;
            Reset();
        }

        public bool IsBmp280 { get; }

        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 22.5;
        [Measures("Pa", 30000, 110000)] public double Pressure { get; set; } = 101325;
        [Measures("%", 0, 100)] public double Humidity { get; set; } = 48.0;

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[0xD0] = (byte)(IsBmp280 ? 0x58 : 0x60);
            WriteCalibration();
            regs[0xF7] = 0x80;
            regs[0xFA] = 0x80;
            regs[0xFD] = 0x80;
            pointer = 0;
            measuringUntil = -1;
            spiState = 0;
        }

        // ---- I2C ----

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
            spiState = 0;
        }

        // ---- SPI: address byte (bit 7 = read), then data; the address auto-increments on reads ----

        public byte Transmit(byte data)
        {
            if(spiState == 0)
            {
                pointer = (byte)(data | 0x80);
                spiState = (data & 0x80) != 0 ? 1 : 2;
                return 0;
            }
            if(spiState == 1)
            {
                return ReadRegister(pointer++);
            }
            WriteRegister((byte)(pointer & 0x7F | 0x80), data);
            spiState = 0;   // writes are address/data pairs
            return 0;
        }

        private byte ReadRegister(byte reg)
        {
            var now = PartTime.Now(machine);
            if(reg == 0xF3)
            {
                return (byte)(now < measuringUntil ? 0x08 : 0x00);
            }
            if(reg >= 0xF7 && reg <= 0xFE)
            {
                Sample();
            }
            return regs[reg];
        }

        private void WriteRegister(byte reg, byte value)
        {
            switch(reg)
            {
            case 0xE0:
                if(value == 0xB6)
                {
                    Reset();
                }
                break;
            case 0xF2:
                if(!IsBmp280)
                {
                    regs[0xF2] = (byte)(value & 7);
                }
                break;
            case 0xF4:
                regs[0xF4] = value;
                if((value & 3) == 1 || (value & 3) == 2)
                {
                    // forced: one measurement now
                    measuringUntil = PartTime.Now(machine) + MeasurementTime();
                    forcedPending = true;
                }
                break;
            case 0xF5:
                regs[0xF5] = (byte)(value & 0xFD);
                break;
            default:
                break;
            }
        }

        private double MeasurementTime()
        {
            int Os(int v) => v == 0 ? 0 : 1 << (v - 1);
            var t = Os((regs[0xF4] >> 5) & 7);
            var p = Os((regs[0xF4] >> 2) & 7);
            var h = IsBmp280 ? 0 : Os(regs[0xF2] & 7);
            return (1.25 + 2.3 * t + (p > 0 ? 2.3 * p + 0.575 : 0) + (h > 0 ? 2.3 * h + 0.575 : 0)) * 1e-3;
        }

        // update the data registers: normal mode always, forced mode once the measurement is done
        private void Sample()
        {
            var mode = regs[0xF4] & 3;
            if(mode == 3 || (forcedPending && PartTime.Now(machine) >= measuringUntil))
            {
                forcedPending = false;
                if(mode != 3)
                {
                    regs[0xF4] &= 0xFC;     // back to sleep
                }
                Store();
            }
        }

        private void Store()
        {
            var tOs = (regs[0xF4] >> 5) & 7;
            var pOs = (regs[0xF4] >> 2) & 7;
            var hOs = regs[0xF2] & 7;
            var adcT = tOs == 0 ? 0x80000 : InvertTemperature(Temperature);
            var tFine = TFine(adcT == 0x80000 ? InvertTemperature(Temperature) : adcT);
            var adcP = pOs == 0 ? 0x80000 : InvertPressure(Pressure, tFine);
            regs[0xF7] = (byte)(adcP >> 12);
            regs[0xF8] = (byte)(adcP >> 4);
            regs[0xF9] = (byte)((adcP & 0xF) << 4);
            regs[0xFA] = (byte)(adcT >> 12);
            regs[0xFB] = (byte)(adcT >> 4);
            regs[0xFC] = (byte)((adcT & 0xF) << 4);
            if(!IsBmp280)
            {
                var adcH = hOs == 0 ? 0x8000 : InvertHumidity(Humidity, tFine);
                regs[0xFD] = (byte)(adcH >> 8);
                regs[0xFE] = (byte)adcH;
            }
        }

        // ---- trimming coefficients (values of a production part) ----

        private const ushort T1 = 27504;
        private const short T2 = 26435, T3 = -1000;
        private const ushort P1 = 36477;
        private const short P2 = -10685, P3 = 3024, P4 = 2855, P5 = 140, P6 = -7, P7 = 15500, P8 = -14600, P9 = 6000;
        private const byte H1 = 75, H3 = 0;
        private const short H2 = 362, H4 = 313, H5 = 50;
        private const sbyte H6 = 30;

        private void WriteCalibration()
        {
            void W16(int a, int v)
            {
                regs[a] = (byte)v;
                regs[a + 1] = (byte)(v >> 8);
            }
            W16(0x88, T1); W16(0x8A, T2); W16(0x8C, T3);
            W16(0x8E, P1); W16(0x90, P2); W16(0x92, P3); W16(0x94, P4); W16(0x96, P5);
            W16(0x98, P6); W16(0x9A, P7); W16(0x9C, P8); W16(0x9E, P9);
            if(!IsBmp280)
            {
                regs[0xA1] = H1;
                W16(0xE1, H2);
                regs[0xE3] = H3;
                regs[0xE4] = (byte)(H4 >> 4);
                regs[0xE5] = (byte)((H4 & 0x0F) | ((H5 & 0x0F) << 4));
                regs[0xE6] = (byte)(H5 >> 4);
                regs[0xE7] = (byte)H6;
            }
        }

        // ---- the datasheet's integer compensation (section 4.2.3), and its inversion ----

        private static int TFine(int adcT)
        {
            int var1 = (((adcT >> 3) - (T1 << 1)) * T2) >> 11;
            int var2 = (((((adcT >> 4) - T1) * ((adcT >> 4) - T1)) >> 12) * T3) >> 14;
            return var1 + var2;
        }

        private static int CompensateT(int adcT) => (TFine(adcT) * 5 + 128) >> 8;   // 0.01 °C

        private static uint CompensateP(int adcP, int tFine)
        {
            long var1 = (long)tFine - 128000;
            long var2 = var1 * var1 * P6;
            var2 = var2 + ((var1 * P5) << 17);
            var2 = var2 + ((long)P4 << 35);
            var1 = ((var1 * var1 * P3) >> 8) + ((var1 * P2) << 12);
            var1 = (((1L << 47) + var1) * P1) >> 33;
            if(var1 == 0)
            {
                return 0;
            }
            long p = 1048576 - adcP;
            p = (((p << 31) - var2) * 3125) / var1;
            var1 = ((long)P9 * (p >> 13) * (p >> 13)) >> 25;
            var2 = ((long)P8 * p) >> 19;
            p = ((p + var1 + var2) >> 8) + ((long)P7 << 4);
            return (uint)p;     // Pa · 256
        }

        private static uint CompensateH(int adcH, int tFine)
        {
            int v = tFine - 76800;
            v = (((((adcH << 14) - (H4 << 20) - (H5 * v)) + 16384) >> 15) *
                 (((((((v * H6) >> 10) * (((v * H3) >> 11) + 32768)) >> 10) + 2097152) * H2 + 8192) >> 14));
            v = v - (((((v >> 15) * (v >> 15)) >> 7) * H1) >> 4);
            v = v < 0 ? 0 : v;
            v = v > 419430400 ? 419430400 : v;
            return (uint)(v >> 12);     // %RH · 1024
        }

        // monotonic search for the raw value whose compensated output is closest to the target
        private static int Search(int lo, int hi, Func<int, double> f, double target, bool increasing)
        {
            while(hi - lo > 1)
            {
                var mid = (lo + hi) / 2;
                var v = f(mid);
                if((v < target) == increasing)
                {
                    lo = mid;
                }
                else
                {
                    hi = mid;
                }
            }
            return Math.Abs(f(lo) - target) <= Math.Abs(f(hi) - target) ? lo : hi;
        }

        private static int InvertTemperature(double celsius)
        {
            return Search(0, 0xFFFFF - 1, a => CompensateT(a) / 100.0, celsius, true);
        }

        private static int InvertPressure(double pa, int tFine)
        {
            return Search(0, 0xFFFFF - 1, a => CompensateP(a, tFine) / 256.0, pa, false);
        }

        private static int InvertHumidity(double rh, int tFine)
        {
            return Search(0, 0xFFFE, a => CompensateH(a, tFine) / 1024.0, rh, true);
        }

        private readonly IMachine machine;
        private readonly byte[] regs = new byte[256];
        private byte pointer;
        private int spiState;
        private double measuringUntil;
        private bool forcedPending;
    }
}
