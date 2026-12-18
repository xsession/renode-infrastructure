//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// TE Connectivity MS5803-14BA pressure sensor, 0 to 14 bar, I2C 0x76 (CSB high) or 0x77, or SPI (PS low; mode 0 or 3).
    /// The commands of <see cref="MS58xx"/> with OSR 256 to 4096 only (D1 40-48, D2 50-58), PROM 0xA0 to 0xAE: 8 words, word 0
    /// factory data, C1..C6, word 7 serial code with the CRC-4 in its low nibble (computed with word 7's low byte cleared,
    /// as the MS5611's AN520 scheme in Linux ms5611_core.c). Compensation from the data sheet: OFF = C2·2^16 + C4·dT/2^7,
    /// SENS = C1·2^15 + C3·dT/2^8, P = (D1·SENS/2^21 - OFF)/2^15 in 0.1 mbar; second order with 7·dT²/2^37 above 20 °C.
    /// Over SPI the command is the first byte while CS is low; the bytes clocked after it carry the answer.
    /// The calibration words are invented near typical values.
    /// </summary>
    [Chip("MS5803_14BA", 0x76)]
    public class MS5803 : MS58xx
    {
        public MS5803(IMachine machine) : base(machine, "14BA")
        {
        }

        [Measures("hPa", 0, 14000)] public double Pressure { get; set; } = 1013.25;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override double PressureSetting => Pressure;
        protected override double TemperatureSetting => Temperature;

        public override byte Transmit(byte data)
        {
            if(spiBytes++ == 0)
            {
                Write(new[] { data });
                base.FinishTransmission();
                return 0xFF;
            }
            return Read(1)[0];
        }

        public override void FinishTransmission()
        {
            spiBytes = 0;
            base.FinishTransmission();
        }

        protected override int PromWords => 8;
        protected override int HighestOsr => 4;
        protected override double PressureStep => 0.1;

        /// <summary>The data sheet's integer compensation with the shifts the SparkFun MS5803-14BA library uses.</summary>
        protected override (long Pressure, long Temperature) Compensate(long d1, long d2)
        {
            var c = Prom;
            var dt = d2 - ((long)c[5] << 8);
            var temp = 2000 + (dt * c[6] >> 23);
            var off = ((long)c[2] << 16) + (c[4] * dt >> 7);
            var sens = ((long)c[1] << 15) + (c[3] * dt >> 8);
            long t2, off2, sens2 = 0;
            if(temp < 2000)
            {
                t2 = 3 * dt * dt >> 33;
                off2 = 3 * (temp - 2000) * (temp - 2000) / 2;
                sens2 = 5 * (temp - 2000) * (temp - 2000) / 8;
                if(temp < -1500)
                {
                    off2 += 7 * (temp + 1500) * (temp + 1500);
                    sens2 += 4 * (temp + 1500) * (temp + 1500);
                }
            }
            else
            {
                t2 = 7 * dt * dt >> 37;
                off2 = (temp - 2000) * (temp - 2000) / 16;
            }
            return (((d1 * (sens - sens2) >> 21) - (off - off2)) >> 15, temp - t2);
        }

        protected override void AddCrc()
        {
            Prom[7] = Prom[7] & 0xFFF0 | Crc4(Prom, 7, 0xFF00);
        }

        private int spiBytes;
    }
}
