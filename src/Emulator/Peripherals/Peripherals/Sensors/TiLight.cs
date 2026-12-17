//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Texas Instruments OPT4048 tristimulus colour sensor, I2C 0x44 (ADDR to GND; 0x45 VDD, 0x46 SDA, 0x41 SCL). 16-bit
    /// registers, high byte first: 00-07 the channels X, Y, Z, W (exponent 15:12 and mantissa 19:8, then mantissa 7:0,
    /// counter 7:4, CRC 3:0), 08 and 09 thresholds, 0A configuration (range, conversion time, mode, latch, polarity,
    /// fault count), 0B interrupt setting and burst, 0C flags, 11 ID (0821).
    /// <para>ADC codes are mantissa &lt;&lt; exponent; lux = codes of channel 1 x 2.15e-3. The model sets channel 1 from
    /// <see cref="Illuminance"/> and channels 0 and 2 so that the sheet's matrix gives the chromaticity
    /// <see cref="ChromaticityX"/>, <see cref="ChromaticityY"/>; channel 3 (wide band) counts as much as channel 1 (no
    /// source). Shorter conversion times zero the low bits of the mantissa as in the sheet's resolution table. All four
    /// channels take four conversion times. Not modelled: the INT pin as an input (hardware trigger), the time to wake up
    /// and to find the range.</para>
    /// </summary>
    [Chip("OPT4048", 0x44)]
    public class OPT4048 : WordChip
    {
        public OPT4048(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("lx", 0, 144000)] public double Illuminance { get; set; } = 250.0;
        [Measures("", 0.1, 0.6)] public double ChromaticityX { get; set; } = 0.3127;
        [Measures("", 0.1, 0.6)] public double ChromaticityY { get; set; } = 0.3290;

        protected override bool InterruptUsed => (Registers[INTCFG] & 0x10) != 0;

        protected override void PowerOn()
        {
            Registers[CONFIG] = 0x3208;
            Registers[INTCFG] = 0x8011;
            Registers[0x11] = 0x0821;
            counter = 0;
            faults = 0;
            Pin(false);
        }

        protected override int Next(int register) => (Registers[INTCFG] & 1) != 0 ? register + 1 & 0xFF : register;

        protected override int ReadRegister(int register)
        {
            var value = Registers[register];
            if(register == CONFIG)
            {
                Registers[FLAGS] &= ~4;
            }
            if(register == FLAGS && (Registers[CONFIG] & 8) != 0)
            {
                Registers[FLAGS] &= ~3;                                 // latched flags end when they are read
                Pin(false);
            }
            return value;
        }

        protected override void WriteRegister(int register, int value)
        {
            switch(register)
            {
            case 0x08: case 0x09:
                Registers[register] = value;
                break;
            case CONFIG:
                Registers[CONFIG] = value & 0xBFFF;
                if(value != 0)
                {
                    Registers[FLAGS] &= ~4;
                }
                var mode = value >> 4 & 3;
                if(mode == 3)
                {
                    Continuous(4 * ConversionTime);
                }
                else if(mode != 0)
                {
                    Single(4 * ConversionTime);
                }
                else
                {
                    StopSampling();
                }
                break;
            case INTCFG:
                Registers[INTCFG] = value & 0x807D | 0x8000;
                break;
            }
        }

        protected override void Sample()
        {
            var y = Illuminance / 2.15e-3;
            var total = Illuminance / ChromaticityY;                    // the ratios X:Y:Z the matrix must give
            var wantX = ChromaticityX * total / Illuminance;
            var wantZ = (1 - ChromaticityX - ChromaticityY) * total / Illuminance;
            // X - wantX Y = 0 and Z - wantZ Y = 0 with X, Y, Z = channels x matrix, channel 1 known: two equations for 0 and 2
            double a(int column, double want) => M[0, column] - want * M[0, 1];
            double b(int column, double want) => M[2, column] - want * M[2, 1];
            double c(int column, double want) => -(M[1, column] - want * M[1, 1]) * y;
            var det = a(0, wantX) * b(2, wantZ) - b(0, wantX) * a(2, wantZ);
            var ch0 = (c(0, wantX) * b(2, wantZ) - b(0, wantX) * c(2, wantZ)) / det;
            var ch2 = (a(0, wantX) * c(2, wantZ) - c(0, wantX) * a(2, wantZ)) / det;
            var codes = new[] { ch0, y, ch2, y };
            counter = (counter + 1) & 15;
            var overload = false;
            for(var i = 0; i < 4; i++)
            {
                var range = Registers[CONFIG] >> 10 & 15;
                var exponent = range <= 6 ? range : 0;
                var value = Math.Max(0, codes[i]);
                while(range > 6 && exponent < 6 && value / (1 << exponent) >= 1 << 20)
                {
                    exponent++;
                }
                var mantissa = (long)Math.Round(value / (1 << exponent));
                if(mantissa > 0xFFFFF)
                {
                    mantissa = 0xFFFFF;
                    overload = true;
                }
                mantissa &= ~((1L << 20 - Bits) - 1);
                Registers[2 * i] = exponent << 12 | (int)(mantissa >> 8);
                Registers[2 * i + 1] = (int)(mantissa & 0xFF) << 8 | counter << 4 | Crc(exponent, (int)mantissa, counter);
                if(i == (Registers[INTCFG] >> 5 & 3))
                {
                    Judge((long)mantissa << exponent);
                }
            }
            Registers[FLAGS] = Registers[FLAGS] & ~0x0C | (overload ? 8 : 0) | 4;
            if((Registers[CONFIG] >> 4 & 3) is 1 or 2)
            {
                Registers[CONFIG] &= ~0x30;                             // a one-shot ends
            }
            if((Registers[INTCFG] >> 2 & 3) != 0)
            {
                Pin(true);
                Pin(false);
            }
        }

        private void Judge(long codes)
        {
            long Threshold(int register) => (long)(Registers[register] & 0xFFF) << 8 + (Registers[register] >> 12);
            var high = codes > Threshold(0x09);
            var low = codes < Threshold(0x08);
            faults = high || low ? faults + 1 : 0;
            var latch = (Registers[CONFIG] & 8) != 0;
            if(faults >= 1 << (Registers[CONFIG] & 3))
            {
                Registers[FLAGS] |= high ? 2 : 1;
            }
            else if(!latch)
            {
                Registers[FLAGS] &= ~3;
            }
            if((Registers[INTCFG] >> 2 & 3) == 0)
            {
                Pin((Registers[FLAGS] & 3) != 0);
            }
        }

        private void Pin(bool active)
        {
            Interrupt.Set(active == ((Registers[CONFIG] & 4) != 0));
        }

        private static int Crc(int exponent, int mantissa, int counter)
        {
            int bit(int value, int n) => value >> n & 1;
            var x0 = 0;
            for(var i = 0; i < 4; i++)
            {
                x0 ^= bit(exponent, i) ^ bit(counter, i);
            }
            for(var i = 0; i < 20; i++)
            {
                x0 ^= bit(mantissa, i);
            }
            var x1 = bit(counter, 1) ^ bit(counter, 3) ^ bit(exponent, 1) ^ bit(exponent, 3);
            for(var i = 1; i < 20; i += 2)
            {
                x1 ^= bit(mantissa, i);
            }
            var x2 = bit(counter, 3) ^ bit(exponent, 3);
            for(var i = 3; i < 20; i += 4)
            {
                x2 ^= bit(mantissa, i);
            }
            var x3 = bit(mantissa, 3) ^ bit(mantissa, 11) ^ bit(mantissa, 19);
            return x3 << 3 | x2 << 2 | x1 << 1 | x0;
        }

        private double ConversionTime => new[] { 0.0006, 0.001, 0.0018, 0.0034, 0.0065, 0.0127, 0.025, 0.05, 0.1, 0.2, 0.4, 0.8, 0.8, 0.8, 0.8, 0.8 }[Registers[CONFIG] >> 6 & 15];

        private int Bits => Math.Min(20, 9 + Math.Min(11, Registers[CONFIG] >> 6 & 15));

        private int counter, faults;

        // channels (rows) to CIE X, Y, Z (columns), the sheet's matrix
        private static readonly double[,] M = {
            { 2.34892992e-04, -1.89652390e-05, 1.20811684e-05 },
            { 4.07467441e-05, 1.98958202e-04, -1.58848115e-05 },
            { 9.28619404e-05, -1.69739553e-05, 6.74021520e-04 },
        };

        private const int CONFIG = 0x0A, INTCFG = 0x0B, FLAGS = 0x0C;
    }
}
