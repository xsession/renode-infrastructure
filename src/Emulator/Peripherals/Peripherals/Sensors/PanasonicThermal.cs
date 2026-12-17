//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Panasonic AMG8833 Grid-EYE 8x8 infrared array, I2C 0x69 (AD_SELECT high) or 0x68. Registers: 00 PCTL (00 normal,
    /// 10 sleep, 20/21 stand-by), 01 RST (30 flags, 3F initial), 02 FPSC (1 = 1 frame/s, else 10), 03 INTC (INTMOD,
    /// INTEN), 04 STAT, 05 SCLR, 07 AVE, 08-0D interrupt levels and hysteresis, 0E-0F thermistor (12 bits, sign and
    /// magnitude, 0.0625 degC), 10-17 interrupt table, 80-FF the 64 pixels (12 bits, two's complement, 0.25 degC, low byte
    /// first, row by row).
    /// <para>Every pixel shows <see cref="ObjectTemperature"/> unless <see cref="SetPixel"/> gave it its own value;
    /// <see cref="ClearPixels"/> ends that. The thermistor shows <see cref="AmbientTemperature"/>. Interrupt in absolute
    /// mode: a pixel above the upper or below the lower level, and out again only past the hysteresis; in difference mode
    /// the change of a pixel since the last frame is compared. The INT pin is low while INTF is set and INTEN is on. In
    /// sleep and stand-by the registers keep their values (the chip gives no valid reads in sleep). Not modelled: the
    /// twice moving average (AVE is stored only), noise, the 10 and 60 s stand-by measurements.</para>
    /// </summary>
    [Chip("AMG8833", 0x69)]
    public class AMG8833 : RegisterChip
    {
        public AMG8833(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("degC", 0, 80)] public double ObjectTemperature { get; set; } = 22.0;
        [Measures("degC", -20, 80)] public double AmbientTemperature { get; set; } = 22.0;

        /// <summary>Pixel 0-63 (row by row, as the registers) gets its own temperature.</summary>
        public void SetPixel(int index, double temperature)
        {
            if(index < 0 || index > 63)
            {
                throw new RecoverableException("A pixel is 0 to 63");
            }
            pixels[index] = temperature;
        }

        public void ClearPixels()
        {
            for(var i = 0; i < 64; i++)
            {
                pixels[i] = double.NaN;
            }
        }

        protected override bool InterruptUsed => Bit(INTC, 0);

        protected override void PowerOn()
        {
            ClearPixels();
            Array.Clear(last, 0, last.Length);
            Array.Clear(inside, 0, inside.Length);
            Interrupt.Set(true);
            Start();
        }

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case PCTL:
                Registers[PCTL] = value;
                Start();
                break;
            case 0x01:
                if(value == 0x30 || value == 0x3F)
                {
                    Registers[STAT] = 0;
                    Array.Clear(Registers, 0x10, 8);
                    if(value == 0x3F)
                    {
                        foreach(var r in new[] { 0x02, INTC, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D })
                        {
                            Registers[r] = 0;
                        }
                        Start();
                    }
                    Pin();
                }
                break;
            case 0x02:
                Registers[0x02] = (byte)(value & 1);
                Start();
                break;
            case INTC:
                Registers[INTC] = (byte)(value & 3);
                Pin();
                break;
            case 0x05:
                Registers[STAT] &= (byte)~(value & 0x0E);
                Pin();
                break;
            case 0x07: case 0x08: case 0x0A: case 0x0C: case 0x1F:
                Registers[register] = value;
                break;
            case 0x09: case 0x0B: case 0x0D:
                Registers[register] = (byte)(value & 0x0F);
                break;
            }
        }

        protected override void Sample()
        {
            var ambient = Clamp(Math.Abs(AmbientTemperature) / 0.0625, 0, 0x7FF) | (AmbientTemperature < 0 ? 0x800 : 0);
            Little(0x0E, ambient);
            var upper = Level(0x08);
            var lower = Level(0x0A);
            var hysteresis = Level(0x0C);
            var absolute = Bit(INTC, 1);
            for(var i = 0; i < 64; i++)
            {
                var t = double.IsNaN(pixels[i]) ? ObjectTemperature : pixels[i];
                var counts = (int)Math.Round(t / 0.25);
                if(counts > 2047 || counts < -2048)
                {
                    counts = -1;                                        // 0xFFF: overflow
                    Put(STAT, 2, true);
                }
                Little(0x80 + 2 * i, counts & 0xFFF);
                var value = absolute ? counts : counts - last[i];
                last[i] = counts;
                bool flag;
                if(inside[i])
                {
                    flag = value > upper - hysteresis || value < lower + hysteresis;
                }
                else
                {
                    flag = value > upper || value < lower;
                }
                inside[i] = flag;
                Put(0x10 + i / 8, i % 8, flag);
            }
            var any = false;
            for(var i = 0; i < 8; i++)
            {
                any |= Registers[0x10 + i] != 0;
            }
            if(any)
            {
                Put(STAT, 1, true);
            }
            Pin();
        }

        private int Level(int register) => Signed12(Registers[register] | Registers[register + 1] << 8);

        private static int Signed12(int value) => (value & 0x800) != 0 ? value - 0x1000 : value;

        private void Start()
        {
            StopSampling();
            if(Registers[PCTL] == 0x00)
            {
                Continuous(Bit(0x02, 0) ? 1.0 : 0.1);
            }
        }

        private void Pin()
        {
            Interrupt.Set(!(Bit(STAT, 1) && Bit(INTC, 0)));
        }

        private readonly double[] pixels = new double[64];
        private readonly int[] last = new int[64];
        private readonly bool[] inside = new bool[64];

        private const int PCTL = 0x00, INTC = 0x03, STAT = 0x04;
    }
}
