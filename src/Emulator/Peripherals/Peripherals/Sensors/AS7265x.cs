//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// ams AS7265x spectral triad: the AS72651 (master, R-W at 610-860 nm), AS72652 (G-L: 560, 585, 645, 705, 900, 940 nm) and
    /// AS72653 (A-F: 410, 435, 460, 485, 510, 535 nm) behind the master's virtual registers at I2C 0x49
    /// (<see cref="AmsVirtualSpectral"/>). Data sheet DS000612, SparkFun AS7265x library:
    /// <list type="bullet">
    /// <item>00 HW version H = 0x40, 01 HW version L = 0x41. 4F DEV_SEL: bits 5 and 4 tell that the second and first slave are
    /// there (both 1 here), bits 1..0 select the device whose 06 temperature, 07 LED config and 08-2B data are read
    /// (0 master, 1 AS72652, 2 AS72653).</item>
    /// <item>07 LED config of the selected device: LED_DRV current 5..4, enable 3, LED_INT current 2..1 (reset 01), indicator
    /// enable 0. The white, IR and UV bulbs are on devices 0, 1, 2 (SparkFun).</item>
    /// <item>Data per device, raw at 08-13 and calibrated at 14-2B, in the order the SparkFun library maps them: AS72651 R S T
    /// U V W, AS72652 G H I J K L, AS72653 A B C D E F.</item>
    /// </list>
    /// The three devices convert together with the master's control register; all six channels of each are given in every
    /// bank mode (the per-bank channel lists of the data sheet are inconsistent). The 35 counts per µW/cm² come from the AS7263
    /// sheet and are used for all three devices (not stated for the AS7265x). The coefficient registers 50-55 are only
    /// storage. <see cref="BulbWhite"/>, <see cref="BulbInfrared"/>, <see cref="BulbUltraviolet"/> show the bulb drivers.
    /// </summary>
    [Chip("AS7265X", 0x49)]
    public class AS7265x : AmsVirtualSpectral
    {
        public AS7265x(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("uW/cm2", 0, 1000)] public double BandA { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double BandB { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double BandC { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double BandD { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double BandE { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double BandF { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double BandG { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double BandH { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double BandI { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double BandJ { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double BandK { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double BandL { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double BandR { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double BandS { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double BandT { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double BandU { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double BandV { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double BandW { get; set; } = 60.0;

        public bool BulbWhite => (leds[0] & 0x08) != 0;
        public bool BulbInfrared => (leds[1] & 0x08) != 0;
        public bool BulbUltraviolet => (leds[2] & 0x08) != 0;

        protected override void PowerOn()
        {
            for(var d = 0; d < 3; d++)
            {
                data[d] = new byte[0x2C];
                leds[d] = 0x02;
            }
            select = 0;
            base.PowerOn();
        }

        protected override byte ReadVirtual(int register)
        {
            switch(register)
            {
            case 0x00:
                return 0x40;
            case 0x01:
                return 0x41;
            case 0x07:
                return leds[select];
            case 0x4F:
                return (byte)(0x30 | select);
            }
            if(register >= 0x50 && register <= 0x55)
            {
                return coefficients[register - 0x50];
            }
            if(register >= 0x08 && register <= 0x2B)
            {
                if(register <= 0x13)
                {
                    Control &= 0xFD;
                }
                return data[select][register];
            }
            return base.ReadVirtual(register);
        }

        protected override void WriteVirtual(int register, byte value)
        {
            if(register == 0x07)
            {
                leds[select] = (byte)(value & 0x3F);
                return;
            }
            if(register == 0x4F)
            {
                select = System.Math.Min(2, value & 3);
                return;
            }
            if(register >= 0x50 && register <= 0x55)
            {
                coefficients[register - 0x50] = value;
                return;
            }
            base.WriteVirtual(register, value);
        }

        protected override void Convert(int bank, double scale)
        {
            var bands = new[]
            {
                new[] { BandR, BandS, BandT, BandU, BandV, BandW },
                new[] { BandG, BandH, BandI, BandJ, BandK, BandL },
                new[] { BandA, BandB, BandC, BandD, BandE, BandF },
            };
            for(var d = 0; d < 3; d++)
            {
                for(var i = 0; i < 6; i++)
                {
                    Store(data[d], i, bands[d][i], scale);
                }
            }
        }

        private readonly byte[][] data = new byte[3][];
        private readonly byte[] leds = new byte[3];
        private readonly byte[] coefficients = new byte[6];
        private int select;
    }
}
