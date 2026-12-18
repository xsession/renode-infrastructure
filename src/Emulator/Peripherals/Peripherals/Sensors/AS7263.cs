//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// ams AS7263 near-infrared spectral sensor, six bands R, S, T, U, V, W at 610, 680, 730, 760, 810, 860 nm, I2C 0x49 through
    /// virtual registers (<see cref="AmsVirtualSpectral"/>). Data sheet v1-00: HW version 00 = 0x40 (device type), 01 = 0x3F
    /// (the SparkFun AS726X library tells the AS7263 by it); 07 LED control (ICL_DRV 5..4, LED_DRV 3, ICL_IND 2..1,
    /// LED_IND 0); raw R, S, T, U, V, W at 08-13; calibrated values 14-2B. Bank mode 0 converts S, T, U, V (R and W read 0),
    /// mode 1 R, T, U, W (S and V read 0), modes 2 and 3 all six. 35 counts per µW/cm² at gain 16x and 166 ms.
    /// </summary>
    [Chip("AS7263", 0x49)]
    public class AS7263 : AmsVirtualSpectral
    {
        public AS7263(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("uW/cm2", 0, 1000)] public double Band610 { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double Band680 { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double Band730 { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double Band760 { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double Band810 { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double Band860 { get; set; } = 60.0;

        protected override void PowerOn()
        {
            System.Array.Clear(data, 0, data.Length);
            leds = 0;
            base.PowerOn();
        }

        protected override byte ReadVirtual(int register)
        {
            switch(register)
            {
            case 0x00:
                return 0x40;
            case 0x01:
                return 0x3F;
            case 0x07:
                return leds;
            }
            if(register >= 0x08 && register <= 0x2B)
            {
                if(register <= 0x13)
                {
                    Control &= 0xFD;                                            // DATA_RDY
                }
                return data[register];
            }
            return base.ReadVirtual(register);
        }

        protected override void WriteVirtual(int register, byte value)
        {
            if(register == 0x07)
            {
                leds = (byte)(value & 0x3F);
                return;
            }
            base.WriteVirtual(register, value);
        }

        protected override void Convert(int bank, double scale)
        {
            var light = new[] { Band610, Band680, Band730, Band760, Band810, Band860 };
            for(var i = 0; i < 6; i++)
            {
                if(bank == 0 && (i == 0 || i == 5) || bank == 1 && (i == 1 || i == 4))
                {
                    Clear(data, i);
                    continue;
                }
                Store(data, i, light[i], scale);
            }
        }

        private readonly byte[] data = new byte[0x2C];
        private byte leds;
    }
}
