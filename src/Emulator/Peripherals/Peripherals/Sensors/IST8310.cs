//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// iSentek IST8310 magnetometer, I2C 0x0E (also 0x0C, 0x0D, 0x0F by its address pins). Facts from PX4's IST8310 driver and
    /// registers file and ArduPilot's AP_Compass_IST8310:
    /// <list type="bullet">
    /// <item>WAI 00 = 0x10. STAT1 02: DRDY 0, DOR 1 (a measurement came before the last one was read). Data 03-08 X, Y, Z,
    /// signed, low byte first. CNTL1 0A: mode 3..0, 0x01 single measurement (back to 0 when done). CNTL2 0B: SRST 0 (a
    /// power-on reset, clears itself). STR 0C, CNTL3 0D (bits 4/5/6: X/Y/Z 16-bit output), TEMPL/H 1C-1D, AVGCNTL 41,
    /// PDCNTL 42.</item>
    /// <item>Scale: 0.3 µT per LSB (ArduPilot, which leaves CNTL3 at 0); with the three 16-bit bits of CNTL3 set, 1320 LSB per
    /// gauss (PX4, which sets them). That CNTL3 makes the difference is an inference from the two drivers.</item>
    /// </list>
    /// Not found in the sources opened: the measurement time (6 ms here, PX4's "6 ms minimum with 16x averaging"), the
    /// temperature formula (TEMPL/H read 0), and what clears DRDY (here reading STAT1 after the data, or reading the last
    /// data byte 08). The cross-axis registers, self-test and averaging are only storage.
    /// </summary>
    [Chip("IST8310", 0x0E)]
    public class IST8310 : RegisterChip
    {
        public IST8310(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("uT", -1600, 1600)] public double MagneticFieldX { get; set; } = 20;
        [Measures("uT", -1600, 1600)] public double MagneticFieldY { get; set; }
        [Measures("uT", -1600, 1600)] public double MagneticFieldZ { get; set; } = -40;

        protected override void PowerOn()
        {
            Registers[0x00] = 0x10;
        }

        protected override byte ReadRegister(int register)
        {
            var value = Registers[register];
            if(register == 0x08)
            {
                Registers[Stat1] &= 0xFC;
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case 0x0A:
                Registers[0x0A] = (byte)(value & 0x0F);
                if((value & 0x0F) == 0x01)
                {
                    Single(0.006);
                }
                break;
            case 0x0B:
                if((value & 0x01) != 0)
                {
                    StopSampling();
                    Reset();
                }
                break;
            case 0x0C:
            case 0x0D:
            case 0x41:
            case 0x42:
                Registers[register] = value;
                break;
            }
        }

        protected override void Sample()
        {
            var perMicroTesla = (Registers[0x0D] & 0x70) == 0x70 ? 13.2 : 1 / 0.3;
            var fields = new[] { MagneticFieldX, MagneticFieldY, MagneticFieldZ };
            for(var i = 0; i < 3; i++)
            {
                Little(0x03 + 2 * i, Signed(fields[i] * perMicroTesla, 16));
            }
            Registers[Stat1] = (byte)((Registers[Stat1] & 0x01) << 1 | 0x01);
            Registers[0x0A] = 0;
        }

        private const int Stat1 = 0x02;
    }
}
