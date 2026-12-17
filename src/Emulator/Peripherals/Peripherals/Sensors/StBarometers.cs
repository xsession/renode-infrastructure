//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// ST LPS25HB pressure sensor, 260 to 1260 hPa, I2C 0x5C (SA0 low) or 0x5D, or SPI.
    /// <list type="bullet">
    /// <item>WHO_AM_I 0F = 0xBD; CTRL_REG1 20: PD has to be set for anything to be measured, ODR 1/7/12.5/25 Hz or one shot;
    /// CTRL_REG2 21: ONE_SHOT, which clears itself when the measurement is done, and SWRESET.</item>
    /// <item>STATUS 27: T_DA is bit 0 and P_DA bit 1, the other way round than in the later chips. PRESS_OUT 28-2A 4096
    /// LSB/hPa, TEMP_OUT 2B-2C 42.5 °C + value / 480. RPDS 39-3A is subtracted.</item>
    /// <item>The address moves on only with bit 7 of the first byte set (SPI: bit 6).</item>
    /// <item>CTRL_REG4 23 puts data ready on <see cref="SensorChip.Interrupt"/>; INT_H_L in 22 turns it around.</item>
    /// </list>
    /// A single measurement takes 40 ms here, the period of the fastest rate. FIFO, AUTOZERO and the threshold interrupt
    /// are only storage.
    /// </summary>
    [Chip("LPS25HB", 0x5C)]
    public class LPS25H : RegisterChip
    {
        public LPS25H(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("hPa", 260, 1260)] public double Pressure { get; set; } = 1013.25;
        [Measures("degC", -30, 105)] public double Temperature { get; set; } = 25;

        protected override void PowerOn()
        {
            Registers[WhoAmI] = 0xBD;
            Registers[0x10] = 0x0F;
            ShowReady();
        }

        protected override int Address(byte first)
        {
            movesOn = (first & 0x80) != 0;
            return first & 0x7F;
        }

        protected override int SpiAddress(byte first)
        {
            movesOn = (first & 0x40) != 0;
            return first & 0x3F;
        }

        protected override int Next(int register) => movesOn ? register + 1 & 0x7F : register;

        protected override bool InterruptUsed => Bit(Control4, 0);

        protected override byte ReadRegister(int register)
        {
            var value = Registers[register];
            if(register == 0x2A || register == 0x2C)
            {
                Registers[Status] &= (byte)(register == 0x2A ? ~0x22 : ~0x11);
                ShowReady();
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register == WhoAmI || register >= 0x25 && register < 0x2E || register == 0x2F)
            {
                return;
            }
            Registers[register] = value;
            if(register == Control2 && Bit(Control2, 2))
            {
                Reset();
                return;
            }
            if(register == Control2)
            {
                Put(Control2, 7, false);
            }
            if(register == Control1 || register == Control2)
            {
                var rate = new[] { 0, 1, 7, 12.5, 25, 0, 0, 0 }[Bits(Control1, 4, 3)];
                if(!Bit(Control1, 7))
                {
                    StopSampling();
                }
                else if(rate != 0)
                {
                    if(register == Control1)
                    {
                        Continuous(1 / rate);
                    }
                }
                else if(register == Control1)
                {
                    StopSampling();
                }
                else if(Bit(Control2, 0))
                {
                    Single(0.04);
                }
            }
            ShowReady();
        }

        protected override void Sample()
        {
            Put(Control2, 0, false);
            Little(0x28, Signed(Pressure * 4096, 24) - (short)(Registers[0x39] | Registers[0x3A] << 8) * 256, 3);
            Little(0x2B, Signed((Temperature - 42.5) * 480, 16));
            Registers[Status] = (byte)(Registers[Status] << 4 & 0x30 | 0x03);
            ShowReady();
        }

        private void ShowReady()
        {
            Interrupt.Set((Bit(Control4, 0) && Bit(Status, 1)) != Bit(0x22, 7));
        }

        private bool movesOn;

        private const int WhoAmI = 0x0F;
        private const int Control1 = 0x20;
        private const int Control2 = 0x21;
        private const int Control4 = 0x23;
        private const int Status = 0x27;
    }

    /// <summary>
    /// ST LPS28DFW pressure sensor for water, 260 to 1260 hPa or, with FS_MODE, to 4060 hPa; I2C 0x5C (SA0 low) or 0x5D. It
    /// has no SPI.
    /// <list type="bullet">
    /// <item>WHO_AM_I 0F = 0xB4; CTRL_REG1 10: ODR 1/4/10/25/50/75/100/200 Hz or one shot, and the averaging, which decides
    /// how long a single measurement takes (2 to 40 ms); CTRL_REG2 11: FS_MODE, SWRESET and ONESHOT, which clears itself;
    /// CTRL_REG3 12: IF_ADD_INC, set after power-on.</item>
    /// <item>STATUS 27: P_DA and T_DA, cleared by reading the high byte of their output; the overrun bits. PRESS_OUT 28-2A
    /// 4096 or 2048 LSB/hPa, TEMP_OUT 2B-2C 100 LSB/°C. RPDS 1A-1B is subtracted.</item>
    /// <item>CTRL_REG4 13 puts data ready on <see cref="SensorChip.Interrupt"/>; INT_H_L turns it around.</item>
    /// </list>
    /// FIFO, AUTOZERO, the threshold interrupt, the low-pass filter and I3C are only storage.
    /// </summary>
    [Chip("LPS28DFW", 0x5C)]
    public class LPS28DFW : RegisterChip
    {
        public LPS28DFW(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("hPa", 260, 4060)] public double Pressure { get; set; } = 1013.25;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override void PowerOn()
        {
            Registers[WhoAmI] = 0xB4;
            Registers[Control3] = 0x01;
            Registers[0x19] = 0x80;
            ShowReady();
        }

        protected override int Next(int register) => Bit(Control3, 0) ? register + 1 & 0xFF : register;

        protected override bool InterruptUsed => Bit(Control4, 5);

        protected override byte ReadRegister(int register)
        {
            var value = Registers[register];
            if(register == 0x2A || register == 0x2C)
            {
                Registers[Status] &= (byte)(register == 0x2A ? ~0x11 : ~0x22);
                ShowReady();
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register < 0x0B || register == WhoAmI || register == 0x16 || register == 0x17 || register > 0x1B)
            {
                return;
            }
            Registers[register] = value;
            if(register == Control2)
            {
                if(Bit(Control2, 1))
                {
                    Reset();
                    return;
                }
                Put(Control2, 7, false);
                if(Bit(Control2, 0) && Bits(Control1, 3, 4) == 0)
                {
                    Single(1 / FastestRates[Bits(Control1, 0, 3)]);
                }
            }
            else if(register == Control1)
            {
                var code = Bits(Control1, 3, 4);
                if(code != 0)
                {
                    Continuous(1 / Rates[code < 8 ? code : 8]);
                }
                else if(Period > 0)
                {
                    StopSampling();
                }
            }
            ShowReady();
        }

        protected override void Sample()
        {
            Put(Control2, 0, false);
            var wide = Bit(Control2, 6);
            var pressure = Pressure > 1260 && !wide ? 1260 : Pressure;
            Little(0x28, Signed(pressure * (wide ? 2048 : 4096), 24) - (short)(Registers[0x1A] | Registers[0x1B] << 8) * 256, 3);
            Little(0x2B, Signed(Temperature * 100, 16));
            Registers[Status] = (byte)(Registers[Status] << 4 & 0x30 | 0x03);
            ShowReady();
        }

        private void ShowReady()
        {
            Interrupt.Set((Bit(Control4, 5) && Bit(Status, 0)) != Bit(Control3, 3));
        }

        private const int WhoAmI = 0x0F;
        private const int Control1 = 0x10;
        private const int Control2 = 0x11;
        private const int Control3 = 0x12;
        private const int Control4 = 0x13;
        private const int Status = 0x27;

        private static readonly double[] Rates = { 0, 1, 4, 10, 25, 50, 75, 100, 200 };
        private static readonly double[] FastestRates = { 500, 400, 300, 200, 100, 75, 75, 25 };
    }
}
