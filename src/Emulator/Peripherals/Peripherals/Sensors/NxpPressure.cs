//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// NXP MPL115A2 pressure sensor, 500 to 1150 hPa, I2C 0x60. It has no identity register.
    /// <list type="bullet">
    /// <item>CONVERT 12 measures pressure and temperature within 3 ms: 10-bit values, left-justified, in 00-03.
    /// Coefficients a0 b1 b2 c12 in 04-0B are those of the data sheet's example. One pressure step is 1.5 hPa.</item>
    /// </list>
    /// Temperature: 472 counts at 25 °C and -5.35 counts/°C, as other drivers for this chip have it. The present data sheet
    /// gives no figure, and the chip is not meant as a thermometer. SHDN and RST are not modelled.
    /// </summary>
    [Chip("MPL115A2", 0x60)]
    public class MPL115A2 : RegisterChip
    {
        public MPL115A2(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("hPa", 500, 1150)] public double Pressure { get; set; } = 1013.25;
        [Measures("degC", -40, 105)] public double Temperature { get; set; } = 25;

        protected override void PowerOn()
        {
            Big(0x04, (int)(A0 * 8));
            Big(0x06, (int)Math.Round(B1 * 8192));
            Big(0x08, (int)Math.Round(B2 * 16384));
            Big(0x0A, (int)Math.Round(C12 * 4194304) << 2);
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register == 0x12)
            {
                Single(0.003);
            }
        }

        protected override void Sample()
        {
            var temperature = Unsigned(472 - 5.35 * (Temperature - 25), 10);
            var compensated = (Pressure / 10 - 50) * 1023 / 65;
            var pressure = Unsigned((compensated - A0 - B2 * temperature) / (B1 + C12 * temperature), 10);
            Big(0x00, pressure << 6);
            Big(0x02, temperature << 6);
        }

        private const double A0 = 2009.75, B1 = -2.37585, B2 = -0.92047, C12 = 0.000790;
    }

    /// <summary>
    /// NXP MPL3115A2 pressure sensor and altimeter, 200 to 1100 hPa, I2C 0x60.
    /// <list type="bullet">
    /// <item>WHO_AM_I 0C = 0xC4. STATUS 00 and 06: PTDR, PDR, TDR and their overwrite bits, only with the flag generators of
    /// PT_DATA_CFG 13 on; reading a value's high byte clears its bits. OUT_P 01-03: 1/4 Pa, or 1/16 m when ALT is set; OUT_T
    /// 04-05: 1/16 °C.</item>
    /// <item>CTRL_REG1 26: SBYB, OST (one measurement; clears itself in standby), RST, oversampling (6 to 512 ms), ALT.
    /// CTRL_REG2 27: a measurement every 2^ST seconds. BAR_IN 14 is the sea-level pressure; OFF_P, OFF_T, OFF_H 2B-2D.</item>
    /// <item>Data ready goes to INT1, <see cref="SensorChip.Interrupt"/>, or INT2, <see cref="Interrupt2"/>.</item>
    /// </list>
    /// The FIFO, the alarms, the minimum, maximum and delta registers are only storage. With DREM the real chip raises the
    /// flags when the value changed; here they come with each measurement, as noise makes it in a real chip.
    /// </summary>
    [Chip("MPL3115A2", 0x60)]
    public class MPL3115A2 : RegisterChip
    {
        public MPL3115A2(IMachine machine) : base(machine)
        {
            Interrupt2 = new GPIO();
            Reset();
        }

        public GPIO Interrupt2 { get; }

        [Measures("hPa", 200, 1100)] public double Pressure { get; set; } = 1013.25;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override void PowerOn()
        {
            Registers[0x0C] = 0xC4;
            Big(0x14, 0xC5E7);
            ShowReady();
        }

        protected override int Next(int register)
        {
            return register == 0x05 ? 0x00 : register == 0x0B ? 0x06 : register == 0x2D ? 0x0C : register + 1 & 0xFF;
        }

        protected override bool InterruptUsed => Bit(0x29, 7);

        protected override byte ReadRegister(int register)
        {
            if(register == 0x06)
            {
                return Registers[Status];
            }
            var value = Registers[register];
            if(register == 0x01 || register == 0x04)
            {
                Registers[Status] &= (byte)(register == 0x01 ? ~0xCC : ~0xAA);
                ShowReady();
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register < 0x13 && register != 0x0F || register > 0x2D)
            {
                return;
            }
            if(register == Control1 && (value & 0x04) != 0)
            {
                Reset();
                return;
            }
            var before = Registers[register];
            Registers[register] = value;
            if(register == Control1)
            {
                if((value & 0x01) != 0 && (before & 0x01) == 0)
                {
                    Continuous(1 << Bits(0x27, 0, 4));
                }
                else if((value & 0x03) == 0)
                {
                    StopSampling();
                }
                if((value & 0x02) != 0 && (before & 0x02) == 0)
                {
                    if((value & 0x01) == 0)
                    {
                        Single(Duration);
                    }
                    else
                    {
                        Sample();
                    }
                }
            }
            ShowReady();
        }

        protected override void Sample()
        {
            var hectopascal = Pressure + (sbyte)Registers[0x2B] * 0.04;
            if(Bit(Control1, 7))
            {
                var metres = 44330.77 * (1 - Math.Pow(hectopascal * 100 / ((Registers[0x14] << 8 | Registers[0x15]) * 2), 0.1902632));
                Big(0x01, Signed((metres + (sbyte)Registers[0x2D]) * 16, 20) << 4, 3);
            }
            else
            {
                Big(0x01, Unsigned(hectopascal * 400, 20) << 4, 3);
            }
            Big(0x04, Signed((Temperature + (sbyte)Registers[0x2C] * 0.0625) * 16, 12) << 4);
            var flags = (Bit(0x13, 1) ? 0x04 : 0) | (Bit(0x13, 0) ? 0x02 : 0);
            flags |= Bit(0x13, 2) && flags != 0 ? 0x08 : 0;
            Registers[Status] = (byte)(Registers[Status] & 0xF0 | (Registers[Status] & flags) << 4 | flags);
            if(!Bit(Control1, 0))
            {
                Put(Control1, 1, false);
            }
            ShowReady();
        }

        private double Duration => (2 + (4 << Bits(Control1, 3, 3))) / 1000.0;

        private void ShowReady()
        {
            var ready = Bit(0x29, 7) && (Registers[Status] & 0x88) != 0;
            Put(0x12, 7, ready);
            Interrupt.Set((ready && Bit(0x2A, 7)) == Bit(0x28, 5));
            Interrupt2.Set((ready && !Bit(0x2A, 7)) == Bit(0x28, 1));
        }

        private const int Status = 0x00;
        private const int Control1 = 0x26;
    }
}
