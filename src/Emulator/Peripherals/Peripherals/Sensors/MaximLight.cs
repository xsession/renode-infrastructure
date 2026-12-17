//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Maxim (Analog Devices) MAX44009 ambient light sensor, I2C 0x4A (A0 low) or 0x4B. Registers: 00 interrupt status
    /// (reading clears it), 01 interrupt enable, 02 configuration (7 continuous, 6 manual, 3 current division, 2:0
    /// integration time 800 ms to 6.25 ms), 03 lux high byte (exponent 7:4, mantissa 7:4), 04 lux low byte (mantissa
    /// 3:0), 05 and 06 upper and lower threshold (exponent, mantissa high nibble), 07 threshold timer (100 ms steps).
    /// <para>lux = 2^exponent x mantissa x 0.045 (Linux driver; no data sheet could be read). Reading 03 holds the low
    /// byte of the same result for the next read of 04. The chip measures every 800 ms, in continuous mode back to back
    /// (100 ms in automatic mode, the integration time in manual mode). In automatic mode the smallest exponent is taken;
    /// in manual mode the exponent is at least the integration time step plus 3 with current division, so that shorter
    /// times are coarser. Reset values (02 = 03, 05 = FF, 07 = FF) are from memory of the data sheet, not confirmed.</para>
    /// </summary>
    [Chip("MAX44009", 0x4A)]
    public class MAX44009 : RegisterChip
    {
        public MAX44009(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("lx", 0, 188000)] public double Illuminance { get; set; } = 250.0;

        protected override bool InterruptUsed => Bit(1, 0);

        protected override void PowerOn()
        {
            Registers[CONFIG] = 0x03;
            Registers[0x05] = 0xFF;
            Registers[0x07] = 0xFF;
            outsideSince = -1;
            held = -1;
            Interrupt.Set(true);
            Continuous(Period);
        }

        protected override byte ReadRegister(int register)
        {
            if(register == 0x00)
            {
                var value = Registers[0];
                Registers[0] = 0;
                Interrupt.Set(true);
                return value;
            }
            if(register == 0x03)
            {
                held = Registers[0x04];
            }
            if(register == 0x04 && held >= 0)
            {
                var value = (byte)held;
                held = -1;
                return value;
            }
            return Registers[register];
        }

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case 0x01:
                Registers[1] = (byte)(value & 1);
                Interrupt.Set(!(Bit(0, 0) && Bit(1, 0)));
                break;
            case CONFIG:
                Registers[CONFIG] = (byte)(value & 0xCF);
                Continuous(Period);
                break;
            case 0x05: case 0x06: case 0x07:
                Registers[register] = value;
                break;
            }
        }

        protected override void Sample()
        {
            var raw = Illuminance / 0.045;
            var exponent = Bit(CONFIG, 6) ? Bits(CONFIG, 0, 3) + (Bit(CONFIG, 3) ? 3 : 0) : 0;
            while(exponent < 14 && raw / (1 << exponent) > 255.5)
            {
                exponent++;
            }
            var mantissa = Clamp(raw / (1 << exponent), 0, 255);
            Registers[0x03] = (byte)(exponent << 4 | mantissa >> 4);
            Registers[0x04] = (byte)(mantissa & 0x0F);
            var value = mantissa << exponent;
            var upper = (Registers[0x05] & 0x0F) << 4 | 0x0F;
            var lower = (Registers[0x06] & 0x0F) << 4;
            var outside = value > upper << (Registers[0x05] >> 4) || value < lower << (Registers[0x06] >> 4);
            if(!outside)
            {
                outsideSince = -1;
            }
            else
            {
                if(outsideSince < 0)
                {
                    outsideSince = Now;
                }
                if(Now - outsideSince >= Registers[0x07] * 0.1 - 1e-9)
                {
                    Registers[0] = 1;
                    Interrupt.Set(!Bit(1, 0));
                }
            }
        }

        private double Period => !Bit(CONFIG, 7) ? 0.8 : Bit(CONFIG, 6) ? 0.8 / (1 << Bits(CONFIG, 0, 3)) : 0.1;

        private double outsideSince;
        private int held;

        private const int CONFIG = 0x02;
    }
}
