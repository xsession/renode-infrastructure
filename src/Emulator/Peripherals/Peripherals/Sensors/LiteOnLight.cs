//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Lite-On LTR-390UV ambient light and ultraviolet sensor, I2C 0x53. Registers: 00 MAIN_CTRL (reset, UV mode, enable), 04
    /// resolution and rate, 05 gain, 06 PART_ID (B2), 07 MAIN_STATUS (cleared by reading), 0D-0F ambient light, 10-12
    /// ultraviolet, 19 INT_CFG, 1A persistence, 21-26 thresholds, 27 variance. One channel is measured at a time.
    /// <para>Counts are 1.667 per lux at gain 1 and 100 ms (the formula of the data sheet), and 2300 per UV index at gain 18 and
    /// 400 ms: the number the makers of drivers use; a later data sheet says 1810.</para>
    /// </summary>
    [Chip("LTR390", 0x53)]
    public class LTR390 : RegisterChip
    {
        public LTR390(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("lx", 0, 157000)] public double Illuminance { get; set; } = 250.0;
        [Measures("UVI", 0, 15)] public double UltravioletIndex { get; set; } = 3.0;

        protected override bool InterruptUsed => Bit(INT_CFG, 2);

        protected override void PowerOn()
        {
            Registers[RATE] = 0x22;
            Registers[GAIN] = 0x01;
            Registers[0x06] = 0xB2;
            Registers[STATUS] = 0x20;
            Registers[INT_CFG] = 0x10;
            Little(0x21, 0x0FFFFF, 3);
            outside = 0;
            Interrupt.Set(true);
        }

        protected override byte ReadRegister(int register)
        {
            var value = Registers[register];
            if(register == STATUS)
            {
                Registers[STATUS] = 0;
                Interrupt.Set(true);
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case CTRL:
                if((value & 0x10) != 0)
                {
                    Reset();
                    return;
                }
                Registers[CTRL] = (byte)(value & 0x0A);
                Restart();
                break;
            case RATE:
                Registers[RATE] = (byte)(value & 0x77);
                Restart();
                break;
            case GAIN: case 0x27:
                Registers[register] = (byte)(value & 0x07);
                break;
            case INT_CFG:
                Registers[register] = (byte)(value & 0x3C);
                outside = 0;
                break;
            case 0x1A:
                Registers[register] = (byte)(value & 0xF0);
                break;
            default:
                if(register >= 0x21 && register <= 0x26)
                {
                    Registers[register] = (byte)(register % 3 == 2 ? value & 0x0F : value);
                }
                break;
            }
        }

        protected override void Sample()
        {
            var ultraviolet = Bit(CTRL, 3);
            var gain = new[] { 1, 3, 6, 9, 18 }[Math.Min(4, Bits(GAIN, 0, 3))];
            var counts = ultraviolet ? UltravioletIndex * 2300 * gain / 18 * Conversion / 0.4 : Illuminance / 0.6 * gain * Conversion / 0.1;
            var value = Unsigned(counts, new[] { 20, 19, 18, 17, 16, 13, 13, 13 }[Bits(RATE, 4, 3)]);
            Little(ultraviolet ? 0x10 : 0x0D, value, 3);
            Put(STATUS, 3, true);
            if(Bits(INT_CFG, 4, 2) == (ultraviolet ? 3 : 1))
            {
                var changed = Bit(INT_CFG, 3) ? Math.Abs(value - last) > 8 << Bits(0x27, 0, 3) : value > Three(0x21) || value < Three(0x24);
                outside = changed ? outside + 1 : 0;
                if(outside > Bits(0x1A, 4, 4))
                {
                    Put(STATUS, 4, true);
                    Interrupt.Set(!Bit(INT_CFG, 2));
                }
            }
            last = value;
            Single(Math.Max(Conversion, new[] { 0.025, 0.05, 0.1, 0.2, 0.5, 1, 2, 2 }[Bits(RATE, 0, 3)]));
        }

        private void Restart()
        {
            StopSampling();
            if(Bit(CTRL, 1))
            {
                Single(Conversion);
            }
        }

        private int Three(int register) => Registers[register] | Registers[register + 1] << 8 | Registers[register + 2] << 16;

        private double Conversion => new[] { 0.4, 0.2, 0.1, 0.05, 0.025, 0.0125, 0.0125, 0.0125 }[Bits(RATE, 4, 3)];

        private int outside, last;

        private const int CTRL = 0x00, RATE = 0x04, GAIN = 0x05, STATUS = 0x07, INT_CFG = 0x19;
    }

    /// <summary>
    /// Lite-On LTR-329ALS ambient light sensor, I2C 0x29. Registers: 80 ALS_CONTR (gain, reset, active), 85 integration time
    /// and rate, 86 PART_ID (A0), 87 MANUFAC_ID (05), 88-89 channel 1 (infrared), 8A-8B channel 0 (visible and infrared), 8C
    /// status. Reading 88 holds the four data bytes until 8B is read.
    /// <para>Daylight gives channel 1 a quarter of the sum of both, inside what the LTR-303ALS data sheet has for a white LED
    /// (0.15 to 0.35); the counts are the inverse of the maker's lux formula for that ratio.</para>
    /// </summary>
    [Chip("LTR329", 0x29)]
    public class LTR329 : RegisterChip
    {
        public LTR329(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("lx", 0, 64000)] public double Illuminance { get; set; } = 250.0;

        protected override bool InterruptUsed => false;

        protected override void PowerOn()
        {
            Registers[RATE] = 0x03;
            Registers[0x86] = 0xA0;
            Registers[0x87] = 0x05;
            held = fresh = false;
            visible = infrared = 0;
            Interrupt.Set(true);
        }

        protected override byte ReadRegister(int register)
        {
            if(register == 0x88)
            {
                Show();
                held = true;
            }
            var value = Registers[register];
            if(register == 0x8B)
            {
                held = false;
                Registers[STATUS] &= 0xF3;                                  // the data is no longer new, the interrupt is over
                Interrupt.Set(!ActiveLow);
                if(fresh)
                {
                    Show();
                }
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case CONTROL:
                if((value & 2) != 0)
                {
                    Reset();
                    return;
                }
                Registers[CONTROL] = (byte)(value & 0x1D);
                Restart();
                break;
            case RATE:
                Registers[RATE] = (byte)(value & 0x3F);
                Restart();
                break;
            }
        }

        protected override void Sample()
        {
            var total = Illuminance / (1.7743 * (1 - InfraredPart) + 1.1059 * InfraredPart) * Gain * Integration / 0.1;
            visible = Unsigned(total * (1 - InfraredPart), 16);
            infrared = Unsigned(total * InfraredPart, 16);
            fresh = true;
            Registers[STATUS] = (byte)(Registers[STATUS] & 0x08 | Bits(CONTROL, 2, 3) << 4 | 0x04);
            if(!held)
            {
                Show();
            }
            Judge(visible);
        }

        /// <summary>What a new value of channel 0 does to the interrupt.</summary>
        protected virtual void Judge(int value)
        {
        }

        protected virtual bool ActiveLow => true;

        protected const int CONTROL = 0x80, RATE = 0x85, STATUS = 0x8C;

        private void Show()
        {
            Little(0x88, infrared);
            Little(0x8A, visible);
            fresh = false;
        }

        private void Restart()
        {
            StopSampling();
            if(Bit(CONTROL, 0))
            {
                Continuous(Math.Max(Integration, new[] { 0.05, 0.1, 0.2, 0.5, 1, 2, 2, 2 }[Bits(RATE, 0, 3)]));
            }
        }

        private double Integration => new[] { 0.1, 0.05, 0.2, 0.4, 0.15, 0.25, 0.3, 0.35 }[Bits(RATE, 3, 3)];

        private int Gain => new[] { 1, 2, 4, 8, 1, 1, 48, 96 }[Bits(CONTROL, 2, 3)];

        private int visible, infrared;
        private bool held, fresh;

        private const double InfraredPart = 0.25;
    }

    /// <summary>
    /// Lite-On LTR-303ALS: an <see cref="LTR329"/> with an interrupt pin. 8F its mode and polarity, 97-98 upper and 99-9A lower
    /// threshold of channel 0, 9E persistence. The interrupt ends when the data is read.
    /// </summary>
    [Chip("LTR303", 0x29)]
    public class LTR303 : LTR329
    {
        public LTR303(IMachine machine) : base(machine)
        {
        }

        protected override bool InterruptUsed => Bit(INTERRUPT, 1);

        protected override bool ActiveLow => !Bit(INTERRUPT, 2);

        protected override void PowerOn()
        {
            base.PowerOn();
            Registers[INTERRUPT] = 0x08;
            Little(0x97, 0xFFFF);
            outside = 0;
        }

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case INTERRUPT:
                Registers[INTERRUPT] = (byte)(value & 0x06 | 0x08);
                Interrupt.Set(ActiveLow);
                break;
            case 0x97: case 0x98: case 0x99: case 0x9A:
                Registers[register] = value;
                break;
            case 0x9E:
                Registers[register] = (byte)(value & 0x0F);
                break;
            default:
                base.WriteRegister(register, value);
                break;
            }
        }

        protected override void Judge(int value)
        {
            outside = value > (Registers[0x97] | Registers[0x98] << 8) || value < (Registers[0x99] | Registers[0x9A] << 8) ? outside + 1 : 0;
            if(InterruptUsed && outside > Bits(0x9E, 0, 4))
            {
                Put(STATUS, 3, true);
                Interrupt.Set(!ActiveLow);
            }
        }

        private int outside;

        private const int INTERRUPT = 0x8F;
    }
}
