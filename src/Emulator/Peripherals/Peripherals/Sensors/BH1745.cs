//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// ROHM BH1745NUC colour sensor (red, green, blue, clear), I2C 0x38 (ADDR low) or 0x39. Data sheet rev 002, Linux bh1745.c,
    /// Pimoroni bh1745-python:
    /// <list type="bullet">
    /// <item>40 SYSTEM_CONTROL (reset 0x0B): SW_RESET 7 (clears itself), INT_RESET 6, part ID 5..0 = 0x0B. 41 MODE_CONTROL1:
    /// measurement time 160/320/640/1280/2560/5120 ms. 42 MODE_CONTROL2: VALID 7 (new data since the last write of 41-44 or
    /// read of 42), RGBC_EN 4, gain 1..0 (1x, 2x, 16x). 44 MODE_CONTROL3 (the sheet says to write 0x02).</item>
    /// <item>RED 50-51, GREEN 52-53, BLUE 54-55, CLEAR 56-57, DINT 58-59, low byte first. 60 INTERRUPT (status 7, latch 4:
    /// 0 latched until read, source 3..2 R/G/B/C, enable 0), 61 PERSISTENCE (reset 0x01), 62-63 TH (reset FFFF), 64-65 TL,
    /// 92 MANUFACTURER_ID 0xE0.</item>
    /// <item>INT (<see cref="SensorChip.Interrupt"/>, active low) when the source channel is above TH or below TL; reading 60
    /// releases a latched one.</item>
    /// </list>
    /// The channels are given in counts at gain 1x and 160 ms and scale with gain and time (the sheet gives no sensitivity in
    /// physical units). Persistence: 0 every measurement, 1 at each change of state, 2/3 after 4/8 in a row (sheet).
    /// </summary>
    [Chip("BH1745", 0x38)]
    public class BH1745 : RegisterChip
    {
        public BH1745(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("counts", 0, 4000)] public double Red { get; set; } = 100;
        [Measures("counts", 0, 4000)] public double Green { get; set; } = 100;
        [Measures("counts", 0, 4000)] public double Blue { get; set; } = 100;
        [Measures("counts", 0, 4000)] public double Clear { get; set; } = 100;

        protected override bool InterruptUsed => Bit(Interrupt0, 0);

        protected override void PowerOn()
        {
            Registers[SystemControl] = 0x0B;
            Registers[0x61] = 0x01;
            Registers[0x62] = 0xFF;
            Registers[0x63] = 0xFF;
            Registers[0x92] = 0xE0;
            count = 0;
            outside = false;
            Interrupt.Set(true);
        }

        protected override byte ReadRegister(int register)
        {
            var value = Registers[register];
            if(register == Mode2)
            {
                Put(Mode2, 7, false);
            }
            else if(register == Interrupt0 && !Bit(Interrupt0, 4))
            {
                Put(Interrupt0, 7, false);
                Interrupt.Set(true);
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case SystemControl:
                if((value & 0x80) != 0)
                {
                    StopSampling();
                    Reset();
                }
                if((value & 0x40) != 0)
                {
                    Put(Interrupt0, 7, false);
                    Interrupt.Set(true);
                }
                return;
            case Mode1:
            case Mode2:
            case 0x44:
                Registers[register] = (byte)(register == Mode2 ? value & 0x13 : value);
                Put(Mode2, 7, false);
                if(Bit(Mode2, 4))
                {
                    Continuous(MeasurementTime);
                }
                else
                {
                    StopSampling();
                }
                return;
            case Interrupt0:
                Registers[register] = (byte)(value & 0x1D | Registers[register] & 0x80);
                return;
            case 0x61: case 0x62: case 0x63: case 0x64: case 0x65:
                Registers[register] = value;
                return;
            }
        }

        protected override void Sample()
        {
            var factor = new[] { 1, 2, 16, 16 }[Bits(Mode2, 0, 2)] * MeasurementTime / 0.16;
            var values = new[] { Red, Green, Blue, Clear };
            for(var i = 0; i < 4; i++)
            {
                Little(0x50 + 2 * i, Unsigned(values[i] * factor, 16));
            }
            Put(Mode2, 7, true);
            if(!Bit(Interrupt0, 0))
            {
                return;
            }
            var source = Bits(Interrupt0, 2, 2);
            var value = Registers[0x50 + 2 * source] | Registers[0x51 + 2 * source] << 8;
            var now = value > (Registers[0x62] | Registers[0x63] << 8) || value < (Registers[0x64] | Registers[0x65] << 8);
            var persistence = Bits(0x61, 0, 2);
            bool fire;
            if(persistence == 0)
            {
                fire = true;
            }
            else if(persistence == 1)
            {
                fire = now != outside;
            }
            else
            {
                count = now ? count + 1 : 0;
                fire = now && count >= (persistence == 2 ? 4 : 8);
            }
            outside = now;
            if(fire)
            {
                Put(Interrupt0, 7, true);
                Interrupt.Set(false);
            }
            else if(Bit(Interrupt0, 4))
            {
                Put(Interrupt0, 7, false);
                Interrupt.Set(true);
            }
        }

        private double MeasurementTime => 0.16 * (1 << System.Math.Min(5, Bits(Mode1, 0, 3)));

        private int count;
        private bool outside;

        private const int SystemControl = 0x40;
        private const int Mode1 = 0x41;
        private const int Mode2 = 0x42;
        private const int Interrupt0 = 0x60;
    }
}
