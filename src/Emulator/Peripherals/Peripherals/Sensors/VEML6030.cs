//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Vishay VEML6030 ambient light sensor, I2C 0x48 (ADDR high) or 0x10 (ADDR low). Data sheet rev 1.8 (2024), Linux veml6030.c:
    /// <list type="bullet">
    /// <item>16-bit registers, low byte first: 00 ALS_CONF (reset 0x0001: shut down; gain 12..11 x1/x2/x1/8/x1/4, IT 9..6
    /// 25-800 ms, PERS 5..4 1/2/4/8, INT_EN 1, SD 0), 01 ALS_WH, 02 ALS_WL, 03 PSM, 04 ALS, 05 WHITE, 06 ALS_INT (bit 15 low,
    /// bit 14 high threshold crossed; reading clears), 07 ID: 0x81 in the low byte, 0xC4 (address 0x10) or 0xD4 (0x48) in the
    /// high one.</item>
    /// <item>0.0042 lx per count at gain x2 and 800 ms, doubling with each halving of gain or time (rev 1.8; older sheets and
    /// the SparkFun library use 0.0036).</item>
    /// <item>INT (<see cref="SensorChip.Interrupt"/>, active low) with INT_EN when ALS goes above WH or below WL for PERS
    /// measurements in a row.</item>
    /// </list>
    /// A new value is there after one integration time (the first one after leaving shutdown too; the sheet asks for 2.5 ms
    /// before the first measurement starts, not modelled). WHITE is set from <see cref="White"/> with the same factor (the
    /// sheet gives no white sensitivity). Power-saving mode is only storage.
    /// </summary>
    [Chip("VEML6030", 0x48)]
    public class VEML6030 : WordChip
    {
        public VEML6030(IMachine machine, int address = 0x48) : base(machine, true)
        {
            identity = address == 0x10 ? 0xC481 : 0xD481;
            Reset();
        }

        [Measures("lx", 0, 120000)] public double Illuminance { get; set; } = 100;
        [Measures("lx", 0, 120000)] public double White { get; set; } = 100;

        protected override bool InterruptUsed => (Registers[Config] & 0x0002) != 0;

        protected override void PowerOn()
        {
            Registers[Config] = 0x0001;
            Registers[Id] = identity;
            count = 0;
            Interrupt.Set(true);
        }

        protected override int ReadRegister(int register)
        {
            var value = register <= Id ? Registers[register] : 0;
            if(register == Flags)
            {
                Registers[Flags] = 0;
                Interrupt.Set(true);
            }
            return value;
        }

        protected override void WriteRegister(int register, int value)
        {
            if(register > 0x03)
            {
                return;
            }
            Registers[register] = value & (register == Config ? 0x1BF3 : register == 0x03 ? 0x0007 : 0xFFFF);
            if(register == Config)
            {
                if((value & 1) != 0)
                {
                    StopSampling();
                }
                else
                {
                    Continuous(IntegrationTime);
                }
            }
        }

        protected override void Sample()
        {
            var perCount = LuxPerCount;
            Registers[Light] = Unsigned(Illuminance / perCount, 16);
            Registers[0x05] = Unsigned(White / perCount, 16);
            if((Registers[Config] & 0x0002) == 0)
            {
                count = 0;
                return;
            }
            var high = Registers[Light] > Registers[0x01];
            var low = Registers[Light] < Registers[0x02];
            count = high || low ? count + 1 : 0;
            if(count >= 1 << (Registers[Config] >> 4 & 3))
            {
                Registers[Flags] |= high ? 0x4000 : 0x8000;
                Interrupt.Set(false);
            }
        }

        private double IntegrationTime
        {
            get
            {
                switch(Registers[Config] >> 6 & 0xF)
                {
                case 0xC: return 0.025;
                case 0x8: return 0.05;
                case 0x1: return 0.2;
                case 0x2: return 0.4;
                case 0x3: return 0.8;
                default: return 0.1;
                }
            }
        }

        private double LuxPerCount
        {
            get
            {
                var gain = new[] { 1.0, 2.0, 0.125, 0.25 }[Registers[Config] >> 11 & 3];
                return 0.0042 * 2 / gain * 0.8 / IntegrationTime;
            }
        }

        private readonly int identity;
        private int count;

        private const int Config = 0x00;
        private const int Light = 0x04;
        private const int Flags = 0x06;
        private const int Id = 0x07;
    }
}
