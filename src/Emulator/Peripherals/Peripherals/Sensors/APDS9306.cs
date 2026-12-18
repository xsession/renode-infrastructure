//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Broadcom APDS-9306 and APDS-9306-065 ambient light sensors, I2C 0x52. Data sheet AV02-4755EN, Linux apds9306.c:
    /// <list type="bullet">
    /// <item>00 MAIN_CTRL (SW_Reset 4, ALS_EN 1), 04 ALS_MEAS_RATE (reset 0x22: resolution/time 6..4 20 bits/400 ms to 13
    /// bits/3.125 ms, rate 2..0 25 ms to 2 s), 05 ALS_GAIN (reset 0x01: 1, 3, 6, 9, 18), 06 PART_ID (0xB1, 0xB3 for -065),
    /// 07 MAIN_STATUS (reset 0x20: power-on 5, ALS interrupt 4, ALS data 3; cleared by reading), 0A-0C CLEAR_DATA and 0D-0F
    /// ALS_DATA (20 bits, low byte first), 19 INT_CFG (reset 0x10: source 5..4, variance mode 3, ALS_INT_EN 2),
    /// 1A INT_PERSISTENCE (7..4: N+1), 21-23 upper threshold (reset FF FF 0F), 24-26 lower, 27 variance.</item>
    /// <item>Counts from lux by Linux's scale: lux = counts × multiplier / gain / integration gain, multiplier 16.326432
    /// (-065: 14.09712), integration gain 128/64/32/16/8/1 for 400/200/100/50/25/3.125 ms.</item>
    /// <item>INT (<see cref="SensorChip.Interrupt"/>, active low) with ALS_INT_EN when the selected channel leaves the
    /// thresholds for N+1 measurements; MAIN_STATUS bit 4 shows it and reading MAIN_STATUS releases it.</item>
    /// </list>
    /// A measurement is done after the longer of the conversion time and the rate (the sheet: rate is the repetition, the
    /// conversion time below it). The CLEAR channel is set from <see cref="Clear"/>, which the data sheet relates to
    /// irradiance, not lux: the same factor is used. The variance mode is only storage. The "data locked while 07-18 is
    /// read" behaviour holds trivially here, as values change only between transfers.
    /// </summary>
    [Chip("APDS9306", 0x52)]
    [Chip("APDS9306_065", 0x52, "variant=APDS9306_065")]
    public class APDS9306 : RegisterChip
    {
        public APDS9306(IMachine machine, string variant = "APDS9306") : base(machine)
        {
            is065 = variant == "APDS9306_065";
            Reset();
        }

        [Measures("lx", 0, 100000)] public double Illuminance { get; set; } = 100;
        [Measures("lx", 0, 100000)] public double Clear { get; set; } = 100;

        protected override bool InterruptUsed => Bit(IntConfig, 2);

        protected override void PowerOn()
        {
            Registers[Rate] = 0x22;
            Registers[Gain] = 0x01;
            Registers[PartId] = (byte)(is065 ? 0xB3 : 0xB1);
            Registers[Status] = 0x20;
            Registers[IntConfig] = 0x10;
            Registers[0x21] = 0xFF;
            Registers[0x22] = 0xFF;
            Registers[0x23] = 0x0F;
            count = 0;
            Interrupt.Set(true);
        }

        protected override byte ReadRegister(int register)
        {
            var value = Registers[register];
            if(register == Status)
            {
                Registers[Status] = 0;
                Interrupt.Set(true);
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case Control:
                if((value & 0x10) != 0)
                {
                    Reset();
                    return;
                }
                Registers[Control] = (byte)(value & 0x02);
                Restart();
                break;
            case Rate:
            case Gain:
                Registers[register] = (byte)(value & (register == Rate ? 0x77 : 0x07));
                Restart();
                break;
            case IntConfig:
            case 0x1A:
            case 0x21: case 0x22: case 0x23: case 0x24: case 0x25: case 0x26: case 0x27:
                Registers[register] = value;
                break;
            }
        }

        protected override void Sample()
        {
            var factor = (is065 ? 14.09712 : 16.326432) / GainValue / IntegrationGain;
            var bits = new[] { 20, 19, 18, 17, 16, 13, 18, 18 }[Bits(Rate, 4, 3)];
            var als = Unsigned(Illuminance / factor, bits);
            var clear = Unsigned(Clear / factor, bits);
            Little(0x0D, als, 3);
            Little(0x0A, clear, 3);
            Registers[Status] |= 0x08;
            if(!Bit(IntConfig, 2))
            {
                count = 0;
                return;
            }
            var value = Bits(IntConfig, 4, 2) == 0 ? clear : als;
            var upper = Registers[0x21] | Registers[0x22] << 8 | (Registers[0x23] & 0x0F) << 16;
            var lower = Registers[0x24] | Registers[0x25] << 8 | (Registers[0x26] & 0x0F) << 16;
            count = value > upper || value < lower ? count + 1 : 0;
            if(count >= Bits(0x1A, 4, 4) + 1)
            {
                Registers[Status] |= 0x10;
                Interrupt.Set(false);
            }
        }

        private void Restart()
        {
            if(Bit(Control, 1))
            {
                var time = new[] { 0.4, 0.2, 0.1, 0.05, 0.025, 0.003125, 0.1, 0.1 }[Bits(Rate, 4, 3)];
                var rate = new[] { 0.025, 0.05, 0.1, 0.2, 0.5, 1.0, 2.0, 2.0 }[Bits(Rate, 0, 3)];
                Continuous(System.Math.Max(time, rate));
            }
            else
            {
                StopSampling();
            }
        }

        private double GainValue => new[] { 1.0, 3, 6, 9, 18, 1, 1, 1 }[Bits(Gain, 0, 3)];

        private double IntegrationGain => new[] { 128.0, 64, 32, 16, 8, 1, 32, 32 }[Bits(Rate, 4, 3)];

        private readonly bool is065;
        private int count;

        private const int Control = 0x00;
        private const int Rate = 0x04;
        private const int Gain = 0x05;
        private const int PartId = 0x06;
        private const int Status = 0x07;
        private const int IntConfig = 0x19;
    }
}
