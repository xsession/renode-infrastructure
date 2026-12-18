//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Renesas (Intersil) ISL29125 RGB light sensor, I2C 0x44. Data sheet FN8424.3, SparkFun ISL29125 library:
    /// <list type="bullet">
    /// <item>00 device ID 0x7D; writing 0x46 to it resets every register (STATUS included). CONFIG1 01: SYNC 5, BITS 4
    /// (16/12 bits), RNG 3 (375/10000 lx), MODE 2..0 (power-down, G, R, B, standby, GRB, GR, GB). CONFIG2 02 IR
    /// compensation, CONFIG3 03 (CONVEN 4, PRST 3..2, INTSEL 1..0), thresholds 04-07 (low byte first).</item>
    /// <item>STATUS 08 (power-up 0x04): RGBCF 5..4 (channel being converted: G, R, B), BOUTF 2 (set at power-up, cleared by an
    /// I2C write to 08 per the sheet; here any write to it), CONVENF 1 (conversion done), RGBTHF 0 (interrupt). Reading
    /// STATUS clears CONVENF and RGBTHF.</item>
    /// <item>GREEN 09-0A, RED 0B-0C, BLUE 0D-0E, low byte first: full scale (65535, or 4095 with 12 bits) is the range in
    /// lux.</item>
    /// <item>INT (<see cref="SensorChip.Interrupt"/>, active low): with INTSEL 1/2/3 when G/R/B leaves the thresholds for
    /// 1/2/4/8 conversions (PRST), or with CONVEN at the end of each conversion; reading STATUS releases it.</item>
    /// </list>
    /// A conversion takes 101 ms per channel at 16 bits (6.25 ms at 12, scaled by the sheet's 16 x per 4 bits; not stated);
    /// in RGB mode the three are done one after another and the cycle repeats. The colours are given in lux of each
    /// channel; the IR compensation and SYNC are only storage. Reading STATUS clearing CONVENF is not stated in the sheet.
    /// </summary>
    [Chip("ISL29125", 0x44)]
    public class ISL29125 : RegisterChip
    {
        public ISL29125(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("lx", 0, 10000)] public double Red { get; set; } = 100;
        [Measures("lx", 0, 10000)] public double Green { get; set; } = 100;
        [Measures("lx", 0, 10000)] public double Blue { get; set; } = 100;

        protected override bool InterruptUsed => Bits(Config3, 0, 2) != 0 || Bit(Config3, 4);

        protected override void PowerOn()
        {
            Registers[0x00] = 0x7D;
            Registers[Status] = 0x04;
            slot = 0;
            count = 0;
            Interrupt.Set(true);
        }

        protected override byte ReadRegister(int register)
        {
            var value = Registers[register];
            if(register == Status)
            {
                Registers[Status] &= 0x34;
                Interrupt.Set(true);
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register == 0x00)
            {
                if(value == 0x46)
                {
                    StopSampling();
                    Reset();
                    Registers[Status] = 0;
                }
                return;
            }
            if(register == Status)
            {
                Put(Status, 2, false);
                return;
            }
            if(register > 0x07)
            {
                return;
            }
            Registers[register] = value;
            if(register == Config1)
            {
                slot = 0;
                var channels = Channels;
                if(channels.Length == 0)
                {
                    StopSampling();
                    Registers[Status] &= 0x0F;
                }
                else
                {
                    Continuous(Bit(Config1, 4) ? 0.00625 : 0.101);
                    Registers[Status] = (byte)(Registers[Status] & 0x0F | channels[0] << 4);
                }
            }
        }

        protected override void Sample()
        {
            var channels = Channels;
            if(channels.Length == 0)
            {
                return;
            }
            var channel = channels[slot % channels.Length];
            var full = Bit(Config1, 3) ? 10000.0 : 375.0;
            var bits = Bit(Config1, 4) ? 12 : 16;
            var light = channel == 1 ? Green : channel == 2 ? Red : Blue;
            var raw = Unsigned(light / full * ((1 << bits) - 1), bits);
            Little(0x09 + 2 * (channel - 1), raw);
            slot = (slot + 1) % channels.Length;
            Registers[Status] = (byte)(Registers[Status] & 0x0F | channels[slot] << 4 | 0x02);
            var interruptChannel = Bits(Config3, 0, 2);
            if(Bit(Config3, 4))
            {
                Put(Status, 0, true);
                Interrupt.Set(false);
            }
            else if(interruptChannel == channel)
            {
                var low = Registers[0x04] | Registers[0x05] << 8;
                var high = Registers[0x06] | Registers[0x07] << 8;
                count = raw < low || raw > high ? count + 1 : 0;
                if(count >= 1 << Bits(Config3, 2, 2))
                {
                    Put(Status, 0, true);
                    Interrupt.Set(false);
                }
            }
        }

        /// <summary>The channels converted in turn: 1 green, 2 red, 3 blue.</summary>
        private int[] Channels
        {
            get
            {
                switch(Bits(Config1, 0, 3))
                {
                case 1: return new[] { 1 };
                case 2: return new[] { 2 };
                case 3: return new[] { 3 };
                case 5: return new[] { 1, 2, 3 };
                case 6: return new[] { 1, 2 };
                case 7: return new[] { 1, 3 };
                default: return new int[0];
                }
            }
        }

        private int slot, count;

        private const int Config1 = 0x01;
        private const int Config3 = 0x03;
        private const int Status = 0x08;
    }
}
