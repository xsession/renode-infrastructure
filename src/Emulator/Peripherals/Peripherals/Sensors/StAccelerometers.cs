//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// ST LIS3DH 3-axis accelerometer, I2C 0x18 (SA0 low) or 0x19, or SPI. Bit 7 of the sub-address (bit 6 over SPI)
    /// makes the address advance.
    /// <list type="bullet">
    /// <item>WHO_AM_I 0F = 0x33, CTRL_REG1 20 (ODR, LPen, axes; 0x07 after power-on: powered down), CTRL_REG4 23 (BDU,
    /// FS ±2/4/8/16 g, HR), CTRL_REG3 22 (I1_ZYXDA puts data ready on <see cref="SensorChip.Interrupt"/>).</item>
    /// <item>STATUS_REG 27: XDA-ZDA and ZYXDA with each sample, the overrun bits when one was not read; reading an
    /// axis' high byte clears its bits. OUT 28-2D, left-justified: 8 bits in low-power, 10 in normal and 12 in
    /// high-resolution mode.</item>
    /// <item>The auxiliary ADC's temperature (TEMP_CFG_REG 1F, OUT_ADC3 0C-0D): 1 digit/°C around 25 °C.</item>
    /// </list>
    /// FIFO, filters, self-test and the motion interrupts are only storage.
    /// </summary>
    [Chip("LIS3DH", 0x18)]
    public class LIS3DH : RegisterChip
    {
        public LIS3DH(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("g", -16, 16)] public double AccelerationX { get; set; }
        [Measures("g", -16, 16)] public double AccelerationY { get; set; }
        [Measures("g", -16, 16)] public double AccelerationZ { get; set; } = 1;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override void PowerOn()
        {
            Registers[WhoAmI] = 0x33;
            Registers[0x1E] = 0x10;
            Registers[Control1] = 0x07;
            Interrupt.Unset();
        }

        protected override int Address(byte first)
        {
            advances = (first & 0x80) != 0;
            return first & 0x7F;
        }

        protected override int SpiAddress(byte first)
        {
            advances = (first & 0x40) != 0;
            return first & 0x3F;
        }

        protected override int Next(int register) => advances ? register + 1 & 0x7F : register;

        protected override bool InterruptUsed => Bit(Control3, 4);

        protected override byte ReadRegister(int register)
        {
            var value = Registers[register];
            if(register >= Output && register < Output + 6 && (register & 1) == 1)
            {
                var axis = (register - Output) / 2;
                Registers[Status] &= (byte)~(0x11 << axis);
                if((Registers[Status] & 0x07) == 0)
                {
                    Registers[Status] &= 0x77;
                    Interrupt.Unset();
                }
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register < 0x1E || register == Status || register >= Output && register < Output + 6)
            {
                return;
            }
            Registers[register] = value;
            switch(register)
            {
            case Control1:
            case Control3:
            case Control4:
                var rate = Rate;
                if(rate == 0)
                {
                    StopSampling();
                }
                else if(register == Control1 || !Converting || InterruptUsed)
                {
                    Continuous(1 / rate);
                }
                break;
            case Control5:
                Put(Control5, 7, false);                                // BOOT is done at once
                break;
            }
        }

        protected override void Sample()
        {
            var bits = Bit(Control1, 3) ? 8 : Bit(Control4, 3) ? 12 : 10;
            var range = Bits(Control4, 4, 2);
            var digit = new[] { 1.0, 2.0, 4.0, 12.0 }[range] / 1000 * (1 << 12 - bits);          // g per digit, Table 4
            var axes = new[] { AccelerationX, AccelerationY, AccelerationZ };
            for(var i = 0; i < 3; i++)
            {
                if(!Bit(Control1, i))
                {
                    continue;
                }
                Little(Output + 2 * i, Signed(axes[i] / digit, bits) << 16 - bits);
                Put(Status, 4 + i, Bit(Status, i));
                Put(Status, i, true);
            }
            Put(Status, 7, Bit(Status, 3));
            Put(Status, 3, true);
            if((Registers[0x1F] & 0xC0) == 0xC0)
            {
                Little(0x0C, Signed(Temperature - 25, 8) << 8);
                Registers[0x07] |= 0x44;
            }
            if(Bit(Control3, 4))
            {
                Interrupt.Set();
            }
        }

        private double Rate
        {
            get
            {
                var low = Bit(Control1, 3);
                return new[] { 0, 1, 10, 25, 50, 100, 200, 400, low ? 1600 : 0, low ? 5376 : 1344, 0, 0, 0, 0, 0, 0 }[Bits(Control1, 4, 4)];
            }
        }

        private bool advances;

        private const int WhoAmI = 0x0F;
        private const int Control1 = 0x20;
        private const int Control3 = 0x22;
        private const int Control4 = 0x23;
        private const int Control5 = 0x24;
        private const int Status = 0x27;
        private const int Output = 0x28;
    }
}
