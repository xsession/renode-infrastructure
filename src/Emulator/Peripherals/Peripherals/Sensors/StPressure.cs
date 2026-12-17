//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// ST LPS22HB pressure sensor, 260 to 1260 hPa, I2C 0x5C (SA0 low) or 0x5D, or SPI.
    /// <list type="bullet">
    /// <item>WHO_AM_I 0F = 0xB1; CTRL_REG1 10 (ODR 1/10/25/50/75 Hz, BDU); CTRL_REG2 11 (IF_ADD_INC, set after power-on;
    /// SWRESET; ONE_SHOT, which clears itself when the measurement is done); CTRL_REG3 12 (DRDY puts data ready on
    /// <see cref="SensorChip.Interrupt"/>, INT_H_L turns it around).</item>
    /// <item>STATUS 27: P_DA and T_DA, cleared by reading the high byte of their output; the overrun bits.
    /// PRESS_OUT 28-2A 4096 LSB/hPa, TEMP_OUT 2B-2C 100 LSB/°C.</item>
    /// </list>
    /// FIFO, the threshold interrupt, AUTOZERO and the low-pass filter are only storage; RPDS is subtracted.
    /// </summary>
    [Chip("LPS22HB", 0x5C)]
    public class LPS22HB : RegisterChip
    {
        public LPS22HB(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("hPa", 260, 1260)] public double Pressure { get; set; } = 1013.25;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override void PowerOn()
        {
            Registers[WhoAmI] = 0xB1;
            Registers[Control2] = 0x10;
            ShowReady();
        }

        protected override int Next(int register) => !Bit(Control2, 4) ? register : register == 0x2C ? 0x28 : register + 1 & 0x7F;

        protected override bool InterruptUsed => Bit(Control3, 2);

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
            if(register == WhoAmI || register >= 0x25 && register < 0x33)
            {
                return;
            }
            Registers[register] = value;
            if(register == Control2 && Bit(Control2, 2))
            {
                Reset();
            }
            else if(register == Control2)
            {
                Put(Control2, 7, false);
                if(Bit(Control2, 0) && Bits(Control1, 4, 3) == 0)
                {
                    Single(0.0132);                                     // low-noise mode; 4.7 ms with LC_EN
                }
            }
            else if(register == Control1 || register == Control3)
            {
                var rate = new[] { 0, 1, 10, 25, 50, 75, 0, 0 }[Bits(Control1, 4, 3)];
                if(rate != 0)
                {
                    Continuous(1.0 / rate);
                }
                else if(Period > 0)
                {
                    StopSampling();
                }
                ShowReady();
            }
        }

        protected override void Sample()
        {
            Put(Control2, 0, false);
            Little(0x28, Signed(Pressure * 4096, 24) - (short)(Registers[0x18] | Registers[0x19] << 8) * 256, 3);
            Little(0x2B, Signed(Temperature * 100, 16));
            Registers[Status] = (byte)(Registers[Status] << 4 & 0x30 | 0x03);
            ShowReady();
        }

        private void ShowReady()
        {
            Interrupt.Set((Bit(Control3, 2) && Bit(Status, 0)) != Bit(Control3, 7));
        }

        private const int WhoAmI = 0x0F;
        private const int Control1 = 0x10;
        private const int Control2 = 0x11;
        private const int Control3 = 0x12;
        private const int Status = 0x27;
    }
}
