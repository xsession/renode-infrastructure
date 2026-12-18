//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// ST LPS22HH pressure sensor, 260 to 1260 hPa, I2C 0x5C (SA0 low) or 0x5D, or SPI (bit 7 of the first byte reads).
    /// Data sheet DocID030890 rev 2, ST lps22hh-pid, Linux st_pressure_core.c:
    /// <list type="bullet">
    /// <item>WHO_AM_I 0F = 0xB3. CTRL_REG1 10: ODR 6..4 (one-shot/power-down, 1, 10, 25, 50, 75, 100, 200 Hz), BDU 1.
    /// CTRL_REG2 11 (reset 0x10): BOOT 7, INT_H_L 6 (1 active low), PP_OD 5, IF_ADD_INC 4, SWRESET 2 (clears itself),
    /// LOW_NOISE_EN 1, ONE_SHOT 0 (with ODR 000; clears itself when the data is ready). CTRL_REG3 12: DRDY 2 puts data
    /// ready on <see cref="SensorChip.Interrupt"/>.</item>
    /// <item>STATUS 27: P_DA 0, T_DA 1, P_OR 4, T_OR 5. PRESS_OUT 28-2A (24 bits, 4096 LSB/hPa), TEMP_OUT 2B-2C (100 LSB/°C),
    /// low byte first.</item>
    /// </list>
    /// Not found in the sources opened: how P_DA/T_DA clear (here, as in the LPS22HB model, by reading PRESS_OUT_H and
    /// TEMP_OUT_H) and the one-shot conversion time (here 13.2 ms, the LPS22HB's low-noise time, as a stand-in).
    /// FIFO, thresholds, reference/AUTOZERO and the low-pass filter are only storage; RPDS 18-19 is subtracted.
    /// </summary>
    [Chip("LPS22HH", 0x5C)]
    public class LPS22HH : RegisterChip
    {
        public LPS22HH(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("hPa", 260, 1260)] public double Pressure { get; set; } = 1013.25;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override void PowerOn()
        {
            Registers[WhoAmI] = 0xB3;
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
            if(register == WhoAmI || register >= 0x24 && register < 0x2D)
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
                    Single(OneShotTime);
                }
                ShowReady();
            }
            else if(register == Control1 || register == Control3)
            {
                var rate = new[] { 0, 1, 10, 25, 50, 75, 100, 200 }[Bits(Control1, 4, 3)];
                if(rate != 0)
                {
                    if(register == Control1 || !Converting)
                    {
                        Continuous(1.0 / rate);
                    }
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
            Interrupt.Set((Bit(Control3, 2) && Bit(Status, 0)) != Bit(Control2, 6));
        }

        private const int WhoAmI = 0x0F;
        private const int Control1 = 0x10;
        private const int Control2 = 0x11;
        private const int Control3 = 0x12;
        private const int Status = 0x27;
        private const double OneShotTime = 0.0132;
    }
}
