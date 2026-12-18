//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Silan SC7A20 accelerometer, I2C 0x18 or 0x19 (SDO), or SPI. Register-compatible with the LIS2DH (Linux st_accel_core.c:
    /// "even though the WAI value is different") and its data sheet v0.4 lists the LIS3DH/LIS2DH12 map: WHO_AM_I 0F = 0x11,
    /// CTRL_REG1 20 (0x07 after power-on), CTRL_REG3-5, STATUS_REG 27, OUT 28-2D; see <see cref="LIS3DH"/> for the behaviour.
    /// Differences kept here: WHO_AM_I, and the data sheet's high-resolution sensitivity of 8 mg per digit at ±16 g (LIS2DH12:
    /// 12; Linux uses 12 for both, which disagrees with Silan's sheet). Not in the sheet's table: STATUS_REG_AUX 07 (reads 0
    /// here), and the temperature formula (OUT_TEMP 0C-0D is listed without one; the LIS3DH's is kept); register 1E is NVM_WR
    /// here, storage only. ODR code 9 is 1.25 kHz (5 kHz low-power) in Silan's sheet; the rate used is the LIS3DH's 1.344 kHz.
    /// </summary>
    [Chip("SC7A20", 0x18)]
    public class SC7A20 : LIS3DH
    {
        public SC7A20(IMachine machine) : base(machine)
        {
        }

        protected override void PowerOn()
        {
            base.PowerOn();
            Registers[0x0F] = 0x11;
            Registers[0x1E] = 0;
        }

        protected override void Sample()
        {
            base.Sample();
            if(Bits(0x23, 4, 2) == 3)
            {
                var bits = Bit(0x20, 3) ? 8 : Bit(0x23, 3) ? 12 : 10;
                var digit = 8.0 / 1000 * (1 << 12 - bits);
                var axes = new[] { AccelerationX, AccelerationY, AccelerationZ };
                for(var i = 0; i < 3; i++)
                {
                    if(Bit(0x20, i))
                    {
                        Little(0x28 + 2 * i, Signed(axes[i] / digit, bits) << 16 - bits);
                    }
                }
            }
        }
    }
}
