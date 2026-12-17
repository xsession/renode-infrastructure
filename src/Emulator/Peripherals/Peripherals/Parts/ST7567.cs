//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Sitronix ST7567 / ST7567A / ST7567S, 65 x 132 monochrome LCD controller: the <see cref="ST7565"/> command set
    /// (the same codes for display on/off, start line, page, column, ADC (SEG direction), reverse, all pixel on, bias,
    /// read-modify-write, reset, COM direction, power control, regulation ratio, EV and power save), with these
    /// differences from the ST7567A data sheet V1.3:
    /// <list type="bullet">
    /// <item>the column address wraps to 0 after column 131 (9-2-6) instead of stopping;</item>
    /// <item>booster F8 + BL (4x / 5x, one bit) (9-2-20); no static indicator (AC / AD are not commands);</item>
    /// <item>N-line inversion 85 + count / release 84, extension command set FF (enter) / FE (leave) with high power
    /// mode and display setting mode (duty, bias, frame rate): state only, the glass is shown at 1/65 duty;</item>
    /// <item>I2C (ST7567A / ST7567S "i" parts): slave address 0111 1 SA1 SA0 (0x3C-0x3F, register the model at the
    /// strapped one; U8g2 uses 0x3C, and 0x3F for its HEM6432 constructor); each command word is a control byte
    /// (Co = bit 7, A0 = bit 6) and a data byte; after a control byte with Co = 0 only data bytes follow, commands or
    /// RAM data by that A0 (6-4-5). Writes only (the I2C interface has no read here).</item>
    /// </list>
    /// </summary>
    public class ST7567 : ST7565, II2CPeripheral
    {
        public ST7567(IMachine machine, int width = 128, int height = 64, int segmentOffset = 0, bool mirrorX = true,
            bool mirrorY = false, bool iconRow = false) : base(width, height, segmentOffset, mirrorX, mirrorY, iconRow, true)
        {
        }

        public void Write(byte[] data)
        {
            var i = 0;
            while(i < data.Length)
            {
                var control = data[i++];
                var co = (control & 0x80) != 0;
                var a0 = (control & 0x40) != 0;
                if(co)
                {
                    if(i < data.Length)
                    {
                        Byte(a0, data[i++]);
                    }
                    continue;
                }
                for(; i < data.Length; i++)
                {
                    Byte(a0, data[i]);
                }
            }
        }

        public byte[] Read(int count = 1)
        {
            return Enumerable.Repeat((byte)0, count).ToArray();
        }
    }
}
