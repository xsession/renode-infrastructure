//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Sino Wealth SH1106, the controller of the 1.3 inch 128x64 OLED modules (I2C or 4-wire SPI, as the
    /// <see cref="SSD1306"/>). Its RAM has 132 columns and the 128 of the glass are columns 2 to 129 (drivers add 2);
    /// it has only page addressing (B0-B7, column nibbles 00-1F; the column wraps after 131), no 20-22 addressing
    /// commands and no scrolling: firmware written for the SSD1306's horizontal mode draws every page on top of the
    /// first one, as on the real module. DC-DC control is AD with one byte, pump voltage 30-33.
    /// </summary>
    public class SH1106 : SSD1306
    {
        public SH1106(IMachine machine, int width = 128, int height = 64, int columnOffset = 2)
            : base(machine, width, height, 0x12, 132, columnOffset, true)
        {
        }
    }
}
