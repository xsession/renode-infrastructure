//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System.Collections.Generic;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// AXS15231B (Shenzhen AXS) TFT LCD driver with built-in touch, display side on QSPI (see <see cref="QspiPanel"/>):
    /// the 3.5 in 320 x 480 (JC3248W535) and 180 x 640 bar panels. Frame memory 360 x 640 (Arduino_GFX
    /// AXS15231B_TFTWIDTH / TFTHEIGHT, the controller's maximum); give width / height of the board's glass if the drivers
    /// address it from 0. The vendor init (Arduino_GFX axs15231b_* tables, Espressif esp_lcd_axs15231b) unlocks the panel
    /// registers with BB ... 5A A5 and locks with BB 00 ...; those registers (A0-A4, C1-C9, CF, D0-DF, E0-E5) do not overlap
    /// the DCS commands, so BB is not modelled as a page. Standard MADCTL (Arduino_GFX AXS15231B_MADCTL_*).
    /// Over QSPI, Espressif's driver sends CASET but no RASET and starts a picture with RAMWR only at row 0, continuing with
    /// RAMWRC (3C) below (a whole-width, top-to-bottom refresh); Arduino_GFX sends RASET too. Whether the chip ignores RASET
    /// on QSPI is not documented anywhere found, so RASET is honoured here; both drivers' sequences give the same picture
    /// for full-width bands drawn top to bottom. The touch side is <see cref="AXS15231BTouch"/> (I2C 0x3B).
    /// </summary>
    public class AXS15231B : QspiPanel
    {
        public AXS15231B(IMachine machine, int width = 360, int height = 640, int viewX = 0, int viewY = 0, int viewWidth = 0, int viewHeight = 0)
            : base(machine, width, height, viewX, viewY, viewWidth, viewHeight)
        {
        }

        public override string Controller => "AXS15231B";
    }
}
