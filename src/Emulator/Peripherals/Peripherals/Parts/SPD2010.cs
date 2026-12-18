//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System.Collections.Generic;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Solomon Systech SPD2010 TFT LCD + touch controller, display side on QSPI (see <see cref="QspiPanel"/>): the
    /// 1.46 in round 412 x 412 panels. Frame memory 412 x 412 (Arduino_GFX SPD2010_TFTWIDTH / TFTHEIGHT; the init sets
    /// CASET / RASET 0-019B = 411). Page command FF with three parameters 20 10 PP: page PP = 00 is the user command set,
    /// any other page holds panel registers whose numbers overlap the DCS commands (10, 11, 20-23, 28, 29, 2A-2C, 36 ...),
    /// so those writes do not reach the DCS core (Arduino_GFX spd2010_init_operations, Espressif esp_lcd_spd2010).
    /// Arduino_GFX does not implement rotation for it; MADCTL is taken in the standard form. The SPD2010's touch side
    /// (its own I2C protocol) is not modelled here.
    /// </summary>
    public class SPD2010 : QspiPanel
    {
        public SPD2010(IMachine machine, int width = 412, int height = 412, int viewX = 0, int viewY = 0, int viewWidth = 0, int viewHeight = 0)
            : base(machine, width, height, viewX, viewY, viewWidth, viewHeight)
        {
        }

        public override string Controller => "SPD2010";

        protected override int PageCommand => 0xFF;

        protected override int PageParameter => 2;
    }
}
