//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System.Collections.Generic;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Sitronix ST77916 TFT LCD driver on QSPI (see <see cref="QspiPanel"/>), the 360 x 360 round 1.5 / 1.8 in panels
    /// (e.g. JC3636W518). Frame memory 360 x 360 (Arduino_GFX ST77916_TFTWIDTH / TFTHEIGHT). Command page register F0:
    /// the vendor init tables (Arduino_GFX st77916_150 / 180 / hd18004c18, Espressif esp_lcd_st77916) write the panel
    /// registers after F0 28 / F0 01 / F0 02 / F0 10 ... and return with F0 00 before the DCS commands (3A, 21, 11, 29,
    /// 2A, 2B); so here a non-zero F0 value is a manufacturer page whose writes do not reach the DCS core (an
    /// assumption: no ST77916 data sheet was found). F2 and F1 (the other enable registers of the tables) are accepted.
    /// Standard MADCTL (Arduino_GFX ST77916_MADCTL_*). No brightness command (backlight is a separate LED driver).
    /// </summary>
    public class ST77916 : QspiPanel
    {
        public ST77916(IMachine machine, int width = 360, int height = 360, int viewX = 0, int viewY = 0, int viewWidth = 0, int viewHeight = 0)
            : base(machine, width, height, viewX, viewY, viewWidth, viewHeight)
        {
        }

        public override string Controller => "ST77916";

        protected override int PageCommand => 0xF0;
    }
}
