//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System.Collections.Generic;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Sino Wealth SH8601 AMOLED driver on QSPI (see <see cref="QspiPanel"/>), e.g. the 1.8 in 368 x 448 and 1.43 in
    /// 466 x 466 AMOLED boards. Frame memory 480 x 480 (Arduino_GFX's SH8601_TFTWIDTH / TFTHEIGHT, "max TFT size").
    /// Brightness 51, CTRL display 53, CE (sunlight readability) 58, HBM brightness 63 are kept as state.
    /// MADCTL: the two drivers disagree, both are taken: horizontal flip from bit 6 (Espressif esp_lcd_sh8601 mirror_x) or
    /// bit 1 (Arduino_GFX SH8601_MADCTL_X_AXIS_FLIP 0x02); vertical flip from bits 0 and 2 together (Arduino_GFX
    /// SH8601_MADCTL_Y_AXIS_FLIP 0x05; Espressif: "mirror_y is not supported"); no row/column exchange (both: "does not
    /// support rotation" / swap_xy not supported); bit 3 BGR. No SH8601 data sheet was found.
    /// </summary>
    public class SH8601 : QspiPanel
    {
        public SH8601(IMachine machine, int width = 480, int height = 480, int viewX = 0, int viewY = 0, int viewWidth = 0, int viewHeight = 0)
            : base(machine, width, height, viewX, viewY, viewWidth, viewHeight)
        {
        }

        public override string Controller => "SH8601";

        protected override bool HasBrightness => true;

        protected override byte MapMadctl(byte value) => AmoledMadctl(value);
    }
}
