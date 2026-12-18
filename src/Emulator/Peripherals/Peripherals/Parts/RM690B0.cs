//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System.Collections.Generic;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Raydium RM690B0 AMOLED driver on QSPI (see <see cref="QspiPanel"/>): the 2.41 in 450 x 600 panel of the LilyGO
    /// T4-S3. Frame memory 482 x 600 (Arduino_GFX RM690B0_TFTWIDTH / TFTHEIGHT); the T4-S3's glass starts at column 16
    /// (LilyGO's and Arduino_GFX's examples use col_offset 16) - give viewX: 16, viewWidth: 450 for it.
    /// Manufacturer command page FE (the init selects page 20 for 26 = MIPI off, 24 = SPI write RAM, 5A / 5B = SWIRE, then
    /// FE 00). Brightness 51, CTRL display 53, CE 58, HBM 63 are kept as state. Standard MADCTL (MY 80, MX 40, MV 20, BGR
    /// 08: Arduino_GFX's RM690B0_MADCTL_* and its rotations).
    /// </summary>
    public class RM690B0 : QspiPanel
    {
        public RM690B0(IMachine machine, int width = 482, int height = 600, int viewX = 0, int viewY = 0, int viewWidth = 0, int viewHeight = 0)
            : base(machine, width, height, viewX, viewY, viewWidth, viewHeight)
        {
        }

        public override string Controller => "RM690B0";

        protected override int PageCommand => 0xFE;

        protected override bool HasBrightness => true;
    }
}
