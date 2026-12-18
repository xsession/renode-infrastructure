//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System.Collections.Generic;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Chipone CO5300 AMOLED driver on QSPI (see <see cref="QspiPanel"/>), e.g. the 1.43 in 466 x 466 and 2.06 in 410 x 502
    /// AMOLED boards. Frame memory 480 x 480 (Arduino_GFX CO5300_TFTWIDTH / TFTHEIGHT); the glass sits at a column offset
    /// on some boards (Arduino_GFX's col_offset1, e.g. 6 for 466 x 466) - give it as viewX / viewWidth.
    /// Page command FE (Arduino_GFX's init sends FE 00 before the user commands; other pages are manufacturer pages, as on
    /// the Raydium parts - an assumption, no CO5300 data sheet was found). SPI mode control C4 (the init writes 80) is
    /// accepted. Brightness 51, CTRL display 53, CE 58, HBM brightness 63 are kept as state. MADCTL as <see cref="SH8601"/>
    /// (Arduino_GFX uses the same X / Y flip constants 0x02 / 0x05 and says "CO5300 does not support rotation").
    /// </summary>
    public class CO5300 : QspiPanel
    {
        public CO5300(IMachine machine, int width = 480, int height = 480, int viewX = 0, int viewY = 0, int viewWidth = 0, int viewHeight = 0)
            : base(machine, width, height, viewX, viewY, viewWidth, viewHeight)
        {
        }

        public override string Controller => "CO5300";

        protected override int PageCommand => 0xFE;

        protected override bool HasBrightness => true;

        protected override byte MapMadctl(byte value) => AmoledMadctl(value);
    }
}
