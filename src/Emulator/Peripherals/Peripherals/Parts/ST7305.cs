//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Sitronix ST7305 reflective low-power monochrome LCD driver (<see cref="SitronixReflectiveLcd"/>). Cells
    /// 13h-28h (264 sources, data sheet V0.2); Y addresses <paramref name="yAddresses"/> pairs of gate lines - the
    /// V0.2 data sheet lists 0-159 (320 lines), the 168 x 384 module U8g2 drives uses 0-BFh with B0h 60h (384 lines),
    /// hence the default 192. The default glass is that module: 168 x 384, U8g2's MADCTL 48h (MX, DO), window from
    /// cell 17h and Y 0.
    /// </summary>
    public class ST7305 : SitronixReflectiveLcd
    {
        public ST7305(IMachine machine, int width = 168, int height = 384, int yAddresses = 192, int bondMadctl = 0x48,
            int firstCell = 0x17, int firstY = 0)
            : base(width, height, 0x13, 0x28, yAddresses, bondMadctl, firstCell, firstY)
        {
        }
    }
}
