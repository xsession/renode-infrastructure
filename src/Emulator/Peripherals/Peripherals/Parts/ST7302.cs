//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Sitronix ST7302 reflective low-power monochrome LCD driver (<see cref="SitronixReflectiveLcd"/>). Cells
    /// 14h-27h (240 sources) and Y addresses 0-159 (320 gate lines), data sheet V0.0. The default glass uses all of it:
    /// 240 x 320 under MADCTL 00h from cell 14h and Y 0.
    /// </summary>
    public class ST7302 : SitronixReflectiveLcd
    {
        public ST7302(IMachine machine, int width = 240, int height = 320, int yAddresses = 160, int bondMadctl = 0,
            int firstCell = 0x14, int firstY = 0)
            : base(width, height, 0x14, 0x27, yAddresses, bondMadctl, firstCell, firstY)
        {
        }
    }
}
