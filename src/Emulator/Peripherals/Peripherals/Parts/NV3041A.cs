//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System.Collections.Generic;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// NewVision NV3041A TFT LCD driver on QSPI (see <see cref="QspiPanel"/>), the 4.3 in 480 x 272 panels (e.g.
    /// JC4827W543). Frame memory 480 x 272 (Arduino_GFX NV3041A_TFTWIDTH / TFTHEIGHT). The vendor init (Arduino_GFX
    /// nv3041a_init_operations) opens its registers with FF A5 and closes with FF 00, but writes MADCTL 36 (C0) and COLMOD
    /// 3A (01) inside that block, so FF does not switch the DCS command set off here; inside the block 51-54, 58, 63 are
    /// gamma / timing registers, so this variant keeps no brightness state. Standard MADCTL (MY 80, MX 40, MV 20;
    /// Arduino_GFX rotation 0 = MX | MY). Arduino_GFX's address window commands (writeC8D16D16Split) are ordinary 0x02
    /// frames with four parameters.
    /// </summary>
    public class NV3041A : QspiPanel
    {
        public NV3041A(IMachine machine, int width = 480, int height = 272, int viewX = 0, int viewY = 0, int viewWidth = 0, int viewHeight = 0)
            : base(machine, width, height, viewX, viewY, viewWidth, viewHeight)
        {
        }

        public override string Controller => "NV3041A";
    }
}
