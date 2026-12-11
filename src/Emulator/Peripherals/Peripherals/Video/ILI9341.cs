//
// Copyright (c) 2010-2026 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
namespace Antmicro.Renode.Peripherals.Video
{
    /// <summary>
    /// Ilitek ILI9341, 240 x 320 TFT controller on SPI, with the glass of the usual 2.2 to 3.2 inch modules: a
    /// <see cref="MipiTftPanel"/> whose portrait glass is upright with MX set (0x48, what the Arduino libraries send
    /// for rotation 0; with the reset value 0x00 the picture is mirrored left to right, as on the real part), with a
    /// BGR colour filter (BGR bit 3 set for the right colours) and normally white (TN: white while the display is off
    /// or asleep). ID 00 93 41 (04, D3).
    /// </summary>
    public class ILI9341 : MipiTftPanel
    {
        public ILI9341() : base(240, 320, 240, 320, 0, 0, true, false, true, false, false, 0x009341)
        {
        }
    }
}
