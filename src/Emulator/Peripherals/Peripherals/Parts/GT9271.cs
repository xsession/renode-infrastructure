//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Goodix GT9271 capacitive touch controller (10.1 inch and other large panels): the GT911's registers (the Linux
    /// goodix driver uses the GT911 chip data for "9271": configuration at 0x8047, coordinates at 0x814E, 8-byte contacts)
    /// with ten touch points and product ID "9271". I2C address 0x5D (0xBA/0xBB) or 0x14 (0x28/0x29), chosen by the INT
    /// level at reset (GT9271 data sheet, section on I2C). The firmware version (0x8144) of a real panel is not known
    /// here; the GT911 model's value is kept.
    /// </summary>
    public class GT9271 : GT911
    {
        public GT9271(int width = 1280, int height = 800) : base(width, height, "9271", 10, 0x8047)
        {
        }
    }
}
