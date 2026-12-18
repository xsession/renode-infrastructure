//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Goodix GT1151(Q) capacitive touch controller (Waveshare's touch e-paper HATs and small panels), I2C address 0x14
    /// (GT1151Q programming guide, section 2). Product ID 0x8140-0x8143 (ASCII; "1151", the ID the Linux goodix driver
    /// matches), CID and patch/mask versions 0x8144-0x8149, configuration 0x8050-0x813B with its 16-bit checksum at
    /// 0x813C/D and Config_Fresh 0x813E; the coordinate area as the GT911's: status 0x814E (buffer status bit 7, number of
    /// points bits 3-0; the host writes 0 to it), ten 8-byte records from 0x814F (track id, X, Y, width, height, little
    /// endian), then the key value and a checksum byte that makes the sum of the status, the records read, the key value
    /// and itself 0 (guide: "sum(0x814E:cur, len) == 0, len = points x 8 + 3").
    /// Not stated in the guide's text, chosen here: the version bytes (0), and the configuration content: the GT911 layout
    /// (version, X and Y output size, touch count, trigger) is put at 0x8050, where the Linux driver reads the size.
    /// </summary>
    public class GT1151 : GT911
    {
        public GT1151(int width = 122, int height = 250) : base(width, height, "1151", 10, 0x8050)
        {
        }

        protected override void SetIdentity()
        {
            Set(ConfigAddress, 0x41, (byte)Width, (byte)(Width >> 8), (byte)Height, (byte)(Height >> 8), 10, 0x0C);
        }

        protected override byte AfterPoints(int offset, int count)
        {
            if(offset == 0)
            {
                return 0;    // key value: no keys
            }
            if(offset != 1)
            {
                return 0;
            }
            var sum = 0;
            for(var a = 0x814E; a < 0x814F + count * 8 + 1; a++)
            {
                sum += ReadRegister(a);
            }
            return (byte)(-sum & 0xFF);
        }
    }
}
