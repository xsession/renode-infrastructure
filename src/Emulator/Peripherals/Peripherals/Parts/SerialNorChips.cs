//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
// Written by embeddyn's tools/serial_flash_chips.py from openFPGALoader's flash table; do not edit.
//
namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>The chips <see cref="SerialNorFlash"/> can be.</summary>
    public static class SerialNorChips
    {
        public static readonly SerialNorChip[] All =
        {
            new SerialNorChip("AT25DF321A", "1F4701", 64, SerialNorFamily.Adesto, true, true, 0x1C),
            new SerialNorChip("AT25QL321", "1F4216", 64, SerialNorFamily.Winbond, true, true, 0x00),
            new SerialNorChip("EM008LX", "6BBB14", 16, SerialNorFamily.Micron, true, true, 0x5C),
            new SerialNorChip("EM016LX", "6BBB15", 32, SerialNorFamily.Micron, true, true, 0x5C),
            new SerialNorChip("EM032LX", "6BBB16", 64, SerialNorFamily.Micron, true, true, 0x5C),
            new SerialNorChip("EM064LX", "6BBB17", 128, SerialNorFamily.Micron, true, true, 0x5C),
            new SerialNorChip("EPCS64", "0102164D00", 128, SerialNorFamily.Spansion, true, true, 0x1C),
            new SerialNorChip("GD25LQ256H", "C86019", 512, SerialNorFamily.Winbond, true, true, 0x3C),
            new SerialNorChip("GD25Q32C", "C84016", 64, SerialNorFamily.Winbond, true, true, 0x3C),
            new SerialNorChip("IS25LP032", "9D6016", 64, SerialNorFamily.Issi, true, true, 0x3C),
            new SerialNorChip("IS25LP064", "9D6017", 128, SerialNorFamily.Issi, true, true, 0x3C),
            new SerialNorChip("IS25LP128", "9D6018", 256, SerialNorFamily.Issi, true, true, 0x3C),
            new SerialNorChip("IS25LP256", "9D6019", 512, SerialNorFamily.Issi, true, true, 0x3C),
            new SerialNorChip("IS25WP256", "9D7019", 512, SerialNorFamily.Issi, true, true, 0x3C),
            new SerialNorChip("M25P16", "202015", 32, SerialNorFamily.St, true, false, 0x1C),
            new SerialNorChip("M25P32", "202016", 64, SerialNorFamily.St, true, false, 0x1C),
            new SerialNorChip("M25P40", "202013", 8, SerialNorFamily.St, true, false, 0x1C),
            new SerialNorChip("M25P80", "202014", 16, SerialNorFamily.St, true, false, 0x1C),
            new SerialNorChip("MT25QL01G", "20BA21104400", 2048, SerialNorFamily.Micron, true, true, 0x5C),
            new SerialNorChip("MT25QL128", "20BA18104000", 256, SerialNorFamily.Micron, true, true, 0x5C),
            new SerialNorChip("MT25QL256", "20BA19104400", 512, SerialNorFamily.Micron, true, true, 0x5C),
            new SerialNorChip("MT25QL512", "20BA20104400", 1024, SerialNorFamily.Micron, true, true, 0x5C),
            new SerialNorChip("MT25QL64", "20BA17104000", 128, SerialNorFamily.Micron, true, true, 0x5C),
            new SerialNorChip("MT25QU01G", "20BB21104400", 2048, SerialNorFamily.Micron, true, true, 0x5C),
            new SerialNorChip("MT25QU02G", "20BB22104400", 4096, SerialNorFamily.Micron, true, true, 0x5C),
            new SerialNorChip("MT25QU128", "20BB18104000", 256, SerialNorFamily.Micron, true, true, 0x5C),
            new SerialNorChip("MT25QU256", "20BB19104400", 512, SerialNorFamily.Micron, true, true, 0x5C),
            new SerialNorChip("MT25QU512", "20BB20104400", 1024, SerialNorFamily.Micron, true, true, 0x5C),
            new SerialNorChip("MX25L12833", "C22018", 256, SerialNorFamily.Macronix, true, true, 0x3C),
            new SerialNorChip("MX25L25645G", "C22019", 512, SerialNorFamily.Macronix, true, true, 0x3C),
            new SerialNorChip("MX25L3233F", "C22016", 64, SerialNorFamily.Macronix, true, true, 0x3C),
            new SerialNorChip("MX25L51245G", "C2201A", 1024, SerialNorFamily.Macronix, true, true, 0x3C),
            new SerialNorChip("MX25L6405", "C22017", 128, SerialNorFamily.Macronix, true, true, 0x3C),
            new SerialNorChip("MX25R6435F", "C22817", 128, SerialNorFamily.Macronix, true, true, 0x3C),
            new SerialNorChip("MX25U6432F", "C22537", 128, SerialNorFamily.Macronix, true, true, 0x3C),
            new SerialNorChip("MX25V8035F", "C22314", 16, SerialNorFamily.Macronix, true, true, 0x3C),
            new SerialNorChip("MX77L25650F", "77B80A", 512, SerialNorFamily.Macronix, true, true, 0x3C),
            new SerialNorChip("MX77L25650F-C27519", "C27519", 512, SerialNorFamily.Macronix, true, true, 0x3C),
            new SerialNorChip("N25Q128", "20BA18100000", 256, SerialNorFamily.Micron, true, true, 0x5C),
            new SerialNorChip("N25Q128A11", "20BB18100000", 256, SerialNorFamily.Micron, true, true, 0x5C),
            new SerialNorChip("N25Q256", "20BA19100000", 512, SerialNorFamily.Micron, true, true, 0x5C),
            new SerialNorChip("N25Q256A11", "20BB19100000", 512, SerialNorFamily.Micron, true, true, 0x5C),
            new SerialNorChip("N25Q32", "20BA16100000", 64, SerialNorFamily.Micron, true, true, 0x1C),
            new SerialNorChip("N25Q64", "20BA17100000", 128, SerialNorFamily.Micron, true, true, 0x5C),
            new SerialNorChip("P25Q32H", "856016", 64, SerialNorFamily.Winbond, true, true, 0x3C),
            new SerialNorChip("S25FL064P", "0102164D00", 128, SerialNorFamily.Spansion, true, true, 0x1C),
            new SerialNorChip("S25FL128L", "016018", 256, SerialNorFamily.Spansion, true, false, 0x3C),
            new SerialNorChip("S25FL128S", "0120184D0180", 256, SerialNorFamily.Spansion, true, false, 0x1C),
            new SerialNorChip("S25FL256L", "016019", 512, SerialNorFamily.Spansion, true, false, 0x3C),
            new SerialNorChip("S25FL256S", "0102194D0180", 512, SerialNorFamily.Spansion, true, false, 0x1C),
            new SerialNorChip("S25FL512S", "0102204D0080", 1024, SerialNorFamily.Spansion, true, false, 0x1C),
            new SerialNorChip("SST25VF040B", "BF258D", 8, SerialNorFamily.Sst25, true, true, 0x3C),
            new SerialNorChip("SST26VF032B", "BF2642", 64, SerialNorFamily.Sst26, false, true, 0x00),
            new SerialNorChip("SST26VF064B", "BF2643", 128, SerialNorFamily.Sst26, true, true, 0x00),
            new SerialNorChip("W25Q128", "EF4018", 256, SerialNorFamily.Winbond, true, true, 0x1C),
            new SerialNorChip("W25Q16", "EF4015", 32, SerialNorFamily.Winbond, true, true, 0x1C),
            new SerialNorChip("W25Q256", "EF4019", 512, SerialNorFamily.Winbond, true, true, 0x3C),
            new SerialNorChip("W25Q25PW", "EF6019", 512, SerialNorFamily.Winbond, true, true, 0x3C),
            new SerialNorChip("W25Q25PW-EF8019", "EF8019", 512, SerialNorFamily.Winbond, true, true, 0x3C),
            new SerialNorChip("W25Q32", "EF4016", 64, SerialNorFamily.Winbond, true, true, 0x1C),
            new SerialNorChip("W25Q512", "EF4020", 1024, SerialNorFamily.Winbond, true, true, 0x3C),
            new SerialNorChip("W25Q64", "EF4017", 128, SerialNorFamily.Winbond, true, true, 0x1C),
            new SerialNorChip("W25Q80BV", "EF4014", 16, SerialNorFamily.Winbond, true, true, 0x1C),
            new SerialNorChip("XT25F32B-S", "0B4016", 64, SerialNorFamily.Winbond, true, true, 0x3C),
            new SerialNorChip("ZD25WQ16CSIGT", "BA6015", 32, SerialNorFamily.Winbond, true, true, 0x1C),
        };
    }
}
