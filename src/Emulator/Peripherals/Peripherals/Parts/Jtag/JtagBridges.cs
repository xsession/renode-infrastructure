//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
// Written by embeddyn's tools/jtag_parts.py from openFPGALoader; do not edit.
//
namespace Antmicro.Renode.Peripherals.Parts.Jtag
{
    /// <summary>Designs that pass SPI (or a parallel flash) from JTAG to the pins, by the fingerprint of their data.</summary>
    public static class JtagBridges
    {
        public static readonly System.Collections.Generic.Dictionary<string, string> All = new System.Collections.Generic.Dictionary<string, string>
        {
            { "618539601a20f5eb", "spiOverJtag_10cl025256" },
            { "26bded9f0d858414", "spiOverJtag_5ce223" },
            { "22223be6535d3030", "spiOverJtag_ep4ce2217" },
            { "c1f22c3ac6ce072f", "spiOverJtag_xc6slx100fgg484" },
            { "7cf17c29b2feab49", "spiOverJtag_xc6slx45csg324" },
            { "d721f40eee165e14", "bpiOverJtag_xc7k480tffg1156" },
            { "aaffa3795ac16fbe", "spiOverJtag_10cl006144" },
            { "6763f691d8f9e249", "spiOverJtag_10cl016484" },
            { "e223a91535545750", "spiOverJtag_10cl055484" },
            { "a5aa76e8857eb2bf", "spiOverJtag_5ce215" },
            { "0baf244c090c75fa", "spiOverJtag_5ce423" },
            { "6fbd96aa2ad076ba", "spiOverJtag_5ce523" },
            { "b40a95d5d8ad134b", "spiOverJtag_5ce927" },
            { "067c6a4b8fb355d0", "spiOverJtag_5sgsd5" },
            { "e2dfea76798d4203", "spiOverJtag_efinix_t120f324" },
            { "777cb3b0957a61c9", "spiOverJtag_efinix_t13f256" },
            { "ea00f6de706abe3b", "spiOverJtag_efinix_t8f81" },
            { "2565224bac0cbe67", "spiOverJtag_efinix_ti180j484" },
            { "cf347f627baa294e", "spiOverJtag_efinix_ti375n484" },
            { "5e16c275250c725c", "spiOverJtag_efinix_ti60f225" },
            { "d84c9352135c0595", "spiOverJtag_ep4ce1017" },
            { "b5b638c721179bc5", "spiOverJtag_ep4ce11523" },
            { "bed714e664da0c73", "spiOverJtag_ep4ce1523" },
            { "5908d38d919a5400", "spiOverJtag_ep4ce622" },
            { "f2a65b8ae712590a", "spiOverJtag_xc3s500evq100" },
            { "ec9aaf6eb013d4b5", "spiOverJtag_xc6slx150tcsg484" },
            { "114c348d6be61816", "spiOverJtag_xc6slx150tfgg484" },
            { "61b739b1b6de3628", "spiOverJtag_xc6slx16csg324" },
            { "76e2e3706eef09dc", "spiOverJtag_xc6slx25csg324" },
            { "b7e2346cc723426d", "spiOverJtag_xc6slx25tcsg324" },
            { "90cbf2b76bb17cb5", "spiOverJtag_xc6slx45tfgg484" },
            { "e69e2ac8ca3ca3ca", "spiOverJtag_xc6slx9csg324" },
            { "6a09acd48f8bd3e0", "spiOverJtag_xc6slx9tqg144" },
            { "64ce4a6fb78c2b44", "spiOverJtag_xc6vlx130tff784" },
            { "0896d8c793a98454", "spiOverJtag_xc7a100t" },
            { "b76bc581966ef586", "spiOverJtag_xc7a12t" },
            { "ff397f8c1c80def7", "spiOverJtag_xc7a15t" },
            { "395a6ff3479536f8", "spiOverJtag_xc7a200t" },
            { "de181835833b3702", "spiOverJtag_xc7a25t" },
            { "b79711ae77e5efeb", "spiOverJtag_xc7a35t" },
            { "2541fdea9d72e709", "spiOverJtag_xc7a50t" },
            { "061cd3fe195cb1ae", "spiOverJtag_xc7a50tcsg325_1v35" },
            { "6535d18df8dbf4df", "spiOverJtag_xc7a75t" },
            { "8f2187d66cb7df3b", "spiOverJtag_xc7k160tffg676" },
            { "93a81185bdb78a14", "spiOverJtag_xc7k325tfbg900" },
            { "d5326b570cf766f5", "spiOverJtag_xc7k325tffg676" },
            { "6fcd78c91929d78e", "spiOverJtag_xc7k420tffg901" },
            { "534a03e05cc4f26c", "spiOverJtag_xc7k70tfbg484" },
            { "8c21880811a5bfe3", "spiOverJtag_xc7k70tfbg676" },
            { "06b5a88efd095355", "spiOverJtag_xc7s100" },
            { "6832a772b9136f4a", "spiOverJtag_xc7s15" },
            { "1e4a03311bfd3861", "spiOverJtag_xc7s25" },
            { "1dee44a9923a9b84", "spiOverJtag_xc7s50" },
            { "03622fd0417208d1", "spiOverJtag_xc7s6" },
            { "209a21246ca350bc", "spiOverJtag_xc7s75" },
            { "17823541bc4459f2", "spiOverJtag_xc7vx330tffg1157" },
            { "7e22010e158b13de", "spiOverJtag_xcau10p-ffvb676" },
            { "433924446101b70b", "spiOverJtag_xcau10p-sbvb484" },
            { "ef710b94d579f179", "spiOverJtag_xcau15p-ffvb676" },
            { "200cd8cc2981dd46", "spiOverJtag_xcku040-ffva1156" },
            { "cf0d5e792e61e865", "spiOverJtag_xcku060-ffva1156" },
            { "4faa09c1693191f8", "spiOverJtag_xcku3p-ffva676" },
            { "d1cf03d395416d89", "spiOverJtag_xcku3p-ffvb676" },
            { "27ee678f6181b9e8", "spiOverJtag_xcku5p-ffvb676" },
            { "75b49bcbfbee7025", "spiOverJtag_xcvu37p-fsvh2892" },
            { "c2c364626e162c38", "spiOverJtag_xcvu7p-flvb2104" },
            { "857fbfcb84af4c75", "spiOverJtag_xcvu9p-flga2104" },
            { "a1c5f9121213c964", "spiOverJtag_xcvu9p-flgb2104" },
        };
    }
}
