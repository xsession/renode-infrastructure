//
// Copyright (c) 2010-2026 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Timers;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    // Artery AT32F435/437 clock and reset manager (CRM), from at32f435_437_crm.h/.c and system_at32f435_437.c of Artery's
    // AT32F435_437 firmware library. The register offsets are those of the STM32F4 RCC, but the PLL is different
    // (PLLCFG: pllms 3:0, pllns 14:6, pllfr 18:16, pllrcs 22; sclk = src * pllns / (pllms * 2^pllfr)), the internal
    // oscillator (HICK) gives 8 MHz (48 MHz with misc1.hick_to_sclk and misc1.hickdiv), and MISC1/MISC2 (0xA0/0xA4) are
    // Artery's own. Modelled: the stable flags follow their enable bits at once (HICK, HEXT, PLL in CTRL; LEXT in BPDC; LICK
    // in CTRLSTS), CFG.sclksts follows sclksel, the reset flags in CTRLSTS (power-on and NRST after reset, cleared by
    // rstfc), the CLKINT stable flags (set when a source is enabled, cleared by the *fc bits; the CRM interrupt is not raised),
    // and the clock tree: SysTick (the NVIC given as `systick`) at HCLK and the timers at their APB clock, twice PCLKx when the
    // APB divider is not 1 (as crm_clocks_freq_get and the reference manual). The reset/enable/low-power registers store what
    // is written; peripherals are clocked whatever they say.
    public sealed class AT32_CRM : IDoubleWordPeripheral, IKnownSize
    {
        public AT32_CRM(IMachine machine, IHasFrequency systick = null, ITimer[] apb1Timers = null, ITimer[] apb2Timers = null,
            long hextFrequency = 8000000)
        {
            this.systick = systick;
            this.apb1Timers = apb1Timers ?? new ITimer[0];
            this.apb2Timers = apb2Timers ?? new ITimer[0];
            HextFrequency = hextFrequency;
            Reset();
        }

        public void Reset()
        {
            regs.Clear();
            regs[Ctrl] = 0x83;            // hicken, hickstbl, hicktrim 0x20
            regs[CtrlSts] = 0x0C000000;   // NRST and power-on reset flags
            UpdateClocks();
        }

        public long Size => 0x400;

        public long HextFrequency { get; set; }

        public long SystemClock
        {
            get
            {
                var cfg = Get(Cfg);
                switch(cfg & 3)
                {
                case 1:
                    return HextFrequency;
                case 2:
                    var pll = Get(PllCfg);
                    var ms = (long)(pll & 0xF);
                    var ns = (long)((pll >> 6) & 0x1FF);
                    var fr = (int)((pll >> 16) & 7);
                    var src = (pll & (1u << 22)) != 0 ? HextFrequency : HickFrequency;
                    if(ms == 0 || fr > 5)
                    {
                        this.Log(LogLevel.Warning, "PLL configuration not valid (pllms {0}, pllfr {1})", ms, fr);
                        return HickFrequency;
                    }
                    return src * ns / (ms << fr);
                default:
                    var misc1 = Get(Misc1);
                    return ((misc1 & (1u << 14)) != 0 && (misc1 & (1u << 12)) != 0) ? 6 * HickFrequency : HickFrequency;
                }
            }
        }

        public long Hclk => SystemClock >> AhbShift((int)((Get(Cfg) >> 4) & 0xF));

        public long Pclk1 => Hclk >> ApbShift((int)((Get(Cfg) >> 10) & 7));

        public long Pclk2 => Hclk >> ApbShift((int)((Get(Cfg) >> 13) & 7));

        public uint ReadDoubleWord(long offset)
        {
            var v = Get(offset);
            switch(offset)
            {
            case Ctrl:
                v &= ~((1u << 1) | (1u << 17) | (1u << 25));
                if((v & 1) != 0) v |= 1u << 1;
                if((v & (1u << 16)) != 0) v |= 1u << 17;
                if((v & (1u << 24)) != 0) v |= 1u << 25;
                return v;
            case Cfg:
                return (v & ~0xCu) | ((v & 3) << 2);
            case ClkInt:
                return v & 0x00001F9F;
            case Bpdc:
                return (v & ~2u) | ((v & 1) << 1);
            case CtrlSts:
                return (v & ~((1u << 1) | (1u << 24))) | ((v & 1) << 1);
            default:
                return v;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case Ctrl:
                {
                    var newly = value & ~Get(Ctrl);
                    regs[Ctrl] = value;
                    // stable flags in CLKINT: hick 2, hext 3, pll 4
                    if((newly & 1) != 0) regs[ClkInt] = Get(ClkInt) | (1u << 2);
                    if((newly & (1u << 16)) != 0) regs[ClkInt] = Get(ClkInt) | (1u << 3);
                    if((newly & (1u << 24)) != 0) regs[ClkInt] = Get(ClkInt) | (1u << 4);
                }
                break;
            case ClkInt:
                // bits 16-20 and 23 clear the flags 0-4 and 7; bits 8-12 are the enables
                var keep = Get(ClkInt) & 0x9F & ~((value >> 16) & 0x9F);
                regs[ClkInt] = keep | (value & 0x1F00);
                break;
            case CtrlSts:
                regs[CtrlSts] = (value & (1u << 24)) != 0 ? (value & 1) : ((Get(CtrlSts) & 0xFC000000u) | (value & 1));
                break;
            default:
                regs[offset] = value;
                break;
            }
            if(offset == Cfg || offset == PllCfg || offset == Ctrl || offset == Misc1)
            {
                UpdateClocks();
            }
        }

        private uint Get(long offset)
        {
            return regs.TryGetValue(offset, out var v) ? v : 0;
        }

        private static int AhbShift(int value) => (value & 8) == 0 ? 0 : new[] { 1, 2, 3, 4, 6, 7, 8, 9 }[value & 7];

        private static int ApbShift(int value) => (value & 4) == 0 ? 0 : (value & 3) + 1;

        private void UpdateClocks()
        {
            if(systick != null)
            {
                systick.Frequency = (ulong)Hclk;
            }
            var apb1 = ApbShift((int)((Get(Cfg) >> 10) & 7));
            var apb2 = ApbShift((int)((Get(Cfg) >> 13) & 7));
            foreach(var timer in apb1Timers)
            {
                timer.Frequency = (ulong)(apb1 == 0 ? Pclk1 : 2 * Pclk1);
            }
            foreach(var timer in apb2Timers)
            {
                timer.Frequency = (ulong)(apb2 == 0 ? Pclk2 : 2 * Pclk2);
            }
        }

        private const long HickFrequency = 8000000;
        private const long Ctrl = 0x00, PllCfg = 0x04, Cfg = 0x08, ClkInt = 0x0C, Bpdc = 0x70, CtrlSts = 0x74, Misc1 = 0xA0;

        private readonly Dictionary<long, uint> regs = new Dictionary<long, uint>();
        private readonly IHasFrequency systick;
        private readonly ITimer[] apb1Timers;
        private readonly ITimer[] apb2Timers;
    }
}
