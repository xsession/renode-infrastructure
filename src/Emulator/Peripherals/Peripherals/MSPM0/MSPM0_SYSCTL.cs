//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.CPU;

namespace Antmicro.Renode.Peripherals.MSPM0
{
    /// <summary>
    /// SYSCTL (0x400AF000): power management and clock unit, family "g" (MSPM0G1x0x/G3x0x,
    /// SLAU846 chapter 2) or "c" (MSPM0C110x, SLAU893).
    ///
    /// Clocks: SYSOSC (G: 32 MHz base, 4 MHz, user trim 16/24 MHz; C: 24 MHz base, 4 MHz), LFOSC or
    /// LFXT/LFCLK_IN at 32768 Hz, HFXT/HFCLK_IN (<c>hfxtFrequency</c>), SYSPLL (G: reference SYSOSC
    /// or HFCLK / 2^PDIV x (QDIV+1); CLK0, CLK1 = VCO / 2(RDIV+1), CLK2X = 2 VCO / (RDIV2X+1)).
    /// MCLK = LFCLK (USELFCLK), HSCLK (USEHSCLK: SYSPLLCLK0 or CLK2X per MCLK2XVCO, or HFCLK per
    /// HSCLKSEL; C: HFCLK_IN) or SYSOSC / (MDIV+1). ULPCLK = MCLK / (UDIV+1) (G). MFCLK and
    /// MFPCLK are 4 MHz. Oscillators and the PLL are ready at once: CLKSTATUS reports the GOOD
    /// flags and the current selections, and the matching interrupts (LFOSCGOOD, LFXTGOOD,
    /// HFCLKGOOD, SYSPLLGOOD, HSCLKGOOD) are raised when a source is enabled. The CPU speed
    /// follows MCLK. FCC counts the selected clock over FCCTRIGCNT+1 LFCLK periods (FCCDONE).
    /// RESETCMD (key 0xE4) resets the machine (RSTCAUSE: BOOTSW, SYSSW or CPUSW after a reset by
    /// level, POREXNRST at power-up); RSTCAUSE clears on read. Flash ECC errors (from FLASHCTL) set SYSSTATUS FLASHSEC/FLASHDED (SYSSTATUSCLR key 0xCE)
    /// and the FLASHDED NMI (NMIRIS bit 4, output to <c>nmi</c>: the NVIC). BOR, SRAM errors, VBOOST and the
    /// low-power policies (PMODECFG) are storage only: WFI waits for an interrupt in every mode.
    /// </summary>
    public class MSPM0_SYSCTL : MSPM0_Peripheral, IMSPM0_Clocks
    {
        public MSPM0_SYSCTL(IMachine machine, string family = "g", BaseCPU cpu = null, long hfxtFrequency = 40000000, IGPIOReceiver nmi = null) : base(machine, 0x2000, 0)
        {
            this.nmi = nmi;
            this.family = family;
            this.cpu = cpu;
            hfxt = (ulong)hfxtFrequency;
            Context.Clocks = this;
            resetCause = 0x02;      // POREXNRST
            Reset();
        }

        public event Action ClocksChanged;

        public ulong MCLK { get; private set; }
        public ulong ULPCLK { get; private set; }
        public ulong MFCLK => 4000000;
        public ulong MFPCLK => 4000000;
        public ulong LFCLK => 32768;
        public ulong HFCLK => hfclkOn ? hfxt : 0;
        public ulong SYSOSC { get; private set; }
        public ulong SYSPLLCLK0 { get; private set; }
        public ulong SYSPLLCLK1 { get; private set; }
        public ulong SYSPLLCLK2X { get; private set; }

        /// <summary>Reset cause reported after the next reset (e.g. by a watchdog).</summary>
        public void SetResetCause(uint cause)
        {
            resetCause = cause;
        }

        /// <summary>A flash ECC error was read: SYSSTATUS.FLASHSEC (and the FLASHSEC interrupt) or
        /// SYSSTATUS.FLASHDED and the FLASHDED NMI.</summary>
        public void FlashEccError(bool doubleError)
        {
            if(doubleError)
            {
                sysStatus |= 1;
                nmiRis |= 1u << 4;
                UpdateNmi();
            }
            else
            {
                sysStatus |= 2;
                SetRaw(0, 1u << 2);
            }
        }

        protected override bool HasGroup(int g) => g != 1;     // 0x1050: NMIIIDX, NMIRIS, NMIISET, NMIICLR

        protected override MSPM0_EventKind[] GroupKinds => new[] { MSPM0_EventKind.None, MSPM0_EventKind.None, MSPM0_EventKind.None };

        protected override void ResetRegisters()
        {
            sysosccfg = 0;
            mclkcfg = 0;
            hsclken = hsclkcfg = hfclkclkcfg = lfclkcfg = 0;
            syspllcfg0 = 0x00000070;
            syspllcfg1 = 0;
            syspllparam0 = syspllparam1 = 0;
            genclkcfg = genclken = pmodecfg = 0;
            fcc = 0;
            sysosctrimuser = 0;
            sramboundary = 0;
            systemcfg = 0;
            writelock = 0;
            resetlevel = 0;
            borthreshold = 0;
            lfxt = exlf = false;
            fccDone = false;
            beepcfg = 0;
            shdnstore[0] = shdnstore[1] = shdnstore[2] = shdnstore[3] = 0;
            nmiRis = 0;
            sysStatus = 0;
            UpdateNmi();
            Recompute();
        }

        protected override uint ReadRegister(long offset)
        {
            switch(offset)
            {
            case 0x1050:
            {
                if(nmiRis == 0)
                {
                    return 0;
                }
                var b = LowestBit(nmiRis);
                nmiRis &= ~(1u << b);
                UpdateNmi();
                return (uint)b + 1;
            }
            case 0x1060: return nmiRis;
            case 0x1100: return sysosccfg;
            case 0x1104: return mclkcfg;
            case 0x1108: return hsclken;
            case 0x110C: return hsclkcfg;
            case 0x1110: return hfclkclkcfg;
            case 0x1114: return lfclkcfg;
            case 0x1120: return syspllcfg0;
            case 0x1124: return syspllcfg1;
            case 0x1128: return syspllparam0;
            case 0x112C: return syspllparam1;
            case 0x1138: return genclkcfg;
            case 0x113C: return genclken;
            case 0x1140: return pmodecfg;
            case 0x1150: return fcc;
            case 0x1170: return sysosctrimuser;
            case 0x1178: return sramboundary;
            case 0x1180: return systemcfg;
            case 0x1190: return beepcfg;
            case 0x1200: return writelock;
            case 0x1204: return ClockStatus;
            case 0x1208: return (G ? 0x00000160u : 0x00000060u) | sysStatus;     // PMUIREFGOOD, ANACPUMPGOOD (+ MCAN0READY), FLASHDED/SEC
            case 0x1220:
            {
                var c = resetCause;
                resetCause = 0;
                return c;
            }
            case 0x1300: return resetlevel;
            case 0x1308: return borthreshold;
            case 0x1400: case 0x1404: case 0x1408: case 0x140C:
                return shdnstore[(offset - 0x1400) / 4];
            default: return 0;
            }
        }

        protected override void WriteRegister(long offset, uint value)
        {
            var key = value >> 24;
            switch(offset)
            {
            case 0x1070: nmiRis |= value & 0x3F; UpdateNmi(); break;
            case 0x1078: nmiRis &= ~value; UpdateNmi(); break;
            case 0x1324: if(key == 0xCE && (value & 1) != 0) { sysStatus = 0; } break;
            case 0x1100: sysosccfg = value & 0x00030703; Recompute(); break;
            case 0x1104: mclkcfg = value & 0x0071FF3F; Recompute(); break;
            case 0x1108: hsclken = value & 0x00010101; Recompute(); break;
            case 0x110C: hsclkcfg = value & 0x00000101; Recompute(); break;
            case 0x1110: hfclkclkcfg = value & 0x100030FF; break;
            case 0x1114: lfclkcfg = value & 0x113; break;
            case 0x1120: syspllcfg0 = value & 0x000FFF73; Recompute(); break;
            case 0x1124: syspllcfg1 = value & 0x00007F03; Recompute(); break;
            case 0x1128: syspllparam0 = value; break;
            case 0x112C: syspllparam1 = value; break;
            case 0x1138: genclkcfg = value & 0x1FFFF3F7; Recompute(); break;
            case 0x113C: genclken = value & 0x11; break;
            case 0x1140: pmodecfg = value & 3; break;
            case 0x1170: sysosctrimuser = value; Recompute(); break;
            case 0x1178: sramboundary = value; break;
            case 0x1180: if(key == 0x1B) { systemcfg = value & 7; } break;
            case 0x1190: beepcfg = value & 0x31; break;
            case 0x1200: writelock = value & 1; break;
            case 0x1300: resetlevel = value & 7; break;
            case 0x1304:
                if(key == 0xE4 && (value & 1) != 0)
                {
                    // levels: 0 BOR, 1 BOOTRST, 2 BOOTRST + BSL entry, 3 POR, 4 BSL exit
                    resetCause = resetlevel == 0 ? 0x05u : resetlevel == 3 ? 0x03u : 0x0Du;
                    this.Log(LogLevel.Info, "software reset (level {0})", resetlevel);
                    machine.RequestReset();
                }
                break;
            case 0x1308: borthreshold = value & 3; break;
            case 0x1314:
                if(key == 0x91)
                {
                    if((value & 2) != 0)
                    {
                        lfxt = true;
                        SetRaw(0, 1u << 4);     // LFXTGOOD
                    }
                }
                break;
            case 0x1318: if(key == 0x36 && (value & 1) != 0) { exlf = true; } break;
            case 0x132C:
                if(key == 0x0E && (value & 1) != 0)
                {
                    RunFcc();
                }
                break;
            case 0x1400: case 0x1404: case 0x1408: case 0x140C:
                shdnstore[(offset - 0x1400) / 4] = value & 0xFF;
                break;
            }
        }

        private bool G => family != "c";

        private uint ClockStatus
        {
            get
            {
                var s = 0u;
                s |= SysoscFreqCode & 3;
                if(UsesHsclk)
                {
                    s |= 1u << 4;           // HSCLKMUX
                }
                s |= (lfxt ? 1u : exlf ? 2u : 0u) << 6;   // LFCLKMUX
                if(hfclkOn)
                {
                    s |= 1u << 8;           // HFCLKGOOD
                }
                if(pllOn)
                {
                    s |= 1u << 9;           // SYSPLLGOOD
                }
                if(lfxt)
                {
                    s |= 1u << 10;          // LFXTGOOD
                }
                s |= 1u << 11;              // LFOSCGOOD
                if(!hfclkOn)
                {
                    s |= 1u << 13;          // HFCLKOFF
                }
                if(!pllOn)
                {
                    s |= 1u << 14;          // SYSPLLOFF
                }
                if(Bit(hsclkcfg, 0))
                {
                    s |= 1u << 16;          // CURHSCLKSEL
                }
                if(Bit(mclkcfg, 20) || Bit(sysosccfg, 10))
                {
                    s |= 1u << 17;          // CURMCLKSEL (LFCLK)
                }
                if(HsclkValid)
                {
                    s |= 1u << 21;          // HSCLKGOOD
                }
                if(fccDone)
                {
                    s |= 1u << 25;
                }
                return s;
            }
        }

        private uint SysoscFreqCode => sysosccfg & 3;
        private bool UsesHsclk => Bit(mclkcfg, 16) && !Bit(mclkcfg, 20);
        private bool hfclkOn => Bit(hsclken, 0) || Bit(hsclken, 16);
        private bool pllOn => G && Bit(hsclken, 8);
        private bool HsclkValid => G ? (Bit(hsclkcfg, 0) ? hfclkOn : pllOn) : hfclkOn;

        private void Recompute()
        {
            var oldMclk = MCLK;
            var wasPll = lastPll;
            var wasHf = lastHf;
            switch(SysoscFreqCode)
            {
            case 1: SYSOSC = 4000000; break;
            case 2: SYSOSC = G ? ((sysosctrimuser & 1) != 0 ? 24000000UL : 16000000UL) : 24000000UL; break;
            default: SYSOSC = G ? 32000000UL : 24000000UL; break;
            }
            if(pllOn)
            {
                var reference = Bit(syspllcfg0, 0) ? (double)hfxt : SYSOSC;
                var vco = reference / (1 << (int)(syspllcfg1 & 3)) * (((syspllcfg1 >> 8) & 0x7F) + 1);
                SYSPLLCLK0 = Bit(syspllcfg0, 4) ? (ulong)(vco / (2 * (((syspllcfg0 >> 8) & 0xF) + 1))) : 0;
                SYSPLLCLK1 = Bit(syspllcfg0, 5) ? (ulong)(vco / (2 * (((syspllcfg0 >> 12) & 0xF) + 1))) : 0;
                SYSPLLCLK2X = Bit(syspllcfg0, 6) ? (ulong)(2 * vco / (((syspllcfg0 >> 16) & 0xF) + 1)) : 0;
            }
            else
            {
                SYSPLLCLK0 = SYSPLLCLK1 = SYSPLLCLK2X = 0;
            }
            ulong mclk;
            if(Bit(mclkcfg, 20) || Bit(sysosccfg, 10))
            {
                mclk = LFCLK;
            }
            else if(UsesHsclk && HsclkValid)
            {
                if(G && !Bit(hsclkcfg, 0))
                {
                    mclk = Bit(syspllcfg0, 1) ? SYSPLLCLK2X : SYSPLLCLK0;
                }
                else
                {
                    mclk = hfxt;
                }
            }
            else
            {
                mclk = SYSOSC / ((mclkcfg & 0xF) + 1);
            }
            MCLK = Math.Max(1, mclk);
            ULPCLK = G ? MCLK / (((mclkcfg >> 4) & 3) + 1) : MCLK;
            if(pllOn && !wasPll)
            {
                SetRaw(0, 1u << 6);         // SYSPLLGOOD
            }
            if(hfclkOn && !wasHf)
            {
                SetRaw(0, 1u << 5);         // HFCLKGOOD
            }
            if(HsclkValid && !lastHs)
            {
                SetRaw(0, 1u << 7);         // HSCLKGOOD
            }
            lastPll = pllOn;
            lastHf = hfclkOn;
            lastHs = HsclkValid;
            if(MCLK != oldMclk)
            {
                if(cpu != null)
                {
                    cpu.PerformanceInMips = (uint)Math.Max(1, MCLK / 1000000);
                }
                this.Log(LogLevel.Debug, "MCLK {0} Hz, ULPCLK {1} Hz", MCLK, ULPCLK);
                ClocksChanged?.Invoke();
            }
        }

        private void RunFcc()
        {
            ulong clk;
            switch((genclkcfg >> 16) & 0xF)
            {
            case 0: clk = MCLK; break;
            case 1: clk = SYSOSC; break;
            case 2: clk = HFCLK; break;
            case 4: clk = SYSPLLCLK0; break;
            case 5: clk = SYSPLLCLK1; break;
            case 6: clk = SYSPLLCLK2X; break;
            default: clk = 0; break;
            }
            var periods = ((genclkcfg >> 24) & 0x1F) + 1;
            fcc = (uint)Math.Min(0x3FFFFF, clk * periods / LFCLK);
            fccDone = true;
        }

        private static int LowestBit(uint v)
        {
            var b = 0;
            while((v & (1u << b)) == 0)
            {
                b++;
            }
            return b;
        }

        private readonly string family;
        private readonly BaseCPU cpu;
        private readonly ulong hfxt;
        private uint sysosccfg, mclkcfg, hsclken, hsclkcfg, hfclkclkcfg, lfclkcfg, syspllcfg0, syspllcfg1, syspllparam0, syspllparam1;
        private uint genclkcfg, genclken, pmodecfg, fcc, sysosctrimuser, sramboundary, systemcfg, writelock, resetlevel, borthreshold, beepcfg;
        private void UpdateNmi()
        {
            var level = nmiRis != 0;
            if(level != nmiLevel)
            {
                nmiLevel = level;
                nmi?.OnGPIO(-14, level);     // NVIC input -14 is exception 2 (NMI)
            }
        }

        private readonly IGPIOReceiver nmi;
        private bool nmiLevel;
        private uint resetCause, nmiRis, sysStatus;
        private readonly uint[] shdnstore = new uint[4];
        private bool lfxt, exlf, fccDone, lastPll, lastHf, lastHs;
    }
}
