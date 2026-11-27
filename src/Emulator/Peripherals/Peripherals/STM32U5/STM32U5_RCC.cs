//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Timers;

namespace Antmicro.Renode.Peripherals.STM32
{
    /// <summary>
    /// STM32U5 reset and clock control (RM0456 §11). Oscillators (MSIS, MSIK, HSI16, HSI48, SHSI, HSE, LSE, LSI)
    /// and PLL1-3 report ready as soon as they are switched on; SWS follows SW. SYSCLK (MSIS, HSI16, HSE or PLL1 R)
    /// with HPRE/PPRE1/PPRE2/PPRE3 drives <c>systick</c>, <c>apb1Timers</c>/<c>apb2Timers</c> (twice PCLKx when
    /// the APB prescaler is not 1) and <c>lptimers</c>. Enable/reset/sleep registers, CCIPR1-3 and the security
    /// configuration are kept for the software.
    /// </summary>
    public class STM32U5_RCC : BasicDoubleWordPeripheral, IKnownSize
    {
        public STM32U5_RCC(IMachine machine, IHasFrequency systick = null, ITimer[] apb1Timers = null,
            ITimer[] apb2Timers = null, ITimer[] lptimers = null, long hseFrequency = 16000000) : base(machine)
        {
            this.systick = systick;
            this.apb1Timers = apb1Timers ?? new ITimer[0];
            this.apb2Timers = apb2Timers ?? new ITimer[0];
            this.lptimers = lptimers ?? new ITimer[0];
            HseFrequency = hseFrequency;
            DefineRegisters();
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            // CSR reset flags (bits 24-31): a system reset sets PINRSTF next to its own cause
            switch(STM32_ResetCause.Take(machine))
            {
            case STM32_ResetCause.Cause.IndependentWatchdog:
                resetFlags.Value = 0x04 | 0x20;
                break;
            case STM32_ResetCause.Cause.WindowWatchdog:
                resetFlags.Value = 0x04 | 0x40;
                break;
            case STM32_ResetCause.Cause.Software:
                resetFlags.Value = 0x04 | 0x10;
                break;
            }
            UpdateClocks();
        }

        public long Size => 0x400;

        public long HseFrequency { get; set; }

        public long SystemClock
        {
            get
            {
                switch(sw.Value)
                {
                case 0: return Msis;
                case 1: return 16000000;
                case 2: return HseFrequency;
                default: return Pll1R;
                }
            }
        }

        public long Hclk => SystemClock >> AhbShift((int)hpre.Value);

        public long Pclk1 => Hclk >> ApbShift((int)ppre1.Value);

        public long Pclk2 => Hclk >> ApbShift((int)ppre2.Value);

        public long Pclk3 => Hclk >> ApbShift((int)ppre3.Value);

        private static int AhbShift(int hpre) => (hpre & 8) == 0 ? 0 : new[] { 1, 2, 3, 4, 6, 7, 8, 9 }[hpre & 7];

        private static int ApbShift(int ppre) => (ppre & 4) == 0 ? 0 : (ppre & 3) + 1;

        private long Msis => MsiRanges[msiRangeSelect.Value ? (int)msisRange.Value : (int)msisStandbyRange.Value];

        private long Pll1R
        {
            get
            {
                long source;
                switch(pllSource.Value)
                {
                case 1: source = Msis; break;
                case 2: source = 16000000; break;
                case 3: source = HseFrequency; break;
                default: return 0;
                }
                var vco = source / ((long)pllM.Value + 1) * ((long)pllN.Value + 1);
                return vco / ((long)pllR.Value + 1);
            }
        }

        private void UpdateClocks()
        {
            if(systick != null)
            {
                systick.Frequency = (ulong)Math.Max(1, Hclk);
            }
            void Apply(ITimer[] timers, int ppre, long pclk)
            {
                var f = (ulong)Math.Max(1, (ppre & 4) == 0 ? pclk : 2 * pclk);
                foreach(var t in timers)
                {
                    if(t.Frequency != f)
                    {
                        t.Frequency = f;
                    }
                }
            }
            Apply(apb1Timers, (int)ppre1.Value, Pclk1);
            Apply(apb2Timers, (int)ppre2.Value, Pclk2);
            foreach(var t in lptimers)
            {
                if(t.Frequency != 32768)
                {
                    t.Frequency = 32768;
                }
            }
            this.Log(LogLevel.Debug, "SYSCLK {0} Hz, HCLK {1} Hz, PCLK1 {2} Hz, PCLK2 {3} Hz", SystemClock, Hclk, Pclk1, Pclk2);
        }

        private void DefineRegisters()
        {
            Registers.Control.Define(this, 0x35)
                .WithFlag(0, out var msisOn, name: "MSISON")
                .WithFlag(1, name: "MSIKERON")
                .WithFlag(2, FieldMode.Read, valueProviderCallback: _ => msisOn.Value, name: "MSISRDY")
                .WithFlag(3, name: "MSIPLLEN")
                .WithFlag(4, out var msikOn, name: "MSIKON")
                .WithFlag(5, FieldMode.Read, valueProviderCallback: _ => msikOn.Value, name: "MSIKRDY")
                .WithFlag(6, name: "MSIPLLSEL")
                .WithFlag(7, name: "MSIPLLFAST")
                .WithFlag(8, out var hsiOn, name: "HSION")
                .WithFlag(9, name: "HSIKERON")
                .WithFlag(10, FieldMode.Read, valueProviderCallback: _ => hsiOn.Value, name: "HSIRDY")
                .WithReservedBits(11, 1)
                .WithFlag(12, out var hsi48On, name: "HSI48ON")
                .WithFlag(13, FieldMode.Read, valueProviderCallback: _ => hsi48On.Value, name: "HSI48RDY")
                .WithFlag(14, out var shsiOn, name: "SHSION")
                .WithFlag(15, FieldMode.Read, valueProviderCallback: _ => shsiOn.Value, name: "SHSIRDY")
                .WithFlag(16, out var hseOn, name: "HSEON")
                .WithFlag(17, FieldMode.Read, valueProviderCallback: _ => hseOn.Value, name: "HSERDY")
                .WithFlag(18, name: "HSEBYP")
                .WithFlag(19, name: "CSSON")
                .WithFlag(20, name: "HSEEXT")
                .WithReservedBits(21, 3)
                .WithFlag(24, out var pll1On, name: "PLL1ON")
                .WithFlag(25, FieldMode.Read, valueProviderCallback: _ => pll1On.Value, name: "PLL1RDY")
                .WithFlag(26, out var pll2On, name: "PLL2ON")
                .WithFlag(27, FieldMode.Read, valueProviderCallback: _ => pll2On.Value, name: "PLL2RDY")
                .WithFlag(28, out var pll3On, name: "PLL3ON")
                .WithFlag(29, FieldMode.Read, valueProviderCallback: _ => pll3On.Value, name: "PLL3RDY")
                .WithReservedBits(30, 2)
                .WithWriteCallback((_, __) => UpdateClocks());

            Registers.InternalClockSourcesCalibration1.Define(this, 0x44000000)
                .WithValueField(0, 23, name: "MSICAL")
                .WithFlag(23, out msiRangeSelect, name: "MSIRGSEL")
                .WithValueField(24, 4, name: "MSIKRANGE")
                .WithValueField(28, 4, out msisRange, name: "MSISRANGE")
                .WithWriteCallback((_, __) => UpdateClocks());
            Registers.InternalClockSourcesCalibration2.Define(this, 0x00084210).WithValueField(0, 32, name: "ICSCR2");
            Registers.InternalClockSourcesCalibration3.Define(this, 0x00100000).WithValueField(0, 32, name: "ICSCR3");
            Registers.ClockRecovery.Define(this).WithValueField(0, 32, name: "CRRCR");

            Registers.Configuration1.Define(this)
                .WithValueField(0, 2, out sw, name: "SW")
                .WithValueField(2, 2, FieldMode.Read, valueProviderCallback: _ => sw.Value, name: "SWS")
                .WithFlag(4, name: "STOPWUCK")
                .WithFlag(5, name: "STOPKERWUCK")
                .WithReservedBits(6, 18)
                .WithValueField(24, 4, name: "MCOSEL")
                .WithValueField(28, 3, name: "MCOPRE")
                .WithReservedBits(31, 1)
                .WithWriteCallback((_, __) => UpdateClocks());
            Registers.Configuration2.Define(this)
                .WithValueField(0, 4, out hpre, name: "HPRE")
                .WithValueField(4, 3, out ppre1, name: "PPRE1")
                .WithReservedBits(7, 1)
                .WithValueField(8, 3, out ppre2, name: "PPRE2")
                .WithReservedBits(11, 5)
                .WithValueField(16, 16, name: "AHBxDIS/APBxDIS")
                .WithWriteCallback((_, __) => UpdateClocks());
            Registers.Configuration3.Define(this)
                .WithReservedBits(0, 4)
                .WithValueField(4, 3, out ppre3, name: "PPRE3")
                .WithReservedBits(7, 10)
                .WithValueField(17, 15, name: "AHB3DIS/APB3DIS")
                .WithWriteCallback((_, __) => UpdateClocks());

            Registers.PLL1Configuration.Define(this)
                .WithValueField(0, 2, out pllSource, name: "PLL1SRC")
                .WithValueField(2, 2, name: "PLL1RGE")
                .WithFlag(4, name: "PLL1FRACEN")
                .WithReservedBits(5, 3)
                .WithValueField(8, 4, out pllM, name: "PLL1M")
                .WithValueField(12, 4, name: "PLL1MBOOST")
                .WithFlag(16, name: "PLL1PEN")
                .WithFlag(17, name: "PLL1QEN")
                .WithFlag(18, name: "PLL1REN")
                .WithReservedBits(19, 13)
                .WithWriteCallback((_, __) => UpdateClocks());
            Registers.PLL2Configuration.Define(this).WithValueField(0, 32, name: "PLL2CFGR");
            Registers.PLL3Configuration.Define(this).WithValueField(0, 32, name: "PLL3CFGR");
            Registers.PLL1Dividers.Define(this, 0x01010280)
                .WithValueField(0, 9, out pllN, name: "PLL1N")
                .WithValueField(9, 7, name: "PLL1P")
                .WithValueField(16, 7, name: "PLL1Q")
                .WithReservedBits(23, 1)
                .WithValueField(24, 7, out pllR, name: "PLL1R")
                .WithReservedBits(31, 1)
                .WithWriteCallback((_, __) => UpdateClocks());
            Registers.PLL1Fractional.Define(this).WithValueField(0, 32, name: "PLL1FRACR");
            Registers.PLL2Dividers.Define(this, 0x01010280).WithValueField(0, 32, name: "PLL2DIVR");
            Registers.PLL2Fractional.Define(this).WithValueField(0, 32, name: "PLL2FRACR");
            Registers.PLL3Dividers.Define(this, 0x01010280).WithValueField(0, 32, name: "PLL3DIVR");
            Registers.PLL3Fractional.Define(this).WithValueField(0, 32, name: "PLL3FRACR");
            Registers.ClockInterruptEnable.Define(this).WithValueField(0, 32, name: "CIER");
            Registers.ClockInterruptFlag.Define(this).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => 0, name: "CIFR");
            Registers.ClockInterruptClear.Define(this).WithValueField(0, 32, FieldMode.Write, name: "CICR");

            // reset/enable/sleep-enable/autonomous registers 0x60-0xDC, then CCIPR1-3
            for(long offset = 0x60; offset <= 0xE8; offset += 4)
            {
                if(Enum.IsDefined(typeof(Registers), (Registers)offset))
                {
                    continue;
                }
                var reset = offset == 0x88 ? 0x100u : 0u; // AHB1ENR: FLASHEN
                RegistersCollection.AddRegister(offset, new DoubleWordRegister(this, reset).WithValueField(0, 32, name: "RCC 0x" + offset.ToString("X")));
            }

            Registers.BackupDomainControl.Define(this)
                .WithFlag(0, out var lseOn, name: "LSEON")
                .WithFlag(1, FieldMode.Read, valueProviderCallback: _ => lseOn.Value, name: "LSERDY")
                .WithFlag(2, name: "LSEBYP")
                .WithValueField(3, 2, name: "LSEDRV")
                .WithFlag(5, name: "LSECSSON")
                .WithFlag(6, FieldMode.Read, valueProviderCallback: _ => false, name: "LSECSSD")
                .WithFlag(7, out var lseSys, name: "LSESYSEN")
                .WithValueField(8, 2, name: "RTCSEL")
                .WithReservedBits(10, 1)
                .WithFlag(11, FieldMode.Read, valueProviderCallback: _ => lseSys.Value, name: "LSESYSRDY")
                .WithFlag(12, name: "LSEGFON")
                .WithValueField(13, 2, name: "LSETRIM")
                .WithFlag(15, name: "RTCEN")
                .WithFlag(16, name: "BDRST")
                .WithReservedBits(17, 7)
                .WithFlag(24, name: "LSCOEN")
                .WithFlag(25, name: "LSCOSEL")
                .WithFlag(26, out var lsiOn, name: "LSION")
                .WithFlag(27, FieldMode.Read, valueProviderCallback: _ => lsiOn.Value, name: "LSIRDY")
                .WithFlag(28, name: "LSIPREDIV")
                .WithReservedBits(29, 3);
            Registers.ControlStatus.Define(this, 0x0C004400)
                .WithReservedBits(0, 8)
                .WithValueField(8, 4, name: "MSIKSRANGE")
                .WithValueField(12, 4, out msisStandbyRange, name: "MSISSRANGE")
                .WithReservedBits(16, 7)
                .WithFlag(23, FieldMode.Write, writeCallback: (_, val) => { if(val) { resetFlags.Value = 0; } }, name: "RMVF")
                .WithValueField(24, 8, out resetFlags, name: "reset flags")
                .WithWriteCallback((_, __) => UpdateClocks());
            Registers.SecureConfiguration.Define(this).WithValueField(0, 32, name: "SECCFGR");
            Registers.PrivilegeConfiguration.Define(this).WithValueField(0, 32, name: "PRIVCFGR");
        }

        // MSIS ranges 0-15 (RM0456 table 102)
        private static readonly long[] MsiRanges =
        {
            48000000, 24000000, 16000000, 12000000, 4000000, 2000000, 1330000, 1000000,
            3072000, 1536000, 1024000, 768000, 400000, 200000, 133000, 100000
        };

        private readonly IHasFrequency systick;
        private readonly ITimer[] apb1Timers;
        private readonly ITimer[] apb2Timers;
        private readonly ITimer[] lptimers;
        private IFlagRegisterField msiRangeSelect;
        private IValueRegisterField msisRange, msisStandbyRange, sw, hpre, ppre1, ppre2, ppre3, pllSource, pllM, pllN,
            pllR, resetFlags;

        private enum Registers
        {
            Control = 0x00,
            InternalClockSourcesCalibration1 = 0x08,
            InternalClockSourcesCalibration2 = 0x0C,
            InternalClockSourcesCalibration3 = 0x10,
            ClockRecovery = 0x14,
            Configuration1 = 0x1C,
            Configuration2 = 0x20,
            Configuration3 = 0x24,
            PLL1Configuration = 0x28,
            PLL2Configuration = 0x2C,
            PLL3Configuration = 0x30,
            PLL1Dividers = 0x34,
            PLL1Fractional = 0x38,
            PLL2Dividers = 0x3C,
            PLL2Fractional = 0x40,
            PLL3Dividers = 0x44,
            PLL3Fractional = 0x48,
            ClockInterruptEnable = 0x50,
            ClockInterruptFlag = 0x54,
            ClockInterruptClear = 0x58,
            BackupDomainControl = 0xF0,
            ControlStatus = 0xF4,
            SecureConfiguration = 0x110,
            PrivilegeConfiguration = 0x114,
        }
    }
}
