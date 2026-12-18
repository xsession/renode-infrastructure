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
    /// STM32U0 reset and clock control (RM0503 §5): the STM32L4 register offsets (CR, ICSCR, CFGR, PLLCFGR, CIER/CIFR/CICR,
    /// AHBRSTR 0x28 ... CCIPR 0x88, BDCR 0x90, CSR 0x94, CRRCR 0x98) with one APB and the STM32G0's CFGR/PLLCFGR fields.
    /// MSI, HSI16, HSE, LSI, LSE, HSI48 (CRRCR) and the PLL report ready as soon as they are switched on; SWS follows SW.
    /// SYSCLK: MSI (range from CR.MSIRANGE when MSIRGSEL = 1, else CSR.MSISRANGE; 4 MHz after power-on), HSI16, HSE, PLLRCLK =
    /// input / (PLLM + 1) * PLLN / (PLLR + 1), LSI, LSE (SW 0-5). HCLK (HPRE) and PCLK (PPRE) drive <c>systick</c> (HCLK),
    /// <c>timers</c> (twice PCLK when the APB prescaler is not 1) and <c>lptimers</c> (CCIPR LPTIMxSEL at bits 18 + 2x:
    /// PCLK, LSI, HSI16, LSE). Ready flags in CIFR (LSI 0, LSE 1, MSI 2, HSI 3, HSE 4, PLL 5, HSI48 10) raise <see cref="IRQ"/>
    /// when CIER enables them. The other registers are kept for the software.
    /// </summary>
    public class STM32U0_RCC : BasicDoubleWordPeripheral, IKnownSize
    {
        public STM32U0_RCC(IMachine machine, IHasFrequency systick = null, ITimer[] timers = null, ITimer[] lptimers = null,
            long hseFrequency = 8000000, long lseFrequency = 32768, long lsiFrequency = 32000) : base(machine)
        {
            this.systick = systick;
            this.timers = timers ?? new ITimer[0];
            this.lptimers = lptimers ?? new ITimer[0];
            HseFrequency = hseFrequency;
            LseFrequency = lseFrequency;
            LsiFrequency = lsiFrequency;
            DefineRegisters();
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            interruptFlags = 0;
            ResetFlags = 0x0C;
            IRQ.Unset();
            UpdateClocks();
        }

        public long Size => 0x400;

        public GPIO IRQ { get; } = new GPIO();

        public long HseFrequency { get; set; }

        public long LseFrequency { get; set; }

        public long LsiFrequency { get; set; }

        /// <summary>CSR bits 31..25 (LPWR, WWDG, IWDG, SFT, PWR, PIN, OBL reset flags), shifted down by 25.</summary>
        public uint ResetFlags { get; set; }

        public long SystemClock
        {
            get
            {
                switch(sw.Value)
                {
                case 0: return Msi;
                case 1: return 16000000;
                case 2: return HseFrequency;
                case 3: return PllR;
                case 4: return LsiFrequency;
                case 5: return LseFrequency;
                default: return Msi;
                }
            }
        }

        public long Hclk => SystemClock >> AhbShift((int)hpre.Value);

        public long Pclk => Hclk >> ApbShift((int)ppre.Value);

        private long Msi
        {
            get
            {
                var range = msiRangeSelect.Value ? (int)msiRange.Value : (int)msiStandbyRange.Value;
                return MsiRanges[Math.Min(range, MsiRanges.Length - 1)];
            }
        }

        private long PllInput
        {
            get
            {
                switch(pllSource.Value)
                {
                case 1: return Msi;
                case 2: return 16000000;
                case 3: return HseFrequency;
                default: return 0;
                }
            }
        }

        private long PllR => PllInput / ((long)pllM.Value + 1) * (long)pllN.Value / ((long)pllR.Value + 1);

        private static int AhbShift(int value) => (value & 8) == 0 ? 0 : new[] { 1, 2, 3, 4, 6, 7, 8, 9 }[value & 7];

        private static int ApbShift(int value) => (value & 4) == 0 ? 0 : (value & 3) + 1;

        private void UpdateClocks()
        {
            if(sw == null || ccipr == null || msiStandbyRange == null)
            {
                return;
            }
            if(systick != null)
            {
                systick.Frequency = (ulong)Math.Max(1, Hclk);
            }
            var timerClock = (ulong)Math.Max(1, ApbShift((int)ppre.Value) == 0 ? Pclk : 2 * Pclk);
            foreach(var timer in timers)
            {
                if(timer.Frequency != timerClock)
                {
                    timer.Frequency = timerClock;
                }
            }
            for(var i = 0; i < lptimers.Length; i++)
            {
                long f;
                switch((ccipr.Value >> (18 + 2 * i)) & 3)
                {
                case 1: f = LsiFrequency; break;
                case 2: f = 16000000; break;
                case 3: f = LseFrequency; break;
                default: f = Pclk; break;
                }
                var u = (ulong)Math.Max(1, f);
                if(lptimers[i].Frequency != u)
                {
                    lptimers[i].Frequency = u;
                }
            }
            this.Log(LogLevel.Debug, "SYSCLK {0} Hz, HCLK {1} Hz, PCLK {2} Hz", SystemClock, Hclk, Pclk);
        }

        private static bool TurnedOn(uint oldValue, uint value, int bit) => ((value & ~oldValue) & (1u << bit)) != 0;

        private void SetReadyFlag(int flag)
        {
            if(((interruptEnable.Value >> flag) & 1) == 0)
            {
                return;
            }
            interruptFlags |= 1u << flag;
            IRQ.Set(true);
        }

        private void DefineRegisters()
        {
            // RM0503: power-on reset value 0x0000 0083 (MSION, MSIRDY, MSIRGSEL = 0: the range comes from CSR.MSISRANGE)
            Registers.Control.Define(this, 0x83)
                .WithFlag(0, out var msiOn, name: "MSION")
                .WithFlag(1, FieldMode.Read, valueProviderCallback: _ => msiOn.Value, name: "MSIRDY")
                .WithFlag(2, name: "MSIPLLEN")
                .WithFlag(3, out msiRangeSelect, name: "MSIRGSEL")
                .WithValueField(4, 4, out msiRange, name: "MSIRANGE")
                .WithFlag(8, out var hsiOn, name: "HSION")
                .WithFlag(9, name: "HSIKERON")
                .WithFlag(10, FieldMode.Read, valueProviderCallback: _ => hsiOn.Value, name: "HSIRDY")
                .WithFlag(11, name: "HSIASFS")
                .WithReservedBits(12, 4)
                .WithFlag(16, out var hseOn, name: "HSEON")
                .WithFlag(17, FieldMode.Read, valueProviderCallback: _ => hseOn.Value, name: "HSERDY")
                .WithFlag(18, name: "HSEBYP")
                .WithFlag(19, name: "CSSON")
                .WithReservedBits(20, 4)
                .WithFlag(24, out var pllOn, name: "PLLON")
                .WithFlag(25, FieldMode.Read, valueProviderCallback: _ => pllOn.Value, name: "PLLRDY")
                .WithReservedBits(26, 6)
                .WithWriteCallback((oldValue, value) =>
                {
                    foreach(var (bit, flag) in new[] { (0, 2), (8, 3), (16, 4), (24, 5) })
                    {
                        if(TurnedOn(oldValue, value, bit))
                        {
                            SetReadyFlag(flag);
                        }
                    }
                    UpdateClocks();
                });

            Registers.InternalClockSourcesCalibration.Define(this, 0x40004000)
                .WithValueField(0, 8, FieldMode.Read, valueProviderCallback: _ => 0x80, name: "MSICAL")
                .WithValueField(8, 8, name: "MSITRIM")
                .WithValueField(16, 8, FieldMode.Read, valueProviderCallback: _ => 0x40, name: "HSICAL")
                .WithValueField(24, 7, name: "HSITRIM")
                .WithReservedBits(31, 1);

            Registers.Configuration.Define(this)
                .WithValueField(0, 3, out sw, name: "SW")
                .WithValueField(3, 3, FieldMode.Read, valueProviderCallback: _ => sw.Value, name: "SWS")
                .WithReservedBits(6, 2)
                .WithValueField(8, 4, out hpre, name: "HPRE")
                .WithValueField(12, 3, out ppre, name: "PPRE")
                .WithFlag(15, name: "STOPWUCK")
                .WithValueField(16, 4, name: "MCO2SEL")
                .WithValueField(20, 4, name: "MCO2PRE")
                .WithValueField(24, 4, name: "MCO1SEL")
                .WithValueField(28, 4, name: "MCO1PRE")
                .WithWriteCallback((_, __) => UpdateClocks());

            Registers.PllConfiguration.Define(this, 0x1000)
                .WithValueField(0, 2, out pllSource, name: "PLLSRC")
                .WithReservedBits(2, 2)
                .WithValueField(4, 3, out pllM, name: "PLLM")
                .WithReservedBits(7, 1)
                .WithValueField(8, 7, out pllN, name: "PLLN")
                .WithReservedBits(15, 1)
                .WithFlag(16, name: "PLLPEN")
                .WithValueField(17, 5, name: "PLLP")
                .WithReservedBits(22, 2)
                .WithFlag(24, name: "PLLQEN")
                .WithValueField(25, 3, name: "PLLQ")
                .WithFlag(28, name: "PLLREN")
                .WithValueField(29, 3, out pllR, name: "PLLR")
                .WithWriteCallback((_, __) => UpdateClocks());

            Registers.ClockInterruptEnable.Define(this).WithValueField(0, 11, out interruptEnable, name: "CIER").WithReservedBits(11, 21);
            Registers.ClockInterruptFlag.Define(this).WithValueField(0, 11, FieldMode.Read, valueProviderCallback: _ => interruptFlags, name: "CIFR").WithReservedBits(11, 21);
            Registers.ClockInterruptClear.Define(this).WithValueField(0, 11, FieldMode.Write, writeCallback: (_, value) =>
            {
                interruptFlags &= ~(uint)value;
                IRQ.Set(interruptFlags != 0);
            }, name: "CICR").WithReservedBits(11, 21);

            foreach(var (register, reset) in new[]
            {
                (Registers.AhbReset, 0u), (Registers.IoPortReset, 0u), (Registers.ApbReset1, 0u), (Registers.ApbReset2, 0u),
                (Registers.AhbEnable, 0x100u), (Registers.IoPortEnable, 0u), (Registers.DebugConfiguration, 0u),
                (Registers.ApbEnable1, 0u), (Registers.ApbEnable2, 0u),
                (Registers.AhbSleepEnable, 0x01051303u), (Registers.IoPortSleepEnable, 0x3Fu),
                (Registers.ApbSleepEnable1, 0xFF7E4C33u), (Registers.ApbSleepEnable2, 0x0017D801u),
            })
            {
                register.Define(this, reset).WithValueField(0, 32, name: register.ToString());
            }

            Registers.IndependentClockConfiguration.Define(this)
                .WithValueField(0, 32, out ccipr, name: "CCIPR")
                .WithWriteCallback((_, __) => UpdateClocks());

            Registers.BackupDomainControl.Define(this)
                .WithFlag(0, out var lseOn, name: "LSEON")
                .WithFlag(1, FieldMode.Read, valueProviderCallback: _ => lseOn.Value, name: "LSERDY")
                .WithFlag(2, name: "LSEBYP")
                .WithValueField(3, 2, name: "LSEDRV")
                .WithFlag(5, name: "LSECSSON")
                .WithFlag(6, FieldMode.Read, valueProviderCallback: _ => false, name: "LSECSSD")
                .WithFlag(7, out var lseSysOn, name: "LSESYSEN")
                .WithValueField(8, 2, name: "RTCSEL")
                .WithReservedBits(10, 1)
                .WithFlag(11, FieldMode.Read, valueProviderCallback: _ => lseSysOn.Value, name: "LSESYSRDY")
                .WithReservedBits(12, 3)
                .WithFlag(15, name: "RTCEN")
                .WithFlag(16, name: "BDRST")
                .WithReservedBits(17, 7)
                .WithFlag(24, name: "LSCOEN")
                .WithFlag(25, name: "LSCOSEL")
                .WithReservedBits(26, 6)
                .WithWriteCallback((oldValue, value) =>
                {
                    if(TurnedOn(oldValue, value, 0))
                    {
                        SetReadyFlag(1);
                    }
                    UpdateClocks();
                });

            Registers.ControlStatus.Define(this, 0x600)
                .WithFlag(0, out var lsiOn, name: "LSION")
                .WithFlag(1, FieldMode.Read, valueProviderCallback: _ => lsiOn.Value, name: "LSIRDY")
                .WithFlag(2, name: "LSIPREDIV")
                .WithReservedBits(3, 5)
                .WithValueField(8, 4, out msiStandbyRange, name: "MSISRANGE")
                .WithReservedBits(12, 11)
                .WithFlag(23, FieldMode.Write, writeCallback: (_, value) => { if(value) { ResetFlags = 0; } }, name: "RMVF")
                .WithReservedBits(24, 1)
                .WithValueField(25, 7, FieldMode.Read, valueProviderCallback: _ => ResetFlags, name: "reset flags")
                .WithWriteCallback((oldValue, value) =>
                {
                    if(TurnedOn(oldValue, value, 0))
                    {
                        SetReadyFlag(0);
                    }
                    UpdateClocks();
                });

            Registers.ClockRecoveryRC.Define(this, 0x8800)
                .WithFlag(0, out var hsi48On, name: "HSI48ON")
                .WithFlag(1, FieldMode.Read, valueProviderCallback: _ => hsi48On.Value, name: "HSI48RDY")
                .WithReservedBits(2, 5)
                .WithValueField(7, 9, FieldMode.Read, valueProviderCallback: _ => 0x110, name: "HSI48CAL")
                .WithReservedBits(16, 16)
                .WithWriteCallback((oldValue, value) =>
                {
                    if(TurnedOn(oldValue, value, 0))
                    {
                        SetReadyFlag(10);
                    }
                });
        }

        private static readonly long[] MsiRanges =
        {
            100000, 200000, 400000, 800000, 1000000, 2000000, 4000000, 8000000, 16000000, 24000000, 32000000, 48000000
        };

        private readonly IHasFrequency systick;
        private readonly ITimer[] timers;
        private readonly ITimer[] lptimers;
        private uint interruptFlags;
        private IFlagRegisterField msiRangeSelect;
        private IValueRegisterField sw, hpre, ppre, msiRange, msiStandbyRange, pllSource, pllM, pllN, pllR, interruptEnable, ccipr;

        private enum Registers
        {
            Control = 0x00,
            InternalClockSourcesCalibration = 0x04,
            Configuration = 0x08,
            PllConfiguration = 0x0C,
            ClockInterruptEnable = 0x18,
            ClockInterruptFlag = 0x1C,
            ClockInterruptClear = 0x20,
            AhbReset = 0x28,
            IoPortReset = 0x2C,
            ApbReset1 = 0x38,
            ApbReset2 = 0x40,
            AhbEnable = 0x48,
            IoPortEnable = 0x4C,
            DebugConfiguration = 0x50,
            ApbEnable1 = 0x58,
            ApbEnable2 = 0x60,
            AhbSleepEnable = 0x68,
            IoPortSleepEnable = 0x6C,
            ApbSleepEnable1 = 0x78,
            ApbSleepEnable2 = 0x80,
            IndependentClockConfiguration = 0x88,
            BackupDomainControl = 0x90,
            ControlStatus = 0x94,
            ClockRecoveryRC = 0x98,
        }
    }
}
