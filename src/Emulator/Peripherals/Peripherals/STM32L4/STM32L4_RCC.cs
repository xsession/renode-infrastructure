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
    /// STM32L4/L4+ reset and clock control (RM0351 §6, RM0432 §6). Oscillators (MSI, HSI16, HSE, LSE, LSI, HSI48)
    /// and the PLL, PLLSAI1 and PLLSAI2 report ready as soon as they are switched on; SWS follows SW. The clock tree
    /// drives the frequencies of what is given: <c>systick</c> (HCLK), <c>apb1Timers</c>/<c>apb2Timers</c> (twice
    /// PCLKx when the APB prescaler is not 1) and <c>lptimers</c> (CCIPR LPTIMxSEL: PCLK1, LSI, HSI16, LSE). The
    /// reset/enable/sleep-enable registers and CCIPR/CCIPR2 are kept for the software. <see cref="SystemClock"/>,
    /// <see cref="Hclk"/>, <see cref="Pclk1"/> and <see cref="Pclk2"/> give the current frequencies. Switching an
    /// oscillator or PLL on sets its ready flag in CIFR when CIER enables it, and <see cref="IRQ"/> (the RCC vector)
    /// follows CIFR; CICR clears the flags.
    /// </summary>
    public class STM32L4_RCC : BasicDoubleWordPeripheral, IKnownSize
    {
        public STM32L4_RCC(IMachine machine, IHasFrequency systick = null, ITimer[] apb1Timers = null,
            ITimer[] apb2Timers = null, ITimer[] lptimers = null, long hseFrequency = 8000000, long lseFrequency = 32768,
            long lsiFrequency = 32000) : base(machine)
        {
            this.systick = systick;
            this.apb1Timers = apb1Timers ?? new ITimer[0];
            this.apb2Timers = apb2Timers ?? new ITimer[0];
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
            IRQ.Unset();
            UpdateClocks();
        }

        public GPIO IRQ { get; } = new GPIO();

        public long Size => 0x400;

        public long HseFrequency { get; set; }

        public long LseFrequency { get; set; }

        public long LsiFrequency { get; set; }

        public long SystemClock
        {
            get
            {
                switch(sw.Value)
                {
                case 0: return Msi;
                case 1: return 16000000;
                case 2: return HseFrequency;
                default: return PllR;
                }
            }
        }

        public long Hclk => SystemClock >> AhbShift((int)hpre.Value);

        public long Pclk1 => Hclk >> ApbShift((int)ppre1.Value);

        public long Pclk2 => Hclk >> ApbShift((int)ppre2.Value);

        private static int AhbShift(int hpre) => (hpre & 8) == 0 ? 0 : new[] { 1, 2, 3, 4, 6, 7, 8, 9 }[hpre & 7];

        private static int ApbShift(int ppre) => (ppre & 4) == 0 ? 0 : (ppre & 3) + 1;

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
                long source;
                switch(pllSource.Value)
                {
                case 1: source = Msi; break;
                case 2: source = 16000000; break;
                case 3: source = HseFrequency; break;
                default: return 0;
                }
                return source / ((long)pllM.Value + 1);
            }
        }

        private long PllR => PllInput * (long)pllN.Value / (2 * ((long)pllR.Value + 1));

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
            for(var i = 0; i < lptimers.Length; i++)
            {
                var sel = (ccipr.Value >> (18 + 2 * i)) & 3;
                long f;
                switch(sel)
                {
                case 0: f = Pclk1; break;
                case 1: f = LsiFrequency; break;
                case 2: f = 16000000; break;
                default: f = LseFrequency; break;
                }
                if(lptimers[i].Frequency != (ulong)f)
                {
                    lptimers[i].Frequency = (ulong)Math.Max(1, f);
                }
            }
            this.Log(LogLevel.Debug, "SYSCLK {0} Hz, HCLK {1} Hz, PCLK1 {2} Hz, PCLK2 {3} Hz", SystemClock, Hclk, Pclk1, Pclk2);
        }

        private void DefineRegisters()
        {
            // CR: an oscillator or PLL is ready as soon as it is on
            Registers.Control.Define(this, 0x63)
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
                .WithFlag(26, out var sai1On, name: "PLLSAI1ON")
                .WithFlag(27, FieldMode.Read, valueProviderCallback: _ => sai1On.Value, name: "PLLSAI1RDY")
                .WithFlag(28, out var sai2On, name: "PLLSAI2ON")
                .WithFlag(29, FieldMode.Read, valueProviderCallback: _ => sai2On.Value, name: "PLLSAI2RDY")
                .WithReservedBits(30, 2)
                .WithWriteCallback((oldValue, value) =>
                {
                    // MSI, HSI16, HSE, PLL, PLLSAI1, PLLSAI2: CR bit -> CIFR ready flag
                    foreach(var (bit, flag) in new[] { (0, 2), (8, 3), (16, 4), (24, 5), (26, 6), (28, 7) })
                    {
                        if(TurnedOn(oldValue, value, bit))
                        {
                            SetReadyFlag(flag);
                        }
                    }
                    UpdateClocks();
                });

            Registers.InternalClockSourcesCalibration.Define(this, 0x40000000)
                .WithValueField(0, 32, name: "ICSCR");

            Registers.Configuration.Define(this)
                .WithValueField(0, 2, out sw, name: "SW")
                .WithValueField(2, 2, FieldMode.Read, valueProviderCallback: _ => sw.Value, name: "SWS")
                .WithValueField(4, 4, out hpre, name: "HPRE")
                .WithValueField(8, 3, out ppre1, name: "PPRE1")
                .WithValueField(11, 3, out ppre2, name: "PPRE2")
                .WithReservedBits(14, 1)
                .WithFlag(15, name: "STOPWUCK")
                .WithReservedBits(16, 8)
                .WithValueField(24, 4, name: "MCOSEL")
                .WithValueField(28, 3, name: "MCOPRE")
                .WithReservedBits(31, 1)
                .WithWriteCallback((_, __) => UpdateClocks());

            Registers.PLLConfiguration.Define(this, 0x1000)
                .WithValueField(0, 2, out pllSource, name: "PLLSRC")
                .WithReservedBits(2, 2)
                .WithValueField(4, 4, out pllM, name: "PLLM")
                .WithValueField(8, 7, out pllN, name: "PLLN")
                .WithReservedBits(15, 1)
                .WithValueField(16, 2, name: "PLLPEN/PLLP")
                .WithReservedBits(18, 2)
                .WithValueField(20, 3, name: "PLLQEN/PLLQ")
                .WithFlag(24, name: "PLLREN")
                .WithValueField(25, 2, out pllR, name: "PLLR")
                .WithValueField(27, 5, name: "PLLPDIV")
                .WithWriteCallback((_, __) => UpdateClocks());

            Registers.PLLSAI1Configuration.Define(this, 0x1000).WithValueField(0, 32, name: "PLLSAI1CFGR");
            Registers.PLLSAI2Configuration.Define(this, 0x1000).WithValueField(0, 32, name: "PLLSAI2CFGR");
            Registers.ClockInterruptEnable.Define(this).WithValueField(0, 32, out interruptEnable, name: "CIER");
            Registers.ClockInterruptFlag.Define(this).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => interruptFlags, name: "CIFR");
            Registers.ClockInterruptClear.Define(this).WithValueField(0, 32, FieldMode.Write, writeCallback: (_, value) =>
            {
                interruptFlags &= ~(uint)value;
                IRQ.Set(interruptFlags != 0);
            }, name: "CICR");

            foreach(var (reg, reset) in new[]
            {
                (Registers.AHB1Reset, 0u), (Registers.AHB2Reset, 0u), (Registers.AHB3Reset, 0u),
                (Registers.APB1Reset1, 0u), (Registers.APB1Reset2, 0u), (Registers.APB2Reset, 0u),
                (Registers.AHB1Enable, 0x100u), (Registers.AHB2Enable, 0u), (Registers.AHB3Enable, 0u),
                (Registers.APB1Enable1, 0u), (Registers.APB1Enable2, 0u), (Registers.APB2Enable, 0u),
                (Registers.AHB1SleepEnable, 0x130Fu), (Registers.AHB2SleepEnable, 0x5F327Fu), (Registers.AHB3SleepEnable, 0x101u),
                (Registers.APB1SleepEnable1, 0xF2FECA3Fu), (Registers.APB1SleepEnable2, 0x25u), (Registers.APB2SleepEnable, 0x01677C01u),
                (Registers.IndependentClockConfiguration2, 0u),
            })
            {
                reg.Define(this, reset).WithValueField(0, 32, name: reg.ToString());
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
                .WithFlag(7, name: "LSESYSDIS")
                .WithValueField(8, 2, name: "RTCSEL")
                .WithReservedBits(10, 5)
                .WithFlag(15, name: "RTCEN")
                .WithFlag(16, name: "BDRST")
                .WithReservedBits(17, 7)
                .WithFlag(24, name: "LSCOEN")
                .WithFlag(25, name: "LSCOSEL")
                .WithReservedBits(26, 6)
                .WithWriteCallback((oldValue, value) => { if(TurnedOn(oldValue, value, 0)) { SetReadyFlag(1); } });

            Registers.ControlStatus.Define(this, 0x0C000600)
                .WithFlag(0, out var lsiOn, name: "LSION")
                .WithFlag(1, FieldMode.Read, valueProviderCallback: _ => lsiOn.Value, name: "LSIRDY")
                .WithReservedBits(2, 6)
                .WithValueField(8, 4, out msiStandbyRange, name: "MSISRANGE")
                .WithReservedBits(12, 11)
                .WithFlag(23, FieldMode.Write, writeCallback: (_, val) => { if(val) { resetFlags.Value = 0; } }, name: "RMVF")
                .WithValueField(24, 8, out resetFlags, name: "reset flags")
                .WithWriteCallback((oldValue, value) =>
                {
                    if(TurnedOn(oldValue, value, 0))
                    {
                        SetReadyFlag(0);
                    }
                    UpdateClocks();
                });

            Registers.ClockRecovery.Define(this)
                .WithFlag(0, out var hsi48On, name: "HSI48ON")
                .WithFlag(1, FieldMode.Read, valueProviderCallback: _ => hsi48On.Value, name: "HSI48RDY")
                .WithReservedBits(2, 5)
                .WithValueField(7, 9, FieldMode.Read, valueProviderCallback: _ => 0x40, name: "HSI48CAL")
                .WithReservedBits(16, 16);
        }

        private static bool TurnedOn(uint oldValue, uint value, int bit) => ((value & ~oldValue) & (1u << bit)) != 0;

        private void SetReadyFlag(int flag)
        {
            // CIFR xRDYF: set when the clock becomes ready and its CIER xRDYIE is set
            if((interruptEnable.Value & (1u << flag)) == 0)
            {
                return;
            }
            interruptFlags |= 1u << flag;
            IRQ.Set(true);
        }

        private uint interruptFlags;
        private IValueRegisterField interruptEnable;

        private static readonly long[] MsiRanges =
            { 100000, 200000, 400000, 800000, 1000000, 2000000, 4000000, 8000000, 16000000, 24000000, 32000000, 48000000 };

        private readonly IHasFrequency systick;
        private readonly ITimer[] apb1Timers;
        private readonly ITimer[] apb2Timers;
        private readonly ITimer[] lptimers;
        private IFlagRegisterField msiRangeSelect;
        private IValueRegisterField msiRange, msiStandbyRange, sw, hpre, ppre1, ppre2, pllSource, pllM, pllN, pllR, ccipr, resetFlags;

        private enum Registers
        {
            Control = 0x00,
            InternalClockSourcesCalibration = 0x04,
            Configuration = 0x08,
            PLLConfiguration = 0x0C,
            PLLSAI1Configuration = 0x10,
            PLLSAI2Configuration = 0x14,
            ClockInterruptEnable = 0x18,
            ClockInterruptFlag = 0x1C,
            ClockInterruptClear = 0x20,
            AHB1Reset = 0x28,
            AHB2Reset = 0x2C,
            AHB3Reset = 0x30,
            APB1Reset1 = 0x38,
            APB1Reset2 = 0x3C,
            APB2Reset = 0x40,
            AHB1Enable = 0x48,
            AHB2Enable = 0x4C,
            AHB3Enable = 0x50,
            APB1Enable1 = 0x58,
            APB1Enable2 = 0x5C,
            APB2Enable = 0x60,
            AHB1SleepEnable = 0x68,
            AHB2SleepEnable = 0x6C,
            AHB3SleepEnable = 0x70,
            APB1SleepEnable1 = 0x78,
            APB1SleepEnable2 = 0x7C,
            APB2SleepEnable = 0x80,
            IndependentClockConfiguration = 0x88,
            BackupDomainControl = 0x90,
            ControlStatus = 0x94,
            ClockRecovery = 0x98,
            IndependentClockConfiguration2 = 0x9C,
        }
    }
}
