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
    /// STM32F1 (F101/F102/F103/F105/F107) reset and clock control, RM0008 §7/§8. HSI (8 MHz), HSE, LSE, LSI and
    /// the PLL report ready as soon as they are switched on; SWS follows SW. SYSCLK (HSI, HSE or PLL: HSI/2 or
    /// HSE/(PLLXTPRE+1) times PLLMUL+2, at most 16), HCLK (HPRE) and PCLK1/PCLK2 (PPRE1/PPRE2) drive what is given:
    /// <c>systick</c> (HCLK), <c>apb1Timers</c>/<c>apb2Timers</c> (twice PCLKx when the APB prescaler is not 1)
    /// and <c>rtc</c> (RTCSEL: LSE, LSI or HSE/128). CIR ready flags with their interrupt enables raise
    /// <see cref="IRQ"/> (the RCC vector). The reset and enable registers, BDCR and CSR (with the reset flags) are
    /// kept for the software; <see cref="ResetFlags"/> lets a model set the reset cause.
    /// With <c>f0f3</c> (STM32F0/F3, RM0091/RM0316) the PLL input is divided by PREDIV (CFGR2) and CFGR.PLLSRC[16:15]
    /// selects HSI/2 (00), HSI/PREDIV (01, F04x/F07x/F09x/F302xE/F303xE/F398xE) or HSE/PREDIV (10); HSI14/HSI48 (CR2)
    /// report ready when on.
    /// </summary>
    public class STM32F1_RCC : BasicDoubleWordPeripheral, IKnownSize
    {
        public STM32F1_RCC(IMachine machine, IHasFrequency systick = null, ITimer[] apb1Timers = null, ITimer[] apb2Timers = null,
            IHasFrequency rtc = null, long hseFrequency = 8000000, long lseFrequency = 32768, long lsiFrequency = 40000,
            bool f0f3 = false) : base(machine)
        {
            this.f0f3 = f0f3;
            this.systick = systick;
            this.apb1Timers = apb1Timers ?? new ITimer[0];
            this.apb2Timers = apb2Timers ?? new ITimer[0];
            this.rtc = rtc;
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
            // power-on reset
            ResetFlags = 0x0C;
            IRQ.Unset();
            UpdateClocks();
        }

        public long Size => 0x400;

        public GPIO IRQ { get; } = new GPIO();

        public long HseFrequency { get; set; }

        public long LseFrequency { get; set; }

        public long LsiFrequency { get; set; }

        /// <summary>CSR bits 31..24 (LPWR, WWDG, IWDG, SFT, POR, PIN reset flags), shifted down.</summary>
        public uint ResetFlags { get; set; }

        public long SystemClock
        {
            get
            {
                switch(sw.Value)
                {
                case 1:
                    return HseFrequency;
                case 2:
                    return PllOutput;
                default:
                    return 8000000;
                }
            }
        }

        public long Hclk => SystemClock >> AhbShift((int)hpre.Value);

        public long Pclk1 => Hclk >> ApbShift((int)ppre1.Value);

        public long Pclk2 => Hclk >> ApbShift((int)ppre2.Value);

        public long AdcClock => Pclk2 / (2 * ((long)adcpre.Value + (pllSourceLow.Value ? 2 : 0) + 1));

        private long PllOutput
        {
            get
            {
                long input;
                if(f0f3)
                {
                    var prediv = (long)(cfgr2.Value & 0xF) + 1;
                    var source = (pllSource.Value ? 2 : 0) | (pllSourceLow.Value ? 1 : 0);
                    input = source >= 2 ? HseFrequency / prediv : source == 1 ? 8000000 / prediv : 4000000;
                }
                else
                {
                    input = pllSource.Value ? HseFrequency / (pllXtpre.Value ? 2 : 1) : 4000000;
                }
                var multiplier = Math.Min(16, (long)pllMul.Value + 2);
                return input * multiplier;
            }
        }

        private static int AhbShift(int value) => (value & 8) == 0 ? 0 : new[] { 1, 2, 3, 4, 6, 7, 8, 9 }[value & 7];

        private static int ApbShift(int value) => (value & 4) == 0 ? 0 : (value & 3) + 1;

        private void UpdateClocks()
        {
            if(sw == null)
            {
                return;
            }
            if(systick != null)
            {
                systick.Frequency = (ulong)Hclk;
            }
            var timers1 = ApbShift((int)ppre1.Value) == 0 ? Pclk1 : 2 * Pclk1;
            var timers2 = ApbShift((int)ppre2.Value) == 0 ? Pclk2 : 2 * Pclk2;
            foreach(var timer in apb1Timers)
            {
                timer.Frequency = (ulong)timers1;
            }
            foreach(var timer in apb2Timers)
            {
                timer.Frequency = (ulong)timers2;
            }
            if(rtc != null)
            {
                long frequency;
                switch(rtcSel.Value)
                {
                case 1:
                    frequency = LseFrequency;
                    break;
                case 2:
                    frequency = LsiFrequency;
                    break;
                case 3:
                    frequency = HseFrequency / 128;
                    break;
                default:
                    frequency = 0;
                    break;
                }
                if(frequency > 0)
                {
                    rtc.Frequency = (ulong)frequency;
                }
            }
            this.Log(LogLevel.Debug, "SYSCLK {0} Hz, HCLK {1} Hz, PCLK1 {2} Hz, PCLK2 {3} Hz", SystemClock, Hclk, Pclk1, Pclk2);
        }

        private static bool TurnedOn(uint oldValue, uint value, int bit) => ((value & ~oldValue) & (1u << bit)) != 0;

        private void SetReadyFlag(int flag)
        {
            // CIR xRDYF is set when the clock becomes ready and its xRDYIE is set
            if(((interruptEnable >> flag) & 1) == 0)
            {
                return;
            }
            interruptFlags |= 1u << flag;
            IRQ.Set(true);
        }

        private void DefineRegisters()
        {
            Registers.Control.Define(this, 0x83)
                .WithFlag(0, out var hsiOn, name: "HSION")
                .WithFlag(1, FieldMode.Read, valueProviderCallback: _ => hsiOn.Value, name: "HSIRDY")
                .WithReservedBits(2, 1)
                .WithValueField(3, 5, name: "HSITRIM")
                .WithValueField(8, 8, FieldMode.Read, valueProviderCallback: _ => 0x40, name: "HSICAL")
                .WithFlag(16, out var hseOn, name: "HSEON")
                .WithFlag(17, FieldMode.Read, valueProviderCallback: _ => hseOn.Value, name: "HSERDY")
                .WithFlag(18, name: "HSEBYP")
                .WithFlag(19, name: "CSSON")
                .WithReservedBits(20, 4)
                .WithFlag(24, out var pllOn, name: "PLLON")
                .WithFlag(25, FieldMode.Read, valueProviderCallback: _ => pllOn.Value, name: "PLLRDY")
                .WithFlag(26, out var pll2On, name: "PLL2ON")
                .WithFlag(27, FieldMode.Read, valueProviderCallback: _ => pll2On.Value, name: "PLL2RDY")
                .WithFlag(28, out var pll3On, name: "PLL3ON")
                .WithFlag(29, FieldMode.Read, valueProviderCallback: _ => pll3On.Value, name: "PLL3RDY")
                .WithReservedBits(30, 2)
                .WithWriteCallback((oldValue, value) =>
                {
                    // HSI, HSE, PLL -> CIR HSIRDYF (2), HSERDYF (3), PLLRDYF (4)
                    foreach(var (bit, flag) in new[] { (0, 2), (16, 3), (24, 4) })
                    {
                        if(TurnedOn(oldValue, value, bit))
                        {
                            SetReadyFlag(flag);
                        }
                    }
                    UpdateClocks();
                });

            Registers.Configuration.Define(this)
                .WithValueField(0, 2, out sw, name: "SW")
                .WithValueField(2, 2, FieldMode.Read, valueProviderCallback: _ => sw.Value, name: "SWS")
                .WithValueField(4, 4, out hpre, name: "HPRE")
                .WithValueField(8, 3, out ppre1, name: "PPRE1")
                .WithValueField(11, 3, out ppre2, name: "PPRE2")
                .WithValueField(14, 1, out adcpre, name: "ADCPRE")
                .WithFlag(15, out pllSourceLow, name: "ADCPRE[1]/PLLSRC[0]")
                .WithFlag(16, out pllSource, name: "PLLSRC")
                .WithFlag(17, out pllXtpre, name: "PLLXTPRE")
                .WithValueField(18, 4, out pllMul, name: "PLLMUL")
                .WithFlag(22, name: "USBPRE")
                .WithReservedBits(23, 1)
                .WithValueField(24, 4, name: "MCO")
                .WithReservedBits(28, 4)
                .WithWriteCallback((_, __) => UpdateClocks());

            Registers.ClockInterrupt.Define(this)
                .WithValueField(0, 8, FieldMode.Read, valueProviderCallback: _ => interruptFlags, name: "flags")
                .WithValueField(8, 5, writeCallback: (_, value) => interruptEnable = (uint)value, valueProviderCallback: _ => interruptEnable, name: "xRDYIE")
                .WithReservedBits(13, 3)
                .WithValueField(16, 5, FieldMode.Write, writeCallback: (_, value) =>
                {
                    interruptFlags &= ~(uint)value;
                    IRQ.Set(interruptFlags != 0);
                }, name: "xRDYC")
                .WithReservedBits(21, 2)
                .WithFlag(23, FieldMode.Write, writeCallback: (_, value) =>
                {
                    if(value)
                    {
                        interruptFlags &= ~0x80u;
                        IRQ.Set(interruptFlags != 0);
                    }
                }, name: "CSSC")
                .WithReservedBits(24, 8);

            Registers.Apb2Reset.Define(this).WithValueField(0, 32, name: "APB2RSTR");
            Registers.Apb1Reset.Define(this).WithValueField(0, 32, name: "APB1RSTR");
            Registers.AhbEnable.Define(this, 0x14).WithValueField(0, 32, name: "AHBENR");
            Registers.Apb2Enable.Define(this).WithValueField(0, 32, name: "APB2ENR");
            Registers.Apb1Enable.Define(this).WithValueField(0, 32, name: "APB1ENR");

            Registers.BackupDomainControl.Define(this)
                .WithFlag(0, out var lseOn, name: "LSEON")
                .WithFlag(1, FieldMode.Read, valueProviderCallback: _ => lseOn.Value, name: "LSERDY")
                .WithFlag(2, name: "LSEBYP")
                .WithReservedBits(3, 5)
                .WithValueField(8, 2, out rtcSel, name: "RTCSEL")
                .WithReservedBits(10, 5)
                .WithFlag(15, name: "RTCEN")
                .WithFlag(16, name: "BDRST")
                .WithReservedBits(17, 15)
                .WithWriteCallback((oldValue, value) =>
                {
                    if(TurnedOn(oldValue, value, 0))
                    {
                        SetReadyFlag(1);
                    }
                    UpdateClocks();
                });

            Registers.ControlStatus.Define(this)
                .WithFlag(0, out var lsiOn, name: "LSION")
                .WithFlag(1, FieldMode.Read, valueProviderCallback: _ => lsiOn.Value, name: "LSIRDY")
                .WithReservedBits(2, 22)
                .WithFlag(24, FieldMode.Write, writeCallback: (_, value) => { if(value) { ResetFlags = 0; } }, name: "RMVF")
                .WithReservedBits(25, 1)
                .WithValueField(26, 6, FieldMode.Read, valueProviderCallback: _ => ResetFlags >> 2, name: "reset flags")
                .WithWriteCallback((oldValue, value) =>
                {
                    if(TurnedOn(oldValue, value, 0))
                    {
                        SetReadyFlag(0);
                    }
                });

            // connectivity line (F105/F107)
            Registers.AhbReset.Define(this).WithValueField(0, 32, name: "AHBRSTR");
            Registers.Configuration2.Define(this).WithValueField(0, 32, out cfgr2, name: "CFGR2")
                .WithWriteCallback((_, __) => UpdateClocks());
            // F0/F3: CFGR3 (USART/I2C/TIM clock sources) and CR2 (HSI14, HSI48)
            Registers.Configuration3.Define(this).WithValueField(0, 32, name: "CFGR3");
            Registers.Control2.Define(this)
                .WithFlag(0, out var hsi14On, name: "HSI14ON")
                .WithFlag(1, FieldMode.Read, valueProviderCallback: _ => hsi14On.Value, name: "HSI14RDY")
                .WithValueField(2, 14, name: "HSI14DIS/TRIM/CAL")
                .WithFlag(16, out var hsi48On, name: "HSI48ON")
                .WithFlag(17, FieldMode.Read, valueProviderCallback: _ => hsi48On.Value, name: "HSI48RDY")
                .WithValueField(18, 14, name: "HSI48CAL");
        }

        private readonly IHasFrequency systick;
        private readonly ITimer[] apb1Timers;
        private readonly ITimer[] apb2Timers;
        private readonly IHasFrequency rtc;
        private uint interruptFlags;
        private uint interruptEnable;
        private IValueRegisterField sw, hpre, ppre1, ppre2, adcpre, pllMul, rtcSel;
        private IFlagRegisterField pllSource, pllXtpre, pllSourceLow;
        private IValueRegisterField cfgr2;
        private readonly bool f0f3;

        private enum Registers
        {
            Control = 0x00,
            Configuration = 0x04,
            ClockInterrupt = 0x08,
            Apb2Reset = 0x0C,
            Apb1Reset = 0x10,
            AhbEnable = 0x14,
            Apb2Enable = 0x18,
            Apb1Enable = 0x1C,
            BackupDomainControl = 0x20,
            ControlStatus = 0x24,
            AhbReset = 0x28,
            Configuration2 = 0x2C,
            Configuration3 = 0x30,
            Control2 = 0x34,
        }
    }
}
