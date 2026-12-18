//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Timers;

namespace Antmicro.Renode.Peripherals.STM32
{
    /// <summary>
    /// STM32C0 reset and clock control (RM0490 §6; register offsets as STM32G0_RCC, but no PLL). HSI48, HSE, LSI, LSE and,
    /// with <c>hsiUsb48</c> (STM32C071), HSIUSB48 report ready as soon as they are switched on; SWS follows SW.
    /// SYSCLK = source / (SYSDIV + 1) with the sources HSISYS (48 MHz / 2^HSIDIV), HSE, HSIUSB48 (48 MHz), LSI, LSE
    /// (SW 0, 1, 2, 3, 4); HCLK (HPRE) and PCLK (PPRE) drive <c>systick</c> (HCLK) and <c>timers</c> (twice PCLK when
    /// the APB prescaler is not 1). Power-on RCC_CR 0x00001540: HSION/HSIRDY, HSIKERDIV /3, HSIDIV /4, so the core starts
    /// at 12 MHz. CIER/CIFR/CICR ready flags (LSI 0, LSE 1, HSIUSB48 2, HSI 3, HSE 4) raise <see cref="IRQ"/>. The reset,
    /// enable and sleep-enable registers, CCIPR/CCIPR2, CSR1 and CSR2 (with the reset flags) are kept for the software.
    /// </summary>
    public class STM32C0_RCC : BasicDoubleWordPeripheral, IKnownSize
    {
        public STM32C0_RCC(IMachine machine, IHasFrequency systick = null, ITimer[] timers = null, bool hsiUsb48 = false,
            long hseFrequency = 8000000, long lseFrequency = 32768, long lsiFrequency = 32000) : base(machine)
        {
            this.systick = systick;
            this.timers = timers ?? new ITimer[0];
            this.hsiUsb48 = hsiUsb48;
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
            ResetFlags = 0x0C;     // PINRSTF and PWRRSTF after power-on
            IRQ.Unset();
            UpdateClocks();
        }

        public long Size => 0x400;

        public GPIO IRQ { get; } = new GPIO();

        public long HseFrequency { get; set; }

        public long LseFrequency { get; set; }

        public long LsiFrequency { get; set; }

        /// <summary>CSR2 bits 31..25 (LPWR, WWDG, IWDG, SFT, PWR, PIN, OBL reset flags), shifted down by 25.</summary>
        public uint ResetFlags { get; set; }

        public long SystemClock
        {
            get
            {
                long source;
                switch(sw.Value)
                {
                case 1: source = HseFrequency; break;
                case 2: source = hsiUsb48 ? Hsi48 : Hsi48 >> (int)hsiDiv.Value; break;
                case 3: source = LsiFrequency; break;
                case 4: source = LseFrequency; break;
                default: source = Hsi48 >> (int)hsiDiv.Value; break;
                }
                return source / ((long)sysDiv.Value + 1);
            }
        }

        public long Hclk => SystemClock >> AhbShift((int)hpre.Value);

        public long Pclk => Hclk >> ApbShift((int)ppre.Value);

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
                systick.Frequency = (ulong)System.Math.Max(1, Hclk);
            }
            var timerClock = (ulong)System.Math.Max(1, ApbShift((int)ppre.Value) == 0 ? Pclk : 2 * Pclk);
            foreach(var timer in timers)
            {
                if(timer.Frequency != timerClock)
                {
                    timer.Frequency = timerClock;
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
            var control = Registers.Control.Define(this, 0x1540)
                .WithReservedBits(0, 2)
                .WithValueField(2, 3, out sysDiv, name: "SYSDIV")
                .WithValueField(5, 3, name: "HSIKERDIV")
                .WithFlag(8, out var hsiOn, name: "HSION")
                .WithFlag(9, name: "HSIKERON")
                .WithFlag(10, FieldMode.Read, valueProviderCallback: _ => hsiOn.Value, name: "HSIRDY")
                .WithValueField(11, 3, out hsiDiv, name: "HSIDIV")
                .WithReservedBits(14, 2)
                .WithFlag(16, out var hseOn, name: "HSEON")
                .WithFlag(17, FieldMode.Read, valueProviderCallback: _ => hseOn.Value, name: "HSERDY")
                .WithFlag(18, name: "HSEBYP")
                .WithFlag(19, name: "CSSON")
                .WithReservedBits(20, 2);
            if(hsiUsb48)
            {
                control.WithFlag(22, out var usbOn, name: "HSIUSB48ON")
                    .WithFlag(23, FieldMode.Read, valueProviderCallback: _ => usbOn.Value, name: "HSIUSB48RDY");
            }
            else
            {
                control.WithReservedBits(22, 2);
            }
            control.WithReservedBits(24, 8)
                .WithWriteCallback((oldValue, value) =>
                {
                    // HSI48 -> CIFR HSIRDYF (3), HSE -> HSERDYF (4), HSIUSB48 -> HSIUSB48RDYF (2)
                    foreach(var (bit, flag) in new[] { (8, 3), (16, 4), (22, 2) })
                    {
                        if(TurnedOn(oldValue, value, bit) && (bit != 22 || hsiUsb48))
                        {
                            SetReadyFlag(flag);
                        }
                    }
                    UpdateClocks();
                });

            Registers.InternalClockSourcesCalibration.Define(this, 0x4000)
                .WithValueField(0, 8, FieldMode.Read, valueProviderCallback: _ => 0x40, name: "HSICAL")
                .WithValueField(8, 7, name: "HSITRIM")
                .WithReservedBits(15, 17);

            Registers.Configuration.Define(this)
                .WithValueField(0, 3, out sw, name: "SW")
                .WithValueField(3, 3, FieldMode.Read, valueProviderCallback: _ => sw.Value, name: "SWS")
                .WithReservedBits(6, 2)
                .WithValueField(8, 4, out hpre, name: "HPRE")
                .WithValueField(12, 3, out ppre, name: "PPRE")
                .WithReservedBits(15, 1)
                .WithValueField(16, 4, name: "MCO2SEL")
                .WithValueField(20, 4, name: "MCO2PRE")
                .WithValueField(24, 4, name: "MCOSEL")
                .WithValueField(28, 4, name: "MCOPRE")
                .WithWriteCallback((_, __) => UpdateClocks());

            // CRRCR: HSIUSB48CAL (factory calibration, read-only)
            Registers.ClockRecoveryRC.Define(this).WithValueField(0, 9, FieldMode.Read, valueProviderCallback: _ => hsiUsb48 ? 0x100u : 0u,
                name: "HSIUSB48CAL").WithReservedBits(9, 23);

            Registers.ClockInterruptEnable.Define(this).WithValueField(0, 5, out interruptEnable, name: "CIER").WithReservedBits(5, 27);
            Registers.ClockInterruptFlag.Define(this).WithValueField(0, 10, FieldMode.Read, valueProviderCallback: _ => interruptFlags, name: "CIFR").WithReservedBits(10, 22);
            Registers.ClockInterruptClear.Define(this).WithValueField(0, 10, FieldMode.Write, writeCallback: (_, value) =>
            {
                interruptFlags &= ~(uint)value;
                IRQ.Set(interruptFlags != 0);
            }, name: "CICR").WithReservedBits(10, 22);

            foreach(var (register, reset) in new[]
            {
                (Registers.IoPortReset, 0u), (Registers.AhbReset, 0u), (Registers.ApbReset1, 0u), (Registers.ApbReset2, 0u),
                (Registers.IoPortEnable, 0u), (Registers.AhbEnable, 0x100u), (Registers.ApbEnable1, 0u), (Registers.ApbEnable2, 0u),
                (Registers.IoPortSleepEnable, 0x3Fu), (Registers.AhbSleepEnable, 0x51303u), (Registers.ApbSleepEnable1, 0x18EF7F36u),
                (Registers.ApbSleepEnable2, 0x0017D801u), (Registers.IndependentClockConfiguration, 0u),
                (Registers.IndependentClockConfiguration2, 0u),
            })
            {
                register.Define(this, reset).WithValueField(0, 32, name: register.ToString());
            }

            Registers.ControlStatus1.Define(this)
                .WithFlag(0, out var lseOn, name: "LSEON")
                .WithFlag(1, FieldMode.Read, valueProviderCallback: _ => lseOn.Value, name: "LSERDY")
                .WithFlag(2, name: "LSEBYP")
                .WithValueField(3, 2, name: "LSEDRV")
                .WithFlag(5, name: "LSECSSON")
                .WithFlag(6, FieldMode.Read, valueProviderCallback: _ => false, name: "LSECSSD")
                .WithReservedBits(7, 1)
                .WithValueField(8, 2, name: "RTCSEL")
                .WithReservedBits(10, 5)
                .WithFlag(15, name: "RTCEN")
                .WithFlag(16, name: "RTCRST")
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

            Registers.ControlStatus2.Define(this)
                .WithFlag(0, out var lsiOn, name: "LSION")
                .WithFlag(1, FieldMode.Read, valueProviderCallback: _ => lsiOn.Value, name: "LSIRDY")
                .WithReservedBits(2, 21)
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
        }

        private const long Hsi48 = 48000000;

        private readonly IHasFrequency systick;
        private readonly ITimer[] timers;
        private readonly bool hsiUsb48;
        private uint interruptFlags;
        private IValueRegisterField sw, hpre, ppre, hsiDiv, sysDiv, interruptEnable;

        private enum Registers
        {
            Control = 0x00,
            InternalClockSourcesCalibration = 0x04,
            Configuration = 0x08,
            ClockRecoveryRC = 0x14,
            ClockInterruptEnable = 0x18,
            ClockInterruptFlag = 0x1C,
            ClockInterruptClear = 0x20,
            IoPortReset = 0x24,
            AhbReset = 0x28,
            ApbReset1 = 0x2C,
            ApbReset2 = 0x30,
            IoPortEnable = 0x34,
            AhbEnable = 0x38,
            ApbEnable1 = 0x3C,
            ApbEnable2 = 0x40,
            IoPortSleepEnable = 0x44,
            AhbSleepEnable = 0x48,
            ApbSleepEnable1 = 0x4C,
            ApbSleepEnable2 = 0x50,
            IndependentClockConfiguration = 0x54,
            IndependentClockConfiguration2 = 0x58,
            ControlStatus1 = 0x5C,
            ControlStatus2 = 0x60,
        }
    }
}
