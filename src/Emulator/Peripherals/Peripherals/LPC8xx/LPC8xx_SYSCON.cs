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

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// <summary>
    /// System configuration of the NXP LPC81x/LPC82x (UM10601 chapter 4). It holds the clock tree:
    /// <list type="bullet">
    /// <item>The sources are the 12 MHz IRC, the system oscillator or CLKIN (<c>externalClockFrequency</c>), and
    /// the watchdog oscillator (WDTOSCCTRL FREQSEL/DIVSEL).</item>
    /// <item>The system PLL multiplies by MSEL + 1 and always reports lock.</item>
    /// <item>MAINCLKSEL picks the main clock. SYSAHBCLKDIV divides it into the system clock, which drives SysTick
    /// (<c>systick</c>) and the peripherals.</item>
    /// <item>UARTCLKDIV and the fractional generator (UARTFRGDIV/MULT) give the USARTs' common clock U_PCLK.</item>
    /// </list>
    /// It also holds the reset status (POR at start, WDT after a watchdog reset), the peripheral resets, the
    /// power-down configuration, PINTSEL0-7 (the pins of the pin interrupts), STARTERP0/1 and DEVICE_ID.
    /// <see cref="ClocksChanged"/> fires when a clock changes.
    /// </summary>
    public class LPC8xx_SYSCON : BasicDoubleWordPeripheral, IKnownSize
    {
        public LPC8xx_SYSCON(IMachine machine, IHasFrequency systick = null, long externalClockFrequency = 12000000,
            uint deviceId = 0x00008122) : base(machine)
        {
            this.systick = systick;
            this.externalClockFrequency = externalClockFrequency;
            this.deviceId = deviceId;
            DefineRegisters();
        }

        public override void Reset()
        {
            base.Reset();
            var cause = STM32.STM32_ResetCause.Take(machine);
            resetStatus.Value = cause == STM32.STM32_ResetCause.Cause.IndependentWatchdog ? 0x04u : (poweredOn ? 0x02u : 0x01u);
            poweredOn = true;
            UpdateClocks();
        }

        public long Size => 0x400;

        public long MainClock
        {
            get
            {
                switch(mainClockSelect)
                {
                case 1:
                    return PllInputClock;
                case 2:
                    return WatchdogOscillatorClock;
                case 3:
                    return PllOutputClock;
                default:
                    return IrcFrequency;
                }
            }
        }

        /// <summary>The system clock: core, memories, peripherals (0 while SYSAHBCLKDIV is 0).</summary>
        public long SystemClock => ahbDivider.Value == 0 ? 0 : MainClock / (long)ahbDivider.Value;

        /// <summary>U_PCLK, the USARTs' clock after UARTCLKDIV and the fractional rate generator.</summary>
        public long UsartClock
        {
            get
            {
                if(uartDivider.Value == 0)
                {
                    return 0;
                }
                var clock = (double)MainClock / uartDivider.Value;
                // the generator divides by 1 + MULT / (DIV + 1); DIV must be 0xFF
                return (long)(clock / (1.0 + fractionalMultiplier.Value / (fractionalDivider.Value + 1.0)));
            }
        }

        public long WatchdogOscillatorClock
        {
            get
            {
                var frequencies = new[] { 0, 600000, 1050000, 1400000, 1750000, 2100000, 2400000, 2700000, 3000000,
                                          3250000, 3500000, 3750000, 4000000, 4200000, 4400000, 4600000 };
                return frequencies[watchdogFrequencySelect.Value] / (2 * ((long)watchdogDivider.Value + 1));
            }
        }

        /// <summary>The pin (0-31) that pin interrupt <paramref name="channel"/> watches (PINTSELn).</summary>
        public int PinInterruptPin(int channel) => (int)pinInterruptSelect[channel].Value;

        public event Action ClocksChanged;

        public event Action<int> PinInterruptSelectChanged;

        public const long IrcFrequency = 12000000;

        private long PllInputClock => pllSource == 1 || pllSource == 3 ? externalClockFrequency : IrcFrequency;

        private long PllOutputClock => PllInputClock * ((long)pllMultiplier.Value + 1);

        private void UpdateClocks()
        {
            if(systick != null && SystemClock > 0)
            {
                systick.Frequency = (ulong)SystemClock;
            }
            this.Log(LogLevel.Debug, "main {0} Hz, system {1} Hz, U_PCLK {2} Hz", MainClock, SystemClock, UsartClock);
            ClocksChanged?.Invoke();
        }

        private void DefineRegisters()
        {
            Registers.MemoryRemap.Define(this, 0x2)
                .WithValueField(0, 2, name: "MAP")
                .WithReservedBits(2, 30);
            Registers.PeripheralReset.Define(this, 0x1FFF)
                .WithValueField(0, 13, name: "PRESETCTRL")
                .WithReservedBits(13, 19);
            Registers.PllControl.Define(this)
                .WithValueField(0, 5, out pllMultiplier, name: "MSEL")
                .WithValueField(5, 2, name: "PSEL")
                .WithReservedBits(7, 25)
                .WithWriteCallback((_, __) => UpdateClocks());
            Registers.PllStatus.Define(this)
                .WithFlag(0, FieldMode.Read, valueProviderCallback: _ => true, name: "LOCK")
                .WithReservedBits(1, 31);
            Registers.SystemOscillatorControl.Define(this)
                .WithValueField(0, 32, name: "SYSOSCCTRL");
            Registers.WatchdogOscillatorControl.Define(this, 0xA0)
                .WithValueField(0, 5, out watchdogDivider, name: "DIVSEL")
                .WithValueField(5, 4, out watchdogFrequencySelect, name: "FREQSEL")
                .WithReservedBits(9, 23)
                .WithWriteCallback((_, __) => UpdateClocks());
            Registers.ResetStatus.Define(this, 0x1)
                .WithValueField(0, 5, out resetStatus, FieldMode.Read | FieldMode.WriteOneToClear, name: "SYSRSTSTAT")
                .WithReservedBits(5, 27);
            // clock source selections take effect on the 0 -> 1 edge of their update enable
            Registers.PllClockSelect.Define(this)
                .WithValueField(0, 2, out pllSourceRequested, name: "SEL")
                .WithReservedBits(2, 30);
            Registers.PllClockUpdate.Define(this, 0x1)
                .WithFlag(0, writeCallback: (previous, value) =>
                {
                    if(value && !previous)
                    {
                        pllSource = (int)pllSourceRequested.Value;
                        UpdateClocks();
                    }
                }, name: "ENA")
                .WithReservedBits(1, 31);
            Registers.MainClockSelect.Define(this)
                .WithValueField(0, 2, out mainClockRequested, name: "SEL")
                .WithReservedBits(2, 30);
            Registers.MainClockUpdate.Define(this, 0x1)
                .WithFlag(0, writeCallback: (previous, value) =>
                {
                    if(value && !previous)
                    {
                        mainClockSelect = (int)mainClockRequested.Value;
                        UpdateClocks();
                    }
                }, name: "ENA")
                .WithReservedBits(1, 31);
            Registers.SystemClockDivider.Define(this, 0x1)
                .WithValueField(0, 8, out ahbDivider, writeCallback: (_, __) => UpdateClocks(), name: "DIV")
                .WithReservedBits(8, 24);
            Registers.SystemClockControl.Define(this, 0x000000DF)
                .WithValueField(0, 20, name: "SYSAHBCLKCTRL")
                .WithReservedBits(20, 12);
            Registers.UsartClockDivider.Define(this)
                .WithValueField(0, 8, out uartDivider, writeCallback: (_, __) => UpdateClocks(), name: "DIV")
                .WithReservedBits(8, 24);
            Registers.ClockOutSelect.Define(this)
                .WithValueField(0, 32, name: "CLKOUTSEL");
            Registers.ClockOutUpdate.Define(this)
                .WithValueField(0, 32, name: "CLKOUTUEN");
            Registers.ClockOutDivider.Define(this)
                .WithValueField(0, 32, name: "CLKOUTDIV");
            Registers.FractionalDivider.Define(this)
                .WithValueField(0, 8, out fractionalDivider, writeCallback: (_, __) => UpdateClocks(), name: "DIV")
                .WithReservedBits(8, 24);
            Registers.FractionalMultiplier.Define(this)
                .WithValueField(0, 8, out fractionalMultiplier, writeCallback: (_, __) => UpdateClocks(), name: "MULT")
                .WithReservedBits(8, 24);
            Registers.ExternalTraceCommand.Define(this)
                .WithValueField(0, 32, name: "EXTTRACECMD");
            Registers.PorCapture.Define(this)
                .WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => 0x3FFFF, name: "PIOPORCAP0");
            for(var i = 0; i < 7; i++)
            {
                RegistersCollection.DefineRegister((long)Registers.IoconClockDivider6 + 4 * i)
                    .WithValueField(0, 32, name: "IOCONCLKDIV" + (6 - i));
            }
            Registers.BrownOutControl.Define(this)
                .WithValueField(0, 32, name: "BODCTRL");
            Registers.SysTickCalibration.Define(this)
                .WithValueField(0, 32, name: "SYSTCKCAL");
            Registers.IrqLatency.Define(this, 0x10)
                .WithValueField(0, 32, name: "IRQLATENCY");
            Registers.NmiSource.Define(this)
                .WithValueField(0, 32, name: "NMISRC");
            for(var i = 0; i < 8; i++)
            {
                var channel = i;
                RegistersCollection.DefineRegister((long)Registers.PinInterruptSelect0 + 4 * channel)
                    .WithValueField(0, 5, out pinInterruptSelect[channel], writeCallback: (_, __) => PinInterruptSelectChanged?.Invoke(channel), name: "INTPIN")
                    .WithReservedBits(5, 27);
            }
            Registers.StartLogic0.Define(this)
                .WithValueField(0, 32, name: "STARTERP0");
            Registers.StartLogic1.Define(this)
                .WithValueField(0, 32, name: "STARTERP1");
            Registers.DeepSleepConfiguration.Define(this, 0xFFFF)
                .WithValueField(0, 32, name: "PDSLEEPCFG");
            Registers.WakeUpConfiguration.Define(this, 0xEDF0)
                .WithValueField(0, 32, name: "PDAWAKECFG");
            Registers.PowerConfiguration.Define(this, 0xEDF0)
                .WithValueField(0, 32, name: "PDRUNCFG");
            Registers.DeviceId.Define(this)
                .WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => deviceId, name: "DEVICE_ID");
        }

        private bool poweredOn;
        private int pllSource;
        private int mainClockSelect;

        private IValueRegisterField pllMultiplier;
        private IValueRegisterField watchdogDivider;
        private IValueRegisterField watchdogFrequencySelect;
        private IValueRegisterField resetStatus;
        private IValueRegisterField pllSourceRequested;
        private IValueRegisterField mainClockRequested;
        private IValueRegisterField ahbDivider;
        private IValueRegisterField uartDivider;
        private IValueRegisterField fractionalDivider;
        private IValueRegisterField fractionalMultiplier;
        private readonly IValueRegisterField[] pinInterruptSelect = new IValueRegisterField[8];

        private readonly IHasFrequency systick;
        private readonly long externalClockFrequency;
        private readonly uint deviceId;

        private enum Registers
        {
            MemoryRemap = 0x000,
            PeripheralReset = 0x004,
            PllControl = 0x008,
            PllStatus = 0x00C,
            SystemOscillatorControl = 0x020,
            WatchdogOscillatorControl = 0x024,
            ResetStatus = 0x030,
            PllClockSelect = 0x040,
            PllClockUpdate = 0x044,
            MainClockSelect = 0x070,
            MainClockUpdate = 0x074,
            SystemClockDivider = 0x078,
            SystemClockControl = 0x080,
            UsartClockDivider = 0x094,
            ClockOutSelect = 0x0E0,
            ClockOutUpdate = 0x0E4,
            ClockOutDivider = 0x0E8,
            FractionalDivider = 0x0F0,
            FractionalMultiplier = 0x0F4,
            ExternalTraceCommand = 0x0FC,
            PorCapture = 0x100,
            IoconClockDivider6 = 0x134,
            BrownOutControl = 0x150,
            SysTickCalibration = 0x154,
            IrqLatency = 0x170,
            NmiSource = 0x174,
            PinInterruptSelect0 = 0x178,
            StartLogic0 = 0x204,
            StartLogic1 = 0x214,
            DeepSleepConfiguration = 0x230,
            WakeUpConfiguration = 0x234,
            PowerConfiguration = 0x238,
            DeviceId = 0x3F8,
        }
    }
}
