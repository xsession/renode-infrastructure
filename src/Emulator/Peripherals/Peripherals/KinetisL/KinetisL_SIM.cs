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

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// <summary>
    /// System Integration Module of the Kinetis L family (KL05 RM chapter 12): SOPT1/2/4/5/7, SDID, the clock gates
    /// SCGC4-7, CLKDIV1 (OUTDIV1 core, OUTDIV4 bus), FCFG1/2, the unique ID and the COP control. The clock tree
    /// below the MCG lives here: <see cref="CoreClock"/> drives SysTick (<c>systick</c>), <see cref="BusClock"/>
    /// the PIT; the TPMs and UART0 take <see cref="TpmClock"/>/<see cref="Uart0Clock"/> (SOPT2 TPMSRC, UART0SRC)
    /// and RTC/LPTMR <see cref="Erclk32k"/> (SOPT1 OSC32KSEL). Peripherals that depend on them subscribe to
    /// <see cref="ClocksChanged"/>.
    /// </summary>
    public class KinetisL_SIM : BasicDoubleWordPeripheral, IKnownSize
    {
        public KinetisL_SIM(IMachine machine, KinetisL_MCG mcg, IHasFrequency systick = null, uint deviceId = 0x05130005,
            uint flashConfiguration1 = 0x0F000000, uint flashConfiguration2 = 0x07000000) : base(machine)
        {
            this.mcg = mcg;
            this.systick = systick;
            this.deviceId = deviceId;
            this.flashConfiguration1 = flashConfiguration1;
            this.flashConfiguration2 = flashConfiguration2;
            mcg.ClocksChanged += UpdateClocks;
            DefineRegisters();
        }

        public override void Reset()
        {
            base.Reset();
            UpdateClocks();
        }

        public long Size => 0x2000;

        public long CoreClock => mcg.OutputClock / ((long)outputDivider1.Value + 1);

        public long BusClock => CoreClock / ((long)outputDivider4.Value + 1);

        public long TpmClock => SelectedClock(tpmSource.Value);

        public long Uart0Clock => SelectedClock(uart0Source.Value);

        /// <summary>ERCLK32K: OSC32KCLK (the external reference when it is a 32 kHz crystal), RTC_CLKIN or LPO.</summary>
        public long Erclk32k
        {
            get
            {
                switch(osc32kSelect.Value)
                {
                case 0:
                    return mcg.ExternalReferenceFrequency <= 40000 ? mcg.ExternalReferenceFrequency : 0;
                case 2:
                    return 32768;
                case 3:
                    return LowPowerOscillator;
                default:
                    return 0;
                }
            }
        }

        public const long LowPowerOscillator = 1000;

        public event Action ClocksChanged;

        private long SelectedClock(ulong source)
        {
            switch(source)
            {
            case 1:
                return mcg.FllClock;
            case 2:
                return mcg.ExternalClock;
            case 3:
                return mcg.IrcClock;
            default:
                return 0;
            }
        }

        private void UpdateClocks()
        {
            if(systick != null && CoreClock > 0)
            {
                systick.Frequency = (ulong)CoreClock;
            }
            this.Log(LogLevel.Debug, "core {0} Hz, bus {1} Hz, TPM {2} Hz, UART0 {3} Hz", CoreClock, BusClock, TpmClock, Uart0Clock);
            ClocksChanged?.Invoke();
        }

        private void DefineRegisters()
        {
            Registers.SystemOptions1.Define(this, 0x00080000)
                .WithReservedBits(0, 18)
                .WithValueField(18, 2, out osc32kSelect, writeCallback: (_, __) => UpdateClocks(), name: "OSC32KSEL")
                .WithReservedBits(20, 12);
            Registers.SystemOptions1Configuration.Define(this)
                .WithValueField(0, 32, name: "SOPT1CFG");
            Registers.SystemOptions2.Define(this)
                .WithReservedBits(0, 4)
                .WithValueField(4, 3, name: "CLKOUTSEL")
                .WithReservedBits(7, 17)
                .WithValueField(24, 2, out tpmSource, writeCallback: (_, __) => UpdateClocks(), name: "TPMSRC")
                .WithValueField(26, 2, out uart0Source, writeCallback: (_, __) => UpdateClocks(), name: "UART0SRC")
                .WithReservedBits(28, 4);
            Registers.SystemOptions4.Define(this)
                .WithValueField(0, 32, name: "SOPT4");
            Registers.SystemOptions5.Define(this)
                .WithValueField(0, 32, name: "SOPT5");
            Registers.SystemOptions7.Define(this)
                .WithValueField(0, 32, name: "SOPT7");
            Registers.DeviceIdentification.Define(this)
                .WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => deviceId, name: "SDID");
            Registers.ClockGating4.Define(this, 0xF0000030)
                .WithValueField(0, 32, name: "SCGC4");
            Registers.ClockGating5.Define(this, 0x00000182)
                .WithValueField(0, 32, name: "SCGC5");
            Registers.ClockGating6.Define(this, 0x00000001)
                .WithValueField(0, 32, name: "SCGC6");
            Registers.ClockGating7.Define(this, 0x00000100)
                .WithValueField(0, 32, name: "SCGC7");
            Registers.ClockDivider1.Define(this, 0x00010000)
                .WithReservedBits(0, 16)
                .WithValueField(16, 3, out outputDivider4, name: "OUTDIV4")
                .WithReservedBits(19, 9)
                .WithValueField(28, 4, out outputDivider1, name: "OUTDIV1")
                .WithWriteCallback((_, __) => UpdateClocks());
            Registers.FlashConfiguration1.Define(this, flashConfiguration1)
                .WithValueField(0, 32, name: "FCFG1");
            Registers.FlashConfiguration2.Define(this)
                .WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => flashConfiguration2, name: "FCFG2");
            Registers.UniqueIdMidHigh.Define(this)
                .WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => 0x0000FFFF, name: "UIDMH");
            Registers.UniqueIdMidLow.Define(this)
                .WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => 0x4B4C3035, name: "UIDML");
            Registers.UniqueIdLow.Define(this)
                .WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => 0x12345678, name: "UIDL");
            // COP (watchdog) control: kept, not running (firmware disables it in SystemInit)
            Registers.CopControl.Define(this, 0x0000000C)
                .WithValueField(0, 32, writeCallback: (_, val) =>
                {
                    if(val != 0)
                    {
                        this.Log(LogLevel.Warning, "COP watchdog configured (0x{0:X}); not modelled", val);
                    }
                }, name: "COPC");
            Registers.ServiceCop.Define(this)
                .WithValueField(0, 32, FieldMode.Write, name: "SRVCOP");
        }

        private IValueRegisterField osc32kSelect;
        private IValueRegisterField tpmSource;
        private IValueRegisterField uart0Source;
        private IValueRegisterField outputDivider1;
        private IValueRegisterField outputDivider4;

        private readonly KinetisL_MCG mcg;
        private readonly IHasFrequency systick;
        private readonly uint deviceId;
        private readonly uint flashConfiguration1;
        private readonly uint flashConfiguration2;

        private enum Registers
        {
            SystemOptions1 = 0x0,
            SystemOptions1Configuration = 0x4,
            SystemOptions2 = 0x1004,
            SystemOptions4 = 0x100C,
            SystemOptions5 = 0x1010,
            SystemOptions7 = 0x1018,
            DeviceIdentification = 0x1024,
            ClockGating4 = 0x1034,
            ClockGating5 = 0x1038,
            ClockGating6 = 0x103C,
            ClockGating7 = 0x1040,
            ClockDivider1 = 0x1044,
            FlashConfiguration1 = 0x104C,
            FlashConfiguration2 = 0x1050,
            UniqueIdMidHigh = 0x1058,
            UniqueIdMidLow = 0x105C,
            UniqueIdLow = 0x1060,
            CopControl = 0x1100,
            ServiceCop = 0x1104,
        }
    }
}
