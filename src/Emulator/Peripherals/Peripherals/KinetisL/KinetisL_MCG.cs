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
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// <summary>
    /// Multipurpose Clock Generator of the Kinetis L parts without a PLL (KL02/KL03/KL04/KL05, KL05 RM chapter 24):
    /// the slow (32.768 kHz) and fast (4 MHz) internal references, the external reference (crystal or clock on
    /// EXTAL0) and the FLL (DCO ranges 0-3, DMX32). The status register follows the control registers at once
    /// (no lock times). <see cref="ClocksChanged"/> fires when an output frequency changes.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.WordToByte | AllowedTranslation.DoubleWordToByte)]
    public class KinetisL_MCG : BasicBytePeripheral, IKnownSize
    {
        public KinetisL_MCG(IMachine machine, long externalReferenceFrequency = 32768, long slowIrcFrequency = 32768,
            long fastIrcFrequency = 4000000) : base(machine)
        {
            this.externalReferenceFrequency = externalReferenceFrequency;
            this.slowIrcFrequency = slowIrcFrequency;
            this.fastIrcFrequency = fastIrcFrequency;
            DefineRegisters();
        }

        public override void Reset()
        {
            base.Reset();
            OnChanged();
        }

        public long Size => 0x1000;

        /// <summary>MCGOUTCLK: the source of the core, platform and bus clocks.</summary>
        public long OutputClock
        {
            get
            {
                switch(clockSource.Value)
                {
                case 0:
                    return FllClock;
                case 1:
                    return InternalReferenceClock;
                default:
                    return externalReferenceFrequency;
                }
            }
        }

        /// <summary>MCGFLLCLK (selected by SIM_SOPT2 for the TPMs and UART0).</summary>
        public long FllClock
        {
            get
            {
                var reference = internalReferenceSelect.Value ? slowIrcFrequency : FllExternalReference;
                var factors = dmx32.Value ? new[] { 732, 1464, 2197, 2929 } : new[] { 640, 1280, 1920, 2560 };
                return reference * factors[(int)dcoRange.Value];
            }
        }

        /// <summary>MCGIRCLK: the selected internal reference when IRCLKEN is set, else 0.</summary>
        public long IrcClock => internalClockEnable.Value ? InternalReferenceClock : 0;

        /// <summary>OSCERCLK, the external reference.</summary>
        public long ExternalClock => externalReferenceFrequency;

        public long ExternalReferenceFrequency => externalReferenceFrequency;

        public event Action ClocksChanged;

        private long InternalReferenceClock => fastIrcSelect.Value ? fastIrcFrequency >> (int)fastIrcDivider.Value : slowIrcFrequency;

        private long FllExternalReference
        {
            get
            {
                // RANGE0 = 0 (32 kHz crystals): FRDIV divides by 1..128; else by 32..1024 (1280, 1536 for 6, 7)
                var divider = range.Value == 0 ? 1 << (int)fllReferenceDivider.Value
                    : new[] { 32, 64, 128, 256, 512, 1024, 1280, 1536 }[fllReferenceDivider.Value];
                return externalReferenceFrequency / divider;
            }
        }

        private void OnChanged()
        {
            var frequencies = Tuple.Create(OutputClock, FllClock, IrcClock);
            if(frequencies.Equals(lastFrequencies))
            {
                return;
            }
            lastFrequencies = frequencies;
            this.Log(LogLevel.Debug, "MCGOUTCLK {0} Hz, MCGFLLCLK {1} Hz, MCGIRCLK {2} Hz", OutputClock, FllClock, IrcClock);
            ClocksChanged?.Invoke();
        }

        protected override void DefineRegisters()
        {
            Registers.Control1.Define(this, 0x04)
                .WithFlag(0, name: "IREFSTEN")
                .WithFlag(1, out internalClockEnable, name: "IRCLKEN")
                .WithFlag(2, out internalReferenceSelect, name: "IREFS")
                .WithValueField(3, 3, out fllReferenceDivider, name: "FRDIV")
                .WithValueField(6, 2, out clockSource, name: "CLKS")
                .WithWriteCallback((_, __) => OnChanged());
            Registers.Control2.Define(this, 0x80)
                .WithFlag(0, out fastIrcSelect, name: "IRCS")
                .WithFlag(1, name: "LP")
                .WithFlag(2, out externalReferenceSelect, name: "EREFS0")
                .WithFlag(3, name: "HGO0")
                .WithValueField(4, 2, out range, name: "RANGE0")
                .WithReservedBits(6, 1)
                .WithFlag(7, name: "LOCRE0")
                .WithWriteCallback((_, __) => OnChanged());
            Registers.Control3.Define(this, 0x80)
                .WithValueField(0, 8, name: "SCTRIM");
            Registers.Control4.Define(this, 0x00)
                .WithFlag(0, name: "SCFTRIM")
                .WithValueField(1, 4, name: "FCTRIM")
                .WithValueField(5, 2, out dcoRange, name: "DRST_DRS")
                .WithFlag(7, out dmx32, name: "DMX32")
                .WithWriteCallback((_, __) => OnChanged());
            Registers.Control5.Define(this)
                .WithValueField(0, 8, name: "C5");
            Registers.Control6.Define(this)
                .WithReservedBits(0, 5)
                .WithFlag(5, name: "CME")
                .WithReservedBits(6, 2);
            Registers.Status.Define(this)
                .WithFlag(0, FieldMode.Read, valueProviderCallback: _ => fastIrcSelect.Value, name: "IRCST")
                .WithFlag(1, FieldMode.Read, valueProviderCallback: _ => externalReferenceSelect.Value, name: "OSCINIT0")
                .WithValueField(2, 2, FieldMode.Read, valueProviderCallback: _ => clockSource.Value == 3 ? 2 : clockSource.Value, name: "CLKST")
                .WithFlag(4, FieldMode.Read, valueProviderCallback: _ => internalReferenceSelect.Value, name: "IREFST")
                .WithFlag(5, FieldMode.Read, valueProviderCallback: _ => false, name: "PLLST")
                .WithFlag(6, FieldMode.Read, valueProviderCallback: _ => false, name: "LOCK0")
                .WithFlag(7, FieldMode.Read, valueProviderCallback: _ => false, name: "LOLS");
            Registers.StatusControl.Define(this, 0x02)
                .WithFlag(0, FieldMode.Read | FieldMode.WriteOneToClear, name: "LOCS0")
                .WithValueField(1, 3, out fastIrcDivider, name: "FCRDIV")
                .WithFlag(4, name: "FLTPRSRV")
                .WithFlag(5, FieldMode.Read | FieldMode.WriteOneToClear, name: "ATMF")
                .WithFlag(6, name: "ATMS")
                // auto trim completes at once (ATME reads back 0)
                .WithFlag(7, valueProviderCallback: _ => false, name: "ATME")
                .WithWriteCallback((_, __) => OnChanged());
            Registers.AutoTrimHigh.Define(this)
                .WithValueField(0, 8, name: "ATCVH");
            Registers.AutoTrimLow.Define(this)
                .WithValueField(0, 8, name: "ATCVL");
        }

        private Tuple<long, long, long> lastFrequencies;

        private IFlagRegisterField internalClockEnable;
        private IFlagRegisterField internalReferenceSelect;
        private IValueRegisterField fllReferenceDivider;
        private IValueRegisterField clockSource;
        private IFlagRegisterField fastIrcSelect;
        private IFlagRegisterField externalReferenceSelect;
        private IValueRegisterField range;
        private IValueRegisterField dcoRange;
        private IFlagRegisterField dmx32;
        private IValueRegisterField fastIrcDivider;

        private readonly long externalReferenceFrequency;
        private readonly long slowIrcFrequency;
        private readonly long fastIrcFrequency;

        private enum Registers
        {
            Control1 = 0x0,
            Control2 = 0x1,
            Control3 = 0x2,
            Control4 = 0x3,
            Control5 = 0x4,
            Control6 = 0x5,
            Status = 0x6,
            StatusControl = 0x8,
            AutoTrimHigh = 0xA,
            AutoTrimLow = 0xB,
        }
    }
}
