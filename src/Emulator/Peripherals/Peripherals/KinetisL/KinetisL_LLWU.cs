//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// <summary>
    /// Low-Leakage Wakeup Unit of the Kinetis L family (KL05 RM chapter 15).
    /// <list type="bullet">
    /// <item>Inputs 0-7 are the wake-up pins LLWU_P0-P7 (KL05: PTA4, PTA5, PTA6, PTA7, PTB0, PTB2, PTB4, PTA0).
    /// PE1/PE2 select rising, falling or either edge for each pin, and an edge sets its F1 flag.</item>
    /// <item>Inputs 8-15 are the module sources M0-M7 (LPTMR0, CMP0, TSI0, RTC alarm, RTC seconds). ME enables
    /// them, and F3 shows the enabled sources that are active.</item>
    /// <item>The filters (FILT1/2) are kept.</item>
    /// <item>The flags only latch while the SMC is set for a low-leakage stop (LLS/VLLSx), the modes the LLWU
    /// serves. Then <c>IRQ</c> (LLW) raises, which also wakes the core from its WFI. A VLLS exit is a reset on
    /// the chip; here the core resumes instead.</item>
    /// </list>
    /// </summary>
    [AllowedTranslations(AllowedTranslation.WordToByte | AllowedTranslation.DoubleWordToByte)]
    public class KinetisL_LLWU : BasicBytePeripheral, IKnownSize, IGPIOReceiver
    {
        public KinetisL_LLWU(IMachine machine, KinetisL_SMC smc = null) : base(machine)
        {
            this.smc = smc;
            IRQ = new GPIO();
            DefineRegisters();
        }

        public override void Reset()
        {
            base.Reset();
            pinFlags = 0;
            IRQ.Unset();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= 16)
            {
                return;
            }
            var previous = levels[number];
            levels[number] = value;
            var armed = smc == null || smc.LowLeakageStopSelected;
            if(number < 8)
            {
                var mode = number < 4 ? (pinEnable1.Value >> (2 * number)) & 3 : (pinEnable2.Value >> (2 * (number - 4))) & 3;
                var edge = value != previous && ((mode == 1 && value) || (mode == 2 && !value) || mode == 3);
                if(edge && armed)
                {
                    pinFlags |= (byte)(1 << number);
                    this.Log(LogLevel.Debug, "Wake-up pin LLWU_P{0}", number);
                }
            }
            UpdateInterrupt();
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        private byte ModuleFlags
        {
            get
            {
                byte flags = 0;
                for(var i = 0; i < 8; i++)
                {
                    if(levels[8 + i] && (moduleEnable.Value & (1u << i)) != 0)
                    {
                        flags |= (byte)(1 << i);
                    }
                }
                return flags;
            }
        }

        private void UpdateInterrupt()
        {
            var armed = smc == null || smc.LowLeakageStopSelected;
            IRQ.Set(armed && (pinFlags != 0 || ModuleFlags != 0));
        }

        protected override void DefineRegisters()
        {
            Registers.PinEnable1.Define(this)
                .WithValueField(0, 8, out pinEnable1, name: "WUPE0-3");
            Registers.PinEnable2.Define(this)
                .WithValueField(0, 8, out pinEnable2, name: "WUPE4-7");
            Registers.ModuleEnable.Define(this)
                .WithValueField(0, 8, out moduleEnable, writeCallback: (_, __) => UpdateInterrupt(), name: "WUME");
            Registers.Flag1.Define(this)
                .WithValueField(0, 8, valueProviderCallback: _ => pinFlags, writeCallback: (_, val) =>
                {
                    pinFlags &= (byte)~val;
                    UpdateInterrupt();
                }, name: "WUF");
            Registers.Flag3.Define(this)
                .WithValueField(0, 8, FieldMode.Read, valueProviderCallback: _ => ModuleFlags, name: "MWUF");
            Registers.Filter1.Define(this)
                .WithValueField(0, 4, name: "FILTSEL")
                .WithReservedBits(4, 1)
                .WithValueField(5, 2, name: "FILTE")
                .WithFlag(7, FieldMode.Read | FieldMode.WriteOneToClear, name: "FILTF");
            Registers.Filter2.Define(this)
                .WithValueField(0, 4, name: "FILTSEL")
                .WithReservedBits(4, 1)
                .WithValueField(5, 2, name: "FILTE")
                .WithFlag(7, FieldMode.Read | FieldMode.WriteOneToClear, name: "FILTF");
        }

        private byte pinFlags;
        private readonly bool[] levels = new bool[16];

        private IValueRegisterField pinEnable1;
        private IValueRegisterField pinEnable2;
        private IValueRegisterField moduleEnable;

        private readonly KinetisL_SMC smc;

        private enum Registers
        {
            PinEnable1 = 0x0,
            PinEnable2 = 0x1,
            ModuleEnable = 0x2,
            Flag1 = 0x3,
            Flag3 = 0x4,
            Filter1 = 0x5,
            Filter2 = 0x6,
        }
    }
}
