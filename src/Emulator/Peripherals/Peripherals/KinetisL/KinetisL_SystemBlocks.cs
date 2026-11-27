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
    /// System Mode Controller of the Kinetis L family (KL05 RM chapter 13): PMPROT (write-once), PMCTRL (RUNM,
    /// STOPM), STOPCTRL and PMSTAT, which follows the run mode at once (RUN, VLPR). The stop modes themselves are
    /// the core's WFI.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.WordToByte | AllowedTranslation.DoubleWordToByte)]
    public class KinetisL_SMC : BasicBytePeripheral, IKnownSize
    {
        public KinetisL_SMC(IMachine machine) : base(machine)
        {
            DefineRegisters();
        }

        public long Size => 0x1000;

        /// <summary>PMCTRL.STOPM selects a low-leakage stop (LLS = 3, VLLSx = 4): the LLWU's wake-up sources apply.</summary>
        public bool LowLeakageStopSelected => stopMode.Value == 3 || stopMode.Value == 4;

        protected override void DefineRegisters()
        {
            Registers.PowerModeProtection.Define(this)
                .WithReservedBits(0, 1)
                .WithFlag(1, name: "AVLLS")
                .WithReservedBits(2, 1)
                .WithFlag(3, name: "ALLS")
                .WithReservedBits(4, 1)
                .WithFlag(5, name: "AVLP")
                .WithReservedBits(6, 2);
            Registers.PowerModeControl.Define(this)
                .WithValueField(0, 3, out stopMode, name: "STOPM")
                .WithFlag(3, FieldMode.Read, valueProviderCallback: _ => false, name: "STOPA")
                .WithReservedBits(4, 1)
                .WithValueField(5, 2, out runMode, writeCallback: (_, val) =>
                {
                    this.Log(LogLevel.Debug, "Run mode: {0}", val == 2 ? "VLPR" : "RUN");
                }, name: "RUNM")
                .WithReservedBits(7, 1);
            Registers.StopControl.Define(this, 0x03)
                .WithValueField(0, 3, name: "VLLSM")
                .WithReservedBits(3, 2)
                .WithFlag(5, name: "PORPO")
                .WithValueField(6, 2, name: "PSTOPO");
            Registers.PowerModeStatus.Define(this)
                .WithValueField(0, 8, FieldMode.Read, valueProviderCallback: _ => runMode.Value == 2 ? 0x04u : 0x01u, name: "PMSTAT");
        }

        private IValueRegisterField runMode;
        private IValueRegisterField stopMode;

        private enum Registers
        {
            PowerModeProtection = 0x0,
            PowerModeControl = 0x1,
            StopControl = 0x2,
            PowerModeStatus = 0x3,
        }
    }

    /// <summary>
    /// Power Management Controller of the Kinetis L family (KL05 RM chapter 14): the low-voltage detect and
    /// warning controls (never triggered) and REGSC with the regulator in run regulation (REGONS) and the
    /// write-one-to-clear ACKISO.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.WordToByte | AllowedTranslation.DoubleWordToByte)]
    public class KinetisL_PMC : BasicBytePeripheral, IKnownSize
    {
        public KinetisL_PMC(IMachine machine) : base(machine)
        {
            DefineRegisters();
        }

        public long Size => 0x1000;

        protected override void DefineRegisters()
        {
            Registers.LowVoltageDetect1.Define(this, 0x10)
                .WithValueField(0, 2, name: "LVDV")
                .WithReservedBits(2, 2)
                .WithFlag(4, name: "LVDRE")
                .WithFlag(5, name: "LVDIE")
                .WithFlag(6, FieldMode.Write, name: "LVDACK")
                .WithFlag(7, FieldMode.Read, valueProviderCallback: _ => false, name: "LVDF");
            Registers.LowVoltageDetect2.Define(this)
                .WithValueField(0, 2, name: "LVWV")
                .WithReservedBits(2, 3)
                .WithFlag(5, name: "LVWIE")
                .WithFlag(6, FieldMode.Write, name: "LVWACK")
                .WithFlag(7, FieldMode.Read, valueProviderCallback: _ => false, name: "LVWF");
            Registers.RegulatorStatusControl.Define(this, 0x04)
                .WithFlag(0, name: "BGBE")
                .WithReservedBits(1, 1)
                .WithFlag(2, FieldMode.Read, valueProviderCallback: _ => true, name: "REGONS")
                .WithFlag(3, FieldMode.Read | FieldMode.WriteOneToClear, name: "ACKISO")
                .WithFlag(4, name: "BGEN")
                .WithReservedBits(5, 3);
        }

        private enum Registers
        {
            LowVoltageDetect1 = 0x0,
            LowVoltageDetect2 = 0x1,
            RegulatorStatusControl = 0x2,
        }
    }

    /// <summary>
    /// Reset Control Module of the Kinetis L family (KL05 RM chapter 16): SRS0/SRS1 report the cause of the last
    /// reset: power-on (POR and LVD) at start, WDOG after a COP timeout (recorded by the SIM). The reset pin filter
    /// registers are kept.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.WordToByte | AllowedTranslation.DoubleWordToByte)]
    public class KinetisL_RCM : BasicBytePeripheral, IKnownSize
    {
        public KinetisL_RCM(IMachine machine) : base(machine)
        {
            DefineRegisters();
        }

        public override void Reset()
        {
            base.Reset();
            // a machine reset after a COP timeout reports WDOG; any other reset counts as a pin reset after the
            // first power-on
            var cause = STM32.STM32_ResetCause.Take(machine);
            resetStatus = (byte)(cause == STM32.STM32_ResetCause.Cause.IndependentWatchdog ? 0x20 : (poweredOn ? 0x40 : 0x82));
            poweredOn = true;
        }

        private byte resetStatus = 0x82;
        private bool poweredOn;

        public long Size => 0x1000;

        protected override void DefineRegisters()
        {
            Registers.SystemResetStatus0.Define(this)
                .WithValueField(0, 8, FieldMode.Read, valueProviderCallback: _ => resetStatus, name: "SRS0");
            Registers.SystemResetStatus1.Define(this)
                .WithValueField(0, 8, FieldMode.Read, valueProviderCallback: _ => 0x00, name: "SRS1");
            Registers.ResetPinFilterControl.Define(this)
                .WithValueField(0, 8, name: "RPFC");
            Registers.ResetPinFilterWidth.Define(this)
                .WithValueField(0, 8, name: "RPFW");
        }

        private enum Registers
        {
            SystemResetStatus0 = 0x0,
            SystemResetStatus1 = 0x1,
            ResetPinFilterControl = 0x4,
            ResetPinFilterWidth = 0x5,
        }
    }
}
