//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;

namespace Antmicro.Renode.Peripherals.STM32
{
    /// <summary>
    /// STM32U5 power control (RM0456 §10): CR1-CR3 (low-power mode, SRAM power-down, REGSEL LDO/SMPS), VOSR (VOS
    /// and BOOSTEN; VOSRDY and BOOSTRDY are set at once), SVMCR, wake-up, backup domain (DBPR), UCPD, security
    /// and privilege configuration, SR/SVMSR (REGS follows REGSEL, ACTVOS follows VOS, ACTVOSRDY set), the
    /// wake-up status/clear registers and the GPIO pull-up/pull-down control (kept).
    /// </summary>
    public class STM32U5_PWR : BasicDoubleWordPeripheral, IKnownSize
    {
        public STM32U5_PWR(IMachine machine) : base(machine)
        {
            Registers.Control1.Define(this).WithValueField(0, 32, name: "CR1");
            Registers.Control2.Define(this).WithValueField(0, 32, name: "CR2");
            Registers.Control3.Define(this)
                .WithReservedBits(0, 1)
                .WithFlag(1, out regulatorSelect, name: "REGSEL")
                .WithFlag(2, name: "FSTEN")
                .WithReservedBits(3, 29);
            Registers.VoltageScaling.Define(this, 0x8000)
                .WithReservedBits(0, 14)
                .WithFlag(14, FieldMode.Read, valueProviderCallback: _ => boost.Value, name: "BOOSTRDY")
                .WithFlag(15, FieldMode.Read, valueProviderCallback: _ => true, name: "VOSRDY")
                .WithValueField(16, 2, out voltageScale, name: "VOS")
                .WithFlag(18, out boost, name: "BOOSTEN")
                .WithReservedBits(19, 13);
            for(long offset = 0x10; offset <= 0x34; offset += 4)
            {
                RegistersCollection.AddRegister(offset, new DoubleWordRegister(this).WithValueField(0, 32, name: "PWR 0x" + offset.ToString("X")));
            }
            Registers.Status.Define(this).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => 0, name: "SR");
            Registers.SupplyVoltageMonitoringStatus.Define(this)
                .WithReservedBits(0, 1)
                .WithFlag(1, FieldMode.Read, valueProviderCallback: _ => regulatorSelect.Value, name: "REGS")
                .WithReservedBits(2, 13)
                .WithFlag(15, FieldMode.Read, valueProviderCallback: _ => true, name: "ACTVOSRDY")
                .WithValueField(16, 2, FieldMode.Read, valueProviderCallback: _ => voltageScale.Value, name: "ACTVOS")
                .WithReservedBits(18, 6)
                .WithValueField(24, 8, FieldMode.Read, valueProviderCallback: _ => 0, name: "VDDxRDY/xVMO");
            for(long offset = 0x40; offset <= 0xC0; offset += 4)
            {
                RegistersCollection.AddRegister(offset, new DoubleWordRegister(this).WithValueField(0, 32, name: "PWR 0x" + offset.ToString("X")));
            }
        }

        public long Size => 0x400;

        private readonly IFlagRegisterField regulatorSelect;
        private readonly IFlagRegisterField boost;
        private readonly IValueRegisterField voltageScale;

        private enum Registers
        {
            Control1 = 0x00,
            Control2 = 0x04,
            Control3 = 0x08,
            VoltageScaling = 0x0C,
            Status = 0x38,
            SupplyVoltageMonitoringStatus = 0x3C,
        }
    }
}
