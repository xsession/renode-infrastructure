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
    /// STM32L4/L4+ power control (RM0351 §5): CR1 (LPMS, DBP, VOS, LPR), CR2 (PVD/PVM, IOSV, USV), CR3/CR4
    /// (wake-up pins, internal wake-up), SR1 (wake-up and standby flags, cleared through SCR), SR2 (REGLPS/REGLPF
    /// follow LPR, VOSF is 0: a voltage-range change completes at once; PVDO from <see cref="SupplyBelowThreshold"/>)
    /// and the GPIO pull-up/pull-down control registers (kept).
    /// </summary>
    public class STM32L4_PWR : BasicDoubleWordPeripheral, IKnownSize
    {
        public STM32L4_PWR(IMachine machine) : base(machine)
        {
            Registers.Control1.Define(this, 0x200)
                .WithValueField(0, 3, name: "LPMS")
                .WithReservedBits(3, 5)
                .WithFlag(8, name: "DBP")
                .WithValueField(9, 2, name: "VOS")
                .WithReservedBits(11, 3)
                .WithFlag(14, out lowPowerRun, name: "LPR")
                .WithReservedBits(15, 17);
            Registers.Control2.Define(this)
                .WithValueField(0, 32, name: "CR2");
            Registers.Control3.Define(this, 0x8000)
                .WithValueField(0, 32, name: "CR3");
            Registers.Control4.Define(this)
                .WithValueField(0, 32, name: "CR4");
            Registers.Status1.Define(this)
                .WithValueField(0, 16, out status1, FieldMode.Read, name: "SR1")
                .WithReservedBits(16, 16);
            Registers.Status2.Define(this)
                .WithReservedBits(0, 8)
                .WithFlag(8, FieldMode.Read, valueProviderCallback: _ => lowPowerRun.Value, name: "REGLPS")
                .WithFlag(9, FieldMode.Read, valueProviderCallback: _ => lowPowerRun.Value, name: "REGLPF")
                .WithFlag(10, FieldMode.Read, valueProviderCallback: _ => false, name: "VOSF")
                .WithFlag(11, FieldMode.Read, valueProviderCallback: _ => SupplyBelowThreshold, name: "PVDO")
                .WithValueField(12, 4, FieldMode.Read, valueProviderCallback: _ => 0, name: "PVMO")
                .WithReservedBits(16, 16);
            Registers.StatusClear.Define(this)
                .WithValueField(0, 16, FieldMode.Write, writeCallback: (_, val) => status1.Value &= ~val, name: "SCR")
                .WithReservedBits(16, 16);
            for(long offset = 0x20; offset <= 0x5C; offset += 4)
            {
                RegistersCollection.AddRegister(offset, new DoubleWordRegister(this).WithValueField(0, 32, name: "PUCR/PDCR"));
            }
        }

        /// <summary>The supply is below the PVD threshold (PVDO).</summary>
        public bool SupplyBelowThreshold { get; set; }

        /// <summary>Sets the standby flag SBF (as after a wake-up from standby).</summary>
        public void SetStandbyFlag()
        {
            status1.Value |= 0x100;
        }

        public long Size => 0x400;

        private readonly IFlagRegisterField lowPowerRun;
        private readonly IValueRegisterField status1;

        private enum Registers
        {
            Control1 = 0x00,
            Control2 = 0x04,
            Control3 = 0x08,
            Control4 = 0x0C,
            Status1 = 0x10,
            Status2 = 0x14,
            StatusClear = 0x18,
        }
    }
}
