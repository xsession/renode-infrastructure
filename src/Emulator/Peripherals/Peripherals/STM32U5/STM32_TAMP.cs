//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.STM32
{
    /// <summary>
    /// Tamper and backup registers of the newer STM32 families (TAMP, RM0456 §64): CR1 (TAMPxE), CR2 (TAMPxNOER,
    /// TAMPxMSK, TAMPxTRG edge selection), CR3, FLTCR, the active-tamper registers (kept), IER, SR/MISR/SCR and
    /// the 32 backup registers BKPxR. Inputs 0-7 are the tamper pins TAMP_IN1-8: an edge of the selected polarity
    /// on an enabled input sets TAMPxF, erases the backup registers unless TAMPxNOER is set, and raises
    /// <c>IRQ</c> when TAMPxIE is set.
    /// </summary>
    public class STM32_TAMP : BasicDoubleWordPeripheral, IKnownSize, IGPIOReceiver
    {
        public STM32_TAMP(IMachine machine) : base(machine)
        {
            IRQ = new GPIO();
            Registers.Control1.Define(this, 0xFFFF0000).WithValueField(0, 32, out control1, name: "CR1");
            Registers.Control2.Define(this).WithValueField(0, 32, out control2, name: "CR2");
            for(long offset = 0x08; offset <= 0x28; offset += 4)
            {
                RegistersCollection.AddRegister(offset, new DoubleWordRegister(this).WithValueField(0, 32, name: "TAMP 0x" + offset.ToString("X")));
            }
            Registers.InterruptEnable.Define(this).WithValueField(0, 32, out interruptEnable, writeCallback: (_, __) => Update(), name: "IER");
            Registers.Status.Define(this).WithValueField(0, 32, out status, FieldMode.Read, name: "SR");
            Registers.MaskedInterruptStatus.Define(this).WithValueField(0, 32, FieldMode.Read,
                valueProviderCallback: _ => status.Value & interruptEnable.Value, name: "MISR");
            Registers.SecureMaskedInterruptStatus.Define(this).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => 0, name: "SMISR");
            Registers.StatusClear.Define(this).WithValueField(0, 32, FieldMode.Write, writeCallback: (_, val) =>
            {
                status.Value &= ~val;
                Update();
            }, name: "SCR");
            Registers.MonotonicCounter.Define(this).WithValueField(0, 32, name: "COUNTR");
            Registers.EraseConfiguration.Define(this).WithValueField(0, 32, name: "ERCFGR");
            for(var i = 0; i < BackupRegisters; i++)
            {
                RegistersCollection.AddRegister(0x100 + 4 * i, new DoubleWordRegister(this).WithValueField(0, 32, name: "BKP" + i + "R"));
            }
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number > 7 || levels[number] == value)
            {
                return;
            }
            levels[number] = value;
            var enabled = (control1.Value & (1u << number)) != 0;
            var fallingSelected = (control2.Value & (1u << (24 + number))) != 0;
            if(!enabled || value == fallingSelected)
            {
                return;
            }
            this.Log(LogLevel.Info, "Tamper event on TAMP_IN{0}", number + 1);
            status.Value |= 1u << number;
            if((control2.Value & (1u << number)) == 0)
            {
                EraseBackupRegisters();
            }
            Update();
        }

        public void EraseBackupRegisters()
        {
            for(var i = 0; i < BackupRegisters; i++)
            {
                RegistersCollection.Write(0x100 + 4 * i, 0);
            }
        }

        public GPIO IRQ { get; }

        public long Size => 0x400;

        private void Update()
        {
            IRQ.Set((status.Value & interruptEnable.Value) != 0);
        }

        private const int BackupRegisters = 32;

        private readonly bool[] levels = new bool[8];
        private readonly IValueRegisterField control1, control2, interruptEnable, status;

        private enum Registers
        {
            Control1 = 0x00,
            Control2 = 0x04,
            InterruptEnable = 0x2C,
            Status = 0x30,
            MaskedInterruptStatus = 0x34,
            SecureMaskedInterruptStatus = 0x38,
            StatusClear = 0x3C,
            MonotonicCounter = 0x40,
            EraseConfiguration = 0x54,
        }
    }
}
