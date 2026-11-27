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

namespace Antmicro.Renode.Peripherals.Analog
{
    /// <summary>
    /// 12-bit DAC of the Kinetis L family (KL05 RM chapter 30) with its two-word data buffer: DACEN, the reference
    /// select (DACRFS: VREFH or VDDA, both <c>referenceVoltage</c>), the buffer read pointer (DACBFRP, advanced by
    /// DACSWTRG in buffer mode) and the read-pointer top/bottom flags. <see cref="OutputVoltage"/> is the analog
    /// output (Vref × (DAT + 1) / 4096 while enabled, else 0).
    /// </summary>
    [AllowedTranslations(AllowedTranslation.WordToByte | AllowedTranslation.DoubleWordToByte)]
    public class KinetisL_DAC : BasicBytePeripheral, IKnownSize
    {
        public KinetisL_DAC(IMachine machine, double referenceVoltage = 3.3) : base(machine)
        {
            this.referenceVoltage = referenceVoltage;
            IRQ = new GPIO();
            DefineRegisters();
        }

        public override void Reset()
        {
            base.Reset();
            IRQ.Unset();
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        /// <summary>Raised when <see cref="OutputVoltage"/> may have changed (comparators listen to it).</summary>
        public event System.Action OutputChanged;

        public double OutputVoltage => enable.Value ? referenceVoltage * (Data(CurrentEntry) + 1) / 4096.0 : 0;

        private int CurrentEntry => bufferEnable.Value ? (int)readPointer.Value : 0;

        private uint Data(int entry) => (uint)(dataLow[entry].Value | (dataHigh[entry].Value << 8));

        private void Changed()
        {
            this.Log(LogLevel.Debug, "Output {0:F3} V", OutputVoltage);
            OutputChanged?.Invoke();
        }

        protected override void DefineRegisters()
        {
            for(var i = 0; i < 2; i++)
            {
                var entry = i;
                RegistersCollection.DefineRegister(2 * entry)
                    .WithValueField(0, 8, out dataLow[entry], writeCallback: (_, __) => Changed(), name: "DATA0");
                RegistersCollection.DefineRegister(2 * entry + 1)
                    .WithValueField(0, 4, out dataHigh[entry], writeCallback: (_, __) => Changed(), name: "DATA1")
                    .WithReservedBits(4, 4);
            }
            Registers.Status.Define(this, 0x02)
                .WithFlag(0, FieldMode.Read, valueProviderCallback: _ => readPointer.Value == upperLimit.Value, name: "DACBFRPBF")
                .WithFlag(1, FieldMode.Read, valueProviderCallback: _ => readPointer.Value == 0, name: "DACBFRPTF")
                .WithReservedBits(2, 6);
            Registers.Control0.Define(this)
                .WithFlag(0, name: "DACBBIEN")
                .WithFlag(1, name: "DACBTIEN")
                .WithReservedBits(2, 1)
                .WithFlag(3, name: "LPEN")
                .WithFlag(4, FieldMode.Write, writeCallback: (_, val) =>
                {
                    if(val && bufferEnable.Value)
                    {
                        readPointer.Value = readPointer.Value >= upperLimit.Value ? 0 : readPointer.Value + 1;
                        Changed();
                    }
                }, name: "DACSWTRG")
                .WithFlag(5, name: "DACTRGSEL")
                .WithFlag(6, name: "DACRFS")
                .WithFlag(7, out enable, writeCallback: (_, __) => Changed(), name: "DACEN");
            Registers.Control1.Define(this)
                .WithFlag(0, out bufferEnable, name: "DACBFEN")
                .WithReservedBits(1, 1)
                .WithFlag(2, name: "DACBFMD")
                .WithReservedBits(3, 4)
                .WithFlag(7, name: "DMAEN");
            Registers.Control2.Define(this, 0x01)
                .WithValueField(0, 1, out upperLimit, name: "DACBFUP")
                .WithReservedBits(1, 3)
                .WithValueField(4, 1, out readPointer, name: "DACBFRP")
                .WithReservedBits(5, 3);
        }

        private readonly IValueRegisterField[] dataLow = new IValueRegisterField[2];
        private readonly IValueRegisterField[] dataHigh = new IValueRegisterField[2];
        private IFlagRegisterField enable;
        private IFlagRegisterField bufferEnable;
        private IValueRegisterField upperLimit;
        private IValueRegisterField readPointer;

        private readonly double referenceVoltage;

        private enum Registers
        {
            Status = 0x20,
            Control0 = 0x21,
            Control1 = 0x22,
            Control2 = 0x23,
        }
    }
}
