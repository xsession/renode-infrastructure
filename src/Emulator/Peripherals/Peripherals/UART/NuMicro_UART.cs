//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.UART
{
    /// <summary>
    /// UART of the Nuvoton NuMicro M031/M032 (register map of the M031 BSP's uart_reg.h, UART_T): DAT 0x00, INTEN 0x04
    /// (RDAIEN bit 0, THREIEN bit 1), FIFO 0x08, LINE 0x0C, FIFOSTS 0x18 (RXPTR bits 8-13, RXEMPTY 14, RXFULL 15,
    /// TXEMPTY 22, TXFULL 23, TXEMPTYF 28), INTSTS 0x1C (RDAIF 0, THREIF 1, RDAINT 8, THREINT 9), BAUD 0x24, FUNCSEL 0x30.
    /// Characters leave at once, so the transmit FIFO is always empty (THREIF set); the receive FIFO is UARTBase's queue
    /// (16 deep in RXPTR). Other registers keep what is written. Line settings, baud rate, IrDA/LIN/RS-485 are not modelled.
    /// </summary>
    public class NuMicro_UART : UARTBase, IDoubleWordPeripheral, IKnownSize
    {
        public NuMicro_UART(IMachine machine) : base(machine)
        {
            IRQ = new GPIO();
            registers = new DoubleWordRegisterCollection(this);
            registers.DefineRegister(0x00)
                .WithValueField(0, 8, name: "DAT",
                    valueProviderCallback: _ => TryGetCharacter(out var c) ? c : (byte)0,
                    writeCallback: (_, v) => TransmitCharacter((byte)v))
                .WithReservedBits(8, 24)
                .WithReadCallback((_, __) => Update());
            registers.DefineRegister(0x04)
                .WithFlag(0, out receiveInterruptEnable, name: "RDAIEN")
                .WithFlag(1, out transmitInterruptEnable, name: "THREIEN")
                .WithValueField(2, 30, name: "INTEN_other")
                .WithWriteCallback((_, __) => Update());
            foreach(var offset in new long[] { 0x08, 0x0C, 0x10, 0x14, 0x20, 0x24, 0x28, 0x2C, 0x30, 0x3C, 0x40, 0x44, 0x48, 0x4C })
            {
                registers.DefineRegister(offset).WithValueField(0, 32, name: $"R{offset:X2}");
            }
            registers.DefineRegister(0x18)
                .WithValueField(0, 8, FieldMode.Read, valueProviderCallback: _ => 0, name: "status")
                .WithValueField(8, 6, FieldMode.Read, valueProviderCallback: _ => (ulong)System.Math.Min(Count, 15), name: "RXPTR")
                .WithFlag(14, FieldMode.Read, valueProviderCallback: _ => Count == 0, name: "RXEMPTY")
                .WithFlag(15, FieldMode.Read, valueProviderCallback: _ => Count >= 16, name: "RXFULL")
                .WithValueField(16, 6, FieldMode.Read, valueProviderCallback: _ => 0, name: "TXPTR")
                .WithFlag(22, FieldMode.Read, valueProviderCallback: _ => true, name: "TXEMPTY")
                .WithFlag(23, FieldMode.Read, valueProviderCallback: _ => false, name: "TXFULL")
                .WithValueField(24, 4, FieldMode.Read, valueProviderCallback: _ => 0, name: "reserved")
                .WithFlag(28, FieldMode.Read, valueProviderCallback: _ => true, name: "TXEMPTYF")
                .WithValueField(29, 3, FieldMode.Read, valueProviderCallback: _ => 0, name: "reserved2");
            registers.DefineRegister(0x1C)
                .WithFlag(0, FieldMode.Read, valueProviderCallback: _ => Count > 0, name: "RDAIF")
                .WithFlag(1, FieldMode.Read, valueProviderCallback: _ => true, name: "THREIF")
                .WithValueField(2, 6, FieldMode.Read, valueProviderCallback: _ => 0, name: "other")
                .WithFlag(8, FieldMode.Read, valueProviderCallback: _ => Count > 0 && receiveInterruptEnable.Value, name: "RDAINT")
                .WithFlag(9, FieldMode.Read, valueProviderCallback: _ => transmitInterruptEnable.Value, name: "THREINT")
                .WithValueField(10, 22, FieldMode.Read, valueProviderCallback: _ => 0, name: "other2");
        }

        public override void Reset()
        {
            base.Reset();
            registers.Reset();
            Update();
        }

        public uint ReadDoubleWord(long offset) => registers.Read(offset);

        public void WriteDoubleWord(long offset, uint value) => registers.Write(offset, value);

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        public override Bits StopBits => Bits.One;

        public override Parity ParityBit => Parity.None;

        public override uint BaudRate => 115200;

        protected override void CharWritten() => Update();

        protected override void QueueEmptied() => Update();

        private void Update()
        {
            IRQ.Set((receiveInterruptEnable.Value && Count > 0) || transmitInterruptEnable.Value);
        }

        private readonly DoubleWordRegisterCollection registers;
        private IFlagRegisterField receiveInterruptEnable;
        private IFlagRegisterField transmitInterruptEnable;
    }
}
