//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System.Collections.Generic;
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.SPI
{
    /// <summary>
    /// SSI of the TI Stellaris LM3S family (a PrimeCell PL022): CR0 (data size 4-16 bits, frame format, clock
    /// rate), CR1 (SSE, master / slave), DR with 8-entry transmit and receive FIFOs, SR (TFE, TNF, RNE, RFF, BSY),
    /// CPSR, IM / RIS / MIS / ICR (TX half empty, RX half full, RX timeout, RX overrun).
    /// As master each written frame goes at once through the device registered at the SSI (<c>@ ssi0</c>); its
    /// answer enters the receive FIFO (a full FIFO sets the overrun flag). Frames wider than 8 bits are sent as
    /// their low byte to the device; CR1.LBM loops each frame back into the receive FIFO instead. Slave mode only
    /// fills the transmit FIFO.
    /// </summary>
    public class Stellaris_SSI : NullRegistrationPointPeripheralContainer<ISPIPeripheral>, IDoubleWordPeripheral, IKnownSize
    {
        public Stellaris_SSI(IMachine machine) : base(machine)
        {
            IRQ = new GPIO();
            registers = new DoubleWordRegisterCollection(this);
            registers.DefineRegister(0x00).WithValueField(0, 16, out control0, name: "CR0");
            registers.DefineRegister(0x04).WithValueField(0, 4, out control1, writeCallback: (_, __) => Update(), name: "CR1");
            registers.DefineRegister(0x08).WithValueField(0, 16, valueProviderCallback: _ => ReadData(), writeCallback: (_, value) => WriteData((uint)value), name: "DR");
            registers.DefineRegister(0x0C).WithValueField(0, 5, FieldMode.Read, valueProviderCallback: _ =>
                1u | (rx.Count > 0 ? 4u : 0) | (rx.Count >= Depth ? 8u : 0) | 2u, name: "SR");
            registers.DefineRegister(0x10).WithValueField(0, 8, name: "CPSR");
            registers.DefineRegister(0x14).WithValueField(0, 4, out interruptMask, writeCallback: (_, __) => Update(), name: "IM");
            registers.DefineRegister(0x18).WithValueField(0, 4, FieldMode.Read, valueProviderCallback: _ => RawInterrupts, name: "RIS");
            registers.DefineRegister(0x1C).WithValueField(0, 4, FieldMode.Read, valueProviderCallback: _ => RawInterrupts & (uint)interruptMask.Value, name: "MIS");
            registers.DefineRegister(0x20).WithValueField(0, 4, FieldMode.Write, writeCallback: (_, value) =>
            {
                if((value & 1) != 0)
                {
                    overrun = false;
                }
                Update();
            }, name: "ICR");
            uint[] id = { 0x00, 0x00, 0x00, 0x00, 0x22, 0x00, 0x18, 0x01, 0x0D, 0xF0, 0x05, 0xB1 };
            for(var i = 0; i < id.Length; i++)
            {
                var value = id[i];
                registers.DefineRegister(0xFD0 + 4 * i).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => value);
            }
        }

        public override void Reset()
        {
            registers.Reset();
            rx.Clear();
            overrun = false;
            IRQ.Unset();
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        public uint ReadDoubleWord(long offset) => registers.Read(offset);

        public void WriteDoubleWord(long offset, uint value) => registers.Write(offset, value);

        private bool Enabled => (control1.Value & 2) != 0;

        private bool Slave => (control1.Value & 4) != 0;

        private uint DataMask => (1u << (int)((control0.Value & 0xF) + 1)) - 1;

        // TX half empty is always true (frames leave at once); RX half full, overrun
        private uint RawInterrupts => (overrun ? 1u : 0) | (rx.Count >= Depth / 2 ? 4u : 0) | 8u;

        private uint ReadData()
        {
            var value = rx.Count > 0 ? rx.Dequeue() : 0u;
            Update();
            return value;
        }

        private void WriteData(uint value)
        {
            if(!Enabled)
            {
                this.Log(LogLevel.Debug, "Write while disabled: 0x{0:X}", value);
                return;
            }
            if(Slave)
            {
                return;
            }
            // CR1.LBM: the transmit shifter feeds the receive one
            var answer = (control1.Value & 1) != 0 ? value & DataMask : RegisteredPeripheral?.Transmit((byte)(value & DataMask)) ?? 0xFF;
            if(rx.Count >= Depth)
            {
                overrun = true;
            }
            else
            {
                rx.Enqueue(answer & DataMask);
            }
            Update();
        }

        private void Update()
        {
            IRQ.Set((RawInterrupts & interruptMask.Value) != 0);
        }

        private bool overrun;
        private readonly Queue<uint> rx = new Queue<uint>();
        private readonly IValueRegisterField control0;
        private readonly IValueRegisterField control1;
        private readonly IValueRegisterField interruptMask;
        private readonly DoubleWordRegisterCollection registers;

        private const int Depth = 8;
    }
}
