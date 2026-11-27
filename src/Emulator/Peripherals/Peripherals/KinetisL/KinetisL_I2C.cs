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

namespace Antmicro.Renode.Peripherals.I2C
{
    /// <summary>
    /// Kinetis I2C (KL05 RM chapter 36), master mode. C1.MST 0 to 1 is a START, RSTA a repeated START, MST 1 to 0
    /// a STOP. The first D write after a START is the address byte: RXAK tells whether a device answers. In
    /// transmit mode D writes collect the bytes that go to the device at the next repeated START or STOP. In
    /// receive mode each D read returns the last byte and, while MST is set, fetches the next one (the first read
    /// is the usual dummy read). Every byte sets IICIF and TCF; IICIE raises <c>IRQ</c>.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.WordToByte | AllowedTranslation.DoubleWordToByte)]
    public class KinetisL_I2C : SimpleContainer<II2CPeripheral>, IBytePeripheral, IKnownSize,
        IProvidesRegisterCollection<ByteRegisterCollection>
    {
        public KinetisL_I2C(IMachine machine) : base(machine)
        {
            IRQ = new GPIO();
            RegistersCollection = new ByteRegisterCollection(this);
            DefineRegisters();
        }

        public override void Reset()
        {
            RegistersCollection.Reset();
            state = State.Idle;
            current = null;
            writeBuffer.Clear();
            received = 0;
            busy = false;
            IRQ.Unset();
        }

        public byte ReadByte(long offset)
        {
            return RegistersCollection.Read(offset);
        }

        public void WriteByte(long offset, byte value)
        {
            RegistersCollection.Write(offset, value);
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        public ByteRegisterCollection RegistersCollection { get; }

        private void Start()
        {
            FlushWrite();
            busy = true;
            state = State.AwaitingAddress;
        }

        private void Stop()
        {
            FlushWrite();
            current?.FinishTransmission();
            current = null;
            busy = false;
            state = State.Idle;
            stopFlag.Value = true;
            UpdateInterrupt();
        }

        private void FlushWrite()
        {
            if(current != null && writeBuffer.Count > 0)
            {
                current.Write(writeBuffer.ToArray());
            }
            writeBuffer.Clear();
        }

        private void ByteDone(bool acknowledged)
        {
            noAcknowledge.Value = !acknowledged;
            interruptFlag.Value = true;
            UpdateInterrupt();
        }

        private void WriteData(byte value)
        {
            if(!master.Value)
            {
                this.Log(LogLevel.Warning, "D write of 0x{0:X} outside a master transfer", value);
                return;
            }
            if(state == State.AwaitingAddress)
            {
                var address = value >> 1;
                reading = (value & 1) != 0;
                if(!TryGetByAddress(address, out current))
                {
                    this.Log(LogLevel.Debug, "No device at address 0x{0:X}", address);
                    current = null;
                    state = State.Nacked;
                    ByteDone(false);
                    return;
                }
                state = reading ? State.Reading : State.Writing;
                ByteDone(true);
                return;
            }
            if(state == State.Writing)
            {
                writeBuffer.Add(value);
                ByteDone(true);
                return;
            }
            // a write in another state (after a NACK, or while reading) gets no acknowledge
            ByteDone(false);
        }

        private byte ReadData()
        {
            var result = received;
            if(master.Value && !transmitMode.Value && state == State.Reading && current != null)
            {
                received = current.Read(1)[0];
                ByteDone(true);
            }
            return result;
        }

        private void UpdateInterrupt()
        {
            IRQ.Set(interruptEnable.Value && (interruptFlag.Value || (stopInterruptEnable.Value && stopFlag.Value)));
        }

        private void DefineRegisters()
        {
            RegistersCollection.DefineRegister((long)Registers.Address1)
                .WithReservedBits(0, 1)
                .WithValueField(1, 7, name: "AD");
            RegistersCollection.DefineRegister((long)Registers.FrequencyDivider)
                .WithValueField(0, 6, name: "ICR")
                .WithValueField(6, 2, name: "MULT");
            RegistersCollection.DefineRegister((long)Registers.Control1)
                .WithFlag(0, name: "DMAEN")
                .WithFlag(1, name: "WUEN")
                .WithFlag(2, FieldMode.Write, writeCallback: (_, val) =>
                {
                    if(val && master.Value)
                    {
                        Start();
                    }
                }, name: "RSTA")
                .WithFlag(3, name: "TXAK")
                .WithFlag(4, out transmitMode, name: "TX")
                .WithFlag(5, out master, writeCallback: (previous, value) =>
                {
                    if(!previous && value)
                    {
                        Start();
                    }
                    else if(previous && !value)
                    {
                        Stop();
                    }
                }, name: "MST")
                .WithFlag(6, out interruptEnable, name: "IICIE")
                .WithFlag(7, name: "IICEN")
                .WithWriteCallback((_, __) => UpdateInterrupt());
            RegistersCollection.DefineRegister((long)Registers.Status, 0x80)
                .WithFlag(0, out noAcknowledge, FieldMode.Read, name: "RXAK")
                .WithFlag(1, out interruptFlag, FieldMode.Read | FieldMode.WriteOneToClear, name: "IICIF")
                .WithFlag(2, FieldMode.Read, valueProviderCallback: _ => false, name: "SRW")
                .WithFlag(3, FieldMode.Read, valueProviderCallback: _ => false, name: "RAM")
                .WithFlag(4, FieldMode.Read | FieldMode.WriteOneToClear, name: "ARBL")
                .WithFlag(5, FieldMode.Read, valueProviderCallback: _ => busy, name: "BUSY")
                .WithFlag(6, FieldMode.Read, valueProviderCallback: _ => false, name: "IAAS")
                // transfers complete at once
                .WithFlag(7, FieldMode.Read, valueProviderCallback: _ => true, name: "TCF")
                .WithWriteCallback((_, __) => UpdateInterrupt());
            RegistersCollection.DefineRegister((long)Registers.Data)
                .WithValueField(0, 8, valueProviderCallback: _ => ReadData(), writeCallback: (_, val) => WriteData((byte)val), name: "DATA");
            RegistersCollection.DefineRegister((long)Registers.Control2)
                .WithValueField(0, 3, name: "AD(10:8)")
                .WithFlag(3, name: "RMEN")
                .WithFlag(4, name: "SBRC")
                .WithFlag(5, name: "HDRS")
                .WithFlag(6, name: "ADEXT")
                .WithFlag(7, name: "GCAEN");
            RegistersCollection.DefineRegister((long)Registers.GlitchFilter)
                .WithValueField(0, 5, name: "FLT")
                .WithFlag(5, out stopInterruptEnable, name: "STOPIE")
                .WithFlag(6, out stopFlag, FieldMode.Read | FieldMode.WriteOneToClear, name: "STOPF")
                .WithFlag(7, name: "SHEN")
                .WithWriteCallback((_, __) => UpdateInterrupt());
            RegistersCollection.DefineRegister((long)Registers.RangeAddress)
                .WithValueField(0, 8, name: "RA");
            RegistersCollection.DefineRegister((long)Registers.SMBus)
                .WithValueField(0, 8, name: "SMB");
            RegistersCollection.DefineRegister((long)Registers.Address2, 0xC2)
                .WithValueField(0, 8, name: "A2");
            RegistersCollection.DefineRegister((long)Registers.SclLowTimeoutHigh)
                .WithValueField(0, 8, name: "SLTH");
            RegistersCollection.DefineRegister((long)Registers.SclLowTimeoutLow)
                .WithValueField(0, 8, name: "SLTL");
        }

        private State state;
        private II2CPeripheral current;
        private bool reading;
        private bool busy;
        private byte received;
        private readonly List<byte> writeBuffer = new List<byte>();

        private IFlagRegisterField transmitMode;
        private IFlagRegisterField master;
        private IFlagRegisterField interruptEnable;
        private IFlagRegisterField noAcknowledge;
        private IFlagRegisterField interruptFlag;
        private IFlagRegisterField stopInterruptEnable;
        private IFlagRegisterField stopFlag;

        private enum State
        {
            Idle,
            AwaitingAddress,
            Writing,
            Reading,
            Nacked,
        }

        private enum Registers
        {
            Address1 = 0x0,
            FrequencyDivider = 0x1,
            Control1 = 0x2,
            Status = 0x3,
            Data = 0x4,
            Control2 = 0x5,
            GlitchFilter = 0x6,
            RangeAddress = 0x7,
            SMBus = 0x8,
            Address2 = 0x9,
            SclLowTimeoutHigh = 0xA,
            SclLowTimeoutLow = 0xB,
        }
    }
}
