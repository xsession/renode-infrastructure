//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.SPI
{
    /// <summary>
    /// 8-bit SPI of the Kinetis L family (KL05 RM chapter 35), master mode: a write to D with SPE and MSTR set
    /// exchanges one byte with the attached device at once (SPRF set, SPTEF stays set); SPMF compares received
    /// bytes with M. Interrupts: SPIE (SPRF/MODF), SPTIE (SPTEF), SPMIE (SPMF). <see cref="EndTransaction"/>
    /// (or SPE cleared, or a rising edge on input 0, the chip select line of boards that drive it from a GPIO)
    /// finishes the device's transmission.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.WordToByte | AllowedTranslation.DoubleWordToByte)]
    public class KinetisL_SPI : NullRegistrationPointPeripheralContainer<ISPIPeripheral>, IBytePeripheral, IKnownSize,
        IProvidesRegisterCollection<ByteRegisterCollection>, IGPIOReceiver
    {
        public KinetisL_SPI(IMachine machine) : base(machine)
        {
            IRQ = new GPIO();
            ReceiveDmaRequest = new GPIO();
            TransmitDmaRequest = new GPIO();
            RegistersCollection = new ByteRegisterCollection(this);
            DefineRegisters();
        }

        public override void Reset()
        {
            RegistersCollection.Reset();
            receiveFull = false;
            matchFlag = false;
            received = 0;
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

        public void OnGPIO(int number, bool value)
        {
            // chip select: deasserting it (rising edge) ends the transaction
            if(number == 0 && value && !chipSelectHigh)
            {
                EndTransaction();
            }
            if(number == 0)
            {
                chipSelectHigh = value;
            }
        }

        public void EndTransaction()
        {
            RegisteredPeripheral?.FinishTransmission();
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        /// <summary>DMA requests (C2.RXDMAE: SPRF, C2.TXDMAE: SPTEF while enabled), levels for the DMAMUX.</summary>
        public GPIO ReceiveDmaRequest { get; }

        public GPIO TransmitDmaRequest { get; }

        public ByteRegisterCollection RegistersCollection { get; }

        private void Exchange(byte value)
        {
            if(!enabled.Value || !master.Value)
            {
                this.Log(LogLevel.Warning, "Write of 0x{0:X} to D while not an enabled master: ignored", value);
                return;
            }
            if(RegisteredPeripheral == null)
            {
                this.Log(LogLevel.Debug, "No device attached; 0x{0:X} sent, 0xFF received", value);
                received = 0xFF;
            }
            else
            {
                var data = lsbFirst.Value ? Reverse(value) : value;
                var response = RegisteredPeripheral.Transmit(data);
                received = lsbFirst.Value ? Reverse(response) : response;
            }
            receiveFull = true;
            if(received == match.Value)
            {
                matchFlag = true;
            }
            UpdateInterrupt();
        }

        private static byte Reverse(byte value)
        {
            byte result = 0;
            for(var i = 0; i < 8; i++)
            {
                if((value & (1 << i)) != 0)
                {
                    result |= (byte)(0x80 >> i);
                }
            }
            return result;
        }

        private void UpdateInterrupt()
        {
            IRQ.Set((interruptEnable.Value && receiveFull) || transmitInterruptEnable.Value
                || (matchInterruptEnable.Value && matchFlag));
            ReceiveDmaRequest.Set(receiveDma.Value && receiveFull);
            TransmitDmaRequest.Set(transmitDma.Value && enabled.Value && master.Value);
        }

        private void DefineRegisters()
        {
            RegistersCollection.DefineRegister((long)Registers.Control1, 0x04)
                .WithFlag(0, out lsbFirst, name: "LSBFE")
                .WithFlag(1, name: "SSOE")
                .WithFlag(2, name: "CPHA")
                .WithFlag(3, name: "CPOL")
                .WithFlag(4, out master, name: "MSTR")
                .WithFlag(5, out transmitInterruptEnable, name: "SPTIE")
                .WithFlag(6, out enabled, writeCallback: (previous, value) =>
                {
                    if(previous && !value)
                    {
                        EndTransaction();
                    }
                }, name: "SPE")
                .WithFlag(7, out interruptEnable, name: "SPIE")
                .WithWriteCallback((_, __) => UpdateInterrupt());
            RegistersCollection.DefineRegister((long)Registers.Control2)
                .WithFlag(0, name: "SPC0")
                .WithFlag(1, name: "SPISWAI")
                .WithFlag(2, out receiveDma, name: "RXDMAE")
                .WithFlag(3, name: "BIDIROE")
                .WithFlag(4, name: "MODFEN")
                .WithFlag(5, out transmitDma, name: "TXDMAE")
                .WithReservedBits(6, 1)
                .WithFlag(7, out matchInterruptEnable, name: "SPMIE")
                .WithWriteCallback((_, __) => UpdateInterrupt());
            RegistersCollection.DefineRegister((long)Registers.BaudRate)
                .WithValueField(0, 4, name: "SPR")
                .WithValueField(4, 3, name: "SPPR")
                .WithReservedBits(7, 1);
            RegistersCollection.DefineRegister((long)Registers.Status, 0x20)
                .WithReservedBits(0, 4)
                .WithFlag(4, FieldMode.Read, valueProviderCallback: _ => false, name: "MODF")
                .WithFlag(5, FieldMode.Read, valueProviderCallback: _ => true, name: "SPTEF")
                .WithFlag(6, FieldMode.Read | FieldMode.WriteOneToClear, valueProviderCallback: _ => matchFlag, writeCallback: (_, val) =>
                {
                    if(val)
                    {
                        matchFlag = false;
                        UpdateInterrupt();
                    }
                }, name: "SPMF")
                .WithFlag(7, FieldMode.Read, valueProviderCallback: _ => receiveFull, name: "SPRF");
            RegistersCollection.DefineRegister((long)Registers.Data)
                .WithValueField(0, 8, valueProviderCallback: _ =>
                {
                    receiveFull = false;
                    UpdateInterrupt();
                    return received;
                }, writeCallback: (_, val) => Exchange((byte)val), name: "D");
            RegistersCollection.DefineRegister((long)Registers.Match)
                .WithValueField(0, 8, out match, name: "M");
        }

        private bool chipSelectHigh = true;
        private bool receiveFull;
        private bool matchFlag;
        private byte received;

        private IFlagRegisterField lsbFirst;
        private IFlagRegisterField master;
        private IFlagRegisterField transmitInterruptEnable;
        private IFlagRegisterField enabled;
        private IFlagRegisterField interruptEnable;
        private IFlagRegisterField matchInterruptEnable;
        private IValueRegisterField match;
        private IFlagRegisterField receiveDma;
        private IFlagRegisterField transmitDma;

        private enum Registers
        {
            Control1 = 0x0,
            Control2 = 0x1,
            BaudRate = 0x2,
            Status = 0x3,
            Data = 0x5,
            Match = 0x7,
        }
    }
}
