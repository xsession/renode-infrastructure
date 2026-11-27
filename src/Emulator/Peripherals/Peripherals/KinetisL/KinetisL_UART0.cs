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
using Antmicro.Renode.Peripherals.Miscellaneous;

namespace Antmicro.Renode.Peripherals.UART
{
    /// <summary>
    /// UART0 (low-power UART, "UARTLP") of the Kinetis L family (KL05 RM chapter 37): BDH/BDL/C4.OSR baud rate from
    /// the SIM's UART0 clock, 8/9/10-bit frames, TDRE/TC/RDRF/OR/IDLE status, the TIE/TCIE/RIE/ILIE/ORIE interrupts
    /// and the DMA request enables in C5. Characters go out at once (TDRE and TC stay set).
    /// </summary>
    [AllowedTranslations(AllowedTranslation.WordToByte | AllowedTranslation.DoubleWordToByte)]
    public class KinetisL_UART0 : UARTBase, IBytePeripheral, IKnownSize, IProvidesRegisterCollection<ByteRegisterCollection>
    {
        public KinetisL_UART0(IMachine machine, KinetisL_SIM sim = null) : base(machine)
        {
            this.sim = sim;
            IRQ = new GPIO();
            ReceiveDmaRequest = new GPIO();
            TransmitDmaRequest = new GPIO();
            RegistersCollection = new ByteRegisterCollection(this);
            DefineRegisters();
        }

        public override void Reset()
        {
            base.Reset();
            RegistersCollection.Reset();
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

        /// <summary>DMA requests (C5.RDMAE: RDRF, C5.TDMAE: TDRE), levels for the DMAMUX.</summary>
        public GPIO ReceiveDmaRequest { get; }

        public GPIO TransmitDmaRequest { get; }

        public ByteRegisterCollection RegistersCollection { get; }

        public override Bits StopBits => twoStopBits.Value ? Bits.Two : Bits.One;

        public override Parity ParityBit => !parityEnable.Value ? Parity.None : (parityOdd.Value ? Parity.Odd : Parity.Even);

        public override uint BaudRate
        {
            get
            {
                var divisor = (oversampling.Value + 1) * ((baudHigh.Value << 8) | baudLow.Value);
                var clock = sim?.Uart0Clock ?? 48000000;
                return divisor == 0 ? 0 : (uint)(clock / (long)divisor);
            }
        }

        protected override void CharWritten()
        {
            UpdateInterrupt();
        }

        protected override void QueueEmptied()
        {
            UpdateInterrupt();
        }

        protected override bool IsReceiveEnabled => receiverEnable.Value;

        private void UpdateInterrupt()
        {
            var irq = (transmitInterruptEnable.Value || transmitCompleteInterruptEnable.Value)
                || (receiveInterruptEnable.Value && Count > 0)
                || (overrunInterruptEnable.Value && overrun.Value);
            IRQ.Set(irq);
            ReceiveDmaRequest.Set(receiveDma.Value && Count > 0);
            TransmitDmaRequest.Set(transmitDma.Value && transmitterEnable.Value);
        }

        private void DefineRegisters()
        {
            RegistersCollection.DefineRegister((long)Registers.BaudRateHigh)
                .WithValueField(0, 5, out baudHigh, name: "SBR(12:8)")
                .WithFlag(5, out twoStopBits, name: "SBNS")
                .WithFlag(6, name: "RXEDGIE")
                .WithFlag(7, name: "LBKDIE");
            RegistersCollection.DefineRegister((long)Registers.BaudRateLow, 0x04)
                .WithValueField(0, 8, out baudLow, name: "SBR(7:0)");
            RegistersCollection.DefineRegister((long)Registers.Control1)
                .WithFlag(0, out parityOdd, name: "PT")
                .WithFlag(1, out parityEnable, name: "PE")
                .WithFlag(2, name: "ILT")
                .WithFlag(3, name: "WAKE")
                .WithFlag(4, name: "M")
                .WithFlag(5, name: "RSRC")
                .WithFlag(6, name: "DOZEEN")
                .WithFlag(7, name: "LOOPS");
            RegistersCollection.DefineRegister((long)Registers.Control2)
                .WithFlag(0, name: "SBK")
                .WithFlag(1, name: "RWU")
                .WithFlag(2, out receiverEnable, name: "RE")
                .WithFlag(3, out transmitterEnable, name: "TE")
                .WithFlag(4, name: "ILIE")
                .WithFlag(5, out receiveInterruptEnable, name: "RIE")
                .WithFlag(6, out transmitCompleteInterruptEnable, name: "TCIE")
                .WithFlag(7, out transmitInterruptEnable, name: "TIE")
                .WithWriteCallback((_, __) => UpdateInterrupt());
            RegistersCollection.DefineRegister((long)Registers.Status1, 0xC0)
                .WithFlag(0, FieldMode.Read | FieldMode.WriteOneToClear, name: "PF")
                .WithFlag(1, FieldMode.Read | FieldMode.WriteOneToClear, name: "FE")
                .WithFlag(2, FieldMode.Read | FieldMode.WriteOneToClear, name: "NF")
                .WithFlag(3, out overrun, FieldMode.Read | FieldMode.WriteOneToClear, name: "OR")
                .WithFlag(4, FieldMode.Read | FieldMode.WriteOneToClear, name: "IDLE")
                .WithFlag(5, FieldMode.Read, valueProviderCallback: _ => Count > 0, name: "RDRF")
                .WithFlag(6, FieldMode.Read, valueProviderCallback: _ => true, name: "TC")
                .WithFlag(7, FieldMode.Read, valueProviderCallback: _ => true, name: "TDRE")
                .WithWriteCallback((_, __) => UpdateInterrupt());
            RegistersCollection.DefineRegister((long)Registers.Status2)
                .WithFlag(0, FieldMode.Read, valueProviderCallback: _ => false, name: "RAF")
                .WithFlag(1, name: "LBKDE")
                .WithFlag(2, name: "BRK13")
                .WithFlag(3, name: "RWUID")
                .WithFlag(4, name: "RXINV")
                .WithFlag(5, name: "MSBF")
                .WithFlag(6, FieldMode.Read | FieldMode.WriteOneToClear, name: "RXEDGIF")
                .WithFlag(7, FieldMode.Read | FieldMode.WriteOneToClear, name: "LBKDIF");
            RegistersCollection.DefineRegister((long)Registers.Control3)
                .WithFlag(0, name: "PEIE")
                .WithFlag(1, name: "FEIE")
                .WithFlag(2, name: "NEIE")
                .WithFlag(3, out overrunInterruptEnable, name: "ORIE")
                .WithFlag(4, name: "TXINV")
                .WithFlag(5, name: "TXDIR")
                .WithFlag(6, name: "R9T8")
                .WithFlag(7, name: "R8T9")
                .WithWriteCallback((_, __) => UpdateInterrupt());
            RegistersCollection.DefineRegister((long)Registers.Data)
                .WithValueField(0, 8, valueProviderCallback: _ =>
                {
                    if(!TryGetCharacter(out var character))
                    {
                        this.Log(LogLevel.Debug, "Read from an empty receive buffer");
                    }
                    UpdateInterrupt();
                    return character;
                }, writeCallback: (_, value) =>
                {
                    if(!transmitterEnable.Value)
                    {
                        this.Log(LogLevel.Warning, "Character 0x{0:X} written while the transmitter is disabled", value);
                        return;
                    }
                    TransmitCharacter((byte)value);
                    UpdateInterrupt();
                }, name: "D");
            RegistersCollection.DefineRegister((long)Registers.MatchAddress1)
                .WithValueField(0, 8, name: "MA1");
            RegistersCollection.DefineRegister((long)Registers.MatchAddress2)
                .WithValueField(0, 8, name: "MA2");
            RegistersCollection.DefineRegister((long)Registers.Control4, 0x0F)
                .WithValueField(0, 5, out oversampling, name: "OSR")
                .WithFlag(5, name: "M10")
                .WithFlag(6, name: "MAEN2")
                .WithFlag(7, name: "MAEN1");
            RegistersCollection.DefineRegister((long)Registers.Control5)
                .WithFlag(0, name: "RESYNCDIS")
                .WithFlag(1, name: "BOTHEDGE")
                .WithReservedBits(2, 3)
                .WithFlag(5, out receiveDma, name: "RDMAE")
                .WithReservedBits(6, 1)
                .WithFlag(7, out transmitDma, name: "TDMAE")
                .WithWriteCallback((_, __) => UpdateInterrupt());
        }

        private IValueRegisterField baudHigh;
        private IValueRegisterField baudLow;
        private IValueRegisterField oversampling;
        private IFlagRegisterField twoStopBits;
        private IFlagRegisterField parityOdd;
        private IFlagRegisterField parityEnable;
        private IFlagRegisterField receiverEnable;
        private IFlagRegisterField transmitterEnable;
        private IFlagRegisterField receiveInterruptEnable;
        private IFlagRegisterField transmitCompleteInterruptEnable;
        private IFlagRegisterField transmitInterruptEnable;
        private IFlagRegisterField overrunInterruptEnable;
        private IFlagRegisterField overrun;
        private IFlagRegisterField receiveDma;
        private IFlagRegisterField transmitDma;

        private readonly KinetisL_SIM sim;

        private enum Registers
        {
            BaudRateHigh = 0x0,
            BaudRateLow = 0x1,
            Control1 = 0x2,
            Control2 = 0x3,
            Status1 = 0x4,
            Status2 = 0x5,
            Control3 = 0x6,
            Data = 0x7,
            MatchAddress1 = 0x8,
            MatchAddress2 = 0x9,
            Control4 = 0xA,
            Control5 = 0xB,
        }
    }
}
