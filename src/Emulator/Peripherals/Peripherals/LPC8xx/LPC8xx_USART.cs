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
    /// USART of the NXP LPC81x/LPC82x (UM10601 chapter 15), as asynchronous and synchronous (master or slave)
    /// UART with 7/8/9-bit data. Its registers:
    /// <list type="bullet">
    /// <item>CFG (ENABLE, DATALEN, PARITYSEL, STOPLEN, SYNCEN, LOOP), CTL (TXBRKEN, TXDIS, CC).</item>
    /// <item>STAT: RXRDY, TXRDY/TXIDLE (characters leave at once), TXDISSTAT, and the overrun, delta-break and
    /// start flags (write one to clear).</item>
    /// <item>INTENSET/INTENCLR/INTSTAT, RXDAT/RXDATSTAT, TXDAT.</item>
    /// <item>BRG: the baud rate is U_PCLK / (16 × (BRGVAL + 1)), U_PCLK from the SYSCON.</item>
    /// </list>
    /// With CFG.LOOP set, transmitted characters come back to the receiver.
    /// </summary>
    public class LPC8xx_USART : UARTBase, IDoubleWordPeripheral, IKnownSize, IProvidesRegisterCollection<DoubleWordRegisterCollection>
    {
        public LPC8xx_USART(IMachine machine, LPC8xx_SYSCON syscon = null) : base(machine)
        {
            this.syscon = syscon;
            IRQ = new GPIO();
            RegistersCollection = new DoubleWordRegisterCollection(this);
            DefineRegisters();
        }

        public override void Reset()
        {
            base.Reset();
            RegistersCollection.Reset();
            IRQ.Unset();
        }

        public uint ReadDoubleWord(long offset)
        {
            return RegistersCollection.Read(offset);
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            RegistersCollection.Write(offset, value);
        }

        /// <summary>While set (the boot ROM's ISP owns the USART), received characters go here instead of RXDAT.</summary>
        public System.Action<byte> RomReceiver { get; set; }

        /// <summary>Sends a character from the boot ROM.</summary>
        public void RomTransmit(byte value)
        {
            TransmitCharacter(value);
        }

        public override void WriteChar(byte value)
        {
            var receiver = RomReceiver;
            if(receiver != null)
            {
                receiver(value);
                return;
            }
            base.WriteChar(value);
        }

        public long Size => 0x4000;

        public GPIO IRQ { get; }

        public DoubleWordRegisterCollection RegistersCollection { get; }

        public override Bits StopBits => twoStopBits.Value ? Bits.Two : Bits.One;

        public override Parity ParityBit
        {
            get
            {
                switch(paritySelect.Value)
                {
                case 2:
                    return Parity.Even;
                case 3:
                    return Parity.Odd;
                default:
                    return Parity.None;
                }
            }
        }

        public override uint BaudRate
        {
            get
            {
                var clock = syscon?.UsartClock ?? 12000000;
                return (uint)(clock / (16 * ((long)baudDivider.Value + 1)));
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

        protected override bool IsReceiveEnabled => enable.Value;

        private uint Status
        {
            get
            {
                uint status = 0;
                status |= Count > 0 ? 1u : 0;                      // RXRDY
                status |= 1u << 1;                                  // RXIDLE
                status |= enable.Value && !transmitDisable.Value ? 1u << 2 : 0;   // TXRDY
                status |= 1u << 3;                                  // TXIDLE
                status |= transmitDisable.Value ? 1u << 6 : 0;      // TXDISSTAT
                return status | latchedFlags;
            }
        }

        private void UpdateInterrupt()
        {
            IRQ.Set((Status & (uint)interruptEnable.Value) != 0);
        }

        private void Transmit(byte value)
        {
            if(!enable.Value)
            {
                this.Log(LogLevel.Warning, "Character 0x{0:X} written while the USART is disabled", value);
                return;
            }
            if(loopback.Value)
            {
                WriteChar(value);
            }
            else
            {
                TransmitCharacter(value);
            }
            UpdateInterrupt();
        }

        private void DefineRegisters()
        {
            RegistersCollection.DefineRegister((long)Registers.Configuration)
                .WithFlag(0, out enable, name: "ENABLE")
                .WithReservedBits(1, 1)
                .WithValueField(2, 2, name: "DATALEN")
                .WithValueField(4, 2, out paritySelect, name: "PARITYSEL")
                .WithFlag(6, out twoStopBits, name: "STOPLEN")
                .WithReservedBits(7, 2)
                .WithFlag(9, name: "CTSEN")
                .WithReservedBits(10, 1)
                .WithFlag(11, name: "SYNCEN")
                .WithFlag(12, name: "CLKPOL")
                .WithReservedBits(13, 1)
                .WithFlag(14, name: "SYNCMST")
                .WithFlag(15, out loopback, name: "LOOP")
                .WithReservedBits(16, 16)
                .WithWriteCallback((_, __) => UpdateInterrupt());
            RegistersCollection.DefineRegister((long)Registers.Control)
                .WithReservedBits(0, 1)
                .WithFlag(1, name: "TXBRKEN")
                .WithFlag(2, name: "ADDRDET")
                .WithReservedBits(3, 3)
                .WithFlag(6, out transmitDisable, name: "TXDIS")
                .WithReservedBits(7, 1)
                .WithFlag(8, name: "CC")
                .WithFlag(9, name: "CLRCCONRX")
                .WithReservedBits(10, 22)
                .WithWriteCallback((_, __) => UpdateInterrupt());
            RegistersCollection.DefineRegister((long)Registers.Status)
                .WithValueField(0, 32, valueProviderCallback: _ => Status, writeCallback: (_, val) =>
                {
                    latchedFlags &= ~((uint)val & LatchedMask);
                    UpdateInterrupt();
                }, name: "STAT");
            RegistersCollection.DefineRegister((long)Registers.InterruptEnableSet)
                .WithValueField(0, 32, out interruptEnable, writeCallback: (previous, val) =>
                {
                    interruptEnable.Value = previous | val;
                    UpdateInterrupt();
                }, name: "INTENSET");
            RegistersCollection.DefineRegister((long)Registers.InterruptEnableClear)
                .WithValueField(0, 32, FieldMode.Write, writeCallback: (_, val) =>
                {
                    interruptEnable.Value &= ~val;
                    UpdateInterrupt();
                }, name: "INTENCLR");
            RegistersCollection.DefineRegister((long)Registers.ReceiveData)
                .WithValueField(0, 9, FieldMode.Read, valueProviderCallback: _ => ReadCharacter(), name: "RXDAT")
                .WithReservedBits(9, 23);
            RegistersCollection.DefineRegister((long)Registers.ReceiveDataStatus)
                .WithValueField(0, 9, FieldMode.Read, valueProviderCallback: _ => ReadCharacter(), name: "RXDAT")
                .WithReservedBits(9, 4)
                .WithFlag(13, FieldMode.Read, valueProviderCallback: _ => false, name: "FRAMERR")
                .WithFlag(14, FieldMode.Read, valueProviderCallback: _ => false, name: "PARITYERR")
                .WithFlag(15, FieldMode.Read, valueProviderCallback: _ => false, name: "RXNOISE")
                .WithReservedBits(16, 16);
            RegistersCollection.DefineRegister((long)Registers.TransmitData)
                .WithValueField(0, 9, writeCallback: (_, val) => Transmit((byte)val), valueProviderCallback: _ => 0, name: "TXDAT")
                .WithReservedBits(9, 23);
            RegistersCollection.DefineRegister((long)Registers.BaudRate)
                .WithValueField(0, 16, out baudDivider, name: "BRGVAL")
                .WithReservedBits(16, 16);
            RegistersCollection.DefineRegister((long)Registers.InterruptStatus)
                .WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => Status & (uint)interruptEnable.Value, name: "INTSTAT");
        }

        private uint ReadCharacter()
        {
            if(!TryGetCharacter(out var character))
            {
                this.Log(LogLevel.Debug, "Read from an empty receiver");
            }
            UpdateInterrupt();
            return character;
        }

        private uint latchedFlags;

        private IFlagRegisterField enable;
        private IValueRegisterField paritySelect;
        private IFlagRegisterField twoStopBits;
        private IFlagRegisterField loopback;
        private IFlagRegisterField transmitDisable;
        private IValueRegisterField interruptEnable;
        private IValueRegisterField baudDivider;

        private readonly LPC8xx_SYSCON syscon;

        // OVERRUNINT, DELTARXBRK, START, FRAMERRINT, PARITYERRINT, RXNOISEINT, DELTACTS
        private const uint LatchedMask = 0x0000F920;

        private enum Registers
        {
            Configuration = 0x00,
            Control = 0x04,
            Status = 0x08,
            InterruptEnableSet = 0x0C,
            InterruptEnableClear = 0x10,
            ReceiveData = 0x14,
            ReceiveDataStatus = 0x18,
            TransmitData = 0x1C,
            BaudRate = 0x20,
            InterruptStatus = 0x24,
        }
    }
}
