//
// Copyright (c) 2010-2026 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Peripherals.Timers;

namespace Antmicro.Renode.Peripherals.UART
{
    // USART of the MSP430x1xx and MSP430x4xx (SLAU049 chapters 13 and 14): UART or SPI master, eight byte registers.
    // Its enable and flag bits live in the shared special function registers: IE1/IFG1 bits 6 (RX) and 7 (TX) for USART0,
    // IE2/IFG2 bits 4 and 5 for USART1. IE1/IFG1 also hold the watchdog's bits, which are passed on to `watchdog`.
    public class MSP430_USART : NullRegistrationPointPeripheralContainer<ISPIPeripheral>, IUART, IBytePeripheral, IKnownSize
    {
        public MSP430_USART(IMachine machine, int rxBit = 6, int txBit = 7, MSP430F2XXX_Watchdog watchdog = null) : base(machine)
        {
            if(rxBit < 0 || rxBit > 7 || txBit < 0 || txBit > 7 || rxBit == txBit)
            {
                throw new Exceptions.ConstructionException("rxBit and txBit have to be two different bits of a byte");
            }
            rxMask = (byte)(1 << rxBit);
            txMask = (byte)(1 << txBit);
            this.watchdog = watchdog;
            Reset();
        }

        public override void Reset()
        {
            Array.Clear(registers, 0, registers.Length);
            registers[Control] = SoftwareReset;
            registers[TransmitControl] = TransmitterEmpty;
            enable = 0;
            flags = txMask;
            received.Clear();
            UpdateInterrupts();
        }

        public byte ReadByte(long offset)
        {
            if(offset == ReceiveBuffer)
            {
                var value = received.Count > 0 ? received.Dequeue() : registers[ReceiveBuffer];
                registers[ReceiveBuffer] = value;
                SetFlag(rxMask, received.Count > 0);
                return value;
            }
            return registers[offset];
        }

        public void WriteByte(long offset, byte value)
        {
            switch(offset)
            {
            case ReceiveBuffer:
                return;
            case TransmitControl:
                registers[offset] = (byte)((value & ~TransmitterEmpty) | TransmitterEmpty);
                return;
            case Control:
                registers[offset] = value;
                if((value & SoftwareReset) != 0)
                {
                    received.Clear();
                    enable &= (byte)~(rxMask | txMask);
                    flags = (byte)((flags & ~rxMask) | txMask);
                    UpdateInterrupts();
                }
                return;
            case TransmitBuffer:
                registers[offset] = value;
                if((registers[Control] & SoftwareReset) != 0)
                {
                    this.Log(LogLevel.Warning, "Byte 0x{0:X} written while the module is held in reset", value);
                    return;
                }
                Transmit(value);
                return;
            default:
                registers[offset] = value;
                return;
            }
        }

        public void WriteChar(byte value)
        {
            if((registers[Control] & (SoftwareReset | Synchronous)) != 0)
            {
                this.Log(LogLevel.Warning, "Byte 0x{0:X} received while the UART is off", value);
                return;
            }
            received.Enqueue(value);
            SetFlag(rxMask, true);
        }

        [ConnectionRegion("interruptEnable")]
        public byte ReadInterruptEnable(long _)
        {
            return (byte)(enable | (watchdog?.ReadByteFromInterruptEnable(0) ?? 0));
        }

        [ConnectionRegion("interruptEnable")]
        public void WriteInterruptEnable(long _, byte value)
        {
            enable = (byte)(value & (rxMask | txMask));
            watchdog?.WriteByteToInterruptEnable(0, (byte)(value & ~(rxMask | txMask)));
            UpdateInterrupts();
        }

        [ConnectionRegion("interruptStatus")]
        public byte ReadInterruptStatus(long _)
        {
            return (byte)(flags | (watchdog?.ReadByteFromInterruptStatus(0) ?? 0));
        }

        [ConnectionRegion("interruptStatus")]
        public void WriteInterruptStatus(long _, byte value)
        {
            flags = (byte)(value & (rxMask | txMask));
            watchdog?.WriteByteToInterruptStatus(0, (byte)(value & ~(rxMask | txMask)));
            UpdateInterrupts();
        }

        [ConnectionRegion("moduleEnable")]
        public byte ReadModuleEnable(long _)
        {
            return moduleEnable;
        }

        [ConnectionRegion("moduleEnable")]
        public void WriteModuleEnable(long _, byte value)
        {
            moduleEnable = value;
        }

        public long Size => 0x8;

        public GPIO RxInterrupt { get; } = new GPIO();

        public GPIO TxInterrupt { get; } = new GPIO();

        public Bits StopBits => (registers[Control] & 0x20) != 0 ? Bits.Two : Bits.One;

        public Parity ParityBit => (registers[Control] & 0x80) == 0 ? Parity.None : (registers[Control] & 0x40) != 0 ? Parity.Even : Parity.Odd;

        public uint BaudRate => 0;         // the clock it divides is not known here

        public event Action<byte> CharReceived;

        private void Transmit(byte value)
        {
            if((registers[Control] & Synchronous) != 0)
            {
                if(RegisteredPeripheral == null)
                {
                    this.Log(LogLevel.Warning, "SPI byte 0x{0:X} sent, but nothing is connected", value);
                }
                received.Clear();          // one byte deep in SPI mode
                received.Enqueue(RegisteredPeripheral?.Transmit(value) ?? 0xFF);
                SetFlag(rxMask, true);
            }
            else
            {
                CharReceived?.Invoke(value);
            }
            // The buffer moves to the shift register at once: for a short time it is full, then ready again.
            SetFlag(txMask, false);
            SetFlag(txMask, true);
        }

        private void SetFlag(byte mask, bool state)
        {
            flags = (byte)(state ? flags | mask : flags & ~mask);
            UpdateInterrupts();
        }

        private void UpdateInterrupts()
        {
            RxInterrupt.Set((flags & enable & rxMask) != 0);
            TxInterrupt.Set((flags & enable & txMask) != 0);
        }

        private byte enable;
        private byte flags;
        private byte moduleEnable;

        private readonly byte rxMask;
        private readonly byte txMask;
        private readonly MSP430F2XXX_Watchdog watchdog;
        private readonly byte[] registers = new byte[8];
        private readonly Queue<byte> received = new Queue<byte>();

        private const int Control = 0;             // UxCTL
        private const int TransmitControl = 1;     // UxTCTL
        private const int ReceiveBuffer = 6;       // UxRXBUF; 2-5 are UxRCTL, UxMCTL, UxBR0, UxBR1
        private const int TransmitBuffer = 7;      // UxTXBUF

        private const byte SoftwareReset = 0x01;
        private const byte Synchronous = 0x04;
        private const byte TransmitterEmpty = 0x01;
    }
}
