//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.AVR
{
    /// <summary>
    /// Classic megaAVR USART in asynchronous mode: UCSRnA (+0), UCSRnB (+1), UCSRnC (+2), UBRRnL (+4),
    /// UBRRnH (+5), UDRn (+6). Frames take their real time on the line (start, data, parity, stop bits at the
    /// UBRR baud rate): a byte written to UDRn reaches the terminal when its last stop bit is sent, received
    /// bytes arrive one frame time apart into the two-level receive FIFO (DOR on overrun). Received bytes
    /// wait while the receiver is disabled. GPIO outputs: 0 RX complete, 1 data register empty, 2 TX complete.
    /// </summary>
    public class AVR_USART : IBytePeripheral, IKnownSize, IUART, INumberedGPIOOutput, IAVRInterruptAcknowledge
    {
        public AVR_USART(IMachine machine, long frequency = 16000000, int rxVector = -1, int udreVector = -1, int txVector = -1)
        {
            this.frequency = frequency;
            vectors = new[] { rxVector, udreVector, txVector };
            txClock = new AVR_CycleClock(machine, this, frequency, "tx");
            rxClock = new AVR_CycleClock(machine, this, frequency, "rx");
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 3; i++)
            {
                c[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            Reset();
        }

        public long Size => 7;

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        [field: Transient]
        public event Action<byte> CharReceived;

        public uint BaudRate
        {
            get
            {
                var div = (ucsra & 0x02) != 0 ? 8u : 16u;
                return (uint)(frequency / (div * (ubrr + 1)));
            }
        }

        public Bits StopBits => (ucsrc & 0x08) != 0 ? Bits.Two : Bits.One;

        public Parity ParityBit
        {
            get
            {
                switch((ucsrc >> 4) & 3)
                {
                case 2: return Parity.Even;
                case 3: return Parity.Odd;
                default: return Parity.None;
                }
            }
        }

        public void Reset()
        {
            txClock.Reset();
            rxClock.Reset();
            ucsra = 0x20;
            ucsrb = 0;
            ucsrc = 0x06;
            ubrr = 0;
            txShifting = false;
            txBufferFull = false;
            rxFifo.Clear();
            rxPending.Clear();
            UpdateInterrupts();
        }

        public void WriteChar(byte value)
        {
            rxPending.Enqueue(value);
            StartReceive();
        }

        public byte ReadByte(long offset)
        {
            switch(offset)
            {
            case 0: return ucsra;
            case 1: return (byte)((ucsrb & 0xFD) | (rxNinth ? 0x02 : 0));
            case 2: return ucsrc;
            case 4: return (byte)ubrr;
            case 5: return (byte)(ubrr >> 8);
            case 6:
            {
                if(rxFifo.Count == 0)
                {
                    return lastRead;
                }
                lastRead = rxFifo.Dequeue();
                if(rxFifo.Count == 0)
                {
                    ucsra &= unchecked((byte)~0x80);  // RXC
                }
                ucsra &= unchecked((byte)~0x08);      // DOR is cleared by reading UDR
                UpdateInterrupts();
                StartReceive();
                return lastRead;
            }
            default: return 0;
            }
        }

        public void WriteByte(long offset, byte value)
        {
            switch(offset)
            {
            case 0:
                ucsra = (byte)((ucsra & 0xBC) | (value & 0x03));
                if((value & 0x40) != 0)
                {
                    ucsra &= unchecked((byte)~0x40);  // TXC: write 1 to clear
                }
                break;
            case 1:
                ucsrb = value;
                if((value & 0x10) == 0)
                {
                    rxFifo.Clear();
                    ucsra &= unchecked((byte)~0x80);
                }
                StartReceive();
                break;
            case 2: ucsrc = value; break;
            case 4: ubrr = (ushort)((ubrr & 0x0F00) | value); break;
            case 5: ubrr = (ushort)((ubrr & 0x00FF) | ((value & 0x0F) << 8)); break;
            case 6: Transmit(value); break;
            default: break;
            }
            UpdateInterrupts();
        }

        public void InterruptAcknowledged(int vector)
        {
            if(vectors[2] >= 0 && vector == vectors[2])
            {
                ucsra &= unchecked((byte)~0x40);
                UpdateInterrupts();
            }
        }

        private ulong FrameCycles
        {
            get
            {
                var div = (ucsra & 0x02) != 0 ? 8UL : 16UL;
                var dataBits = 5 + ((ucsrc >> 1) & 3) + ((ucsrb & 0x04) != 0 ? 4 : 0);
                if(dataBits > 9)
                {
                    dataBits = 9;
                }
                var frameBits = 1 + dataBits + (((ucsrc >> 4) & 3) != 0 ? 1 : 0) + ((ucsrc & 0x08) != 0 ? 2 : 1);
                return (ulong)frameBits * div * (ulong)(ubrr + 1);
            }
        }

        private void Transmit(byte value)
        {
            if((ucsrb & 0x08) == 0)
            {
                return;     // TXEN clear
            }
            if(!txShifting)
            {
                txShift = value;
                txShifting = true;
                txClock.Schedule(FrameCycles, OnTxDone);
            }
            else
            {
                txBuffer = value;
                txBufferFull = true;
                ucsra &= unchecked((byte)~0x20);      // UDRE
            }
        }

        private void OnTxDone()
        {
            CharReceived?.Invoke(txShift);
            if(txBufferFull)
            {
                txShift = txBuffer;
                txBufferFull = false;
                ucsra |= 0x20;
                txClock.Schedule(FrameCycles, OnTxDone);
            }
            else
            {
                txShifting = false;
                ucsra |= 0x40;      // TXC
            }
            UpdateInterrupts();
        }

        private void StartReceive()
        {
            if(rxClock.Pending || rxPending.Count == 0 || (ucsrb & 0x10) == 0)
            {
                return;
            }
            rxClock.Schedule(FrameCycles, OnRxDone);
        }

        private void OnRxDone()
        {
            if(rxPending.Count == 0 || (ucsrb & 0x10) == 0)
            {
                return;
            }
            var b = rxPending.Dequeue();
            if(rxFifo.Count >= 2)
            {
                ucsra |= 0x08;      // DOR: the byte in the shift register is lost
            }
            else
            {
                rxFifo.Enqueue(b);
                ucsra |= 0x80;      // RXC
            }
            UpdateInterrupts();
            StartReceive();
        }

        private void UpdateInterrupts()
        {
            Connections[0].Set((ucsra & 0x80) != 0 && (ucsrb & 0x80) != 0);
            Connections[1].Set((ucsra & 0x20) != 0 && (ucsrb & 0x20) != 0);
            Connections[2].Set((ucsra & 0x40) != 0 && (ucsrb & 0x40) != 0);
        }

        private readonly long frequency;
        private readonly int[] vectors;
        private readonly AVR_CycleClock txClock, rxClock;
        private readonly Queue<byte> rxFifo = new Queue<byte>();
        private readonly Queue<byte> rxPending = new Queue<byte>();
        private byte ucsra, ucsrb, ucsrc, txShift, txBuffer, lastRead;
        private ushort ubrr;
        private bool txShifting, txBufferFull, rxNinth;
    }
}
