//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>
    /// dsPIC30F UART: UxMODE, UxSTA, UxTXREG, UxRXREG, UxBRG (U1 at 0x020C, U2 at 0x0216).
    /// Characters are sent as soon as they are written (TRMT stays set); the receiver has the
    /// 4-character FIFO with URXISEL interrupt levels and OERR. Baud rate = Fcy / (16 (BRG + 1)).
    /// IRQ outputs: RxIRQ, TxIRQ.
    /// </summary>
    public class dsPIC30_UART : UARTBase, IWordPeripheral, IBytePeripheral, IKnownSize
    {
        public dsPIC30_UART(IMachine machine, ulong frequency = 30000000) : base(machine)
        {
            this.frequency = frequency;
            RxIRQ = new GPIO();
            TxIRQ = new GPIO();
            Reset();
        }

        public GPIO RxIRQ { get; }
        public GPIO TxIRQ { get; }
        public long Size => 0x0A;

        public override Bits StopBits => (mode & 1) != 0 ? Bits.Two : Bits.One;

        public override Parity ParityBit
        {
            get
            {
                switch((mode >> 1) & 3)
                {
                case 1: return Parity.Even;
                case 2: return Parity.Odd;
                default: return Parity.None;
                }
            }
        }

        public override uint BaudRate => (uint)(frequency / (16UL * (brg + 1UL)));

        public override void Reset()
        {
            base.Reset();
            mode = 0;
            sta = 0x0110;
            brg = 0;
            rx.Clear();
            RxIRQ.Unset();
            TxIRQ.Unset();
        }

        public ushort ReadWord(long offset) => Read(offset & ~1L);
        public void WriteWord(long offset, ushort value) => Write(offset & ~1L, value, 0xFFFF);
        public byte ReadByte(long offset) => (byte)(Read(offset & ~1L) >> (int)(8 * (offset & 1)));
        public void WriteByte(long offset, byte value)
        {
            var shift = (int)(8 * (offset & 1));
            Write(offset & ~1L, (ushort)(value << shift), (ushort)(0xFF << shift));
        }

        protected override bool IsReceiveEnabled => (mode & 0x8000) != 0;

        protected override void CharWritten()
        {
            while(TryGetCharacter(out var c))
            {
                Receive(c);
            }
        }

        protected override void QueueEmptied()
        {
        }

        private void Receive(byte c)
        {
            if(rx.Count >= 4)
            {
                sta |= 0x0002;          // OERR: the character is lost
                return;
            }
            rx.Enqueue(c);
            RxInterrupt();
        }

        private void RxInterrupt()
        {
            var level = (sta >> 6) & 3;
            var n = rx.Count;
            if(level < 2 || (level == 2 && n >= 3) || (level == 3 && n >= 4))
            {
                RxIRQ.Blink();
            }
        }

        private ushort Read(long offset)
        {
            switch(offset)
            {
            case 0: return mode;
            case 2:
                return (ushort)((sta & ~0x0201) | (rx.Count > 0 ? 1 : 0) | 0x0100 | 0x0010);   // TRMT, RIDLE; UTXBF never set
            case 4: return 0;
            case 6:
                if(rx.Count == 0)
                {
                    return 0;
                }
                var c = rx.Dequeue();
                if(rx.Count > 0 && ((sta >> 6) & 3) < 2)
                {
                    RxIRQ.Blink();
                }
                return c;
            case 8: return brg;
            default: return 0;
            }
        }

        private void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0:
            {
                var was = mode;
                mode = (ushort)(((mode & ~mask) | (value & mask)) & 0xA4E7);
                if((was & 0x8000) != 0 && (mode & 0x8000) == 0)
                {
                    rx.Clear();
                    sta &= 0x00E0 | 0x8000;
                }
                break;
            }
            case 2:
            {
                var was = sta;
                var writable = (ushort)0x8CE2;  // UTXISEL, UTXBRK, UTXEN, URXISEL, ADDEN, OERR (clear only)
                var nv = (ushort)((sta & ~(mask & writable)) | (value & mask & writable));
                if((sta & 0x0002) != 0 && (value & mask & 0x0002) != 0)
                {
                    nv |= 0x0002;          // OERR can only be cleared
                }
                sta = nv;
                if((was & 0x0400) == 0 && (sta & 0x0400) != 0 && (mode & 0x8000) != 0)
                {
                    TxIRQ.Blink();         // transmit buffer empty
                }
                break;
            }
            case 4:
                if((mode & 0x8000) == 0 || (sta & 0x0400) == 0)
                {
                    this.Log(LogLevel.Debug, "TX write with UART or transmitter disabled");
                    break;
                }
                var ch = (byte)(value & mask);
                if((mode & 0x0040) != 0)
                {
                    Receive(ch);           // LPBACK
                }
                else
                {
                    TransmitCharacter(ch);
                }
                TxIRQ.Blink();
                break;
            case 8: brg = (ushort)((brg & ~mask) | (value & mask)); break;
            }
        }

        private ushort mode, sta, brg;
        private readonly Queue<byte> rx = new Queue<byte>();
        private readonly ulong frequency;
    }
}
