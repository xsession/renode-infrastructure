//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Peripherals.UART;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>
    /// dsPIC30F UART: UxMODE, UxSTA, UxTXREG, UxRXREG, UxBRG (U1 at 0x020C, U2 at 0x0216).
    ///
    /// Transmit: a 4-character buffer (UTXBF when full) feeds the shift register; each character
    /// takes its frame time at the baud rate Fcy / (16 (BRG + 1)) (start, 8 or 9 data bits, parity,
    /// 1 or 2 stop bits per PDSEL/STSEL), TRMT is set when the shift register and buffer are empty.
    /// UTXISEL 0: interrupt each time a character moves into the shift register; 1: when that
    /// empties the buffer. Setting UTXEN raises the interrupt (buffer empty). <c>instantTransmit</c>
    /// sends at once instead.
    /// Receive: 4-character FIFO, URXISEL 0x/10/11 = every character / 3 / 4 characters, OERR on
    /// overflow (cleared by software, which also resumes reception), LPBACK. In Sleep the UART stops;
    /// with WAKE a received start bit raises the receive interrupt (wake-up). USIDL stops it in Idle.
    /// Renode characters are 8-bit: in 9-bit mode bit 8 reads 0 and ADDEN accepts nothing.
    /// IRQ outputs: RxIRQ, TxIRQ.
    /// </summary>
    public class dsPIC30_UART : UARTBase, IWordPeripheral, IBytePeripheral, IKnownSize
    {
        public dsPIC30_UART(IMachine machine, IdsPIC_System system = null, ulong frequency = 30000000, bool instantTransmit = false,
            bool family33f = false) : base(machine)
        {
            this.family33f = family33f;
            ErrIRQ = new GPIO();
            this.system = system;
            this.frequency = frequency;
            this.instantTransmit = instantTransmit;
            RxIRQ = new GPIO();
            TxIRQ = new GPIO();
            shifter = new LimitTimer(machine.ClockSource, 1000000000, this, "uart-tx", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            shifter.LimitReached += CharacterSent;
            Reset();
        }

        public GPIO RxIRQ { get; }
        public GPIO TxIRQ { get; }
        /// <summary>dsPIC33F UART error interrupt (overrun).</summary>
        public GPIO ErrIRQ { get; }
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

        public override uint BaudRate => (uint)(Fcy / ((family33f && (mode & 0x0008) != 0 ? 4UL : 16UL) * (brg + 1UL)));   // dsPIC33F BRGH

        public override void Reset()
        {
            base.Reset();
            mode = 0;
            sta = 0x0110;
            brg = 0;
            rx.Clear();
            tx.Clear();
            shifting = false;
            shifter.Enabled = false;
            RxIRQ.Unset();
            TxIRQ.Unset();
        }

        public IdsPIC_System Pmd { get; set; }
        public int PmdBit { get; set; } = -1;
        private bool Disabled => Pmd != null && PmdBit >= 0 && Pmd.ModuleDisabled(PmdBit);

        public ushort ReadWord(long offset) => Disabled ? (ushort)0 : Read(offset & ~1L);
        public void WriteWord(long offset, ushort value) { if(!Disabled) { Write(offset & ~1L, value, 0xFFFF); } }
        public byte ReadByte(long offset) => Disabled ? (byte)0 : (byte)(Read(offset & ~1L) >> (int)(8 * (offset & 1)));
        public void WriteByte(long offset, byte value)
        {
            if(Disabled)
            {
                return;
            }
            var shift = (int)(8 * (offset & 1));
            Write(offset & ~1L, (ushort)(value << shift), (ushort)(0xFF << shift));
        }

        protected override bool IsReceiveEnabled => Enabled;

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

        private bool Enabled => (mode & 0x8000) != 0;
        private ulong Fcy => system?.CpuFrequency ?? frequency;
        private dsPIC30_PowerState Power => system?.PowerState ?? dsPIC30_PowerState.Run;
        private bool Stopped => Power == dsPIC30_PowerState.Sleep || (Power == dsPIC30_PowerState.Idle && (mode & 0x2000) != 0);

        private void Receive(byte c)
        {
            if(Stopped)
            {
                if((mode & 0x0080) != 0 && Power == dsPIC30_PowerState.Sleep)
                {
                    mode &= unchecked((ushort)~0x0080);   // WAKE clears on the wake-up
                    RxIRQ.Blink();
                }
                return;
            }
            if(((mode >> 1) & 3) == 3 && (sta & 0x0020) != 0)
            {
                return;                // ADDEN: no address bit on 8-bit characters
            }
            if((sta & 0x0002) != 0)
            {
                return;                // OERR stops reception until cleared
            }
            if(rx.Count >= 4)
            {
                sta |= 0x0002;
                ErrIRQ.Blink();
                return;
            }
            rx.Enqueue(c);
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
            {
                ushort s = (ushort)(sta & ~0x0311);
                if(rx.Count > 0) { s |= 0x0001; }
                if(!shifting && tx.Count == 0) { s |= 0x0100; }         // TRMT
                if(tx.Count >= 4) { s |= 0x0200; }                       // UTXBF
                s |= 0x0010;                                              // RIDLE
                return s;
            }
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
                mode = (ushort)(((mode & ~mask) | (value & mask)) & (family33f ? 0xBBFF : 0xA4E7));
                if((was & 0x8000) != 0 && !Enabled)
                {
                    rx.Clear();
                    tx.Clear();
                    shifting = false;
                    shifter.Enabled = false;
                    sta &= 0x80E0;
                }
                break;
            }
            case 2:
            {
                var was = sta;
                var writable = (ushort)(family33f ? 0xECE0 : 0x8CE0);   // UTXISEL(1:0), UTXINV, UTXBRK, UTXEN, URXISEL, ADDEN
                var nv = (ushort)((sta & ~(mask & writable)) | (value & mask & writable));
                if((sta & 0x0002) != 0 && (mask & 0x0002) != 0 && (value & 0x0002) == 0)
                {
                    rx.Clear();                       // clearing OERR resets the receive FIFO
                }
                else
                {
                    nv |= (ushort)(sta & 0x0002);
                }
                sta = nv;
                if((was & 0x0400) == 0 && (sta & 0x0400) != 0 && Enabled)
                {
                    TxIRQ.Blink();
                }
                if((sta & 0x0400) == 0)
                {
                    tx.Clear();
                    shifting = false;
                    shifter.Enabled = false;
                }
                break;
            }
            case 4:
                if(!Enabled || (sta & 0x0400) == 0)
                {
                    this.Log(LogLevel.Debug, "TX write with UART or transmitter disabled");
                    break;
                }
                var ch = (byte)(value & mask);
                if(instantTransmit)
                {
                    Emit(ch);
                    TxIRQ.Blink();
                    break;
                }
                if(tx.Count >= 4)
                {
                    this.Log(LogLevel.Warning, "TX buffer overflow, character dropped");
                    break;
                }
                tx.Enqueue(ch);
                if(!shifting)
                {
                    LoadShifter();
                }
                break;
            case 8: brg = (ushort)((brg & ~mask) | (value & mask)); break;
            }
        }

        private void LoadShifter()
        {
            if(tx.Count == 0)
            {
                shifting = false;
                return;
            }
            shiftChar = tx.Dequeue();
            shifting = true;
            // dsPIC30F UTXISEL: 0 every move into the shift register, 1 when that empties the buffer.
            // dsPIC33F UTXISEL<1:0>: 00 every move, 10 when that empties the buffer, 01 when all is sent.
            var isel = family33f ? ((sta >> 14) & 2) | ((sta >> 13) & 1) : ((sta & 0x8000) != 0 ? 2 : 0);
            if(isel == 0 || (isel == 2 && tx.Count == 0))
            {
                TxIRQ.Blink();
            }
            var pdsel = (mode >> 1) & 3;
            var bits = 1 + (pdsel == 3 ? 9 : 8) + (pdsel == 1 || pdsel == 2 ? 1 : 0) + ((mode & 1) != 0 ? 2 : 1);
            var ns = (ulong)Math.Max(1, Math.Round(bits * 1e9 / Math.Max(1, BaudRate)));
            shifter.Enabled = false;
            shifter.Limit = ns;
            shifter.Value = 0;
            shifter.Enabled = true;
        }

        private void CharacterSent()
        {
            Emit(shiftChar);
            LoadShifter();
            if(!shifting && family33f && ((sta >> 13) & 3) == 1 && (sta & 0x8000) == 0)
            {
                TxIRQ.Blink();     // UTXISEL = 01: transmission complete
            }
        }

        private void Emit(byte ch)
        {
            if((mode & 0x0040) != 0)
            {
                Receive(ch);           // LPBACK
            }
            else
            {
                TransmitCharacter(ch);
            }
        }

        private ushort mode, sta, brg;
        private byte shiftChar;
        private bool shifting;
        private readonly Queue<byte> rx = new Queue<byte>();
        private readonly Queue<byte> tx = new Queue<byte>();
        private readonly LimitTimer shifter;
        private readonly IdsPIC_System system;
        private readonly ulong frequency;
        private readonly bool instantTransmit, family33f;
    }
}
