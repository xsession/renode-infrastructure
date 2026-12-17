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
    /// dsPIC33C multiprotocol UART (U1 at 0x0238, U2 at 0x0260, U3 at 0x0F00): UxMODE (+0x00), UxMODEH (+0x02), UxSTA (+0x04),
    /// UxSTAH (+0x06), UxBRG (+0x08), UxBRGH (+0x0A), UxRXREG (+0x0C), UxTXREG (+0x10), UxP1-P3H, UxTXCHK, UxRXCHK, UxSCCON,
    /// UxSCINT, UxINT (+0x14-+0x24, stored). Registers and reset values from the device pack (DSPIC33CK256MP508.PIC) and the
    /// dsPIC33CK data sheet register descriptions.
    ///
    /// Asynchronous modes only (MOD 0000-0100: 8-bit, 7-bit, 8-bit + odd/even parity, 9-bit address mode); LIN, DMX, IrDA and
    /// smart card modes are stored, not run. FIFOs: 8 words each way. Transmit runs while UARTEN and UTXEN are set: each
    /// character takes its frame time (start, 7/8/9 data bits, 1/1.5/2 stop bits per STSEL) at the baud rate
    /// BCLKMOD = 0: baudclk / (16 (BRG + 1)), BRGH = 1: baudclk / (4 (BRG + 1)); BCLKMOD = 1 (fractional): baudclk / BRG
    /// (BRG = UxBRGH[3:0]:UxBRG); baudclk per BCLKSEL: 00 FP (Fcy), 10 FOSC (2 Fcy), 11 AFVCO/3 (taken as FOSC, not modelled).
    /// TRMT = shift register and FIFO empty, UTXBE = FIFO empty, UTXBF = FIFO full (a write then sets TXWRE and is lost).
    /// Transmit interrupt (TxIRQ, a pulse) when the FIFO has at least 8 - UTXISEL free words (000: empty ... 111: one
    /// free) after a character leaves it, and when UTXEN is set. Receive: URXBE/URXBF, interrupt (RxIRQ) when the FIFO holds
    /// at least URXISEL + 1 words; a ninth word sets OERR (error interrupt ErrIRQ when OERIE). <c>instantTransmit</c> sends
    /// at once. Writing 1 to UTXBE (URXBE) while UTXEN (URXEN) is 0 empties that FIFO.
    /// </summary>
    public class dsPIC33C_UART : UARTBase, IWordPeripheral, IBytePeripheral, IKnownSize
    {
        public dsPIC33C_UART(IMachine machine, IdsPIC_System system = null, ulong frequency = 4000000, bool instantTransmit = false)
            : base(machine)
        {
            this.system = system;
            this.frequency = frequency;
            this.instantTransmit = instantTransmit;
            RxIRQ = new GPIO();
            TxIRQ = new GPIO();
            ErrIRQ = new GPIO();
            shifter = new LimitTimer(machine.ClockSource, 1000000000, this, "uart-tx", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            shifter.LimitReached += CharacterSent;
            Reset();
        }

        public GPIO RxIRQ { get; }
        public GPIO TxIRQ { get; }
        public GPIO ErrIRQ { get; }
        public long Size => 0x28;

        public IdsPIC_System Pmd { get; set; }
        public int PmdBit { get; set; } = -1;

        public override Bits StopBits => ((modeh >> 4) & 3) == 0 ? Bits.One : ((modeh >> 4) & 3) == 1 ? Bits.OneAndAHalf : Bits.Two;

        public override Parity ParityBit
        {
            get
            {
                switch(mode & 0xF)
                {
                case 2: return Parity.Odd;
                case 3: return Parity.Even;
                default: return Parity.None;
                }
            }
        }

        public override uint BaudRate
        {
            get
            {
                var div = (ulong)brgValue;
                if((modeh & 0x0800) != 0)
                {
                    return (uint)(BaudClock / Math.Max(1UL, div));
                }
                return (uint)(BaudClock / (((mode & 0x0080) != 0 ? 4UL : 16UL) * (div + 1)));
            }
        }

        public override void Reset()
        {
            base.Reset();
            mode = 0;
            modeh = 0;
            sta = 0;
            stah = 0x0004;            // XON; TRMT, UTXBE, URXBE, RIDLE are computed
            brg = 0;
            brgh = 0;
            Array.Clear(other, 0, other.Length);
            rx.Clear();
            tx.Clear();
            shifting = false;
            shifter.Enabled = false;
        }

        public ushort ReadWord(long offset) => Disabled ? (ushort)0 : Read(offset & ~1L);

        public void WriteWord(long offset, ushort value)
        {
            if(!Disabled)
            {
                Write(offset & ~1L, value, 0xFFFF);
            }
        }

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

        protected override bool IsReceiveEnabled => Enabled && (mode & 0x0010) != 0;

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

        private bool Disabled => Pmd != null && PmdBit >= 0 && Pmd.ModuleDisabled(PmdBit);
        private bool Enabled => (mode & 0x8000) != 0;
        private bool TxEnabled => Enabled && (mode & 0x0020) != 0;
        private ulong Fcy => system?.CpuFrequency ?? frequency;
        private ulong BaudClock => ((modeh >> 9) & 3) == 0 ? Fcy : 2 * Fcy;
        private uint brgValue => (uint)(((brgh & 0xF) << 16) | brg);
        private bool Stopped
        {
            get
            {
                var power = system?.PowerState ?? dsPIC30_PowerState.Run;
                return (power == dsPIC30_PowerState.Sleep && (modeh & 0x8000) == 0) || (power == dsPIC30_PowerState.Idle && (mode & 0x2000) != 0);
            }
        }

        private void Receive(byte c)
        {
            if(Stopped)
            {
                if((mode & 0x1000) != 0)
                {
                    mode &= unchecked((ushort)~0x1000);       // WAKE: interrupt on the falling edge, cleared on the next rising one
                    RxIRQ.Blink();
                }
                return;
            }
            if((sta & 0x0002) != 0 && (modeh & 0x0080) == 0)
            {
                return;                                          // OERR stops reception until cleared (RUNOVF = 0)
            }
            if(rx.Count >= FifoDepth)
            {
                sta |= 0x0002;
                if((sta & 0x0200) != 0)
                {
                    ErrIRQ.Blink();
                }
                return;
            }
            rx.Enqueue((ushort)((mode & 0xF) == 1 ? c & 0x7F : c));
            if(rx.Count >= ((stah >> 8) & 7) + 1)
            {
                RxIRQ.Blink();
            }
        }

        private ushort Read(long offset)
        {
            switch(offset)
            {
            case 0x00: return mode;
            case 0x02: return modeh;
            case 0x04:
            {
                var s = (ushort)(sta & ~0x0080);
                if(!shifting && tx.Count == 0)
                {
                    s |= 0x0080;                                 // TRMT
                }
                return s;
            }
            case 0x06:
            {
                var s = (ushort)(stah & 0x77C4);
                if(rx.Count >= FifoDepth) { s |= 0x0001; }       // URXBF
                if(rx.Count == 0) { s |= 0x0002; }               // URXBE
                s |= 0x0008;                                     // RIDLE
                if(tx.Count >= FifoDepth) { s |= 0x0010; }       // UTXBF
                if(tx.Count == 0) { s |= 0x0020; }               // UTXBE
                return s;
            }
            case 0x08: return brg;
            case 0x0A: return brgh;
            case 0x0C:
                if(rx.Count == 0)
                {
                    return 0;
                }
                var c = rx.Dequeue();
                if(rx.Count >= ((stah >> 8) & 7) + 1)
                {
                    RxIRQ.Blink();
                }
                return (ushort)(c & 0xFF);
            case 0x10: return 0;
            default:
                return offset >= 0x14 && offset < 0x28 ? other[(offset - 0x14) / 2] : (ushort)0;
            }
        }

        private void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0x00:
            {
                var wasTx = TxEnabled;
                var wasOn = Enabled;
                mode = (ushort)(Merge(mode, value, mask) & 0xBBFF);
                if(wasOn && !Enabled)
                {
                    rx.Clear();                                  // UARTEN = 0 resets the FIFO pointers and counters
                    tx.Clear();
                    shifting = false;
                    shifter.Enabled = false;
                }
                if(!wasTx && TxEnabled)
                {
                    StartNext();
                    if(TxThresholdMet())
                    {
                        TxIRQ.Blink();
                    }
                }
                break;
            }
            case 0x02: modeh = (ushort)(Merge(modeh, value, mask) & 0x8FFF); break;
            case 0x04:
            {
                // TXMTIE..TXCIE are R/W; ABDOVF, CERIF, RXBKIF, OERR, TXCIF are cleared by software
                var v = Merge(sta, value, mask);
                sta = (ushort)((v & 0xFF00) | (sta & v & 0x0037) | (sta & 0x0048));
                break;
            }
            case 0x06:
            {
                var v = (ushort)(value & mask);
                if((v & 0x0020) != 0 && (mode & 0x0020) == 0)
                {
                    tx.Clear();
                }
                if((v & 0x0002) != 0 && (mode & 0x0010) == 0)
                {
                    rx.Clear();
                }
                var keep = (ushort)(Merge(stah, value, mask) & 0x77C4);
                stah = (ushort)((keep & ~0x0080) | (stah & keep & 0x0080));     // TXWRE: cleared by software only
                break;
            }
            case 0x08: brg = Merge(brg, value, mask); break;
            case 0x0A: brgh = (ushort)(Merge(brgh, value, mask) & 0x000F); break;
            case 0x10:
                if((mask & 0x00FF) == 0)
                {
                    break;
                }
                if(tx.Count >= FifoDepth)
                {
                    stah |= 0x0080;                              // TXWRE
                    break;
                }
                tx.Enqueue((byte)value);
                StartNext();
                break;
            default:
                if(offset >= 0x14 && offset < 0x28)
                {
                    other[(offset - 0x14) / 2] = Merge(other[(offset - 0x14) / 2], value, mask);
                }
                break;
            }
        }

        private bool TxThresholdMet() => FifoDepth - tx.Count >= FifoDepth - ((stah >> 12) & 7);

        private void StartNext()
        {
            if(shifting || tx.Count == 0 || !TxEnabled)
            {
                return;
            }
            var c = tx.Dequeue();
            if(instantTransmit)
            {
                TransmitCharacter(c);
                if(TxThresholdMet())
                {
                    TxIRQ.Blink();
                }
                StartNext();
                return;
            }
            shifting = true;
            current = c;
            var baud = Math.Max(1u, BaudRate);
            var dataBits = (mode & 0xF) == 1 ? 7 : (mode & 0xF) >= 2 && (mode & 0xF) <= 4 ? 9 : 8;
            var stopHalves = new[] { 2, 3, 4, 4 }[(modeh >> 4) & 3];
            var ns = (ulong)((1 + dataBits + stopHalves / 2.0) * 1e9 / baud);
            shifter.Enabled = false;
            shifter.Value = 0;
            shifter.Limit = Math.Max(1UL, ns);
            shifter.Enabled = true;
        }

        private void CharacterSent()
        {
            shifting = false;
            TransmitCharacter(current);
            if(TxThresholdMet())
            {
                TxIRQ.Blink();
            }
            StartNext();
        }

        private static ushort Merge(ushort old, ushort value, ushort mask) => (ushort)((old & ~mask) | (value & mask));

        private ushort mode, modeh, sta, stah, brg, brgh;
        private bool shifting;
        private byte current;
        private readonly ushort[] other = new ushort[10];
        private readonly Queue<ushort> rx = new Queue<ushort>();
        private readonly Queue<byte> tx = new Queue<byte>();
        private readonly LimitTimer shifter;
        private readonly IdsPIC_System system;
        private readonly ulong frequency;
        private readonly bool instantTransmit;

        private const int FifoDepth = 8;
    }
}
