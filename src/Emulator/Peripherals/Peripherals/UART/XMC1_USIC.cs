//
// Copyright (c) 2010-2026 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.UART
{
    // One channel of the Infineon USIC (Universal Serial Interface Channel) in ASC (UART) mode, as on XMC1000 and XMC4000
    // (the channel register layout is the same in both families: XMC1100.h / XMC4500.h USIC_CH_TypeDef).
    // Modelled: KSCFG, FDR, BRG, INPR, SCTR, TCSR (TDV), PCR, CCR (MODE, event enables), PSR/PSCR (TBIF, TSIF, RIF, AIF, RSIF,
    // TXIDLE, RXIDLE), RBUFSR/RBUF/RBUFD (RDV0), FMR (MTDV, CRDV0, SIOx), TBUF[32], the transmit and receive FIFOs
    // (TBCTR, RBCTR, TRBPTR, TRBSR, TRBSCR, OUTR/OUTDR, IN[32]) with the standard buffer events (STBI, SRBI, LOF, STBTEN/SRBTEN)
    // and the six service request outputs SR0-SR5 the node pointers select (INPR, TBCTR.STBINP/ATBINP, RBCTR.SRBINP/ARBINP).
    // A USIC module's two channels share the module's SR lines: connect both channels' SRn to the same interrupt input
    // (the outputs are pulses). Data leaves at once: a word written to TBUF or IN is sent in the same step.
    // Not modelled: SSC (SPI), IIC and IIS protocols, the DX input selection, parity/stop-bit checking, the shared 64-word
    // FIFO RAM (each FIFO here has its own storage of SIZE words; DPTR is stored only), the bypass (BYP/BYPCR), the capture
    // mode timer, the receive buffer RBUF0/RBUF1 double buffer (RBUF shows the oldest word).
    public class XMC1_USIC : UARTBase, IDoubleWordPeripheral, IKnownSize, INumberedGPIOOutput
    {
        public XMC1_USIC(IMachine machine, ulong frequency = 32000000) : base(machine)
        {
            this.frequency = frequency;
            var gpios = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 6; i++)
            {
                gpios[i] = new GPIO();
            }
            Connections = gpios;
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            kscfg = fdr = brg = inpr = sctr = pcr = ccr = cmtr = tbctr = rbctr = byp = bypcr = 0;
            dxcr = new uint[6];
            tcsr = 0;
            psr = 0;
            rbuf = null;
            txFifo.Clear();
            rxFifo.Clear();
            stbi = srbi = arbi = tberi = rberi = false;
            tbuf0 = 0;
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public long Size => 0x200;

        public override Bits StopBits => ((pcr >> 1) & 1) == 1 ? Bits.Two : Bits.One;

        public override Parity ParityBit
        {
            get
            {
                switch((ccr >> 8) & 3)
                {
                case 2: return Parity.Even;
                case 3: return Parity.Odd;
                default: return Parity.None;
                }
            }
        }

        public override uint BaudRate
        {
            get
            {
                // FDR.DM 1 normal: fFD = f / (1024 - STEP); 2 fractional: fFD = f * STEP / 1024; BRG.PDIV and BRG.DCTQ divide further
                var step = fdr & 0x3FF;
                double fd;
                switch((fdr >> 14) & 3)
                {
                case 1: fd = frequency / (double)(1024 - step); break;
                case 2: fd = frequency * step / 1024.0; break;
                default: return 0;
                }
                var pdiv = ((brg >> 16) & 0x3FF) + 1;
                var dctq = ((brg >> 10) & 0x1F) + 1;
                return (uint)Math.Round(fd / pdiv / dctq);
            }
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset >= 0x80 && offset < 0x100)
            {
                return tbuf0;
            }
            if(offset >= 0x180 && offset < 0x200)
            {
                return 0; // IN[] is write-only
            }
            switch((Register)offset)
            {
            case Register.CCFG:
                return 0xF; // SSC, ASC, IIC, IIS available
            case Register.ModuleID:
                return 0x00AAC000; // USIC module ID (module number 0xAA, 32-bit); read at USIC0_BASE = channel 0 + 8
            case Register.KSCFG: return kscfg;
            case Register.FDR: return fdr;
            case Register.BRG: return brg;
            case Register.INPR: return inpr;
            case Register.DX0CR: case Register.DX1CR: case Register.DX2CR:
            case Register.DX3CR: case Register.DX4CR: case Register.DX5CR:
                return dxcr[(offset - (long)Register.DX0CR) / 4];
            case Register.SCTR: return sctr;
            case Register.TCSR: return tcsr;
            case Register.PCR: return pcr;
            case Register.CCR: return ccr;
            case Register.CMTR: return cmtr;
            case Register.PSR: return psr | 0x3; // TXIDLE and RXIDLE: the line is idle between steps
            case Register.RBUFSR:
            case Register.RBUF01SR:
                return RbufStatus();
            case Register.RBUF:
                return ReadRbuf(true);
            case Register.RBUFD:
            case Register.RBUF0:
                return ReadRbuf(false);
            case Register.BYP: return byp;
            case Register.BYPCR: return bypcr;
            case Register.TBCTR: return tbctr;
            case Register.RBCTR: return rbctr;
            case Register.TRBPTR: return 0;
            case Register.TRBSR: return TrbStatus();
            case Register.OUTR: return ReadOutr(true);
            case Register.OUTDR: return ReadOutr(false);
            default:
                this.Log(LogLevel.Noisy, "Read from unhandled offset 0x{0:X}", offset);
                return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset >= 0x80 && offset < 0x100)
            {
                // TBUF[n]: the index only carries control information for SSC/IIC; in ASC each one is a data word
                tbuf0 = value & 0xFFFF;
                tcsr |= TCSR_TDV;
                Transmit();
                return;
            }
            if(offset >= 0x180 && offset < 0x200)
            {
                PutTxFifo(value & 0xFFFF);
                return;
            }
            switch((Register)offset)
            {
            case Register.KSCFG:
                // MODEN is written only with BPMODEN, NOMCFG only with BPNOM, SUMCFG only with BPSUM
                if((value & 0x2) != 0) { kscfg = (kscfg & ~1u) | (value & 1u); }
                if((value & 0x80) != 0) { kscfg = (kscfg & ~0x30u) | (value & 0x30u); }
                if((value & 0x800) != 0) { kscfg = (kscfg & ~0x300u) | (value & 0x300u); }
                break;
            case Register.FDR: fdr = value & 0xC3FF; break;
            case Register.BRG: brg = value; break;
            case Register.INPR: inpr = value & 0x77777; break;
            case Register.DX0CR: case Register.DX1CR: case Register.DX2CR:
            case Register.DX3CR: case Register.DX4CR: case Register.DX5CR:
                dxcr[(offset - (long)Register.DX0CR) / 4] = value;
                break;
            case Register.SCTR: sctr = value; break;
            case Register.TCSR: tcsr = (tcsr & TCSR_TDV) | (value & ~TCSR_TDV & 0x1F00FF7Fu); break;
            case Register.PCR: pcr = value; break;
            case Register.CCR:
                var oldMode = ccr & 0xF;
                ccr = value & 0x1FF4F;
                if(oldMode != (ccr & 0xF))
                {
                    this.Log(LogLevel.Debug, "mode {0}", ccr & 0xF);
                    if((ccr & 0xF) == 2)
                    {
                        Transmit(); // a word waiting in TBUF or the FIFO starts now
                        PullReceived();
                    }
                }
                break;
            case Register.CMTR: cmtr = value & 0x3FF; break;
            case Register.PSR: psr = value & 0x1FFFC; break;
            case Register.PSCR: psr &= ~value; break;
            case Register.FMR:
                if((value & 0x3) == 1) { tcsr &= ~TCSR_TDV; }
                if((value & 0x3) == 2) { tcsr |= TCSR_TDV; Transmit(); }
                if((value & (1u << 14)) != 0 && rbuf != null) { rbuf = null; PullReceived(); }
                for(var i = 0; i < 6; i++)
                {
                    if((value & (1u << (16 + i))) != 0)
                    {
                        Pulse(i);
                    }
                }
                break;
            case Register.BYP: byp = value & 0xFFFF; break;
            case Register.BYPCR: bypcr = value; break;
            case Register.TBCTR:
                {
                    var oldSize = TxSize;
                    tbctr = value & 0xD73FFF3Fu;
                    if(TxSize != oldSize) { txFifo.Clear(); }
                    Transmit();
                }
                break;
            case Register.RBCTR:
                {
                    var oldSize = RxSize;
                    rbctr = value & 0xFFFFFF3Fu;
                    if(RxSize != oldSize) { rxFifo.Clear(); }
                    PullReceived();
                }
                break;
            case Register.TRBSCR:
                if((value & 1) != 0) { srbi = false; }
                if((value & 2) != 0) { rberi = false; }
                if((value & 4) != 0) { arbi = false; }
                if((value & 0x100) != 0) { stbi = false; }
                if((value & 0x200) != 0) { tberi = false; }
                if((value & 0x400) != 0) { tcsr &= ~TCSR_TDV; }
                if((value & 0x4000) != 0) { rxFifo.Clear(); PullReceived(); }
                if((value & 0x8000) != 0) { txFifo.Clear(); }
                break;
            default:
                this.Log(LogLevel.Noisy, "Write 0x{0:X} to unhandled offset 0x{1:X}", value, offset);
                break;
            }
        }

        protected override void CharWritten()
        {
            PullReceived();
        }

        protected override void QueueEmptied()
        {
        }

        private bool AscRunning => (kscfg & 1) != 0 && (ccr & 0xF) == 2;

        private int TxSize => FifoWords((tbctr >> 24) & 7);

        private int RxSize => FifoWords((rbctr >> 24) & 7);

        private static int FifoWords(uint code)
        {
            return code == 0 || code > 6 ? 0 : 1 << (int)code;
        }

        private void PutTxFifo(uint word)
        {
            if(TxSize == 0)
            {
                this.Log(LogLevel.Warning, "IN[] written while the transmit FIFO is off");
                return;
            }
            if(txFifo.Count >= TxSize)
            {
                tberi = true; // transmit buffer error: written while full
                if((tbctr & (1u << 31)) != 0)
                {
                    Pulse((int)((tbctr >> 19) & 7));
                }
                return;
            }
            txFifo.Enqueue(word);
            Transmit();
        }

        private void Transmit()
        {
            if(!AscRunning)
            {
                return;
            }
            // the FIFO, when on, feeds TBUF; TBUF goes to the shift register at once
            while(true)
            {
                if((tcsr & TCSR_TDV) == 0 && TxSize > 0 && txFifo.Count > 0 && ((tcsr >> 10) & 3) != 0)
                {
                    var before = txFifo.Count;
                    tbuf0 = txFifo.Dequeue();
                    tcsr |= TCSR_TDV;
                    StandardTransmitEvent(before, txFifo.Count);
                }
                if((tcsr & TCSR_TDV) == 0 || ((tcsr >> 10) & 3) == 0)
                {
                    return;
                }
                // TDEN 1: a valid TBUF word is sent; 2/3 wait for the DX2 input level, which is taken as active
                tcsr &= ~TCSR_TDV;
                // TBIF: TBUF was moved to the shift register
                SetFlag(PSR_TBIF, CCR_TBIEN, (int)((inpr >> 4) & 7));
                TransmitCharacter((byte)(tbuf0 & DataMask()));
                // TSIF: the frame (with its stop bits) has left the shift register
                SetFlag(PSR_TSIF, CCR_TSIEN, (int)(inpr & 7));
            }
        }

        private void StandardTransmitEvent(int before, int after)
        {
            var limit = (int)((tbctr >> 8) & 0x3F);
            var lof = (tbctr & (1u << 28)) != 0;
            var trigger = (tbctr & (1u << 15)) != 0;
            // LOF 0: event when the level falls from LIMIT; LOF 1: when it rises above LIMIT (not by transmission)
            var hit = !lof && ((before == limit && after < limit) || (trigger && after < limit));
            if(hit)
            {
                stbi = true;
                if((tbctr & (1u << 30)) != 0)
                {
                    Pulse((int)((tbctr >> 16) & 7));
                }
            }
        }

        private void PullReceived()
        {
            if(!AscRunning)
            {
                return;
            }
            byte c;
            if(RxSize > 0)
            {
                while(rxFifo.Count < RxSize && TryGetCharacter(out c))
                {
                    var before = rxFifo.Count;
                    rxFifo.Enqueue(c);
                    ReceiveEvents(before, rxFifo.Count, true);
                }
                return;
            }
            if(rbuf == null && TryGetCharacter(out c))
            {
                rbuf = c;
                ReceiveEvents(0, 1, false);
            }
        }

        private void ReceiveEvents(int before, int after, bool fifo)
        {
            // RSIF (receiver start) and RIF (standard receive) for every word; with the FIFO on, the received word goes to it
            SetFlag(PSR_RSIF, CCR_RSIEN, (int)((inpr >> 8) & 7));
            SetFlag(PSR_RIF, CCR_RIEN, (int)((inpr >> 8) & 7));
            if(!fifo)
            {
                return;
            }
            var limit = (int)((rbctr >> 8) & 0x3F);
            var lof = (rbctr & (1u << 28)) != 0;
            var trigger = (rbctr & (1u << 15)) != 0;
            var hit = lof ? (before == limit && after > limit) || (trigger && after > limit)
                          : false;
            if(hit)
            {
                srbi = true;
                if((rbctr & (1u << 30)) != 0)
                {
                    Pulse((int)((rbctr >> 16) & 7));
                }
            }
        }

        private void SetFlag(uint flag, uint enable, int node)
        {
            psr |= flag;
            if((ccr & enable) != 0)
            {
                Pulse(node);
            }
        }

        private void Pulse(int node)
        {
            if(node >= 0 && node < 6)
            {
                Connections[node].Blink();
            }
        }

        private uint DataMask()
        {
            var wle = (sctr >> 24) & 0xF;
            return (1u << (int)(wle + 1)) - 1;
        }

        private uint RbufStatus()
        {
            var wlen = (sctr >> 24) & 0xF;
            return rbuf != null ? (wlen | (1u << 13) | (1u << 15)) : wlen;
        }

        private uint ReadRbuf(bool consume)
        {
            if(rbuf == null)
            {
                return 0;
            }
            var v = (uint)rbuf.Value;
            if(consume)
            {
                rbuf = null;
                PullReceived();
            }
            return v;
        }

        private uint ReadOutr(bool consume)
        {
            if(rxFifo.Count == 0)
            {
                return 0;
            }
            var v = consume ? rxFifo.Dequeue() : rxFifo.Peek();
            if(consume)
            {
                PullReceived();
            }
            return v;
        }

        private uint TrbStatus()
        {
            uint v = 0;
            if(srbi) v |= 1;
            if(rberi) v |= 2;
            if(arbi) v |= 4;
            if(rxFifo.Count == 0) v |= 1u << 3;
            if(RxSize > 0 && rxFifo.Count >= RxSize) v |= 1u << 4;
            if(stbi) v |= 1u << 8;
            if(tberi) v |= 1u << 9;
            if(txFifo.Count == 0) v |= 1u << 11;
            if(TxSize > 0 && txFifo.Count >= TxSize) v |= 1u << 12;
            if((rbctr & (1u << 15)) != 0 && rxFifo.Count > ((rbctr >> 8) & 0x3F)) v |= 1u << 6;   // SRBT
            if((tbctr & (1u << 15)) != 0 && txFifo.Count < ((tbctr >> 8) & 0x3F)) v |= 1u << 14;  // STBT
            v |= (uint)rxFifo.Count << 16;
            v |= (uint)txFifo.Count << 24;
            return v;
        }

        private uint kscfg, fdr, brg, inpr, sctr, tcsr, pcr, ccr, cmtr, psr, tbctr, rbctr, byp, bypcr, tbuf0;
        private uint[] dxcr = new uint[6];
        private byte? rbuf;
        private bool stbi, srbi, arbi, tberi, rberi;
        private readonly Queue<uint> txFifo = new Queue<uint>();
        private readonly Queue<uint> rxFifo = new Queue<uint>();
        private readonly ulong frequency;

        private const uint TCSR_TDV = 1u << 7;
        private const uint PSR_RSIF = 1u << 10, PSR_TSIF = 1u << 12, PSR_TBIF = 1u << 13, PSR_RIF = 1u << 14;
        private const uint CCR_RSIEN = 1u << 10, CCR_TSIEN = 1u << 12, CCR_TBIEN = 1u << 13, CCR_RIEN = 1u << 14;

        private enum Register
        {
            CCFG = 0x04,
            ModuleID = 0x08,
            KSCFG = 0x0C,
            FDR = 0x10,
            BRG = 0x14,
            INPR = 0x18,
            DX0CR = 0x1C,
            DX1CR = 0x20,
            DX2CR = 0x24,
            DX3CR = 0x28,
            DX4CR = 0x2C,
            DX5CR = 0x30,
            SCTR = 0x34,
            TCSR = 0x38,
            PCR = 0x3C,
            CCR = 0x40,
            CMTR = 0x44,
            PSR = 0x48,
            PSCR = 0x4C,
            RBUFSR = 0x50,
            RBUF = 0x54,
            RBUFD = 0x58,
            RBUF0 = 0x5C,
            RBUF1 = 0x60,
            RBUF01SR = 0x64,
            FMR = 0x68,
            BYP = 0x100,
            BYPCR = 0x104,
            TBCTR = 0x108,
            RBCTR = 0x10C,
            TRBPTR = 0x110,
            TRBSR = 0x114,
            TRBSCR = 0x118,
            OUTR = 0x11C,
            OUTDR = 0x120,
        }
    }
}
