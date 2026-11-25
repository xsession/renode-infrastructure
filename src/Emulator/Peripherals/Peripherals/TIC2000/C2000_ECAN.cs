//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.CAN;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.CAN;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.TIC2000
{
    /// <summary>
    /// eCAN-A (0x6000, 0x200 words): control/status registers (0x00), local acceptance masks LAM0-31
    /// (0x40), time stamps MOTS (0x80), time-outs MOTO (0xC0) and 32 mailboxes (0x100: MSGID,
    /// MSGCTRL, MDL, MDH, 8 words each). Connect to a CANHub like any ICAN.
    ///
    /// Configuration: CANMC.CCR = 1 grants CANES.CCE (bit timing CANBTC: bit rate SYSCLKOUT / 2 /
    /// ((BRPREG + 1)(TSEG1REG + TSEG2REG + 3))); CCR = 0 starts the module. SCB selects eCAN mode
    /// (32 mailboxes, LAMs) or SCC (16, CANGAM/LAM0/LAM3). Transmit: CANTRS bits are sent by TPL,
    /// then by mailbox number; each takes the frame's bit time; CANTA set and the mailbox interrupt
    /// raised (CANMIM, CANMIL selects line 0/1; CANGIF.MIV holds the highest pending mailbox).
    /// CANTRR aborts (CANAA). Receive: enabled receive mailboxes (CANMD) are searched from the
    /// highest number; the ID must match under the LAM (AME), RMP set with OPC skips to the next
    /// candidate, otherwise RML is set and the message overwritten. Remote frames answer from AAM
    /// mailboxes. Self test (STM) receives its own frames without the bus. Data byte order: DBO = 0
    /// puts byte 0 in MDL bits 31:24 (DBO = 1: bits 7:0). Time stamps from CANTSC (bit clock).
    /// Errors: <see cref="InjectError"/> raises TEC/REC with the warning (96), passive (128) and
    /// bus-off (256) levels (CANES EW/EP/BO, GIF WLIF/EPIF/BOIF; ABO recovers).
    /// Interrupts: INT0 (ECAN0INTA), INT1 (ECAN1INTA).
    /// </summary>
    public class C2000_ECAN : C2000_Peripheral, ICAN
    {
        public C2000_ECAN(IMachine machine) : base(machine, 0x200)
        {
            INT0 = new GPIO();
            INT1 = new GPIO();
            tx = new LimitTimer(machine.ClockSource, 1000000000, this, "tx", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            tx.LimitReached += TransmitDone;
            Reset();
        }

        public GPIO INT0 { get; }
        public GPIO INT1 { get; }

        public event Action<CANMessageFrame> FrameSent;

        public double BitRate
        {
            get
            {
                var brp = (btc >> 16) & 0xFF;
                var ts1 = (btc >> 3) & 0xF;
                var ts2 = btc & 7;
                return SysClk / 2.0 / ((brp + 1.0) * (ts1 + ts2 + 3.0));
            }
        }

        public override void Reset()
        {
            me = md = trs = trr = ta = aa = rmp = rml = rfp = 0;
            gam = 0;
            mc = 0x00001000;    // CCR set after reset
            btc = 0;
            es = 0x00000010;    // CCE
            tec = rec = 0;
            gif0 = gif1 = 0;
            gim = 0;
            mim = mil = 0;
            opc = 0;
            tioc = rioc = 0;
            tscBase = 0;
            toc = tos = 0;
            Array.Clear(lam, 0, 32);
            Array.Clear(mots, 0, 32);
            Array.Clear(moto, 0, 32);
            Array.Clear(msgid, 0, 32);
            Array.Clear(msgctrl, 0, 32);
            Array.Clear(mdl, 0, 32);
            Array.Clear(mdh, 0, 32);
            sending = -1;
            tx.Enabled = false;
        }

        public void OnFrameReceived(CANMessageFrame frame)
        {
            if(Bit(mc, 12) || Bit(mc, 6) || Bit(es, 18))
            {
                return;     // in configuration, self test (bus disconnected) or bus-off
            }
            Receive(frame);
        }

        /// <summary>Error injection: "tx" (TEC += 8), "rx" (REC += 1), "ack" (TEC += 8, ACKE), "recover".</summary>
        public void InjectError(string kind)
        {
            switch(kind)
            {
            case "tx": tec = Math.Min(256, tec + 8); es |= 1u << 20; break;
            case "ack": tec = Math.Min(256, tec + 8); es |= 1u << 19; break;
            case "rx": rec = Math.Min(255, rec + 1); es |= 1u << 21; break;
            case "recover": tec = rec = 0; es &= ~((1u << 18) | (1u << 17) | (1u << 16)); break;
            }
            UpdateErrorState();
        }

        protected override ushort Read(int word)
        {
            var v = Read32(word & ~1);
            return (word & 1) == 0 ? (ushort)v : (ushort)(v >> 16);
        }

        protected override void Write(int word, ushort value)
        {
            var old = Read32(word & ~1);
            var v = (word & 1) == 0 ? (old & 0xFFFF0000) | value : (old & 0xFFFF) | ((uint)value << 16);
            // write-1-to-clear registers take only the written half
            var w1c = (word & 1) == 0 ? (uint)value : (uint)value << 16;
            Write32Reg(word & ~1, v, w1c);
        }

        protected override void Write32(int word, uint value)
        {
            Write32Reg(word, value, value);
        }

        private uint Read32(int word)
        {
            if(word >= 0x100)
            {
                var n = (word - 0x100) / 8;
                switch((word - 0x100) & 7)
                {
                case 0: return msgid[n];
                case 2: return msgctrl[n];
                case 4: return mdl[n];
                case 6: return mdh[n];
                }
                return 0;
            }
            if(word >= 0xC0)
            {
                return moto[(word - 0xC0) / 2];
            }
            if(word >= 0x80)
            {
                return mots[(word - 0x80) / 2];
            }
            if(word >= 0x40)
            {
                return lam[(word - 0x40) / 2];
            }
            switch(word)
            {
            case 0x00: return me;
            case 0x02: return md;
            case 0x04: return trs;
            case 0x06: return trr;
            case 0x08: return ta;
            case 0x0A: return aa;
            case 0x0C: return rmp;
            case 0x0E: return rml;
            case 0x10: return rfp;
            case 0x12: return gam;
            case 0x14: return mc;
            case 0x16: return btc;
            case 0x18: return es;
            case 0x1A: return (uint)tec;
            case 0x1C: return (uint)rec;
            case 0x1E: return gif0;
            case 0x20: return gim;
            case 0x22: return gif1;
            case 0x24: return mim;
            case 0x26: return mil;
            case 0x28: return opc;
            case 0x2A: return tioc;
            case 0x2C: return rioc;
            case 0x2E: return Tsc;
            case 0x30: return toc;
            case 0x32: return tos;
            default: return 0;
            }
        }

        private void Write32Reg(int word, uint v, uint w1c)
        {
            if(word >= 0x100)
            {
                var n = (word - 0x100) / 8;
                if(Bit(me, n) && ((word - 0x100) & 7) == 0)
                {
                    return;     // MSGID is write-protected while the mailbox is enabled
                }
                switch((word - 0x100) & 7)
                {
                case 0: msgid[n] = v; break;
                case 2: msgctrl[n] = v & 0x1F1F; break;
                case 4: mdl[n] = v; break;
                case 6: mdh[n] = v; break;
                }
                return;
            }
            if(word >= 0xC0)
            {
                moto[(word - 0xC0) / 2] = v;
                return;
            }
            if(word >= 0x80)
            {
                mots[(word - 0x80) / 2] = v;
                return;
            }
            if(word >= 0x40)
            {
                lam[(word - 0x40) / 2] = v & 0x9FFFFFFF;
                return;
            }
            switch(word)
            {
            case 0x00: me = v; break;
            case 0x02: md = v; break;
            case 0x04: trs |= v & me & (~md | RemoteRequests()); StartTransmit(); break;   // TRS: set only; receive mailboxes send remote requests
            case 0x06:
                // TRR: abort pending transmissions
                foreach(var n in Bits(v & trs))
                {
                    if(n != sending)
                    {
                        trs &= ~(1u << n);
                        aa |= 1u << n;
                        GlobalFlag(14);
                    }
                }
                break;
            case 0x08: ta &= ~w1c; UpdateMiv(); break;
            case 0x0A: aa &= ~w1c; break;
            case 0x0C: rmp &= ~w1c; rml &= ~w1c; UpdateMiv(); break;
            case 0x12: gam = v & 0x9FFFFFFF; break;
            case 0x14:
                if(!Eallow)
                {
                    break;
                }
                mc = v & 0x0003FFFF;
                if(Bit(mc, 5))
                {
                    Reset();        // SRES
                    break;
                }
                es = Bit(mc, 12) ? es | 0x10 : es & ~0x10u;                   // CCE follows CCR
                break;
            case 0x16:
                if(Eallow && Bit(es, 4))
                {
                    btc = v & 0x00FF03FF;
                }
                break;
            case 0x18: es &= ~(w1c & 0x01F80000); break;                     // error flags write 1 to clear
            case 0x1E: gif0 &= ~(w1c & 0x00037F00); break;
            case 0x20: if(Eallow) { gim = v & 0x00037F07; } break;
            case 0x22: gif1 &= ~(w1c & 0x00037F00); break;
            case 0x24: if(Eallow) { mim = v; } break;
            case 0x26: mil = v; break;
            case 0x28: opc = v; break;
            case 0x2A: if(Eallow) { tioc = v & 8; } break;
            case 0x2C: if(Eallow) { rioc = v & 8; } break;
            case 0x2E: if(Eallow) { tscBase = v - TscRaw; } break;
            case 0x30: toc = v; break;
            case 0x32: tos &= ~w1c; break;
            }
            UpdateLines();
        }

        private uint TscRaw => (uint)(machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds * Math.Max(1, BitRate));
        private uint Tsc => TscRaw + tscBase;

        private void StartTransmit()
        {
            if(sending >= 0 || Bit(mc, 12) || trs == 0 || Bit(es, 18))
            {
                return;
            }
            var best = -1;
            var bestTpl = -1;
            for(var n = 31; n >= 0; n--)
            {
                if(!Bit(trs, n))
                {
                    continue;
                }
                var tpl = (int)((msgctrl[n] >> 8) & 0x1F);
                if(tpl > bestTpl)
                {
                    bestTpl = tpl;
                    best = n;
                }
            }
            if(best < 0)
            {
                return;
            }
            sending = best;
            this.Log(LogLevel.Debug, "TX mailbox {0} (TRS 0x{1:X8})", best, trs);
            es |= 1;            // TM
            var dlc = Math.Min(8, (int)(msgctrl[best] & 0xF));
            var bits = (Bit(msgid[best], 31) ? 67 : 47) + 8 * dlc;
            tx.Limit = (ulong)Math.Max(1, Math.Round(bits * 1e9 / Math.Max(1, BitRate)));
            tx.Value = 0;
            tx.Enabled = true;
        }

        private void TransmitDone()
        {
            var n = sending;
            sending = -1;
            es &= ~1u;
            if(n < 0)
            {
                return;
            }
            var frame = BuildFrame(n);
            trs &= ~(1u << n);
            ta |= 1u << n;
            mots[n] = Tsc;
            if(tec > 0)
            {
                tec--;
                UpdateErrorState();
            }
            if(Bit(mc, 6))
            {
                Receive(frame);     // self test: our own receive mailboxes see it
            }
            else
            {
                FrameSent?.Invoke(frame);
            }
            MailboxInterrupt(n);
            StartTransmit();
        }

        private CANMessageFrame BuildFrame(int n)
        {
            var id = msgid[n];
            var dlc = Math.Min(8, (int)(msgctrl[n] & 0xF));
            var rtr = Bit(msgctrl[n], 4);
            var data = new byte[dlc];
            for(var i = 0; i < dlc; i++)
            {
                data[i] = GetByte(n, i);
            }
            if(Bit(id, 31))
            {
                return new CANMessageFrame(id & 0x1FFFFFFF, data, extendedFormat: true, remoteFrame: rtr);
            }
            return new CANMessageFrame((id >> 18) & 0x7FF, data, extendedFormat: false, remoteFrame: rtr);
        }

        private byte GetByte(int n, int i)
        {
            var reg = i < 4 ? mdl[n] : mdh[n];
            var k = i % 4;
            return Bit(mc, 10) ? (byte)(reg >> (8 * k)) : (byte)(reg >> (24 - 8 * k));
        }

        private void SetByte(int n, int i, byte b)
        {
            var k = i % 4;
            var shift = Bit(mc, 10) ? 8 * k : 24 - 8 * k;
            if(i < 4)
            {
                mdl[n] = (mdl[n] & ~(0xFFu << shift)) | ((uint)b << shift);
            }
            else
            {
                mdh[n] = (mdh[n] & ~(0xFFu << shift)) | ((uint)b << shift);
            }
        }

        private void Receive(CANMessageFrame frame)
        {
            this.Log(LogLevel.Debug, "RX {0}", frame);
            var fid = frame.ExtendedFormat ? frame.Id & 0x1FFFFFFF : (frame.Id & 0x7FF) << 18;
            var scc = !Bit(mc, 13);
            var count = scc ? 16 : 32;
            if(frame.RemoteFrame)
            {
                // auto-answer mailboxes (transmit, AAM) send their data
                for(var n = count - 1; n >= 0; n--)
                {
                    if(Bit(me, n) && !Bit(md, n) && Bit(msgid[n], 29) && Matches(n, fid, frame.ExtendedFormat, scc))
                    {
                        trs |= 1u << n;
                        StartTransmit();
                        return;
                    }
                }
            }
            var candidate = -1;
            for(var n = count - 1; n >= 0; n--)
            {
                if(!Bit(me, n) || !Bit(md, n) || !Matches(n, fid, frame.ExtendedFormat, scc))
                {
                    continue;
                }
                if(Bit(rmp, n) && Bit(opc, n))
                {
                    if(candidate < 0)
                    {
                        candidate = -2;     // matched but protected: keep looking
                    }
                    continue;
                }
                candidate = n;
                break;
            }
            if(candidate < 0)
            {
                return;
            }
            var m = candidate;
            if(Bit(rmp, m))
            {
                rml |= 1u << m;
                GlobalFlag(11);
            }
            if(frame.RemoteFrame)
            {
                rfp |= 1u << m;
            }
            msgid[m] = (msgid[m] & 0xE0000000) | fid | (frame.ExtendedFormat ? 0x80000000 : 0);
            var dlc = frame.Data?.Length ?? 0;
            msgctrl[m] = (msgctrl[m] & ~0x1Fu) | (uint)Math.Min(8, dlc) | (frame.RemoteFrame ? 0x10u : 0);
            for(var i = 0; i < Math.Min(8, dlc); i++)
            {
                SetByte(m, i, frame.Data[i]);
            }
            rmp |= 1u << m;
            mots[m] = Tsc;
            if(rec > 0)
            {
                rec--;
                UpdateErrorState();
            }
            MailboxInterrupt(m);
        }

        private bool Matches(int n, uint fid, bool extended, bool scc)
        {
            var id = msgid[n];
            if(Bit(id, 31) != extended && !(Bit(id, 30) && Bit(MaskOf(n, scc), 31)))
            {
                return false;
            }
            var mask = Bit(id, 30) ? MaskOf(n, scc) & 0x1FFFFFFF : 0;
            return ((id ^ fid) & 0x1FFFFFFF & ~mask) == 0;
        }

        private uint MaskOf(int n, bool scc)
        {
            if(scc)
            {
                return n < 3 ? lam[0] : n < 6 ? lam[3] : gam;
            }
            return lam[n];
        }

        private void MailboxInterrupt(int n)
        {
            UpdateMiv();
            if(!Bit(mim, n))
            {
                return;
            }
            if(Bit(mil, n))
            {
                gif1 |= 1u << 15;
                if(Bit(gim, 1))
                {
                    INT1.Blink();
                }
            }
            else
            {
                gif0 |= 1u << 15;
                if(Bit(gim, 0))
                {
                    INT0.Blink();
                }
            }
        }

        private void UpdateMiv()
        {
            var pending = ta | rmp;
            var miv = -1;
            for(var n = 31; n >= 0; n--)
            {
                if(Bit(pending, n) && Bit(mim, n))
                {
                    miv = n;
                    break;
                }
            }
            if(miv < 0)
            {
                gif0 &= ~(1u << 15);
                gif1 &= ~(1u << 15);
                return;
            }
            if(Bit(mil, miv))
            {
                gif1 = (gif1 & ~0x1Fu) | (uint)miv;
            }
            else
            {
                gif0 = (gif0 & ~0x1Fu) | (uint)miv;
            }
        }

        private void GlobalFlag(int bit)
        {
            var line1 = Bit(gim, 2);
            if(line1)
            {
                gif1 |= 1u << bit;
            }
            else
            {
                gif0 |= 1u << bit;
            }
            if(Bit(gim, bit) && Bit(gim, line1 ? 1 : 0))
            {
                (line1 ? INT1 : INT0).Blink();
            }
        }

        private void UpdateErrorState()
        {
            var ew = tec >= 96 || rec >= 96;
            var ep = tec >= 128 || rec >= 128;
            var bo = tec >= 256;
            if(ew && !Bit(es, 16))
            {
                GlobalFlag(8);
            }
            if(ep && !Bit(es, 17))
            {
                GlobalFlag(9);
            }
            if(bo && !Bit(es, 18))
            {
                GlobalFlag(10);
                if(Bit(mc, 7))
                {
                    // ABO: recover after 128 x 11 recessive bits
                    machine.ScheduleAction(TimeInterval.FromSeconds(128 * 11 / Math.Max(1, BitRate)), _ => { tec = 0; rec = 0; UpdateErrorState(); });
                }
            }
            es = ew ? es | (1u << 16) : es & ~(1u << 16);
            es = ep ? es | (1u << 17) : es & ~(1u << 17);
            es = bo ? es | (1u << 18) : es & ~(1u << 18);
            if(!bo)
            {
                StartTransmit();
            }
        }

        private void UpdateLines()
        {
        }

        private uint RemoteRequests()
        {
            var r = 0u;
            for(var n = 0; n < 32; n++)
            {
                if(Bit(msgctrl[n], 4))
                {
                    r |= 1u << n;
                }
            }
            return r;
        }

        private static System.Collections.Generic.IEnumerable<int> Bits(uint v)
        {
            for(var n = 0; n < 32; n++)
            {
                if(Bit(v, n))
                {
                    yield return n;
                }
            }
        }

        private uint me, md, trs, trr, ta, aa, rmp, rml, rfp, gam, mc, btc, es, gif0, gim, gif1, mim, mil, opc, tioc, rioc, tscBase, toc, tos;
        private int tec, rec;
        private readonly uint[] lam = new uint[32], mots = new uint[32], moto = new uint[32];
        private readonly uint[] msgid = new uint[32], msgctrl = new uint[32], mdl = new uint[32], mdh = new uint[32];
        private int sending;
        private readonly LimitTimer tx;
    }
}
