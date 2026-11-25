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

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>
    /// dsPIC33F ECAN module at 0x0400 (C1CTRL1 .. C1RXF15EID). C1CTRL1.WIN selects the register window
    /// at 0x20-0x7E: WIN = 0 RXFUL1/2, RXOVF1/2, TR01CON-TR67CON, RXD/TXD; WIN = 1 BUFPNT1-4,
    /// RXM0-2 SID/EID, RXF0-15 SID/EID.
    ///
    /// Message buffers (8 words: SID/IDE, EID 17:6, EID 5:0/RTR/DLC, 4 data words, FILHIT) live in DMA
    /// RAM, at the start address of the DMA channel whose PAD is C1RXD (receive) or C1TXD (transmit);
    /// C1FCTRL.DMABS sets their number. Buffers 0-7 transmit when TXENn and TXREQn are set (by TXnPRI,
    /// then the higher buffer), taking the frame time at the CFG1/CFG2 bit rate (Fcan = Fcy with
    /// CANCKS, else 2 Fcy). Received frames go through the enabled filters (C1FEN1, mask per C1FMSKSEL,
    /// MIDE/EXIDE) to the buffer in C1BUFPNTn (15 = FIFO from C1FCTRL.FSA to the last buffer, C1FIFO
    /// FBP/FNRB); RXFUL/RXOVF, C1VEC (ICODE, FILHIT), TBIF/RBIF/RBOVIF/FIFOIF/ERRIF/WAKIF and the
    /// error states (TEC/REC, EWARN..TXBO, bus-off recovery; <see cref="InjectTransmitErrors"/>,
    /// <see cref="AcknowledgePresent"/>) as on the dsPIC30 model. Modes: normal, disable (bus activity
    /// sets WAKIF), loopback, listen-only, configuration, listen-all. IRQ is the C1 interrupt.
    /// </summary>
    public class dsPIC33F_ECAN : dsPIC30_Sfr, ICAN
    {
        public dsPIC33F_ECAN(IMachine machine, dsPIC33F_DMA dma, IdsPIC_System system = null, ulong frequency = 40000000,
            ushort rxdAddress = 0x0440, ushort txdAddress = 0x0442) : base(machine, 0x80)
        {
            this.dma = dma;
            this.system = system;
            this.frequency = frequency;
            this.rxd = rxdAddress;
            this.txd = txdAddress;
            IRQ = new GPIO();
            bus = new LimitTimer(machine.ClockSource, 1000000000, this, "ecan-tx", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            bus.LimitReached += FrameDone;
            recovery = new LimitTimer(machine.ClockSource, 1000000000, this, "ecan-busoff", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            recovery.LimitReached += () => { busOff = false; tec = rec = 0; UpdateErrors(); TransmitNext(); };
            Reset();
        }

        public GPIO IRQ { get; }

        public event Action<CANMessageFrame> FrameSent;

        public bool AcknowledgePresent { get; set; } = true;

        public void InjectTransmitErrors(int count) { tec += 8 * count; UpdateErrors(); }

        public void InjectReceiveErrors(int count) { rec = Math.Min(255, rec + count); UpdateErrors(); }

        public double BitRate
        {
            get
            {
                var fcy = (double)(system?.CpuFrequency ?? frequency);
                var fcan = Bit(ctrl1, 11) ? fcy : 2 * fcy;
                var tq = 2.0 * ((cfg1 & 0x3F) + 1) / fcan;
                var prseg = (cfg2 & 7) + 1;
                var seg1 = ((cfg2 >> 3) & 7) + 1;
                var seg2 = Bit(cfg2, 7) ? ((cfg2 >> 8) & 7) + 1 : Math.Max(seg1, 2);
                return 1.0 / ((1 + prseg + seg1 + seg2) * tq);
            }
        }

        public override void Reset()
        {
            ctrl1 = 0x0480;
            ctrl2 = vec = fctrl = fifo = intf = inte = cfg1 = cfg2 = fen1 = 0;
            Array.Clear(fmsksel, 0, 2);
            Array.Clear(bufpnt, 0, 4);
            Array.Clear(rxm, 0, rxm.Length);
            Array.Clear(rxf, 0, rxf.Length);
            Array.Clear(trcon, 0, 4);
            rxful = rxovf = 0;
            tec = rec = 0;
            busOff = false;
            sending = -1;
            bus.Enabled = false;
            recovery.Enabled = false;
        }

        public void OnFrameReceived(CANMessageFrame frame)
        {
            var mode = OpMode;
            if(mode == 1)
            {
                Flag(0x0040);            // WAKIF
                return;
            }
            if(mode == 4 || mode == 2)
            {
                return;
            }
            Receive(frame, mode == 7);
        }

        protected override ushort Read(long offset)
        {
            switch(offset)
            {
            case 0x00: return (ushort)(ctrl1 | (OpMode << 5));
            case 0x02: return ctrl2;
            case 0x04: return Vector();
            case 0x06: return fctrl;
            case 0x08: return fifo;
            case 0x0A: return intf;
            case 0x0C: return inte;
            case 0x0E: return (ushort)((Math.Min(255, tec) << 8) | Math.Min(255, rec));
            case 0x10: return cfg1;
            case 0x12: return cfg2;
            case 0x14: return fen1;
            case 0x18: return fmsksel[0];
            case 0x1A: return fmsksel[1];
            }
            if(Window)
            {
                if(offset >= 0x20 && offset < 0x28) return bufpnt[(offset - 0x20) / 2];
                if(offset >= 0x30 && offset < 0x3C) return rxm[(offset - 0x30) / 2];
                if(offset >= 0x40 && offset < 0x80) return rxf[(offset - 0x40) / 2];
                return 0;
            }
            switch(offset)
            {
            case 0x20: return (ushort)rxful;
            case 0x22: return (ushort)(rxful >> 16);
            case 0x28: return (ushort)rxovf;
            case 0x2A: return (ushort)(rxovf >> 16);
            }
            if(offset >= 0x30 && offset < 0x38)
            {
                return trcon[(offset - 0x30) / 2];
            }
            return 0;
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0x00:
            {
                var v = Merge(ctrl1, value, mask);
                if(Bit(v, 12))
                {
                    for(var b = 0; b < 8; b++)
                    {
                        if(TxReq(b) && b != sending)
                        {
                            SetTr(b, (ushort)((Tr(b) & ~0x08) | 0x40));    // TXABT
                        }
                    }
                }
                ctrl1 = (ushort)(v & 0x7F09);
                TransmitNext();
                return;
            }
            case 0x02: ctrl2 = (ushort)(Merge(ctrl2, value, mask) & 0x1F); return;
            case 0x06: fctrl = (ushort)(Merge(fctrl, value, mask) & 0xE01F); fifo = (ushort)((fctrl & 0x1F) << 8 | (fctrl & 0x1F)); return;
            case 0x0A: intf = (ushort)((intf & (value | ~mask) & ~0x3F00) | (intf & 0x3F00)); return;
            case 0x0C: inte = (ushort)(Merge(inte, value, mask) & 0xEF); return;
            case 0x10: cfg1 = (ushort)(Merge(cfg1, value, mask) & 0xFF); return;
            case 0x12: cfg2 = (ushort)(Merge(cfg2, value, mask) & 0x47FF); return;
            case 0x14: fen1 = Merge(fen1, value, mask); return;
            case 0x18: fmsksel[0] = Merge(fmsksel[0], value, mask); return;
            case 0x1A: fmsksel[1] = Merge(fmsksel[1], value, mask); return;
            }
            if(Window)
            {
                if(offset >= 0x20 && offset < 0x28) bufpnt[(offset - 0x20) / 2] = Merge(bufpnt[(offset - 0x20) / 2], value, mask);
                else if(offset >= 0x30 && offset < 0x3C) rxm[(offset - 0x30) / 2] = Merge(rxm[(offset - 0x30) / 2], value, mask);
                else if(offset >= 0x40 && offset < 0x80) rxf[(offset - 0x40) / 2] = Merge(rxf[(offset - 0x40) / 2], value, mask);
                return;
            }
            switch(offset)
            {
            case 0x20: rxful &= ~(uint)(~value & mask); return;                   // cleared by software
            case 0x22: rxful &= ~((uint)(~value & mask) << 16); return;
            case 0x28: rxovf &= ~(uint)(~value & mask); return;
            case 0x2A: rxovf &= ~((uint)(~value & mask) << 16); return;
            }
            if(offset >= 0x30 && offset < 0x38)
            {
                var i = (int)(offset - 0x30) / 2;
                trcon[i] = Merge(trcon[i], value, mask);
                TransmitNext();
            }
        }

        private bool Window => Bit(ctrl1, 0);
        private int OpMode => (ctrl1 >> 8) & 7;          // REQOP takes effect at once
        private ushort Tr(int b) => (ushort)(b % 2 == 0 ? trcon[b / 2] & 0xFF : trcon[b / 2] >> 8);
        private void SetTr(int b, ushort v)
        {
            var i = b / 2;
            trcon[i] = b % 2 == 0 ? (ushort)((trcon[i] & 0xFF00) | (v & 0xFF)) : (ushort)((trcon[i] & 0x00FF) | ((v & 0xFF) << 8));
        }
        private bool TxReq(int b) => (Tr(b) & 0x88) == 0x88;     // TXEN and TXREQ
        private int Buffers => new[] { 4, 6, 8, 12, 16, 24, 32, 32 }[(fctrl >> 13) & 7];

        private uint BufferAddress(int n, bool transmit)
        {
            var ch = dma?.ChannelFor(transmit ? txd : rxd) ?? -1;
            if(ch < 0)
            {
                ch = dma?.ChannelFor(transmit ? rxd : txd) ?? -1;
            }
            return ch < 0 ? 0 : dma.BufferAddress(ch) + (uint)(16 * n);
        }

        private void TransmitNext()
        {
            var mode = OpMode;
            if(sending >= 0 || busOff || mode == 4 || mode == 1 || mode == 3)
            {
                return;
            }
            var next = Enumerable.Range(0, 8).Where(TxReq).OrderByDescending(b => Tr(b) & 3).ThenByDescending(b => b).Cast<int?>().FirstOrDefault();
            if(next == null)
            {
                return;
            }
            sending = next.Value;
            var frame = ReadFrame(sending);
            var bits = (frame.ExtendedFormat ? 67 : 47) + 8 * (frame.RemoteFrame ? 0 : frame.Data.Length);
            bits += bits / 5;
            bus.Enabled = false;
            bus.Limit = (ulong)Math.Max(1, Math.Round(bits * 1e9 / Math.Max(1, BitRate)));
            bus.Value = 0;
            bus.Enabled = true;
        }

        private void FrameDone()
        {
            var b = sending;
            sending = -1;
            if(b < 0 || !TxReq(b))
            {
                TransmitNext();
                return;
            }
            var frame = ReadFrame(b);
            if(!AcknowledgePresent && OpMode != 2)
            {
                SetTr(b, (ushort)(Tr(b) | 0x10));     // TXERR, retried
                if(tec < 128)
                {
                    tec += 8;
                }
                UpdateErrors();
                TransmitNext();
                return;
            }
            SetTr(b, (ushort)(Tr(b) & ~0x78));
            if(tec > 0)
            {
                tec--;
                UpdateErrors();
            }
            if(OpMode == 2)
            {
                Receive(frame, false);
            }
            else
            {
                FrameSent?.Invoke(frame);
            }
            vec = (ushort)((vec & ~0x7F) | b);
            Flag(0x0001);                             // TBIF
            TransmitNext();
        }

        private CANMessageFrame ReadFrame(int b)
        {
            var a = BufferAddress(b, true);
            var w = new ushort[7];
            for(var i = 0; i < 7; i++)
            {
                w[i] = a == 0 ? (ushort)0 : machine.SystemBus.ReadWord(a + 2 * (ulong)i);
            }
            var ide = (w[0] & 1) != 0;
            var sid = (uint)(w[0] >> 2) & 0x7FF;
            var rtr = (w[2] & 0x0200) != 0;
            var dlc = Math.Min(8, w[2] & 0xF);
            var data = new byte[dlc];
            for(var k = 0; k < dlc; k++)
            {
                data[k] = (byte)((k & 1) == 0 ? w[3 + k / 2] : w[3 + k / 2] >> 8);
            }
            if(ide)
            {
                var eid = ((uint)(w[1] & 0xFFF) << 6) | (uint)((w[2] >> 10) & 0x3F);
                return new CANMessageFrame(sid, eid, data, extendedFormat: true, remoteFrame: rtr);
            }
            return new CANMessageFrame(sid, data, extendedFormat: false, remoteFrame: rtr);
        }

        private void Receive(CANMessageFrame frame, bool acceptAll)
        {
            int hit = -1;
            for(var f = 0; f < 16 && hit < 0; f++)
            {
                if(acceptAll || (Bit(fen1, f) && Matches(frame, f)))
                {
                    hit = acceptAll ? 0 : f;
                }
            }
            if(hit < 0)
            {
                return;
            }
            var pointer = (bufpnt[hit / 4] >> (4 * (hit % 4))) & 0xF;
            int buffer;
            if(pointer == 15)
            {
                var start = fctrl & 0x1F;
                buffer = (fifo >> 8) & 0x3F;          // FBP
                if(buffer < start || buffer >= Buffers)
                {
                    buffer = start;
                }
                if((rxful & (1u << buffer)) != 0)
                {
                    Overflow(buffer);
                    return;
                }
                var nextBuffer = buffer + 1 >= Buffers ? start : buffer + 1;
                fifo = (ushort)((nextBuffer << 8) | (fifo & 0x3F));
                Flag(0x0008);                         // FIFOIF
            }
            else
            {
                buffer = pointer;
                if((rxful & (1u << buffer)) != 0)
                {
                    Overflow(buffer);
                    return;
                }
            }
            WriteFrame(buffer, frame, hit);
            rxful |= 1u << buffer;
            if(rec > 0)
            {
                rec = rec > 127 ? 120 : rec - 1;
                UpdateErrors();
            }
            vec = (ushort)((hit << 8) | buffer);
            Flag(0x0002);                             // RBIF
        }

        private void Overflow(int buffer)
        {
            rxovf |= 1u << buffer;
            Flag(0x0004);                             // RBOVIF
        }

        private void WriteFrame(int b, CANMessageFrame frame, int filter)
        {
            var a = BufferAddress(b, false);
            if(a == 0)
            {
                this.Log(LogLevel.Warning, "No DMA channel for C1RXD: frame dropped");
                return;
            }
            uint sid, eid = 0;
            if(frame.ExtendedFormat)
            {
                sid = (frame.Id >> 18) & 0x7FF;
                eid = frame.Id & 0x3FFFF;
            }
            else
            {
                sid = frame.Id & 0x7FF;
            }
            var dlc = frame.Data?.Length ?? 0;
            var w = new ushort[8];
            w[0] = (ushort)((sid << 2) | (frame.ExtendedFormat ? 1 : 0) | (frame.RemoteFrame && !frame.ExtendedFormat ? 2 : 0));
            w[1] = (ushort)((eid >> 6) & 0xFFF);
            w[2] = (ushort)(((eid & 0x3F) << 10) | (frame.RemoteFrame ? 0x0200 : 0) | (dlc & 0xF));
            for(var k = 0; k < 4; k++)
            {
                var lo = 2 * k < dlc ? frame.Data[2 * k] : 0;
                var hi = 2 * k + 1 < dlc ? frame.Data[2 * k + 1] : 0;
                w[3 + k] = (ushort)(lo | (hi << 8));
            }
            w[7] = (ushort)(filter << 8);
            for(var i = 0; i < 8; i++)
            {
                machine.SystemBus.WriteWord(a + 2 * (ulong)i, w[i]);
            }
        }

        private bool Matches(CANMessageFrame frame, int f)
        {
            var fsid = rxf[2 * f];
            var feid = rxf[2 * f + 1];
            var sel = (fmsksel[f / 8] >> (2 * (f % 8))) & 3;
            ushort msid = 0, meid = 0;
            if(sel < 3)
            {
                msid = rxm[2 * sel];
                meid = rxm[2 * sel + 1];
            }
            var exide = Bit(fsid, 3);
            var mide = sel < 3 && Bit(msid, 3);
            if(mide && exide != frame.ExtendedFormat)
            {
                return false;
            }
            uint sid = frame.ExtendedFormat ? (frame.Id >> 18) & 0x7FF : frame.Id & 0x7FF;
            if(((sid ^ (uint)(fsid >> 5)) & (uint)(msid >> 5) & 0x7FF) != 0)
            {
                return false;
            }
            if(!frame.ExtendedFormat)
            {
                return true;
            }
            var feid18 = ((uint)(fsid & 3) << 16) | feid;
            var meid18 = ((uint)(msid & 3) << 16) | meid;
            return (((frame.Id & 0x3FFFF) ^ feid18) & meid18) == 0;
        }

        private void UpdateErrors()
        {
            ushort flags = 0;
            if(tec >= 96 || rec >= 96) { flags |= 0x0100; }
            if(rec >= 96) { flags |= 0x0200; }
            if(tec >= 96) { flags |= 0x0400; }
            if(rec >= 128) { flags |= 0x0800; }
            if(tec >= 128) { flags |= 0x1000; }
            if(tec > 255) { flags |= 0x2000; }
            var old = (ushort)(intf & 0x3F00);
            intf = (ushort)((intf & ~0x3F00) | flags);
            if(tec > 255 && !busOff)
            {
                busOff = true;
                bus.Enabled = false;
                sending = -1;
                recovery.Enabled = false;
                recovery.Limit = (ulong)Math.Max(1, Math.Round(128 * 11 * 1e9 / Math.Max(1, BitRate)));
                recovery.Value = 0;
                recovery.Enabled = true;
            }
            if(old != flags)
            {
                Flag(0x0020);                         // ERRIF
            }
        }

        // C1VEC.ICODE: the highest-priority enabled interrupt: error 0x44, wake-up 0x43, receive overflow 0x42,
        // FIFO 0x41, then the buffer of the last TB/RB event; 0x45 when none is pending and enabled
        private ushort Vector()
        {
            var active = intf & inte & 0xEF;
            int code;
            if((active & 0x20) != 0) code = 0x44;
            else if((active & 0x40) != 0) code = 0x43;
            else if((active & 0x04) != 0) code = 0x42;
            else if((active & 0x08) != 0) code = 0x41;
            else if((active & 0x03) != 0) code = vec & 0x1F;
            else code = 0x45;
            return (ushort)((vec & 0x1F00) | code);
        }

        private void Flag(ushort bits)
        {
            intf |= bits;
            if((bits & inte & 0xEF) != 0)
            {
                IRQ.Blink();
            }
        }

        private ushort ctrl1, ctrl2, vec, fctrl, fifo, intf, inte, cfg1, cfg2, fen1;
        private uint rxful, rxovf;
        private int tec, rec, sending = -1;
        private bool busOff;
        private readonly ushort[] fmsksel = new ushort[2];
        private readonly ushort[] bufpnt = new ushort[4];
        private readonly ushort[] rxm = new ushort[6];
        private readonly ushort[] rxf = new ushort[32];
        private readonly ushort[] trcon = new ushort[4];
        private readonly ushort rxd, txd;
        private readonly dsPIC33F_DMA dma;
        private readonly IdsPIC_System system;
        private readonly ulong frequency;
        private readonly LimitTimer bus, recovery;
    }
}
