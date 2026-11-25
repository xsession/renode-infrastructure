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
    /// dsPIC30F CAN module (C1 at 0x0300, C2 at 0x03C0): acceptance filters RXF0-5, masks RXM0-1,
    /// transmit buffers TX0-2, receive buffers RX0-1, CxCTRL, CxCFG1/2, CxINTF, CxINTE, CxEC.
    /// TXREQ sends the frame at once (by TXPRI, then buffer number); received frames are filtered
    /// into RXB0 (RXM0 with RXF0/RXF1; DBEN overflows into RXB1) or RXB1 (RXM1 with RXF2-RXF5).
    /// Modes (REQOP, mirrored to OPMODE at once): normal, disable, loopback, listen-only,
    /// configuration, listen-all. IRQ goes to the CxIF source. Connect to a CANHub like any ICAN.
    /// Timing: a frame occupies the bus for its length in bits (with typical stuffing) at the bit rate of
    /// CxCFG1/CxCFG2: TQ = 2 (BRP + 1) / Fcan, Fcan = Fcy (CANCKS = 1) or 4 Fcy; bit = 1 + (PRSEG + 1) +
    /// (SEG1PH + 1) + SEG2 TQ. TXREQ clears and TXnIF sets when the frame has been sent; queued buffers go
    /// one after another by TXPRI. ABAT aborts pending requests (TXABT). In Disable mode a frame on the
    /// bus sets WAKIF instead of being received.
    /// Errors (fault injection): <see cref="InjectTransmitErrors"/>, <see cref="InjectReceiveErrors"/> and
    /// <see cref="AcknowledgePresent"/> = false (every frame gets an ACK error and is retried) move the
    /// TEC/REC counters (CxEC) by the CAN rules (+8 per transmit error, +1 per receive error, -1 per
    /// success); CxINTF shows EWARN/TXWARN/RXWARN (96), TXBP/RXBP (128) and TXBO (TEC > 255: bus-off, no
    /// transmissions, automatic recovery after 128 x 11 bit times). ERRIF is raised on every state change,
    /// TXERR marks the buffer that hit an error.
    /// </summary>
    public class dsPIC30_CAN : dsPIC30_Sfr, ICAN
    {
        public dsPIC30_CAN(IMachine machine, dsPIC30_SystemControl system = null, ulong frequency = 30000000, bool instantTransmit = false) : base(machine, 0x9C)
        {
            this.system = system;
            this.frequency = frequency;
            this.instantTransmit = instantTransmit;
            IRQ = new GPIO();
            busTimer = new LimitTimer(machine.ClockSource, 1000000000, this, "can-tx", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            busTimer.LimitReached += FrameDone;
            recovery = new LimitTimer(machine.ClockSource, 1000000000, this, "can-busoff", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            recovery.LimitReached += Recovered;
            Reset();
        }

        /// <summary>False: no other node acknowledges, so every transmission fails and is retried.</summary>
        public bool AcknowledgePresent { get; set; } = true;

        public int TransmitErrorCount => tec;
        public int ReceiveErrorCount => rec;

        /// <summary>Count <paramref name="count"/> transmit errors (+8 each), as from bit or form errors on the bus.</summary>
        public void InjectTransmitErrors(int count)
        {
            tec += 8 * count;
            UpdateErrorState();
        }

        /// <summary>Count <paramref name="count"/> receive errors (+1 each).</summary>
        public void InjectReceiveErrors(int count)
        {
            rec = Math.Min(255, rec + count);
            UpdateErrorState();
        }

        /// <summary>Nominal bit rate from CxCFG1/CxCFG2 in bit/s.</summary>
        public double BitRate
        {
            get
            {
                var cfg1 = regs[0x92 / 2];
                var cfg2 = regs[0x94 / 2];
                var fcy = (double)(system?.CpuFrequency ?? frequency);
                var fcan = (regs[Ctrl / 2] & 0x0800) != 0 ? fcy : 4 * fcy;
                var tq = 2.0 * ((cfg1 & 0x3F) + 1) / fcan;
                var prseg = (cfg2 & 7) + 1;
                var seg1 = ((cfg2 >> 3) & 7) + 1;
                var seg2 = (cfg2 & 0x80) != 0 ? ((cfg2 >> 8) & 7) + 1 : Math.Max(seg1, 2);
                return 1.0 / ((1 + prseg + seg1 + seg2) * tq);
            }
        }

        public GPIO IRQ { get; }

        public event Action<CANMessageFrame> FrameSent;

        public override void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[Ctrl / 2] = 0x0480;     // REQOP = OPMODE = configuration
            busTimer.Enabled = false;
            sending = -1;
            tec = rec = 0;
            busOff = false;
            UpdateIrq(0);
        }

        public void OnFrameReceived(CANMessageFrame frame)
        {
            var mode = OpMode;
            if(mode == ModeDisable)
            {
                regs[Intf / 2] |= 0x0040;        // WAKIF: bus activity while disabled
                UpdateIrq(0x0040);
                return;
            }
            if(mode == ModeConfig || mode == ModeLoopback)
            {
                return;
            }
            Receive(frame, mode == ModeListenAll);
        }

        protected override ushort Read(long offset)
        {
            return offset < Size ? regs[offset / 2] : (ushort)0;
        }

        // CxEC (0x9A) is read-only

        protected override void Write(long offset, ushort value, ushort mask)
        {
            if(offset >= Size)
            {
                return;
            }
            var i = offset / 2;
            var old = regs[i];
            switch(offset)
            {
            case Ctrl:
            {
                var v = Merge(old, value, mask);
                var reqop = (v >> 8) & 7;
                v = (ushort)((v & ~0x00E0 & ~0x1000) | (reqop << 5));        // OPMODE follows; ABAT completes
                if((v & 0x1000) != 0 || (value & mask & 0x1000) != 0)
                {
                    foreach(var tx in TxCon)
                    {
                        if((regs[tx / 2] & 0x0008) != 0 && Array.IndexOf(TxCon, tx) != sending)
                        {
                            regs[tx / 2] = (ushort)((regs[tx / 2] & ~0x0008) | 0x0040);     // TXABT
                        }
                    }
                }
                regs[i] = (ushort)((v & ~0x000E) | (Icode() << 1));
                return;
            }
            case Intf:
                // flags are cleared by software (write 0); the error-state bits 8-13 follow the counters
                regs[i] = (ushort)((old & (value | ~mask) & ~0x3F00) | (old & 0x3F00));
                UpdateIrq(0);
                return;
            case Inte:
                regs[i] = (ushort)(Merge(old, value, mask) & 0x00FF);
                UpdateIrq(0);
                return;
            case 0x7E: case 0x8E:
                // RXFUL is cleared by software; FILHIT read-only
                regs[i] = (ushort)((old & ~0x0004 & ~0x0080) | (Merge(old, value, mask) & 0x0004) | (old & 0x0080 & (value | ~mask)));
                return;
            }
            if(offset == 0x9A)
            {
                return;
            }
            regs[i] = Merge(old, value, mask);
            if(Array.IndexOf(TxCon, (int)offset) >= 0 && (regs[i] & 0x0008) != 0 && (old & 0x0008) == 0)
            {
                TransmitPending();
            }
        }

        private int OpMode => (regs[Ctrl / 2] >> 5) & 7;

        private void TransmitPending()
        {
            var mode = OpMode;
            if(sending >= 0 || busOff || mode == ModeConfig || mode == ModeDisable || mode == ModeListen)
            {
                return;
            }
            // highest TXPRI first, then the higher buffer number
            var next = Enumerable.Range(0, 3).Where(b => (regs[TxCon[b] / 2] & 0x0008) != 0)
                .OrderByDescending(b => regs[TxCon[b] / 2] & 3).ThenByDescending(b => b).Cast<int?>().FirstOrDefault();
            if(next == null)
            {
                return;
            }
            sending = next.Value;
            var frame = BuildFrame(TxBase[sending]);
            if(instantTransmit)
            {
                FrameDone();
                return;
            }
            var bits = (frame.ExtendedFormat ? 67 : 47) + 8 * (frame.RemoteFrame ? 0 : frame.Data.Length);
            bits += bits / 5;            // typical bit stuffing
            busTimer.Enabled = false;
            busTimer.Limit = (ulong)Math.Max(1, Math.Round(bits * 1e9 / Math.Max(1, BitRate)));
            busTimer.Value = 0;
            busTimer.Enabled = true;
        }

        private void FrameDone()
        {
            var b = sending;
            sending = -1;
            if(b < 0 || (regs[TxCon[b] / 2] & 0x0008) == 0)
            {
                TransmitPending();
                return;
            }
            var frame = BuildFrame(TxBase[b]);
            if(!AcknowledgePresent && OpMode != ModeLoopback)
            {
                // ACK error: the frame stays requested and is retried; an error-passive node does not count it
                regs[TxCon[b] / 2] |= 0x0010;           // TXERR
                if(tec < 128)
                {
                    tec += 8;
                }
                UpdateErrorState();
                TransmitPending();
                return;
            }
            regs[TxCon[b] / 2] &= unchecked((ushort)~0x0078);
            if(tec > 0)
            {
                tec--;
                UpdateErrorState();
            }
            if(OpMode == ModeLoopback)
            {
                Receive(frame, false);
            }
            else
            {
                FrameSent?.Invoke(frame);
            }
            regs[Intf / 2] |= (ushort)(1 << (2 + b));
            UpdateIrq(1 << (2 + b));
            TransmitPending();
        }

        private CANMessageFrame BuildFrame(int b)
        {
            var sidw = regs[b / 2];
            var eidw = regs[b / 2 + 1];
            var dlcw = regs[b / 2 + 2];
            var sid = (uint)(((sidw >> 2) & 0x3F) | (((sidw >> 11) & 0x1F) << 6));
            var ext = (sidw & 1) != 0;
            var rtr = (dlcw & 0x0200) != 0;
            var dlc = Math.Min(8, (dlcw >> 3) & 0xF);
            var data = new byte[dlc];
            for(var k = 0; k < dlc; k++)
            {
                var w = regs[b / 2 + 3 + k / 2];
                data[k] = (byte)((k & 1) == 0 ? w : w >> 8);
            }
            if(ext)
            {
                var eid = (uint)(((dlcw >> 10) & 0x3F) | ((eidw & 0xFF) << 6) | (((eidw >> 12) & 0xF) << 14));
                return new CANMessageFrame(sid, eid, data, extendedFormat: true, remoteFrame: rtr);
            }
            return new CANMessageFrame(sid, data, extendedFormat: false, remoteFrame: rtr);
        }

        private void Receive(CANMessageFrame frame, bool acceptAll)
        {
            int filter = -1, buffer = -1;
            if(acceptAll)
            {
                buffer = (regs[0x8E / 2] & 0x80) == 0 ? 0 : 1;
            }
            else
            {
                for(var f = 0; f < 6 && filter < 0; f++)
                {
                    if(Matches(frame, f, f < 2 ? 0 : 1))
                    {
                        filter = f;
                    }
                }
                if(filter < 0)
                {
                    return;
                }
                if(filter < 2)
                {
                    buffer = (regs[0x8E / 2] & 0x80) == 0 ? 0 : ((regs[0x8E / 2] & 0x04) != 0 ? 1 : -1);
                }
                else
                {
                    buffer = 1;
                }
            }
            var con = buffer == 0 ? 0x8E : 0x7E;
            if(buffer < 0 || (regs[con / 2] & 0x80) != 0)
            {
                regs[Intf / 2] |= (ushort)(buffer == 1 ? 0x4000 : 0x8000);    // RXBnOVFL
                regs[Intf / 2] |= 0x0020;                                     // ERRIF
                UpdateIrq(0x0020);
                return;
            }
            if(rec > 0)
            {
                rec = rec > 127 ? 120 : rec - 1;
                UpdateErrorState();
            }
            var b = buffer == 0 ? 0x80 : 0x70;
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
            regs[b / 2] = (ushort)((sid << 2) | (frame.ExtendedFormat ? 1 : 0) | (frame.RemoteFrame && !frame.ExtendedFormat ? 2 : 0));
            regs[b / 2 + 1] = (ushort)((eid >> 6) & 0xFFF);
            var dlc = frame.Data?.Length ?? 0;
            regs[b / 2 + 2] = (ushort)((dlc & 0xF) | ((eid & 0x3F) << 10) | (frame.RemoteFrame ? 0x0200 : 0));
            for(var k = 0; k < 4; k++)
            {
                var lo = 2 * k < dlc ? frame.Data[2 * k] : 0;
                var hi = 2 * k + 1 < dlc ? frame.Data[2 * k + 1] : 0;
                regs[b / 2 + 3 + k] = (ushort)(lo | (hi << 8));
            }
            var hit = acceptAll ? 0 : filter;
            if(buffer == 0)
            {
                regs[con / 2] = (ushort)((regs[con / 2] & 0x0006) | 0x80 | (hit & 1) | (frame.RemoteFrame ? 8 : 0));
            }
            else
            {
                regs[con / 2] = (ushort)(0x80 | (hit & 7) | (frame.RemoteFrame ? 8 : 0));
            }
            regs[Intf / 2] |= (ushort)(1 << buffer);
            UpdateIrq(1 << buffer);
        }

        private bool Matches(CANMessageFrame frame, int f, int m)
        {
            var fb = FilterBase[f] / 2;
            var mb = MaskBase[m] / 2;
            var fsid = (uint)(regs[fb] >> 2) & 0x7FF;
            var msid = (uint)(regs[mb] >> 2) & 0x7FF;
            var exide = (regs[fb] & 1) != 0;
            var mide = (regs[mb] & 1) != 0;
            if(mide && exide != frame.ExtendedFormat)
            {
                return false;
            }
            uint sid = frame.ExtendedFormat ? (frame.Id >> 18) & 0x7FF : frame.Id & 0x7FF;
            if(((sid ^ fsid) & msid) != 0)
            {
                return false;
            }
            if(!frame.ExtendedFormat)
            {
                return true;
            }
            var feid = (uint)(((regs[fb + 1] & 0xFFF) << 6) | ((regs[fb + 2] >> 10) & 0x3F));
            var meid = (uint)(((regs[mb + 1] & 0xFFF) << 6) | ((regs[mb + 2] >> 10) & 0x3F));
            return (((frame.Id & 0x3FFFF) ^ feid) & meid) == 0;
        }

        private void UpdateErrorState()
        {
            ushort flags = 0;
            if(tec >= 96 || rec >= 96) { flags |= 0x0100; }      // EWARN
            if(rec >= 96) { flags |= 0x0200; }                   // RXWARN
            if(tec >= 96) { flags |= 0x0400; }                   // TXWARN
            if(rec >= 128) { flags |= 0x0800; }                  // RXBP
            if(tec >= 128) { flags |= 0x1000; }                  // TXBP
            if(tec > 255) { flags |= 0x2000; }                   // TXBO
            var old = (ushort)(regs[Intf / 2] & 0x3F00);
            regs[Intf / 2] = (ushort)((regs[Intf / 2] & ~0x3F00) | flags);
            regs[0x9A / 2] = (ushort)((Math.Min(255, tec) << 8) | Math.Min(255, rec));
            if(tec > 255 && !busOff)
            {
                busOff = true;
                busTimer.Enabled = false;
                sending = -1;
                // recovery after 128 occurrences of 11 recessive bits
                recovery.Enabled = false;
                recovery.Limit = (ulong)Math.Max(1, Math.Round(128 * 11 * 1e9 / Math.Max(1, BitRate)));
                recovery.Value = 0;
                recovery.Enabled = true;
            }
            if(old != flags)
            {
                regs[Intf / 2] |= 0x0020;                         // ERRIF
                UpdateIrq(0x0020);
            }
        }

        private void Recovered()
        {
            busOff = false;
            tec = rec = 0;
            UpdateErrorState();
            TransmitPending();
        }

        private int Icode()
        {
            var active = regs[Intf / 2] & regs[Inte / 2] & 0xFF;
            if((active & 0x20) != 0) return 1;
            if((active & 0x10) != 0) return 2;
            if((active & 0x08) != 0) return 3;
            if((active & 0x04) != 0) return 4;
            if((active & 0x02) != 0) return 5;
            if((active & 0x01) != 0) return 6;
            if((active & 0x40) != 0) return 7;
            return 0;
        }

        private void UpdateIrq(int newFlags)
        {
            var ctrl = regs[Ctrl / 2];
            regs[Ctrl / 2] = (ushort)((ctrl & ~0x000E) | (Icode() << 1));
            if((newFlags & regs[Inte / 2]) != 0)
            {
                IRQ.Blink();
            }
        }

        private readonly ushort[] regs = new ushort[0x9C / 2];
        private int sending = -1;
        private int tec, rec;
        private bool busOff;
        private readonly LimitTimer recovery;
        private readonly LimitTimer busTimer;
        private readonly dsPIC30_SystemControl system;
        private readonly ulong frequency;
        private readonly bool instantTransmit;

        private const int Ctrl = 0x90, Intf = 0x96, Inte = 0x98;
        private const int ModeNormal = 0, ModeDisable = 1, ModeLoopback = 2, ModeListen = 3, ModeConfig = 4, ModeListenAll = 7;
        private static readonly int[] TxBase = { 0x60, 0x50, 0x40 };
        private static readonly int[] TxCon = { 0x6E, 0x5E, 0x4E };
        private static readonly int[] FilterBase = { 0x00, 0x08, 0x10, 0x18, 0x20, 0x28 };
        private static readonly int[] MaskBase = { 0x30, 0x38 };
    }
}
