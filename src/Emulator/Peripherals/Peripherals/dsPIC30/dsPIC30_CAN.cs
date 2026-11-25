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

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>
    /// dsPIC30F CAN module (C1 at 0x0300, C2 at 0x03C0): acceptance filters RXF0-5, masks RXM0-1,
    /// transmit buffers TX0-2, receive buffers RX0-1, CxCTRL, CxCFG1/2, CxINTF, CxINTE, CxEC.
    /// TXREQ sends the frame at once (by TXPRI, then buffer number); received frames are filtered
    /// into RXB0 (RXM0 with RXF0/RXF1; DBEN overflows into RXB1) or RXB1 (RXM1 with RXF2-RXF5).
    /// Modes (REQOP, mirrored to OPMODE at once): normal, disable, loopback, listen-only,
    /// configuration, listen-all. Bit timing (CFG1/2) is stored only. IRQ goes to the CxIF source.
    /// Connect to a CANHub like any ICAN.
    /// </summary>
    public class dsPIC30_CAN : dsPIC30_Sfr, ICAN
    {
        public dsPIC30_CAN(IMachine machine) : base(machine, 0x9C)
        {
            IRQ = new GPIO();
            Reset();
        }

        public GPIO IRQ { get; }

        public event Action<CANMessageFrame> FrameSent;

        public override void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[Ctrl / 2] = 0x0480;     // REQOP = OPMODE = configuration
            UpdateIrq(0);
        }

        public void OnFrameReceived(CANMessageFrame frame)
        {
            var mode = OpMode;
            if(mode == ModeConfig || mode == ModeDisable || mode == ModeLoopback)
            {
                return;
            }
            Receive(frame, mode == ModeListenAll);
        }

        protected override ushort Read(long offset)
        {
            return offset < Size ? regs[offset / 2] : (ushort)0;
        }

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
                        regs[tx / 2] &= unchecked((ushort)~0x0008);
                    }
                }
                regs[i] = (ushort)((v & ~0x000E) | (Icode() << 1));
                return;
            }
            case Intf:
                // flags are cleared by software (write 0); the overflow/state bits too
                regs[i] = (ushort)(old & (value | ~mask));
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
            if(mode == ModeConfig || mode == ModeDisable || mode == ModeListen)
            {
                return;
            }
            // highest TXPRI first, then the higher buffer number
            var order = Enumerable.Range(0, 3).Where(b => (regs[TxCon[b] / 2] & 0x0008) != 0)
                .OrderByDescending(b => regs[TxCon[b] / 2] & 3).ThenByDescending(b => b).ToList();
            foreach(var b in order)
            {
                var frame = BuildFrame(TxBase[b]);
                regs[TxCon[b] / 2] &= unchecked((ushort)~0x0078);
                if(mode == ModeLoopback)
                {
                    Receive(frame, false);
                }
                else
                {
                    FrameSent?.Invoke(frame);
                }
                regs[Intf / 2] |= (ushort)(1 << (2 + b));
                UpdateIrq(1 << (2 + b));
            }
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

        private const int Ctrl = 0x90, Intf = 0x96, Inte = 0x98;
        private const int ModeNormal = 0, ModeDisable = 1, ModeLoopback = 2, ModeListen = 3, ModeConfig = 4, ModeListenAll = 7;
        private static readonly int[] TxBase = { 0x60, 0x50, 0x40 };
        private static readonly int[] TxCon = { 0x6E, 0x5E, 0x4E };
        private static readonly int[] FilterBase = { 0x00, 0x08, 0x10, 0x18, 0x20, 0x28 };
        private static readonly int[] MaskBase = { 0x30, 0x38 };
    }
}
