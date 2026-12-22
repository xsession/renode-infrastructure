//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Network;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CAN;
using Antmicro.Renode.Core.CAN;

namespace Antmicro.Renode.Peripherals.Concerto
{
    /// <summary>
    /// TI D_CAN (SPRUH22 chapter 23), 32 message objects; CAN0 at 0x40070000, CAN1 at 0x40074000 (M3).
    /// Registers: CTL (Init, IE0, SIE, EIE, DAR, CCE, Test, SWR, IE1), ES (LEC, TxOK, RxOK, EPass, EWarn,
    /// BOff; TxOK/RxOK clear and LEC becomes 7 on read), ERRC, BTR (stored; frames are not timed), INT
    /// (Int0ID: 0x8000 status or the lowest pending object on line 0; Int1ID: line 1), TEST (LBack,
    /// Silent, Rx = 1), PERR, ABOTR, TXRQ, NWDAT, INTPND, MSGVAL, INTMUX (objects on line 1), the IF1/IF2
    /// interface sets (CMD: message number, Busy 0, DataB, DataA, TxRqst/NewDat, ClrIntPnd, Control, Arb,
    /// Mask, WR/RD; the transfer starts when its low byte is written; MSK; ARB: ID 28:0 (standard IDs in 28:18), Dir, Xtd, MsgVal; MCTL: DLC, EoB, TxRqst,
    /// RmtEn, RxIE, TxIE, UMask, IntPnd, MsgLst, NewDat; DATA/DATB bytes 0-7, byte 0 lowest) and IF3
    /// (stored). Transmission: a valid transmit object with TxRqst leaves at once (lowest number first)
    /// unless Init or the controller is bus-off; with TEST.LBack it is also received by this node, with
    /// Silent it is only looped back. Reception: acceptance filtering over the valid receive objects in
    /// order (UMask with MSK/MXtd/MDir), FIFO buffers (EoB ends a buffer, filled while NewDat is clear),
    /// NewDat, MsgLst, IntPnd with RxIE; remote frames answered by transmit objects with RmtEn. Error
    /// counters and bus errors are not modelled. Outputs INT0, INT1 (levels).
    /// </summary>
    public class Concerto_DCAN : IDoubleWordPeripheral, IWordPeripheral, IBytePeripheral, IKnownSize, ICAN
    {
        public Concerto_DCAN(IMachine machine)
        {
            this.machine = machine;
            INT0 = new GPIO();
            INT1 = new GPIO();
            for(var i = 0; i < 32; i++)
            {
                objects[i] = new MessageObject();
            }
            ifs = new[] { new InterfaceSet(), new InterfaceSet(), new InterfaceSet() };
            Reset();
        }

        public long Size => 0x4000;
        public GPIO INT0 { get; }
        public GPIO INT1 { get; }
        public event Action<CANMessageFrame> FrameSent;

        public void Reset()
        {
            ctl = 0x1401;       // Init, PMD 0x5
            es = 0x7;
            btr = 0x2301;
            test = 0;
            abotr = 0;
            intmux = 0;
            statusInt = false;
            foreach(var o in objects)
            {
                o.Reset();
            }
            foreach(var f in ifs)
            {
                f.Reset();
            }
            Update();
        }

        public void OnFrameReceived(CANMessageFrame frame)
        {
            if(Init || ((ctl & (1u << 7)) != 0 && (test & 0x110) != 0))
            {
                return;     // initialisation, or loopback mode: internal or external: frames from the bus are ignored
            }
            Receive(frame);
        }

        public byte ReadByte(long offset) => (byte)(ReadDoubleWord(offset & ~3L) >> (int)(8 * (offset & 3)));
        public ushort ReadWord(long offset) => (ushort)(ReadDoubleWord(offset & ~3L) >> (int)(8 * (offset & 2)));
        public void WriteByte(long offset, byte value) => WritePart(offset, value, 0xFF);
        public void WriteWord(long offset, ushort value) => WritePart(offset, value, 0xFFFF);

        // TI's driver writes IFxCMD in halves, the upper one first: the transfer starts with the message number
        private void WritePart(long offset, uint value, uint mask)
        {
            var register = offset & ~3L;
            var shift = (int)(8 * (offset & 3));
            var merged = ReadDoubleWord(register) & ~(mask << shift) | (value << shift);
            if((register == 0x100 || register == 0x120) && shift != 0)
            {
                ifs[(register - 0x100) / 0x20].Cmd = merged & 0x00FFC0FF;
                return;
            }
            WriteDoubleWord(register, merged);
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset >= 0x100 && offset < 0x160)
            {
                return ReadInterface((int)((offset - 0x100) / 0x20), offset & 0x1F);
            }
            switch(offset)
            {
            case 0x00: return ctl;
            case 0x04:
            {
                var v = es;
                es = (es & ~0x18u) | 7;      // TxOK/RxOK clear, LEC = no change
                statusInt = false;
                Update();
                return v;
            }
            case 0x08: return 0;
            case 0x0C: return btr;
            case 0x10: return IntId();
            case 0x14: return test | (1u << 7);     // Rx pin reads recessive
            case 0x1C: return 0;
            case 0x80: return abotr;
            case 0x88: return Bits(o => o.TxRqst);
            case 0x9C: return Bits(o => o.NewDat);
            case 0xB0: return Bits(o => o.IntPnd);
            case 0xC4: return Bits(o => o.MsgVal);
            case 0xD8: return intmux;
            case 0x160: return ifs[2].Update;
            default: return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset >= 0x100 && offset < 0x160)
            {
                WriteInterface((int)((offset - 0x100) / 0x20), offset & 0x1F, value);
                return;
            }
            switch(offset)
            {
            case 0x00:
                if((value & (1u << 15)) != 0)
                {
                    Reset();
                    return;
                }
                var leavingInit = Init && (value & 1) == 0;
                ctl = value & 0x033F3EEF;
                if(leavingInit)
                {
                    TransmitPending();
                }
                Update();
                break;
            case 0x04: es &= ~(value & 0x18); break;
            case 0x0C: if(Init && (ctl & (1u << 6)) != 0) { btr = value; } break;
            case 0x14: if((ctl & (1u << 7)) != 0) { test = value & 0x37F & ~(1u << 7); } break;
            case 0x80: abotr = value; break;
            case 0xD8: intmux = value; Update(); break;
            case 0x160: ifs[2].Update = value; break;
            }
        }

        private bool Init => (ctl & 1) != 0;

        private uint Bits(Func<MessageObject, bool> f)
        {
            uint v = 0;
            for(var i = 0; i < 32; i++)
            {
                if(f(objects[i]))
                {
                    v |= 1u << i;
                }
            }
            return v;
        }

        private uint ReadInterface(int n, long reg)
        {
            var f = ifs[n];
            switch(reg)
            {
            case 0x00: return f.Cmd & ~(1u << 15);      // never busy
            case 0x04: return f.Mask;
            case 0x08: return f.Arb;
            case 0x0C: return f.Mctl;
            case 0x10: return f.DataA;
            case 0x14: return f.DataB;
            default: return 0;
            }
        }

        private void WriteInterface(int n, long reg, uint value)
        {
            if(n == 2)
            {
                return;     // IF3 is read-only (observation)
            }
            var f = ifs[n];
            switch(reg)
            {
            case 0x00:
                f.Cmd = value & 0x00FFC0FF;
                Transfer(f);
                break;
            case 0x04: f.Mask = value; break;
            case 0x08: f.Arb = value; break;
            case 0x0C: f.Mctl = value & 0xFF8F; break;
            case 0x10: f.DataA = value; break;
            case 0x14: f.DataB = value; break;
            }
        }

        private void Transfer(InterfaceSet f)
        {
            var number = (int)(f.Cmd & 0xFF);
            if(number < 1 || number > 32)
            {
                return;
            }
            var o = objects[number - 1];
            var write = (f.Cmd & (1u << 23)) != 0;
            bool mask = (f.Cmd & (1u << 22)) != 0, arb = (f.Cmd & (1u << 21)) != 0, control = (f.Cmd & (1u << 20)) != 0;
            bool clrIntPnd = (f.Cmd & (1u << 19)) != 0, txNew = (f.Cmd & (1u << 18)) != 0;
            bool dataA = (f.Cmd & (1u << 17)) != 0, dataB = (f.Cmd & (1u << 16)) != 0;
            if(write)
            {
                if(mask)
                {
                    o.Mask = f.Mask;
                }
                if(arb)
                {
                    o.Arb = f.Arb;
                }
                if(control)
                {
                    o.Mctl = f.Mctl;
                }
                if(dataA)
                {
                    o.DataA = f.DataA;
                }
                if(dataB)
                {
                    o.DataB = f.DataB;
                }
                if(txNew)
                {
                    o.TxRqst = true;
                }
                if(clrIntPnd)
                {
                    o.IntPnd = false;
                }
                TransmitPending();
            }
            else
            {
                if(mask)
                {
                    f.Mask = o.Mask;
                }
                if(arb)
                {
                    f.Arb = o.Arb;
                }
                if(control)
                {
                    f.Mctl = o.Mctl;
                }
                if(dataA)
                {
                    f.DataA = o.DataA;
                }
                if(dataB)
                {
                    f.DataB = o.DataB;
                }
                // the interface keeps the values read; the message object's flags are cleared
                if(clrIntPnd)
                {
                    o.IntPnd = false;
                }
                if(txNew)
                {
                    o.NewDat = false;
                }
            }
            Update();
        }

        private void TransmitPending()
        {
            if(Init || (es & (1u << 7)) != 0 || transmitting)
            {
                return;
            }
            transmitting = true;
            try
            {
                for(var i = 0; i < 32; i++)
                {
                    var o = objects[i];
                    if(!o.MsgVal || !o.TxRqst)
                    {
                        continue;
                    }
                    o.TxRqst = false;
                    var frame = CANMessageFrame.CreateWithExtendedId(o.Xtd ? o.Id : o.Id << 18, o.Data(), o.Xtd, !o.Dir);
                    es |= 1u << 3;          // TxOK
                    es &= ~7u;              // LEC no error
                    if(o.TxIE)
                    {
                        o.IntPnd = true;
                    }
                    if((ctl & (1u << 2)) != 0)
                    {
                        statusInt = true;
                    }
                    this.Log(LogLevel.Noisy, "sent {0}", frame);
                    var loop = (ctl & (1u << 7)) != 0 && (test & 0x110) != 0;
                    var silent = (ctl & (1u << 7)) != 0 && (test & (1u << 3)) != 0;
                    if(!silent)
                    {
                        FrameSent?.Invoke(frame);
                    }
                    if(loop)
                    {
                        Receive(frame);
                    }
                }
            }
            finally
            {
                transmitting = false;
            }
            Update();
        }

        private void Receive(CANMessageFrame frame)
        {
            var id = frame.Id;
            for(var i = 0; i < 32; i++)
            {
                var o = objects[i];
                if(!o.MsgVal)
                {
                    continue;
                }
                if(frame.RemoteFrame)
                {
                    // a remote frame asks a transmit object (Dir = 1) with RmtEn to send
                    if(o.Dir && o.Matches(id, frame.ExtendedFormat, true) && o.RmtEn)
                    {
                        o.TxRqst = true;
                        TransmitPending();
                        return;
                    }
                    continue;
                }
                if(o.Dir || !o.Matches(id, frame.ExtendedFormat, false))
                {
                    continue;
                }
                // FIFO buffer: skip objects that still hold unread data unless this is the end of the buffer
                if(o.NewDat && !o.EoB)
                {
                    continue;
                }
                if(o.NewDat)
                {
                    o.MsgLst = true;
                }
                o.Store(frame, id);
                o.NewDat = true;
                if(o.RxIE)
                {
                    o.IntPnd = true;
                }
                es |= 1u << 4;      // RxOK
                if((ctl & (1u << 2)) != 0)
                {
                    statusInt = true;
                }
                Update();
                return;
            }
        }

        private uint IntId()
        {
            uint id0 = 0, id1 = 0;
            if(statusInt && (ctl & (1u << 1)) != 0)
            {
                id0 = 0x8000;
            }
            for(var i = 0; i < 32; i++)
            {
                if(!objects[i].IntPnd)
                {
                    continue;
                }
                if((intmux & (1u << i)) != 0)
                {
                    if(id1 == 0)
                    {
                        id1 = (uint)(i + 1);
                    }
                }
                else if(id0 == 0)
                {
                    id0 = (uint)(i + 1);
                }
            }
            return id0 | (id1 << 16);
        }

        private void Update()
        {
            var id = IntId();
            INT0.Set((ctl & (1u << 1)) != 0 && (id & 0xFFFF) != 0);
            INT1.Set((ctl & (1u << 17)) != 0 && (id >> 16) != 0);
        }

        private readonly IMachine machine;
        private readonly MessageObject[] objects = new MessageObject[32];
        private readonly InterfaceSet[] ifs;
        private uint ctl, es, btr, test, abotr, intmux;
        private bool statusInt, transmitting;

        private class InterfaceSet
        {
            public void Reset()
            {
                Cmd = Mask = Arb = Mctl = DataA = DataB = Update = 0;
                Mask = 0xFFFFFFFF;
            }

            public uint Cmd, Mask, Arb, Mctl, DataA, DataB, Update;
        }

        private class MessageObject
        {
            public void Reset()
            {
                Mask = 0xFFFFFFFF;
                Arb = Mctl = DataA = DataB = 0;
            }

            public uint Mask, Arb, Mctl, DataA, DataB;

            public bool MsgVal => (Arb & (1u << 31)) != 0;
            public bool Xtd => (Arb & (1u << 30)) != 0;
            public bool Dir => (Arb & (1u << 29)) != 0;
            public uint Id => Xtd ? Arb & 0x1FFFFFFF : (Arb >> 18) & 0x7FF;
            public bool EoB => (Mctl & (1u << 7)) != 0;
            public bool RmtEn => (Mctl & (1u << 9)) != 0;
            public bool RxIE => (Mctl & (1u << 10)) != 0;
            public bool TxIE => (Mctl & (1u << 11)) != 0;
            public bool UMask => (Mctl & (1u << 12)) != 0;
            public bool TxRqst { get => Flag(8); set => Set(8, value); }
            public bool IntPnd { get => Flag(13); set => Set(13, value); }
            public bool MsgLst { get => Flag(14); set => Set(14, value); }
            public bool NewDat { get => Flag(15); set => Set(15, value); }

            public byte[] Data()
            {
                var n = Math.Min(8, (int)(Mctl & 0xF));
                var d = new byte[n];
                for(var i = 0; i < n; i++)
                {
                    d[i] = (byte)((i < 4 ? DataA : DataB) >> (8 * (i & 3)));
                }
                return d;
            }

            public bool Matches(uint id, bool xtd, bool remote)
            {
                if(!UMask)
                {
                    return Xtd == xtd && Id == id;
                }
                var mxtd = (Mask & (1u << 31)) != 0;
                if(mxtd && Xtd != xtd)
                {
                    return false;
                }
                var m = Xtd ? Mask & 0x1FFFFFFF : (Mask >> 18) & 0x7FF;
                return ((Id ^ id) & m) == 0;
            }

            public void Store(CANMessageFrame frame, uint id)
            {
                // with acceptance masking the received identifier replaces the object's
                Arb = (Arb & 0xE0000000) | (frame.ExtendedFormat ? id & 0x1FFFFFFF : (id & 0x7FF) << 18);
                var d = frame.Data ?? new byte[0];
                Mctl = (Mctl & ~0xFu) | (uint)Math.Min(8, d.Length);
                DataA = DataB = 0;
                for(var i = 0; i < Math.Min(8, d.Length); i++)
                {
                    if(i < 4)
                    {
                        DataA |= (uint)d[i] << (8 * i);
                    }
                    else
                    {
                        DataB |= (uint)d[i] << (8 * (i - 4));
                    }
                }
            }

            private bool Flag(int b) => (Mctl & (1u << b)) != 0;
            private void Set(int b, bool v) => Mctl = v ? Mctl | (1u << b) : Mctl & ~(1u << b);
        }
    }
}
