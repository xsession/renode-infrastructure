//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.MSPM0
{
    /// <summary>
    /// DMA (SLAU846 chapter 5, 0x4042A000): <c>channels</c> channels with DMATCTL (0x1110 + 4n:
    /// DMATSEL, DMATINT), DMACTL/DMASA/DMADA/DMASZ (0x1200 + 0x10 n) and DMAPRIO.
    /// Triggers: DMATSEL 0 = software (DMACTL.DMAREQ), 1/2 = generic subscribers FSUB_0/FSUB_1,
    /// 3.. = peripheral DMA triggers (GPIO inputs, numbered as in the datasheet DMA trigger table);
    /// with DMATINT the trigger is the completion of channel DMATSEL (chaining).
    /// DMATM: single (one element per trigger), block (DMASZ elements per trigger), repeated
    /// single and repeated block (size and addresses reload at the end; the channel stays enabled).
    /// Element widths 8/16/32/64 bit for source and destination (zero extension or truncation
    /// between them), increments unchanged/decrement/increment/stride 2-9. DMAEM fill mode writes
    /// the DMASA value itself (stepped by 1/2/4/8 with DMASRCINCR), gather mode reads 32-bit addresses
    /// from the source and copies the data they point to, table mode reads 64-bit (address, data)
    /// entries and writes the data to the address. DMAPREIRQ raises PREIRQCHn when the remaining count reaches 1, 2, 4,
    /// 8, 32, 64 or half the size. CPU_INT: DMACHn (bit n) at completion, PREIRQCHn (16 + n),
    /// ADDRERR 24 (unmapped address). GEN_EVENT (0x1050, FPUB_1) carries the same bits. At the end
    /// of a transfer the triggering peripheral is told (its DMA_DONE interrupt).
    /// Transfers complete instantly (no bus cycles or arbitration); DMAPRIO round robin and burst
    /// size, gather mode and DMAAUTOEN are stored only.
    /// </summary>
    public class MSPM0_DMA : MSPM0_Peripheral, IGPIOReceiver
    {
        public MSPM0_DMA(IMachine machine, int channels = 7) : base(machine, 0x2000, 1)
        {
            count = channels;
            ch = new Channel[16];
            for(var i = 0; i < 16; i++)
            {
                ch[i] = new Channel();
            }
            Reset();
        }

        public void OnGPIO(int number, bool value)
        {
            if(value)
            {
                TriggerSource(number, false);
            }
        }

        public override void OnSubscribedEvent(int port)
        {
            TriggerSource(1 + port, false);
        }

        protected override MSPM0_EventKind[] GroupKinds => new[] { MSPM0_EventKind.Generic, MSPM0_EventKind.None, MSPM0_EventKind.None };
        protected override int[] GroupPublisher => new[] { 1, 1, 1 };

        protected override void ResetRegisters()
        {
            prio = 0;
            for(var i = 0; i < 16; i++)
            {
                ch[i].Reset();
            }
        }

        protected override uint ReadRegister(long offset)
        {
            if(offset == 0x1100)
            {
                return prio;
            }
            if(offset >= 0x1110 && offset < 0x1150)
            {
                return ch[(offset - 0x1110) / 4].Tctl;
            }
            if(offset >= 0x1200 && offset < 0x1300)
            {
                var c = ch[(offset - 0x1200) / 0x10];
                switch(offset & 0xF)
                {
                case 0x0: return c.Ctl;
                case 0x4: return c.Sa;
                case 0x8: return c.Da;
                case 0xC: return c.Sz;
                }
            }
            return 0;
        }

        protected override void WriteRegister(long offset, uint value)
        {
            if(offset == 0x1100)
            {
                prio = value & 0x30001;
                return;
            }
            if(offset >= 0x1110 && offset < 0x1150)
            {
                ch[(offset - 0x1110) / 4].Tctl = value & 0xBF;
                return;
            }
            if(offset >= 0x1200 && offset < 0x1300)
            {
                var n = (int)((offset - 0x1200) / 0x10);
                if(n >= count)
                {
                    return;
                }
                var c = ch[n];
                switch(offset & 0xF)
                {
                case 0x0:
                    var wasEnabled = Bit(c.Ctl, 1);
                    c.Ctl = value & 0x33FF777E;
                    if(Bit(c.Ctl, 1) && !wasEnabled)
                    {
                        c.Latch();
                        Context.RetriggerDma();
                    }
                    if(Bit(value, 0) && Bit(c.Ctl, 1) && (c.Tctl & 0x80) == 0 && (c.Tctl & 0x3F) == 0)
                    {
                        Run(n);     // DMAREQ: software trigger
                    }
                    break;
                case 0x4: c.Sa = value; c.StartSa = value; break;
                case 0x8: c.Da = value; c.StartDa = value; break;
                case 0xC: c.Sz = value & 0xFFFF; c.StartSz = c.Sz; break;
                }
            }
        }

        private void TriggerSource(int source, bool fromChannel)
        {
            this.Log(LogLevel.Noisy, "trigger {0} (channel completion: {1})", source, fromChannel);
            for(var n = 0; n < count; n++)
            {
                var c = ch[n];
                var internalTrigger = (c.Tctl & 0x80) != 0;
                if(internalTrigger == fromChannel && (c.Tctl & 0x3F) == source && Bit(c.Ctl, 1))
                {
                    Run(n);
                }
            }
        }

        private void Run(int n)
        {
            if(running[n])
            {
                pending[n] = true;
                return;
            }
            running[n] = true;
            try
            {
                do
                {
                    pending[n] = false;
                    Transfer(n);
                }
                while(pending[n] && Bit(ch[n].Ctl, 1));
            }
            finally
            {
                running[n] = false;
            }
        }

        private void Transfer(int n)
        {
            var c = ch[n];
            if(!Bit(c.Ctl, 1) || c.Sz == 0)
            {
                return;
            }
            this.Log(LogLevel.Noisy, "CH{0} transfer, size {1}", n, c.Sz);
            var mode = (c.Ctl >> 28) & 3;
            var block = mode == 1 || mode == 3 || ((c.Ctl >> 24) & 3) == 2;    // fill is always a block
            var elements = block ? c.Sz : 1u;
            for(var i = 0u; i < elements && c.Sz > 0; i++)
            {
                MoveOne(n, c);
                c.Sz--;
                EarlyIrq(n, c);
            }
            if(c.Sz != 0)
            {
                return;
            }
            // transfer complete
            SetRaw(0, 1u << n);
            SetRaw(1, 1u << n);
            if((c.Tctl & 0x80) == 0)
            {
                Context.RaiseDmaDone((int)(c.Tctl & 0x3F));
            }
            if(mode >= 2)
            {
                c.Sz = c.StartSz;
                c.Sa = c.StartSa;
                c.Da = c.StartDa;
            }
            else
            {
                c.Ctl &= ~2u;       // DMAEN cleared
            }
            TriggerSource(n, true);  // chained channels
        }

        private void MoveOne(int n, Channel c)
        {
            var em = (c.Ctl >> 24) & 3;
            var srcIncr = (c.Ctl >> 16) & 0xF;
            var srcW = Width((c.Ctl >> 8) & 7);
            var dstW = Width((c.Ctl >> 12) & 7);
            switch(em)
            {
            case 3:
            {
                // table: 64-bit entries, address in the low word, data in the high word
                var address = Read(c.Sa, 4);
                var data = Read(c.Sa + 4, 4);
                Write(address, data, 4);
                c.Sa = Advance(c.Sa, srcIncr, 8);
                return;
            }
            case 2:
            {
                // fill: DMASA is the pattern, stepped by 1/2/4/8 (DMASRCWDTH) when SRCINCR says so
                Write(c.Da, c.Sa, dstW);
                var step = 1u << (int)((c.Ctl >> 8) & 3);
                if(srcIncr == 2)
                {
                    c.Sa -= step;
                }
                else if(srcIncr == 3)
                {
                    c.Sa += step;
                }
                c.Da = Advance(c.Da, (c.Ctl >> 20) & 0xF, dstW);
                return;
            }
            case 1:
            {
                // gather: the source is a table of 32-bit addresses
                var address = Read(c.Sa, 4);
                Write(c.Da, Read(address, srcW), dstW);
                c.Sa = Advance(c.Sa, srcIncr, 4);
                c.Da = Advance(c.Da, (c.Ctl >> 20) & 0xF, dstW);
                return;
            }
            }
            Write(c.Da, Read(c.Sa, srcW), dstW);
            c.Sa = Advance(c.Sa, srcIncr, srcW);
            c.Da = Advance(c.Da, (c.Ctl >> 20) & 0xF, dstW);
        }

        private void EarlyIrq(int n, Channel c)
        {
            var sel = (c.Ctl >> 4) & 7;
            if(sel == 0 || n >= 8)
            {
                return;
            }
            uint threshold;
            switch(sel)
            {
            case 1: threshold = 1; break;
            case 2: threshold = 2; break;
            case 3: threshold = 4; break;
            case 4: threshold = 8; break;
            case 5: threshold = 32; break;
            case 6: threshold = 64; break;
            default: threshold = c.StartSz / 2; break;
            }
            if(c.Sz == threshold)
            {
                SetRaw(0, 1u << (16 + n));
            }
        }

        private static int Width(uint code)
        {
            switch(code)
            {
            case 0: return 1;
            case 1: return 2;
            case 2: return 4;
            default: return 8;
            }
        }

        private static uint Advance(uint addr, uint incr, int width)
        {
            switch(incr)
            {
            case 0: return addr;
            case 2: return (uint)(addr - width);
            case 3: return (uint)(addr + width);
            default:
                return incr >= 8 ? (uint)(addr + width * (incr - 6)) : addr;
            }
        }

        private ulong Read(ulong addr, int width)
        {
            var bus = machine.SystemBus;
            if(bus.WhatIsAt(addr) == null)
            {
                SetRaw(0, 1u << 24);    // ADDRERR
                return 0;
            }
            switch(width)
            {
            case 1: return bus.ReadByte(addr);
            case 2: return bus.ReadWord(addr);
            case 4: return bus.ReadDoubleWord(addr);
            default: return bus.ReadDoubleWord(addr) | ((ulong)bus.ReadDoubleWord(addr + 4) << 32);
            }
        }

        private void Write(ulong addr, ulong value, int width)
        {
            var bus = machine.SystemBus;
            if(bus.WhatIsAt(addr) == null)
            {
                SetRaw(0, 1u << 24);
                return;
            }
            switch(width)
            {
            case 1: bus.WriteByte(addr, (byte)value); break;
            case 2: bus.WriteWord(addr, (ushort)value); break;
            case 4: bus.WriteDoubleWord(addr, (uint)value); break;
            default:
                bus.WriteDoubleWord(addr, (uint)value);
                bus.WriteDoubleWord(addr + 4, (uint)(value >> 32));
                break;
            }
        }

        private readonly int count;
        private readonly Channel[] ch;
        private readonly bool[] running = new bool[16], pending = new bool[16];
        private uint prio;

        private class Channel
        {
            public void Reset()
            {
                Ctl = Sa = Da = Sz = Tctl = 0;
                StartSa = StartDa = StartSz = 0;
            }

            public void Latch()
            {
                StartSa = Sa;
                StartDa = Da;
                StartSz = Sz;
            }

            public uint Ctl, Sa, Da, Sz, Tctl, StartSa, StartDa, StartSz;
        }
    }
}
