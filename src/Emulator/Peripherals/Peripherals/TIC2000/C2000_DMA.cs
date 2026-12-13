//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.TIC2000
{
    /// <summary>
    /// DMA (0x1000, 0xE0 words): DMACTRL, DEBUGCTRL, REVISION, PRIORITYCTRL1, PRIORITYSTAT and six
    /// channels of 0x20 words at 0x20 (MODE, CONTROL, burst/transfer/wrap sizes, counts and steps,
    /// shadow and active address pointers). All registers are EALLOW protected.
    ///
    /// GPIO inputs are the PERINTSEL trigger numbers (1 ADCINT1, 2 ADCINT2, 3-5 XINT1-3, 7-10 and
    /// 30-31 USB endpoints, 11-13 TINT0-2, 14 MXEVTA, 15 MREVTA, 18-29 ePWM2-7 SOCA/SOCB); a rising
    /// edge latches PERINTFLG of every channel selecting it (OVRFLG when already latched).
    /// Inputs 32-37 are level requests of channels 1-6 (SPI FIFOs): they trigger for as long as they are active.
    /// A latched trigger on a running channel with PERINTE runs the state machine of SPRUH18
    /// figure 11-5: at the start of a transfer the shadow pointers become active and the counts
    /// are loaded (channel interrupt when CHINTMODE = 0); each burst moves BURST_SIZE + 1 16-bit words
    /// (as 16-bit or, with DATASIZE, (BURST_SIZE + 1) / 2 32-bit transfers) with the burst steps, then adds the transfer steps and handles
    /// the wrap counters; ONESHOT runs all bursts on one trigger. At the end TRANSFERSTS clears,
    /// RUNSTS too unless CONTINUOUS, and the interrupt fires when CHINTMODE = 1.
    /// Transfers complete instantly on the trigger (no bus cycles or arbitration) and may access
    /// any address; channel 1 high priority only changes the order of pending channels.
    /// Outputs CH1-CH6 are DINTCH1-6.
    /// </summary>
    public class C2000_DMA : C2000_Peripheral, IGPIOReceiver
    {
        /// <summary>The C28x whose address map the DMA uses (needed when other CPUs share the machine).</summary>
        public CPU.C2000 Cpu { get; set; }

        /// <summary>SRC/DST_WRAP_SIZE after a reset: 0 in the manuals of the older chips. On the F28004x it has to be 0xFFFF (no wrapping): TI's
        /// examples (adc_ex6, dma_ex1, lin_ex3 and others) move whole buffers without writing these registers.</summary>
        public ushort WrapSizeAfterReset
        {
            get => wrapSizeAfterReset;
            set
            {
                wrapSizeAfterReset = value;
                Reset();
            }
        }

        public C2000_DMA(IMachine machine) : base(machine, 0xE0)
        {
            CH1 = new GPIO();
            CH2 = new GPIO();
            CH3 = new GPIO();
            CH4 = new GPIO();
            CH5 = new GPIO();
            CH6 = new GPIO();
            irq = new[] { CH1, CH2, CH3, CH4, CH5, CH6 };
            for(var i = 0; i < 6; i++)
            {
                ch[i] = new Channel();
            }
            Reset();
        }

        public GPIO CH1 { get; }
        public GPIO CH2 { get; }
        public GPIO CH3 { get; }
        public GPIO CH4 { get; }
        public GPIO CH5 { get; }
        public GPIO CH6 { get; }

        public override void Reset()
        {
            debugctrl = 0;
            priority1 = 0;
            foreach(var c in ch)
            {
                c.Reset();
                c.SrcWrapSize = c.DstWrapSize = wrapSizeAfterReset;
            }
        }

        public void OnGPIO(int number, bool value)
        {
            if(number >= LevelInputs && number < LevelInputs + 6)
            {
                request[number - LevelInputs] = value;
                Service();
                return;
            }
            if(!value || number <= 0 || number > 31)
            {
                return;
            }
            for(var i = 0; i < 6; i++)
            {
                if((ch[i].Mode & 0x1F) == number)
                {
                    Trigger(i);
                }
            }
            Service();
        }

        protected override ushort Read(int word)
        {
            if(word < 0x20)
            {
                switch(word)
                {
                case 0x1: return debugctrl;
                case 0x2: return 0;            // REVISION
                case 0x4: return priority1;
                case 0x6: return 0;            // PRIORITYSTAT: nothing in flight between CPU accesses
                default: return 0;
                }
            }
            var n = (word - 0x20) / 0x20;
            if(n >= 6)
            {
                return 0;
            }
            var c = ch[n];
            var r = (word - 0x20) % 0x20;
            switch(r)
            {
            case 0x0: return c.Mode;
            case 0x1: return c.Status;
            case 0x2: return c.BurstSize;
            case 0x3: return c.BurstCount;
            case 0x4: return (ushort)c.SrcBurstStep;
            case 0x5: return (ushort)c.DstBurstStep;
            case 0x6: return c.TransferSize;
            case 0x7: return c.TransferCount;
            case 0x8: return (ushort)c.SrcTransferStep;
            case 0x9: return (ushort)c.DstTransferStep;
            case 0xA: return c.SrcWrapSize;
            case 0xB: return c.SrcWrapCount;
            case 0xC: return (ushort)c.SrcWrapStep;
            case 0xD: return c.DstWrapSize;
            case 0xE: return c.DstWrapCount;
            case 0xF: return (ushort)c.DstWrapStep;
            }
            var p = c.Pointers[(r - 0x10) / 2];
            return (r & 1) == 0 ? (ushort)p : (ushort)(p >> 16);
        }

        protected override void Write(int word, ushort value)
        {
            if(!Eallow)
            {
                return;
            }
            if(word < 0x20)
            {
                switch(word)
                {
                case 0x0:
                    if(Bit(value, 0))
                    {
                        Reset();        // HARDRESET
                    }
                    break;
                case 0x1: debugctrl = (ushort)(value & 0x8000); break;
                case 0x4: priority1 = (ushort)(value & 1); break;
                }
                return;
            }
            var n = (word - 0x20) / 0x20;
            if(n >= 6)
            {
                return;
            }
            var c = ch[n];
            var r = (word - 0x20) % 0x20;
            switch(r)
            {
            case 0x0: c.Mode = (ushort)(value & 0xCF9F); break;
            case 0x1: Control(n, value); return;
            case 0x2: c.BurstSize = (ushort)(value & 0x1F); break;
            case 0x4: c.SrcBurstStep = (short)value; break;
            case 0x5: c.DstBurstStep = (short)value; break;
            case 0x6: c.TransferSize = value; break;
            case 0x8: c.SrcTransferStep = (short)value; break;
            case 0x9: c.DstTransferStep = (short)value; break;
            case 0xA: c.SrcWrapSize = value; break;
            case 0xC: c.SrcWrapStep = (short)value; break;
            case 0xD: c.DstWrapSize = value; break;
            case 0xF: c.DstWrapStep = (short)value; break;
            case 0x10: case 0x11: case 0x12: case 0x13:
            case 0x18: case 0x19: case 0x1A: case 0x1B:
                // shadow pointers (22-bit); the active ones are read only
                var i = (r - 0x10) / 2;
                var p = c.Pointers[i];
                p = (r & 1) == 0 ? (p & 0xFFFF0000) | value : (p & 0xFFFF) | ((uint)(value & 0x3F) << 16);
                c.Pointers[i] = p;
                break;
            }
        }

        private void Control(int n, ushort value)
        {
            var c = ch[n];
            if(Bit(value, 2))
            {
                // SOFTRESET
                c.Running = c.InTransfer = false;
                c.BurstCount = c.TransferCount = c.SrcWrapCount = c.DstWrapCount = 0;
            }
            if(Bit(value, 1))
            {
                c.Running = false;     // HALT
            }
            if(Bit(value, 4))
            {
                c.PerIntFlag = false;
            }
            if(Bit(value, 7))
            {
                c.Overflow = false;
                c.SyncError = false;
            }
            if(Bit(value, 3))
            {
                Trigger(n);            // PERINTFRC
            }
            if(Bit(value, 0))
            {
                c.Running = true;       // RUN
            }
            Service();
        }

        private const int LevelInputs = 32;
        private readonly bool[] request = new bool[6];

        private void Trigger(int n)
        {
            var c = ch[n];
            this.Log(LogLevel.Noisy, "CH{0} trigger (flag {1}, run {2}, servicing {3})", n + 1, c.PerIntFlag, c.Running, servicing);
            if(!Bit(c.Mode, 8))
            {
                return;                 // PERINTE off: neither peripheral nor software triggers
            }
            if(c.PerIntFlag)
            {
                c.Overflow = true;
                if(Bit(c.Mode, 7))
                {
                    irq[n].Blink();
                }
            }
            c.PerIntFlag = true;
        }

        private void Service()
        {
            if(servicing)
            {
                return;
            }
            servicing = true;
            try
            {
                // channel order (CH1 first); repeat while triggers arrive during a burst (e.g. a
                // McBSP fed by this DMA raising XRDY again), bounded against runaway loops
                for(var pass = 0; pass < 0x10000; pass++)
                {
                    var any = false;
                    for(var i = 0; i < 6; i++)
                    {
                        var c = ch[i];
                        if(c.Running && (c.PerIntFlag || request[i]) && Bit(c.Mode, 8))
                        {
                            RunBursts(i);
                            any = true;
                        }
                    }
                    if(!any)
                    {
                        break;
                    }
                }
            }
            finally
            {
                servicing = false;
            }
        }

        private void RunBursts(int n)
        {
            var c = ch[n];
            var guard = 0;
            do
            {
                if(!c.InTransfer)
                {
                    // start of a transfer
                    c.Pointers[2] = c.Pointers[0];      // SRC_BEG_ADDR_ACTIVE
                    c.Pointers[3] = c.Pointers[1];      // SRC_ADDR_ACTIVE
                    c.Pointers[6] = c.Pointers[4];
                    c.Pointers[7] = c.Pointers[5];
                    c.TransferCount = c.TransferSize;
                    c.SrcWrapCount = c.SrcWrapSize;
                    c.DstWrapCount = c.DstWrapSize;
                    c.InTransfer = true;
                    if(!Bit(c.Mode, 9) && Bit(c.Mode, 15))
                    {
                        irq[n].Blink();
                    }
                }
                c.PerIntFlag = false;
                this.Log(LogLevel.Noisy, "CH{0} burst, TRANSFER_COUNT {1}", n + 1, c.TransferCount);
                Burst(c);
                if(c.TransferCount == 0)
                {
                    c.InTransfer = false;
                    if(!Bit(c.Mode, 11))
                    {
                        c.Running = false;
                    }
                    if(Bit(c.Mode, 9) && Bit(c.Mode, 15))
                    {
                        irq[n].Blink();
                    }
                    return;
                }
                Wrap(ref c.Pointers[2], ref c.Pointers[3], ref c.SrcWrapCount, c.SrcWrapSize, c.SrcWrapStep);
                Wrap(ref c.Pointers[6], ref c.Pointers[7], ref c.DstWrapCount, c.DstWrapSize, c.DstWrapStep);
                c.TransferCount--;
            }
            while(Bit(c.Mode, 10) && ++guard < 0x10000);
        }

        private static void Wrap(ref uint beg, ref uint addr, ref ushort count, ushort size, short step)
        {
            if(count == 0)
            {
                beg = (uint)(beg + step) & 0x3FFFFF;
                addr = beg;
                count = size;
            }
            else
            {
                count--;
            }
        }

        private void Burst(Channel c)
        {
            var wide = Bit(c.Mode, 14);
            var bus = machine.SystemBus;
            c.BurstCount = c.BurstSize;
            while(true)
            {
                var src = c.Pointers[3] & 0x3FFFFF;
                var dst = c.Pointers[7] & 0x3FFFFF;
                if(wide)
                {
                    bus.WriteDoubleWord(2UL * (dst & ~1u), bus.ReadDoubleWord(2UL * (src & ~1u), Cpu), Cpu);
                }
                else
                {
                    bus.WriteWord(2UL * dst, bus.ReadWord(2UL * src, Cpu), Cpu);
                }
                // BURST_SIZE counts 16-bit words even for 32-bit transfers (SPRUH22 11.6):
                // a 32-bit transfer uses up two of them
                var used = wide ? 2 : 1;
                if(c.BurstCount < used)
                {
                    c.BurstCount = 0;
                    break;
                }
                c.BurstCount -= (ushort)used;
                c.Pointers[3] = (uint)(c.Pointers[3] + c.SrcBurstStep) & 0x3FFFFF;
                c.Pointers[7] = (uint)(c.Pointers[7] + c.DstBurstStep) & 0x3FFFFF;
            }
            c.Pointers[3] = (uint)(c.Pointers[3] + c.SrcTransferStep) & 0x3FFFFF;
            c.Pointers[7] = (uint)(c.Pointers[7] + c.DstTransferStep) & 0x3FFFFF;
        }

        private ushort debugctrl, priority1, wrapSizeAfterReset;
        private bool servicing;
        private readonly Channel[] ch = new Channel[6];
        private readonly GPIO[] irq;

        private class Channel
        {
            public void Reset()
            {
                Mode = 0;
                BurstSize = BurstCount = TransferSize = TransferCount = 0;
                SrcBurstStep = DstBurstStep = SrcTransferStep = DstTransferStep = SrcWrapStep = DstWrapStep = 0;
                SrcWrapSize = DstWrapSize = 0;
                SrcWrapCount = DstWrapCount = 0;
                Array.Clear(Pointers, 0, 8);
                Running = InTransfer = PerIntFlag = Overflow = SyncError = false;
            }

            public ushort Status => (ushort)((PerIntFlag ? 0x100 : 0) | (SyncError ? 0x400 : 0) | (InTransfer ? 0x800 : 0)
                | (Running ? 0x2000 : 0) | (Overflow ? 0x4000 : 0));

            public ushort Mode, BurstSize, BurstCount, TransferSize, TransferCount, SrcWrapSize, SrcWrapCount, DstWrapSize, DstWrapCount;
            public short SrcBurstStep, DstBurstStep, SrcTransferStep, DstTransferStep, SrcWrapStep, DstWrapStep;
            // 0 SRC_BEG_SHADOW, 1 SRC_SHADOW, 2 SRC_BEG_ACTIVE, 3 SRC_ACTIVE, 4-7 the same for DST
            public readonly uint[] Pointers = new uint[8];
            public bool Running, InTransfer, PerIntFlag, Overflow, SyncError;
        }
    }
}
