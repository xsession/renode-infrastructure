//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.TIC2000
{
    /// <summary>
    /// Sigma-delta filter module (SDFM1 of the F28004x, 0x5E00): four channels, each with a data filter (SincFast, Sinc1-3,
    /// ratio 1-256, 16 or 32-bit results, 16-entry FIFO, ePWM synchronization) and a comparator filter (ratio 1-32, high, low
    /// and Z thresholds), modulator failure detection, and the error and data-ready interrupts.
    ///
    /// Bit streams come from the pins (inputs 0-3 SD-D1-4, 4-7 SD-C1-4; all modulator modes, Manchester included) or from the built-in
    /// second-order modulators: set <see cref="ModulatorFrequency"/> and the normalized input voltages <see cref="Input1"/>-4 (-1 to 1 is
    /// full scale). The bits are the ones a real modulator gives, only the pins do not toggle, which is far faster.
    /// Inputs 16 + s are the SDSYNC sources (SDFM_SYNC_PWMx_SOCy: 4 (x - 1) + 0 or 1).
    /// </summary>
    public class C2000_SDFM : C2000_Peripheral, IGPIOReceiver
    {
        public C2000_SDFM(IMachine machine) : base(machine, 0x80)
        {
            INT = new GPIO();
            for(var n = 0; n < 4; n++)
            {
                dataReady[n] = new GPIO();
                high[n] = new GPIO();
                low[n] = new GPIO();
                channels[n] = new Channel(this, n);
            }
            Reset();
        }

        public GPIO INT { get; }
        public GPIO DRINT1 => dataReady[0];
        public GPIO DRINT2 => dataReady[1];
        public GPIO DRINT3 => dataReady[2];
        public GPIO DRINT4 => dataReady[3];
        /// <summary>Comparator outputs (X-BAR sources SD1FLTn.COMPH and COMPL).</summary>
        public GPIO COMPH1 => high[0];
        public GPIO COMPH2 => high[1];
        public GPIO COMPH3 => high[2];
        public GPIO COMPH4 => high[3];
        public GPIO COMPL1 => low[0];
        public GPIO COMPL2 => low[1];
        public GPIO COMPL3 => low[2];
        public GPIO COMPL4 => low[3];

        /// <summary>Clock of the built-in modulators in Hz; 0: the bit streams come from the pins.</summary>
        public double ModulatorFrequency
        {
            get => frequency;
            set
            {
                frequency = value;
                foreach(var c in channels)
                {
                    c.Plan();
                }
            }
        }

        public double Input1 { get => channels[0].Voltage; set => channels[0].Voltage = value; }
        public double Input2 { get => channels[1].Voltage; set => channels[1].Voltage = value; }
        public double Input3 { get => channels[2].Voltage; set => channels[2].Voltage = value; }
        public double Input4 { get => channels[3].Voltage; set => channels[3].Voltage = value; }

        public override void Reset()
        {
            flags = 0;
            control = 0;
            master = 0;
            zFlags = 0;
            INT.Unset();
            foreach(var c in channels)
            {
                c.Reset();
            }
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 4)
            {
                channels[number].Data(value);
            }
            else if(number < 8)
            {
                channels[number - 4].Clock(value);
            }
            else if(number >= 16 && value)
            {
                foreach(var c in channels)
                {
                    c.Sync(number - 16);
                }
            }
        }

        protected override ushort Read(int word)
        {
            switch(word)
            {
            case 0: return (ushort)flags;
            case 1: return (ushort)(flags >> 16);
            case 4: return control;
            case 6: return master;
            case 7: return zFlags;
            }
            return word >= 0x10 && word < 0x50 ? channels[(word >> 4) - 1].Read(word & 0xF) : (ushort)0;
        }

        protected override void Write(int word, ushort value)
        {
            switch(word)
            {
            case 2:
                Clear(value);
                return;
            case 3:
                Clear((uint)value << 16);
                return;
            case 4:
                if(Eallow)
                {
                    zFlags &= (ushort)~(value & 0xF);       // write 1 clears the Z flag
                    control = (ushort)(value & 0x2000);
                    UpdateInterrupt();
                }
                return;
            case 6:
                if(Eallow)
                {
                    master = (ushort)(value & 0x800);
                    foreach(var c in channels)
                    {
                        c.Restart();
                    }
                }
                return;
            }
            if(word >= 0x10 && word < 0x50)
            {
                channels[(word >> 4) - 1].Write(word & 0xF, value, Eallow);
            }
        }

        private void Clear(uint mask)
        {
            flags &= ~(mask & 0x00FFFFFF);
            if((mask & 0x80000000) != 0)
            {
                flags &= 0x7FFFFFFF;
            }
            foreach(var c in channels)
            {
                c.FlagsCleared(mask);
            }
            UpdateInterrupt();
        }

        /// <summary>SDFM_ERR: thresholds, modulator failure and FIFO overflow, for the channels that enable them.</summary>
        private void UpdateInterrupt()
        {
            uint active = 0;
            for(var n = 0; n < 4; n++)
            {
                active |= flags & channels[n].ErrorMask;
            }
            if(active != 0 && (flags & 0x80000000) == 0 && Bit(control, 13))
            {
                flags |= 0x80000000;
                INT.Blink();
            }
        }

        private void Raise(uint mask)
        {
            flags |= mask;
            UpdateInterrupt();
        }

        private uint flags;
        private ushort control, master, zFlags;
        private double frequency;
        private readonly Channel[] channels = new Channel[4];
        private readonly GPIO[] dataReady = new GPIO[4], high = new GPIO[4], low = new GPIO[4];

        private class Channel
        {
            public Channel(C2000_SDFM owner, int index)
            {
                this.owner = owner;
                this.index = index;
                next = new LimitTimer(owner.machine.ClockSource, 1000000, owner, $"modulator{index + 1}", limit: 1, direction: Direction.Ascending,
                    workMode: WorkMode.OneShot, eventEnabled: true);
                next.LimitReached += () => { Act(); Plan(); };
                missing = new LimitTimer(owner.machine.ClockSource, 100000000, owner, $"clockfail{index + 1}", limit: FailureCycles, direction: Direction.Ascending,
                    workMode: WorkMode.OneShot, eventEnabled: true);
                missing.LimitReached += () => owner.Raise(1u << (8 + index));
            }

            public double Voltage { get; set; }

            public uint ErrorMask
            {
                get
                {
                    var c = regs[5];
                    return ((c & 0x20) != 0 ? 1u << (2 * index) : 0) | ((c & 0x40) != 0 ? 2u << (2 * index) : 0)
                        | ((c & 0x200) != 0 ? 1u << (8 + index) : 0) | ((regs[0xD] & 0x8000) != 0 ? 1u << (16 + index) : 0);
                }
            }

            public void Reset()
            {
                Array.Clear(regs, 0, regs.Length);
                regs[3] = 0x7FFF;
                regs[0xE] = 0x400;
                fifo.Clear();
                result = 0;
                comparison = 0;
                s1 = s2 = 0;
                clockLevel = dataLevel = halfBit = false;
                next.Enabled = false;
                missing.Enabled = false;
                Restart();
                owner.high[index].Unset();
                owner.low[index].Unset();
            }

            public void Restart()
            {
                RestartData();
                Array.Clear(cSum, 0, 3);
                Array.Clear(cDelay, 0, 4);
                cCount = 0;
                pendingData = pendingComparison = false;
                Plan();
            }

            public ushort Read(int w)
            {
                switch(w)
                {
                case 6: return (ushort)(Wide ? result : 0);
                case 7: return (ushort)(result >> 16);
                case 8:
                    last = fifo.Count > 0 ? fifo.Dequeue() : 0;
                    return (ushort)last;
                case 9: return (ushort)(last >> 16);
                case 0xA: return comparison;
                case 0xD: return (ushort)((regs[w] & 0xF01F) | (fifo.Count << 6));
                default: return regs[w];
                }
            }

            public void Write(int w, ushort value, bool eallow)
            {
                if(!eallow)
                {
                    return;
                }
                switch(w)
                {
                case 6: case 7: case 8: case 9: case 0xA: case 0xB:
                    return;
                case 0xD:
                    if((value & 0x2000) == 0)
                    {
                        fifo.Clear();
                    }
                    regs[w] = (ushort)(value & 0xF01F);
                    return;
                case 0xE:
                    if((value & 0x100) != 0)
                    {
                        regs[w] &= 0xFF7F;
                    }
                    regs[w] = (ushort)((value & 0x67F) | (regs[w] & 0x80));
                    return;
                }
                var old = regs[w];
                regs[w] = value;
                if((w == 1 || w == 5) && ((old ^ value) & (w == 1 ? 0xDFF : 0x219F)) != 0 || w == 0)
                {
                    Restart();
                }
                owner.UpdateInterrupt();
            }

            public void FlagsCleared(uint mask)
            {
                if((mask >> (8 + index) & 1) != 0)
                {
                    Watch();
                }
                // a threshold that is still crossed sets its flag again with the next comparator result
            }

            public void Sync(int source)
            {
                if((regs[0xE] & 0x3F) != source)
                {
                    return;
                }
                if((regs[0xE] & 0x40) != 0)
                {
                    regs[0xE] |= 0x80;
                }
                if((regs[1] & 0x1000) != 0)
                {
                    if((regs[0xE] & 0x200) != 0)
                    {
                        fifo.Clear();
                    }
                    RestartData();
                    pendingData = false;
                    Plan();
                }
            }

            // ------------------------------------------------------------ bits

            private bool DataOn => (owner.master & 0x800) != 0 && (regs[1] & 0x100) != 0;
            private bool ComparatorOn => (regs[5] & 0x2000) != 0;
            private bool Wide => (regs[2] & 0x400) != 0;

            /// <summary>Let the built-in modulator run to its next result and set the timer for it.</summary>
            public void Plan()
            {
                Watch();
                next.Enabled = false;
                if(owner.frequency <= 0 || !(DataOn || ComparatorOn))
                {
                    return;
                }
                var bits = 0;
                do
                {
                    // second-order modulator
                    var u = Math.Max(-0.95, Math.Min(0.95, Voltage));
                    var bit = s2 >= 0;
                    var y = bit ? 1.0 : -1.0;
                    s1 += u - y;
                    s2 += s1 - y;
                    s2 = Math.Max(-8, Math.Min(8, s2));
                    s1 = Math.Max(-4, Math.Min(4, s1));
                    Feed(bit);
                    bits++;
                }
                while(!pendingData && !pendingComparison && bits < 4096);
                next.Frequency = (ulong)Math.Max(1, owner.frequency);
                next.Limit = (ulong)bits;
                next.Value = 0;
                next.Enabled = true;
            }

            /// <summary>Modulator data pin; in Manchester mode (2) the data carries the clock.</summary>
            public void Data(bool level)
            {
                if(level == dataLevel)
                {
                    return;
                }
                dataLevel = level;
                if((regs[0] & 3) != 2)
                {
                    return;
                }
                Watch();
                // a transition in the middle of a bit gives its value; one at the bit boundary comes half a bit after it
                var now = owner.machine.ElapsedVirtualTime.TimeElapsed.TotalMicroseconds;
                var gap = now - lastEdge;
                lastEdge = now;
                if(!halfBit && shortest > 0 && gap < 1.5 * shortest)
                {
                    halfBit = true;
                    return;
                }
                if(gap > 0 && (shortest <= 0 || gap < 0.75 * shortest))
                {
                    shortest = gap;
                }
                halfBit = false;
                FeedPin(level);
            }

            public void Clock(bool level)
            {
                if(level == clockLevel)
                {
                    return;
                }
                clockLevel = level;
                Watch();
                switch(regs[0] & 3)
                {
                case 0:
                    if(level)
                    {
                        FeedPin(dataLevel);
                    }
                    break;
                case 1:
                    FeedPin(dataLevel);
                    break;
                case 3:
                    if(level)
                    {
                        halfBit = !halfBit;
                        if(halfBit)
                        {
                            FeedPin(dataLevel);
                        }
                    }
                    break;
                }
            }

            private void FeedPin(bool bit)
            {
                if(owner.frequency <= 0)
                {
                    Feed(bit);
                    Act();
                }
            }

            /// <summary>Clock missing for more than 256 SYSCLK cycles: modulator failure.</summary>
            private void Watch()
            {
                missing.Enabled = false;
                if(owner.frequency <= 0 && (DataOn || ComparatorOn) && (owner.flags >> (8 + index) & 1) == 0)
                {
                    missing.Frequency = Math.Max(1, owner.SysClk);
                    missing.Value = 0;
                    missing.Enabled = true;
                }
            }

            // ------------------------------------------------------------ filters

            private static int Order(int structure) => structure == 0 ? 2 : structure;

            private void Feed(bool bit)
            {
                if(DataOn)
                {
                    var order = Order(regs[1] >> 10 & 3);
                    dSum[0] += bit ? 1 : -1;
                    for(var k = 1; k < order; k++)
                    {
                        dSum[k] += dSum[k - 1];
                    }
                    if(++dCount > (regs[1] & 0xFF))
                    {
                        dCount = 0;
                        dataValue = Comb(dSum[order - 1], dDelay, order, (regs[1] >> 10 & 3) == 0);
                        pendingData = true;
                    }
                }
                if(ComparatorOn)
                {
                    var order = Order(regs[5] >> 7 & 3);
                    cSum[0] += bit ? 1 : 0;
                    for(var k = 1; k < order; k++)
                    {
                        cSum[k] += cSum[k - 1];
                    }
                    if(++cCount > (regs[5] & 0x1F))
                    {
                        cCount = 0;
                        var v = Comb(cSum[order - 1], cDelay, order, (regs[5] >> 7 & 3) == 0);
                        var now = (ushort)Math.Max(0, Math.Min(0x7FFF, v));
                        if(owner.frequency <= 0 || Crossed(now) != Crossed(comparison) || now >= regs[3] || now <= regs[4])
                        {
                            pendingComparison = true;
                        }
                        comparison = now;
                    }
                }
            }

            /// <summary>Differentiators at the output rate; SincFast is (1 - z^-1)^2 (1 + z^-2).</summary>
            private static int Comb(int x, int[] delay, int order, bool fast)
            {
                for(var k = 0; k < order; k++)
                {
                    var t = x;
                    x -= delay[k];
                    delay[k] = t;
                }
                if(fast)
                {
                    var t = x + delay[3];
                    delay[3] = delay[2];
                    delay[2] = x;
                    return t;
                }
                return x;
            }

            private int Crossed(ushort v) =>
                (v >= regs[3] ? 1 : 0) | (v <= regs[4] ? 2 : 0) | ((regs[5] & 0x400) != 0 && v >= regs[0xC] ? 4 : 0);

            private void RestartData()
            {
                Array.Clear(dSum, 0, 3);
                Array.Clear(dDelay, 0, 4);
                dCount = 0;
            }

            /// <summary>Put the results that are due into the registers.</summary>
            private void Act()
            {
                if(pendingComparison)
                {
                    pendingComparison = false;
                    var crossed = Crossed(comparison);
                    owner.high[index].Set((crossed & 1) != 0);
                    owner.low[index].Set((crossed & 2) != 0);
                    if((crossed & 4) != 0)
                    {
                        owner.zFlags |= (ushort)(1 << index);
                    }
                    owner.Raise((uint)(crossed & 3) << (2 * index));
                }
                if(!pendingData)
                {
                    return;
                }
                pendingData = false;
                result = Wide ? (uint)dataValue : (uint)(dataValue >> (regs[2] >> 11)) << 16;
                var fifoCause = (regs[0xD] & 0x4000) != 0;
                if((regs[0xD] & 0x2000) != 0 && ((regs[0xE] & 0x40) == 0 || (regs[0xE] & 0x80) != 0))
                {
                    if(fifo.Count >= 16)
                    {
                        owner.Raise(1u << (16 + index));
                    }
                    else
                    {
                        fifo.Enqueue(result);
                    }
                    var level = regs[0xD] & 0x1F;
                    if(level != 0 && fifo.Count >= level)
                    {
                        owner.flags |= 1u << (20 + index);
                        if((regs[0xE] & 0x400) != 0)
                        {
                            regs[0xE] &= 0xFF7F;
                        }
                        if(fifoCause && (regs[0xD] & 0x1000) != 0)
                        {
                            owner.dataReady[index].Blink();
                        }
                    }
                }
                owner.flags |= 1u << (12 + index);
                if(!fifoCause && (regs[1] & 0x200) != 0)
                {
                    owner.dataReady[index].Blink();
                }
            }

            private const ulong FailureCycles = 256;

            private double s1, s2, lastEdge, shortest;
            private bool clockLevel, dataLevel, halfBit, pendingData, pendingComparison;
            private int dCount, cCount, dataValue;
            private uint result, last;
            private ushort comparison;
            private readonly int[] dSum = new int[3], dDelay = new int[4], cSum = new int[3], cDelay = new int[4];
            private readonly ushort[] regs = new ushort[16];
            private readonly Queue<uint> fifo = new Queue<uint>();
            private readonly LimitTimer next, missing;
            private readonly C2000_SDFM owner;
            private readonly int index;
        }
    }
}
