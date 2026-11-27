//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Timers
{
    /// <summary>
    /// SAM3X timer/counter block (three channels, SAM3X datasheet chapter 36) with waveform outputs. Per channel
    /// (0x40·n): CCR (CLKEN, CLKDIS, SWTRG), CMR (TCCLKS MCK/2, /8, /32, /128, SLCK; capture mode with CPCTRG;
    /// waveform mode WAVSEL UP / UP_RC (the up-down selections count up), CPCSTOP, CPCDIS, ACPA/ACPC/ASWTRG and
    /// BCPB/BCPC/BSWTRG actions on TIOA/TIOB), CV, RA, RB, RC, SR (COVFS, CPAS, CPBS, CPCS cleared on read; CLKSTA,
    /// MTIOA, MTIOB), IER/IDR/IMR; BCR (SYNC), BMR and WPMR are kept. Counting is exact in virtual time.
    /// GPIO outputs: 0-2 the channels' interrupts, 3 + 2·n TIOA of channel n, 4 + 2·n TIOB (connect them to the
    /// PIO's peripheral inputs). External clocks, captures, the quadrature decoder and the up-down modes are not modelled.
    /// </summary>
    public class SAM3X_TC : IDoubleWordPeripheral, IKnownSize, INumberedGPIOOutput
    {
        public SAM3X_TC(IMachine machine, long masterClockFrequency = 84000000)
        {
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 9; i++)
            {
                c[i] = new GPIO();
            }
            Connections = c;
            for(var n = 0; n < 3; n++)
            {
                channels[n] = new Channel(machine, this, n, masterClockFrequency);
            }
            Reset();
        }

        public long Size => 0x100;

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public void Reset()
        {
            foreach(var ch in channels)
            {
                ch.Reset();
            }
            bmr = 0;
            wpmr = 0;
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset < 0xC0)
            {
                return channels[offset / 0x40].Read(offset % 0x40);
            }
            switch(offset)
            {
            case 0xC4:
                return bmr;
            case 0xE4:
                return wpmr;
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset < 0xC0)
            {
                channels[offset / 0x40].Write(offset % 0x40, value);
                return;
            }
            switch(offset)
            {
            case 0xC0:      // BCR.SYNC: a software trigger on every channel
                if((value & 1) != 0)
                {
                    foreach(var ch in channels)
                    {
                        ch.Trigger();
                    }
                }
                return;
            case 0xC4:
                bmr = value;
                return;
            case 0xE4:
                wpmr = value;
                return;
            }
        }

        private readonly Channel[] channels = new Channel[3];
        private uint bmr, wpmr;

        private class Channel
        {
            public Channel(IMachine machine, SAM3X_TC parent, int index, long mck)
            {
                this.parent = parent;
                this.index = index;
                this.mck = mck;
                counter = new PwmCounter(machine, 2);
                counter.PeriodStart += OnRc;
                counter.Match += OnMatch;
            }

            public void Reset()
            {
                counter.Stop();
                counter.Value = 0;
                cmr = 0;
                ra = rb = 0;
                rc = 0;
                sr = 0;
                imr = 0;
                clockEnabled = false;
                tioa = tiob = false;
                Apply();
                UpdateOutputs();
                UpdateIrq();
            }

            public uint Read(long offset)
            {
                switch(offset)
                {
                case 0x04:
                    return cmr;
                case 0x10:
                    return (uint)counter.Value;
                case 0x14:
                    return ra;
                case 0x18:
                    return rb;
                case 0x1C:
                    return rc;
                case 0x20:
                {
                    var v = sr | (counter.Running ? 1u << 16 : 0) | (tioa ? 1u << 17 : 0) | (tiob ? 1u << 18 : 0);
                    sr = 0;     // COVFS..ETRGS are cleared by reading SR
                    UpdateIrq();
                    return v;
                }
                case 0x2C:
                    return imr;
                }
                return 0;
            }

            public void Write(long offset, uint value)
            {
                switch(offset)
                {
                case 0x00:      // CCR
                    if((value & 2) != 0)
                    {
                        clockEnabled = false;
                        counter.Stop();
                    }
                    else if((value & 1) != 0)
                    {
                        clockEnabled = true;
                    }
                    if((value & 4) != 0)
                    {
                        Trigger();
                    }
                    return;
                case 0x04:
                    cmr = value;
                    counter.Frequency = ClockFrequency;
                    Apply();
                    return;
                case 0x14:
                    ra = value;
                    Apply();
                    return;
                case 0x18:
                    rb = value;
                    Apply();
                    return;
                case 0x1C:
                    rc = value;
                    Apply();
                    return;
                case 0x24:
                    imr |= value & 0xFF;
                    UpdateIrq();
                    return;
                case 0x28:
                    imr &= ~value;
                    UpdateIrq();
                    return;
                }
            }

            // a trigger (SWTRG, SYNC) resets the counter and starts the clock if enabled
            public void Trigger()
            {
                if(!clockEnabled)
                {
                    return;
                }
                counter.Frequency = ClockFrequency;
                counter.Value = 0;
                counter.Start();
                counter.Restart();
                if(Wave)
                {
                    tioa = Act(tioa, (int)(cmr >> 22) & 3);     // ASWTRG
                    tiob = Act(tiob, (int)(cmr >> 30) & 3);     // BSWTRG
                    UpdateOutputs();
                }
            }

            private bool Wave => (cmr & (1u << 15)) != 0;

            // the counter wraps at RC in waveform UP_RC (WAVSEL 2, 3) or with capture-mode CPCTRG
            private bool WrapAtRc => Wave ? ((cmr >> 13) & 3) >= 2 : (cmr & (1u << 14)) != 0;

            private double ClockFrequency
            {
                get
                {
                    switch(cmr & 7)
                    {
                    case 0: return mck / 2.0;
                    case 1: return mck / 8.0;
                    case 2: return mck / 32.0;
                    case 3: return mck / 128.0;
                    case 4: return 32768;
                    default: return mck / 2.0;    // XC0-2: not modelled
                    }
                }
            }

            private void Apply()
            {
                counter.Top = WrapAtRc ? Math.Max(1, (ulong)rc) : 0xFFFFFFFFUL;
                counter.Compare[0] = Wave ? ra : ulong.MaxValue;
                counter.Compare[1] = Wave ? rb : ulong.MaxValue;
                counter.Reschedule();
            }

            private static bool Act(bool level, int action)
            {
                switch(action)
                {
                case 1: return true;
                case 2: return false;
                case 3: return !level;
                default: return level;
                }
            }

            // the count reached RC (or overflowed)
            private void OnRc()
            {
                if(WrapAtRc)
                {
                    sr |= 1u << 4;      // CPCS
                    if(Wave)
                    {
                        tioa = Act(tioa, (int)(cmr >> 18) & 3);   // ACPC
                        tiob = Act(tiob, (int)(cmr >> 26) & 3);   // BCPC
                        UpdateOutputs();
                        if((cmr & (1u << 6)) != 0)                // CPCSTOP
                        {
                            counter.Stop();
                        }
                        if((cmr & (1u << 7)) != 0)                // CPCDIS
                        {
                            clockEnabled = false;
                            counter.Stop();
                        }
                    }
                }
                else
                {
                    sr |= 1;            // COVFS
                }
                UpdateIrq();
            }

            private void OnMatch(int which)
            {
                if(which == 0)
                {
                    sr |= 1u << 2;      // CPAS
                    tioa = Act(tioa, (int)(cmr >> 16) & 3);       // ACPA
                }
                else
                {
                    sr |= 1u << 3;      // CPBS
                    tiob = Act(tiob, (int)(cmr >> 24) & 3);       // BCPB
                }
                UpdateOutputs();
                UpdateIrq();
            }

            private void UpdateOutputs()
            {
                Set(3 + 2 * index, tioa);
                Set(4 + 2 * index, tiob);
            }

            private void Set(int n, bool level)
            {
                if(parent.Connections[n].IsSet != level)
                {
                    parent.Connections[n].Set(level);
                }
            }

            private void UpdateIrq()
            {
                Set(index, (sr & imr) != 0);
            }

            private readonly SAM3X_TC parent;
            private readonly int index;
            private readonly long mck;
            private readonly PwmCounter counter;
            private uint cmr, ra, rb, rc, sr, imr;
            private bool clockEnabled, tioa, tiob;
        }
    }

    /// <summary>
    /// SAM3X PWM controller (SAM3X datasheet chapter 38), as Arduino's analogWrite uses it: CLK (DIVA/PREA,
    /// DIVB/PREB), ENA/DIS/SR, IER1/IDR1/IMR1/ISR1 (counter events), and per channel (0x200 + 0x20·n) CMR (CPRE
    /// MCK/2^n, CLKA, CLKB; CALG; CPOL), CDTY/CDTYUPD, CPRD/CPRDUPD (the update registers apply at the next period),
    /// CCNT. Left-aligned waveform: OCx is at the CPOL level for CDTY periods of the channel clock, then inverted;
    /// PWMHx = OCx, PWMLx = its complement (dead times are not modelled). Center-aligned channels count up only.
    /// GPIO outputs: 0-7 PWML0-7, 8-15 PWMH0-7 (connect them to the PIO's peripheral inputs); IRQ.
    /// </summary>
    public class SAM3X_PWM : IDoubleWordPeripheral, IKnownSize, INumberedGPIOOutput
    {
        public SAM3X_PWM(IMachine machine, long masterClockFrequency = 84000000)
        {
            mck = masterClockFrequency;
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 16; i++)
            {
                c[i] = new GPIO();
            }
            Connections = c;
            IRQ = new GPIO();
            for(var n = 0; n < 8; n++)
            {
                var ch = n;
                counters[n] = new PwmCounter(machine, 1);
                counters[n].PeriodStart += () => OnPeriod(ch);
                counters[n].Match += _ => OnDuty(ch);
            }
            Reset();
        }

        public long Size => 0x4000;

        public GPIO IRQ { get; }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public void Reset()
        {
            clk = 0;
            enabled = 0;
            imr1 = isr1 = 0;
            for(var n = 0; n < 8; n++)
            {
                counters[n].Stop();
                counters[n].Value = 0;
                cmr[n] = 0;
                cdty[n] = cprd[n] = 0;
                cdtyUpd[n] = cprdUpd[n] = null;
                active[n] = false;
                UpdateOutputs(n);
            }
            IRQ.Unset();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x00:
                return clk;
            case 0x0C:
                return enabled;
            case 0x18:
                return imr1;
            case 0x1C:
            {
                var v = isr1;
                isr1 = 0;
                IRQ.Unset();
                return v;
            }
            }
            if(offset >= 0x200 && offset < 0x300)
            {
                var n = (int)(offset - 0x200) / 0x20;
                switch((offset - 0x200) % 0x20)
                {
                case 0x00: return cmr[n];
                case 0x04: return cdty[n];
                case 0x0C: return cprd[n];
                case 0x14: return (uint)counters[n].Value;
                }
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00:
                clk = value;
                for(var n = 0; n < 8; n++)
                {
                    Configure(n);
                }
                return;
            case 0x04:      // ENA
                for(var n = 0; n < 8; n++)
                {
                    if((value >> n & 1) != 0 && (enabled >> n & 1) == 0)
                    {
                        enabled |= 1u << n;
                        Configure(n);
                        counters[n].Value = 0;
                        counters[n].Start();
                        counters[n].Restart();
                    }
                }
                return;
            case 0x08:      // DIS
                for(var n = 0; n < 8; n++)
                {
                    if((value >> n & 1) != 0)
                    {
                        enabled &= ~(1u << n);
                        counters[n].Stop();
                        active[n] = false;
                        UpdateOutputs(n);
                    }
                }
                return;
            case 0x10:
                imr1 |= value;
                return;
            case 0x14:
                imr1 &= ~value;
                return;
            }
            if(offset >= 0x200 && offset < 0x300)
            {
                var n = (int)(offset - 0x200) / 0x20;
                var running = (enabled >> n & 1) != 0;
                switch((offset - 0x200) % 0x20)
                {
                case 0x00:
                    cmr[n] = value;
                    Configure(n);
                    break;
                case 0x04:
                    cdty[n] = value & 0xFFFFFF;
                    Configure(n);
                    break;
                case 0x08:
                    if(running)
                    {
                        cdtyUpd[n] = value & 0xFFFFFF;
                    }
                    else
                    {
                        cdty[n] = value & 0xFFFFFF;
                        Configure(n);
                    }
                    break;
                case 0x0C:
                    cprd[n] = value & 0xFFFFFF;
                    Configure(n);
                    break;
                case 0x10:
                    if(running)
                    {
                        cprdUpd[n] = value & 0xFFFFFF;
                    }
                    else
                    {
                        cprd[n] = value & 0xFFFFFF;
                        Configure(n);
                    }
                    break;
                }
            }
        }

        private double ChannelClock(int n)
        {
            var cpre = cmr[n] & 0xF;
            if(cpre <= 10)
            {
                return mck / Math.Pow(2, cpre);
            }
            var word = cpre == 11 ? clk & 0xFFFF : clk >> 16;    // CLKA / CLKB
            var div = word & 0xFF;
            var pre = (word >> 8) & 0xF;
            if(div == 0)
            {
                return 0;
            }
            return mck / Math.Pow(2, pre) / div;
        }

        private void Configure(int n)
        {
            counters[n].Frequency = Math.Max(1, ChannelClock(n));
            counters[n].Top = Math.Max(1, (ulong)cprd[n]) - 1;
            counters[n].Compare[0] = cdty[n];
            if((enabled >> n & 1) != 0)
            {
                active[n] = counters[n].Value < cdty[n];
                UpdateOutputs(n);
            }
            counters[n].Reschedule();
        }

        private void OnPeriod(int n)
        {
            if(cdtyUpd[n].HasValue)
            {
                cdty[n] = cdtyUpd[n].Value;
                cdtyUpd[n] = null;
            }
            if(cprdUpd[n].HasValue)
            {
                cprd[n] = cprdUpd[n].Value;
                cprdUpd[n] = null;
            }
            counters[n].Top = Math.Max(1, (ulong)cprd[n]) - 1;
            counters[n].Compare[0] = cdty[n];
            active[n] = cdty[n] > 0;
            UpdateOutputs(n);
            isr1 |= 1u << n;    // CHIDn: counter event
            if((imr1 & isr1) != 0)
            {
                IRQ.Set();
            }
        }

        private void OnDuty(int n)
        {
            if(cdty[n] < cprd[n])
            {
                active[n] = false;
                UpdateOutputs(n);
            }
        }

        // OCx: the CPOL level during the duty part of the period, the other level after it
        private void UpdateOutputs(int n)
        {
            var on = (enabled >> n & 1) != 0;
            var cpol = (cmr[n] & (1u << 9)) != 0;
            var oc = on ? (active[n] ? cpol : !cpol) : false;
            Set(8 + n, oc);                 // PWMHn
            Set(n, on ? !oc : false);       // PWMLn
        }

        private void Set(int i, bool level)
        {
            if(Connections[i].IsSet != level)
            {
                Connections[i].Set(level);
            }
        }

        private readonly long mck;
        private readonly PwmCounter[] counters = new PwmCounter[8];
        private readonly uint[] cmr = new uint[8];
        private readonly uint[] cdty = new uint[8];
        private readonly uint[] cprd = new uint[8];
        private readonly uint?[] cdtyUpd = new uint?[8];
        private readonly uint?[] cprdUpd = new uint?[8];
        private readonly bool[] active = new bool[8];
        private uint clk, enabled, imr1, isr1;
    }
}
