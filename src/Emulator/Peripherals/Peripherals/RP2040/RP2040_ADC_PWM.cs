//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.RP2040
{
    /// <summary>
    /// ADC (4.9): 12-bit SAR, inputs 0-3 on GPIO26-29 and 4 the temperature sensor (TS_EN), 96 clk_adc cycles per
    /// conversion. CS (EN, TS_EN, START_ONCE, START_MANY, READY, ERR, AINSEL, RROBIN), RESULT, FCS (EN, SHIFT,
    /// ERR, DREQ_EN, EMPTY, FULL, UNDER, OVER, LEVEL, THRESH), FIFO (4 deep), DIV (start interval in clk_adc
    /// cycles, INT.FRAC + 1), INTR/INTE/INTF/INTS (FIFO level >= THRESH) and DREQ 36.
    /// Input voltages come from <see cref="SetVoltage"/> (volts, 3.3 V reference); the sensor follows
    /// <see cref="Temperature"/> (0.706 V at 27 C, -1.721 mV/C).
    /// </summary>
    public class RP2040_ADC : RP2040_Peripheral, IRP2040DreqSource, IGPIOSender
    {
        public RP2040_ADC(IMachine machine, RP2040_Clocks clocks = null, double vref = 3.3, int resetBit = 0) : base(machine, resetBit)
        {
            this.clocks = clocks;
            this.vref = vref;
            IRQ = new GPIO();
            conv = new LimitTimer(machine.ClockSource, 48000000, this, "conv", limit: 96, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            conv.LimitReached += Converted;
            Temperature = 27.0;
            Reset();
        }

        public GPIO IRQ { get; }
        public event Action DreqChanged;
        public double Temperature { get; set; }

        public void SetVoltage(int channel, double volts)
        {
            if(channel >= 0 && channel < 4)
            {
                voltage[channel] = volts;
            }
        }

        public double GetVoltage(int channel) => channel >= 0 && channel < 4 ? voltage[channel] : 0;

        public override void Reset()
        {
            conv.Enabled = false;
            cs = 0;
            result = 0;
            fcs = 0;
            div = 0;
            inte = intf = 0;
            fifo.Clear();
            converting = false;
            Update();
        }

        public bool IsDreqActive(int dreq) => dreq == 36 && (fcs & 9) == 9 && fifo.Count > 0;
        public void DreqAcknowledge(int dreq) { }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x00: return cs | ((cs & 1) != 0 && !converting ? 0x100u : 0);
            case 0x04: return result;
            case 0x08:
                return fcs | (fifo.Count == 0 ? 0x100u : 0) | (fifo.Count >= 4 ? 0x200u : 0) | (uint)Math.Min(fifo.Count, 15) << 16;
            case 0x0C:
                if(fifo.Count == 0)
                {
                    fcs |= 0x400;
                    return 0;
                }
                var v = fifo.Dequeue();
                Update();
                return v;
            case 0x10: return div;
            case 0x14: return Level ? 1u : 0;
            case 0x18: return inte;
            case 0x1C: return intf;
            case 0x20: return ((Level ? 1u : 0) | intf) & inte;
            default: return 0;
            }
        }

        protected override uint Peek(long offset) => offset == 0x0C ? 0 : Read(offset);

        protected override void Write(long offset, uint value, uint mask)
        {
            switch(offset)
            {
            case 0x00:
                var v = Merge(cs, value, mask);
                var once = (v & 4) != 0;
                cs = v & 0x1F770B;
                if((cs & 1) == 0)
                {
                    conv.Enabled = false;
                    converting = false;
                    break;
                }
                if((cs & 8) != 0)
                {
                    StartMany();
                }
                else if(once && !converting)
                {
                    StartOne(96);
                }
                else if((cs & 8) == 0 && !once && !converting)
                {
                    conv.Enabled = false;
                }
                break;
            case 0x08:
                var w = Merge(fcs, value, mask);
                fcs = (w & 0x0F00000F) & ~0x0C00u;
                fcs &= ~(value & mask & 0xC00);
                Update();
                break;
            case 0x10:
                div = Merge(div, value, mask) & 0xFFFFFF;
                if((cs & 8) != 0)
                {
                    StartMany();
                }
                break;
            case 0x18: inte = Merge(inte, value, mask) & 1; Update(); break;
            case 0x1C: intf = Merge(intf, value, mask) & 1; Update(); break;
            }
        }

        private bool Level => fifo.Count > 0 && fifo.Count >= Math.Max(1, (fcs >> 24) & 0xF);

        private long AdcHz
        {
            get
            {
                var hz = clocks?.AdcHz ?? 48000000;
                return hz > 0 ? hz : 48000000;
            }
        }

        private void StartOne(ulong cycles)
        {
            converting = true;
            conv.Enabled = false;
            conv.Frequency = (ulong)AdcHz;
            conv.Value = 0;
            conv.Limit = cycles;
            conv.Mode = WorkMode.OneShot;
            conv.Enabled = true;
        }

        private void StartMany()
        {
            // conversions start every max(96, DIV + 1) cycles (DIV = INT.FRAC)
            var period = div == 0 ? 96.0 : Math.Max(96.0, (div >> 8) + (div & 0xFF) / 256.0 + 1);
            converting = true;
            conv.Enabled = false;
            conv.Frequency = (ulong)AdcHz * 256;
            conv.Value = 0;
            conv.Limit = (ulong)Math.Round(period * 256);
            conv.Mode = WorkMode.Periodic;
            conv.Enabled = true;
        }

        private void Converted()
        {
            var ch = (int)((cs >> 12) & 7);
            double volts;
            if(ch < 4)
            {
                volts = voltage[ch];
            }
            else if(ch == 4 && (cs & 2) != 0)
            {
                volts = 0.706 - (Temperature - 27.0) * 0.001721;
            }
            else
            {
                volts = 0;
            }
            var code = (uint)Math.Max(0, Math.Min(4095, Math.Round(volts / vref * 4096)));
            result = code;
            if((fcs & 1) != 0)
            {
                var entry = (fcs & 2) != 0 ? code >> 4 : code;
                if(fifo.Count >= 4)
                {
                    fcs |= 0x800;
                }
                else
                {
                    fifo.Enqueue(entry);
                }
            }
            var rr = (cs >> 16) & 0x1F;
            if(rr != 0)
            {
                for(var i = 1; i <= 5; i++)
                {
                    var next = (ch + i) % 5;
                    if((rr & (1u << next)) != 0)
                    {
                        cs = (cs & ~0x7000u) | (uint)next << 12;
                        break;
                    }
                }
            }
            if((cs & 8) == 0)
            {
                converting = false;
                conv.Enabled = false;
                cs &= ~4u;
            }
            Update();
            DreqChanged?.Invoke();
        }

        private void Update()
        {
            IRQ.Set((((Level ? 1u : 0) | intf) & inte) != 0);
        }

        private readonly RP2040_Clocks clocks;
        private readonly double vref;
        private readonly double[] voltage = new double[4];
        private readonly LimitTimer conv;
        private readonly Queue<uint> fifo = new Queue<uint>();
        private uint cs, result, fcs, div, inte, intf;
        private bool converting;
    }

    /// <summary>
    /// PWM (4.5): eight slices, each CSR (EN, PH_CORRECT, A_INV, B_INV, DIVMODE, PH_RET, PH_ADV), DIV (8.4),
    /// CTR, CC (A, B), TOP; EN (all slices), INTR/INTE/INTF/INTS (wrap) and DREQ 24 + slice on each wrap.
    /// The counter runs at clk_sys / DIV (DIVMODE 0), while input B is high (1) or on its rising (2) or falling
    /// (3) edges. Outputs drive GPIO function 4 (even pins A, odd pins B of slice (pin / 2) mod 8): high from
    /// the wrap until the counter reaches CC (phase-correct: while the counter is below CC).
    /// </summary>
    public class RP2040_PWM : RP2040_Peripheral, IRP2040DreqSource, IGPIOSender
    {
        public RP2040_PWM(IMachine machine, RP2040_Clocks clocks = null, RP2040_IOBank gpio = null, int resetBit = 14) : base(machine, resetBit)
        {
            this.clocks = clocks;
            this.gpio = gpio;
            IRQ = new GPIO();
            for(var i = 0; i < 8; i++)
            {
                slices[i] = new Slice(this, i);
            }
            if(gpio != null)
            {
                gpio.InputChanged += OnInput;
                gpio.FastLevel = (pin, t) => slices[(pin / 2) % 8].LevelAt(pin & 1, t);
            }
            if(clocks != null)
            {
                clocks.Changed += () =>
                {
                    foreach(var s in slices)
                    {
                        s.Retime();
                    }
                };
            }
            Reset();
        }

        public GPIO IRQ { get; }
        public event Action DreqChanged;

        public override void Reset()
        {
            inte = intf = intr = 0;
            foreach(var s in slices)
            {
                s.Reset();
            }
            Update();
        }

        public bool IsDreqActive(int dreq) => dreq >= 24 && dreq < 32 && slices[dreq - 24].Credits > 0;

        public void DreqAcknowledge(int dreq)
        {
            if(dreq >= 24 && dreq < 32 && slices[dreq - 24].Credits > 0)
            {
                slices[dreq - 24].Credits--;
            }
        }

        /// <summary>Duty cycle of a slice channel (0 = A, 1 = B), from the counter settings.</summary>
        public double DutyCycle(int slice, int channel) => slices[slice].Duty(channel);

        protected override uint Read(long offset)
        {
            if(offset < 0xA0)
            {
                return slices[offset / 0x14].Read((int)(offset % 0x14));
            }
            switch(offset)
            {
            case 0xA0:
                uint en = 0;
                for(var i = 0; i < 8; i++)
                {
                    if(slices[i].Enabled)
                    {
                        en |= 1u << i;
                    }
                }
                return en;
            case 0xA4: return intr;
            case 0xA8: return inte;
            case 0xAC: return intf;
            case 0xB0: return (intr & inte) | intf;
            default: return 0;
            }
        }

        protected override void Write(long offset, uint value, uint mask)
        {
            if(offset < 0xA0)
            {
                slices[offset / 0x14].Write((int)(offset % 0x14), value, mask);
                return;
            }
            switch(offset)
            {
            case 0xA0:
                for(var i = 0; i < 8; i++)
                {
                    if((mask & (1u << i)) != 0)
                    {
                        slices[i].SetEnabled((value & (1u << i)) != 0);
                    }
                }
                break;
            case 0xA4: intr &= ~W1C(value, mask); Update(); break;
            case 0xA8: inte = Merge(inte, value, mask) & 0xFF; Update(); break;
            case 0xAC: intf = Merge(intf, value, mask) & 0xFF; Update(); break;
            }
        }

        private void UpdateFastPins()
        {
            if(gpio == null)
            {
                return;
            }
            uint m = 0;
            for(var n = 0; n < 8; n++)
            {
                if(slices[n].Fast)
                {
                    for(var pin = 2 * n; pin < RP2040_IOBank.Pins; pin += 16)
                    {
                        m |= 3u << pin;
                    }
                }
            }
            gpio.FastPins = m & 0x3FFFFFFF;
        }

        private void OnInput(int pin, bool level)
        {
            if((pin & 1) == 0)
            {
                return;
            }
            slices[(pin / 2) % 8].InputB(pin, level);
        }

        private void Wrapped(int n)
        {
            intr |= 1u << n;
            Update();
            DreqChanged?.Invoke();
        }

        private void Update()
        {
            IRQ.Set(((intr & inte) | intf) != 0);
        }

        private double TimeNow => gpio?.Now ?? machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds;

        private long SysHz
        {
            get
            {
                var hz = clocks?.SysHz ?? 125000000;
                return hz > 0 ? hz : 125000000;
            }
        }

        private readonly RP2040_Clocks clocks;
        private readonly RP2040_IOBank gpio;
        private readonly Slice[] slices = new Slice[8];
        private uint inte, intf, intr;

        private class Slice
        {
            public Slice(RP2040_PWM owner, int n)
            {
                this.owner = owner;
                this.n = n;
                // (LimitTimer.Value may never exceed the limit given here, so start with the largest period)
                wrap = new LimitTimer(owner.machine.ClockSource, 1000000, owner, "pwm" + n, limit: 0x20000, direction: Direction.Ascending,
                    workMode: WorkMode.Periodic, eventEnabled: true);
                wrap.LimitReached += OnWrap;
                for(var c = 0; c < 2; c++)
                {
                    var ch = c;
                    cmp[c] = new LimitTimer(owner.machine.ClockSource, 1000000, owner, "pwm" + n + (c == 0 ? "a" : "b"), limit: 1,
                        direction: Direction.Ascending, workMode: WorkMode.OneShot, eventEnabled: true);
                    cmp[c].LimitReached += () => SetOutput(ch, false, true);
                }
            }

            public bool Enabled => (csr & 1) != 0;
            public int Credits { get; set; }

            public void Reset()
            {
                csr = 0;
                div = 0x10;
                ctr = 0;
                cc = 0;
                top = 0xFFFF;
                Credits = 0;
                gated = 0;
                Stop();
                SetOutput(0, false, false);
                SetOutput(1, false, false);
            }

            public double Duty(int channel)
            {
                var c = channel == 0 ? cc & 0xFFFF : cc >> 16;
                return Math.Min(1.0, (double)c / (top + 1));
            }

            public uint Read(int off)
            {
                switch(off)
                {
                case 0x00: return csr;
                case 0x04: return div;
                case 0x08: return Counter;
                case 0x0C: return cc;
                case 0x10: return top;
                default: return 0;
                }
            }

            public void Write(int off, uint value, uint mask)
            {
                switch(off)
                {
                case 0x00:
                    var count = Counter;                        // under the old settings (a gated count ends here)
                    var v = Merge(csr, value, mask);
                    var adv = (v & 0x80) != 0;
                    var ret = (v & 0x40) != 0;
                    csr = v & 0x3F;
                    if(adv || ret)
                    {
                        count = (uint)((count + (adv ? 1 : top)) % (top + 1));
                    }
                    Restart(count);
                    break;
                case 0x04: div = Merge(div, value, mask) & 0xFFF; Retime(); break;
                case 0x08: ctr = Merge(Counter, value, mask) & 0xFFFF; Restart(ctr); break;
                case 0x0C: cc = Merge(cc, value, mask); Retime(); break;
                case 0x10: top = Merge(top, value, mask) & 0xFFFF; Retime(); break;
                }
            }

            public void SetEnabled(bool on)
            {
                var c = Counter;
                csr = on ? csr | 1 : csr & ~1u;
                Restart(c);
            }

            public void Retime()
            {
                Restart(Counter);
            }

            public void InputB(int pin, bool level)
            {
                if(!Enabled)
                {
                    return;
                }
                var mode = (csr >> 4) & 3;
                var b = level ^ ((csr & 8) != 0);
                switch(mode)
                {
                case 1:
                    if(b)
                    {
                        gateStart = owner.TimeNow;
                        gateHigh = true;
                    }
                    else if(gateHigh)
                    {
                        gated += (owner.TimeNow - gateStart) * owner.SysHz / Div;
                        gateHigh = false;
                    }
                    break;
                case 2:
                case 3:
                    if((mode == 2) == b)
                    {
                        edges += 1.0 / Div;
                        if(edges >= 1)
                        {
                            var k = (uint)edges;
                            edges -= k;
                            Count(k);
                        }
                    }
                    break;
                }
            }

            private bool BInput()
            {
                if(owner.gpio == null)
                {
                    return false;
                }
                for(var pin = 2 * n + 1; pin < RP2040_IOBank.Pins; pin += 16)
                {
                    if(owner.gpio.FunctionOf(pin) == 4)
                    {
                        return (((owner.gpio.Inputs >> pin) & 1) != 0) ^ ((csr & 8) != 0);
                    }
                }
                return false;
            }

            private double Div
            {
                get
                {
                    var d = (div >> 4) + (div & 0xF) / 16.0;
                    return d == 0 ? 256 : d;
                }
            }

            private bool phaseCorrect => (csr & 2) != 0;
            private uint Period => phaseCorrect ? 2 * (top + 1) : top + 1;

            private uint Counter
            {
                get
                {
                    var mode = (csr >> 4) & 3;
                    if(!Enabled)
                    {
                        return ctr;
                    }
                    if(mode == 1)
                    {
                        var g = gated;
                        if(gateHigh)
                        {
                            g += (owner.TimeNow - gateStart) * owner.SysHz / Div;
                        }
                        return (uint)((ctr + (ulong)g) % (top + 1));
                    }
                    if(mode != 0)
                    {
                        return ctr;
                    }
                    var t = (uint)(wrap.Value % Period);
                    if(phaseCorrect && t > top)
                    {
                        return 2 * top + 1 - t;
                    }
                    return t;
                }
            }

            private void Count(uint k)
            {
                for(var i = 0u; i < k; i++)
                {
                    if(ctr == top)
                    {
                        ctr = 0;
                        Wrapped();
                    }
                    else
                    {
                        ctr++;
                    }
                }
            }

            private void Stop()
            {
                wrap.Enabled = false;
                cmp[0].Enabled = false;
                cmp[1].Enabled = false;
            }

            private void Restart(uint from)
            {
                if(from > top)
                {
                    from = 0;                                   // TOP moved below the counter: it wraps
                }
                ctr = from;
                gated = 0;
                Stop();
                var mode = (csr >> 4) & 3;
                if(!Enabled || mode != 0)
                {
                    if(Fast)
                    {
                        Fast = false;
                        owner.UpdateFastPins();
                    }
                    if(mode == 1 && Enabled)
                    {
                        // a gate already open counts from now
                        gateHigh = BInput();
                        gateStart = owner.TimeNow;
                    }
                    Outputs(from);
                    return;
                }
                var hz = owner.SysHz / Div;
                wrap.Frequency = (ulong)Math.Max(1, (long)Math.Round(hz));
                wrap.Value = 0;
                wrap.Limit = Period;
                wrap.Value = Math.Min(from, Period - 1);
                wrap.Enabled = true;
                Outputs(from);
                ScheduleCompares(from);
            }

            private void OnWrap()
            {
                Wrapped();
                Outputs(0);
                ScheduleCompares(0);
            }

            private void Wrapped()
            {
                if(Credits < 1)
                {
                    Credits++;
                }
                owner.Wrapped(n);
            }

            private void Outputs(uint at)
            {
                for(var c = 0; c < 2; c++)
                {
                    var level = Edge(c) > at;
                    falling[c] = level;
                    SetOutput(c, level, true);
                }
            }

            private uint Compare(int c) => c == 0 ? cc & 0xFFFF : cc >> 16;
            // falling edge position within the period (phase-correct: drawn as one pulse of the same width)
            private uint Edge(int c) => phaseCorrect ? 2 * Compare(c) : Compare(c);

            /// <summary>Running so fast that its edges are not drawn (PIO and others read its level at a time instead).</summary>
            public bool Fast { get; private set; }

            public bool? LevelAt(int c, double t)
            {
                if(!Fast || !Enabled || ((csr >> 4) & 3) != 0 || owner.gpio == null)
                {
                    return null;
                }
                var now = owner.gpio.PreciseNow;
                var period = (double)Period;
                var at = wrap.Value - (now - t) * wrap.Frequency;
                var ctrAt = ((at % period) + period) % period;
                var level = ctrAt < Edge(c);
                var inv = c == 0 ? (csr & 4) != 0 : (csr & 8) != 0;
                return level ^ inv;
            }

            private void ScheduleCompares(uint from)
            {
                // edges faster than ~2 MHz are not drawn; their level is computed when read (LevelAt)
                var fast = wrap.Frequency / Math.Max(1, Period) > 2000000;
                if(fast != Fast)
                {
                    Fast = fast;
                    owner.UpdateFastPins();
                }
                if(fast)
                {
                    return;
                }
                for(var c = 0; c < 2; c++)
                {
                    cmp[c].Enabled = false;
                    var at = Edge(c);
                    if(at > from && at < Period)
                    {
                        cmp[c].Frequency = wrap.Frequency;
                        cmp[c].Value = 0;
                        cmp[c].Limit = at - from;
                        cmp[c].Enabled = true;
                    }
                }
            }

            private void SetOutput(int c, bool level, bool enable)
            {
                var inv = c == 0 ? (csr & 4) != 0 : (csr & 8) != 0;
                var l = level ^ inv;
                if(owner.gpio == null)
                {
                    return;
                }
                for(var pin = 2 * n + c; pin < RP2040_IOBank.Pins; pin += 16)
                {
                    owner.gpio.SetFunctionOutput(4, pin, l, c == 0 || ((csr >> 4) & 3) == 0);
                }
            }

            private readonly RP2040_PWM owner;
            private readonly int n;
            private readonly LimitTimer wrap;
            private readonly LimitTimer[] cmp = new LimitTimer[2];
            private readonly bool[] falling = new bool[2];
            private uint csr, div, ctr, cc, top;
            private double gated, gateStart, edges;
            private bool gateHigh;
        }
    }
}
