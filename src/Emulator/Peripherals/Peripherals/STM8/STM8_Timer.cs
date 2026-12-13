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

namespace Antmicro.Renode.Peripherals.STM8
{
    /// <summary>
    /// TIM1 (kind 1), TIM2, TIM3 and TIM5 (kind 2) or TIM4 and TIM6 (kind 4): counting up, down and up-down, compare and PWM outputs with
    /// the inverted ones of TIM1, capture, and on TIM1 repetition, the break input, encoder inputs, and clock, reset and start by an
    /// input. Not modelled: dead time, the input filters, synchronization of timers with each other.
    /// </summary>
    public class STM8_Timer : IBytePeripheral, IKnownSize
    {
        /// <param name="gate">Its bit in CLK_PCKENR.</param>
        /// <param name="update">Interrupt number of the update event.</param>
        /// <param name="compare">Interrupt number of capture and compare.</param>
        /// <param name="pins">The channels' pins: "1:D4!0 1:C5@0 2:D3 1N:C3@7 BKIN:B5@4" (@ with, ! without this remap option).</param>
        public STM8_Timer(IMachine machine, STM8_System system, int kind, int gate, int update, int compare = -1, string pins = "")
        {
            this.machine = machine;
            this.system = system;
            this.kind = kind;
            this.gate = gate;
            this.update = update;
            this.compare = compare;
            routes = PinRoute.Parse(pins);
            names = kind == 1 ? Names1 : kind == 2 ? Names2 : Names4;
            index = new int[(int)R.Count];
            for(var i = 0; i < index.Length; i++)
            {
                index[i] = Array.IndexOf(names, (R)i);
            }
            counter = new CycleCounter(system.Master, "tim" + update, kind == 4 ? 256UL : 65536, OnOverflow);
            channels = Enumerable.Range(0, kind == 1 ? 4 : kind == 2 ? 3 : 0).Select(i => new Channel(this, i)).ToArray();
            counter.Moved += ArmAll;
            foreach(var letter in routes.Select(r => r.Letter).Distinct())
            {
                listeners.Add(letter);
            }
            system.WasReset += OnReset;
            system.ClockGatesChanged += Configure;
            machine.StateChanged += (m, s) => Listen();
            OnReset();
        }

        public long Size => names.Length;

        /// <summary>Periods in a second, 0 when it does not run.</summary>
        public double Frequency => counter.Running ? system.Master.Frequency / (counter.Modulo * prescale) : 0;

        /// <summary>The part of a period that a PWM output (channel 1 to 4) is active.</summary>
        public double DutyCycle(int channel) => channels[channel - 1].Duty;

        public byte ReadByte(long offset)
        {
            var n = names[(int)offset];
            switch(n)
            {
            case R.CNTRH:
            {
                var c = Count();
                lowLatch = (byte)c;
                latched = true;
                return (byte)(c >> 8);
            }
            case R.CNTRL:
                if(kind != 4 && latched)
                {
                    latched = false;
                    return lowLatch;
                }
                return (byte)Count();
            case R.CR1: return (byte)((registers[offset] & ~0x10) | (Direction() ? 0x10 : 0));
            case R.EGR: return 0;
            case R.CCR1H: case R.CCR2H: case R.CCR3H: case R.CCR4H: return registers[offset];
            case R.CCR1L: case R.CCR2L: case R.CCR3L: case R.CCR4L:
            {
                var i = (n - R.CCR1L) / 2;
                var v = registers[offset];
                if(channels[i].IsInput)
                {
                    this[R.SR1] &= (byte)~(2 << i);
                    UpdateInterrupts();
                }
                return v;
            }
            default: return registers[offset];
            }
        }

        public void WriteByte(long offset, byte value)
        {
            var n = names[(int)offset];
            if(n == R.None)
            {
                return;
            }
            if(!system.Clocked(gate))
            {
                this.Log(LogLevel.Warning, "Write to a timer whose clock is off (CLK_PCKENR)");
                return;
            }
            switch(n)
            {
            case R.SR1:
            case R.SR2:
                registers[offset] &= value;                 // write 0 to clear
                UpdateInterrupts();
                break;
            case R.IER: registers[offset] = value; UpdateInterrupts(); break;
            case R.EGR: Generate(value); break;
            case R.CR1:
                Freeze();
                registers[offset] = value;
                down = kind == 1 && (value & 0x60) == 0 && (value & 0x10) != 0;
                center = kind == 1 && (value & 0x60) != 0;
                Reshape();
                Configure();
                break;
            case R.CNTRH: registers[offset] = value; break;
            case R.CNTRL: SetCount(kind == 4 ? value : (uint)(this[R.CNTRH] << 8 | value)); break;
            case R.ARRH: registers[offset] = value; break;
            case R.ARRL:
                registers[offset] = value;
                if((this[R.CR1] & 0x80) == 0)
                {
                    Freeze();
                    LoadPeriod();
                    Reshape();
                }
                break;
            case R.CCR1H: case R.CCR2H: case R.CCR3H: case R.CCR4H:
                if(!channels[(n - R.CCR1H) / 2].IsInput)
                {
                    registers[offset] = value;
                }
                break;
            case R.CCR1L: case R.CCR2L: case R.CCR3L: case R.CCR4L:
            {
                var c = channels[(n - R.CCR1L) / 2];
                if(c.IsInput)
                {
                    break;
                }
                registers[offset] = value;
                if((c.Mode & 8) == 0 || (this[R.CR1] & 1) == 0)
                {
                    c.Load();
                    c.Arm();
                }
                break;
            }
            case R.CCMR1: case R.CCMR2: case R.CCMR3: case R.CCMR4:
                registers[offset] = value;
                channels[n - R.CCMR1].Arm();
                break;
            case R.CCER1: case R.CCER2: case R.OISR:
                registers[offset] = value;
                Outputs();
                break;
            case R.BKR:
                registers[offset] = value;
                Outputs();
                break;
            default: registers[offset] = value; break;
            }
        }

        public void Reset()
        {
        }

        private byte this[R name]
        {
            get => index[(int)name] < 0 ? (byte)0 : registers[index[(int)name]];
            set
            {
                if(index[(int)name] >= 0)
                {
                    registers[index[(int)name]] = value;
                }
            }
        }

        private int SlaveMode => kind == 1 ? this[R.SMCR] & 7 : 0;

        // the counter of the model always counts up: p goes from 0 to the end of a period
        private uint Position(uint count) => down ? period - Math.Min(count, period) : count;

        private uint Count()
        {
            var p = (uint)counter.Value;
            return down ? (p > period ? 0 : period - p) : center && p > period ? 2 * period - p : p;
        }

        private bool Direction() => down || (center && counter.Value >= period && period > 0);

        private void Freeze() => frozen = Count();

        private void Reshape()
        {
            counter.Full = kind == 4 ? 256UL : 65536;
            counter.Modulo = Math.Max(1UL, center ? 2UL * period : period + 1UL);
            counter.Set(Position(frozen));
        }

        private void SetCount(uint value)
        {
            counter.Set(Position(value));
        }

        private void Configure()
        {
            var runs = (this[R.CR1] & 1) != 0 && system.Clocked(gate) && period > 0 && SlaveMode != 7 && (SlaveMode == 0 || SlaveMode > 3);
            counter.Configure(runs, prescale);
        }

        private void LoadPeriod()
        {
            period = kind == 4 ? this[R.ARRL] : (uint)(this[R.ARRH] << 8 | this[R.ARRL]);
        }

        private void LoadAll()
        {
            prescale = kind == 1 ? (ulong)(this[R.PSCRH] << 8 | this[R.PSCRL]) + 1u : 1UL << (this[R.PSCRL] & (kind == 2 ? 15 : 7));
            repeat = this[R.RCR];
            LoadPeriod();
            foreach(var c in channels)
            {
                c.Load();
            }
        }

        private void Generate(byte events)
        {
            if((events & 1) != 0)
            {
                LoadAll();
                frozen = down ? period : 0;
                Reshape();
                Configure();
                if((this[R.CR1] & 4) == 0)
                {
                    this[R.SR1] |= 1;
                }
            }
            for(var i = 0; i < channels.Length; i++)
            {
                if((events & 2 << i) != 0)
                {
                    if(channels[i].IsInput)
                    {
                        channels[i].Capture();
                    }
                    else
                    {
                        this[R.SR1] |= (byte)(2 << i);
                    }
                }
            }
            if((events & 0x40) != 0)
            {
                this[R.SR1] |= 0x40;
            }
            if((events & 0x80) != 0)
            {
                Break();
            }
            UpdateInterrupts();
        }

        private void OnOverflow()
        {
            foreach(var c in channels)
            {
                c.OnWrap();
            }
            if(repeat > 0)
            {
                repeat--;
                return;
            }
            if((this[R.CR1] & 8) != 0)                      // one pulse
            {
                this[R.CR1] &= 0xFE;
                Configure();
            }
            if((this[R.CR1] & 2) != 0)                      // UDIS
            {
                repeat = this[R.RCR];
                return;
            }
            var (oldPeriod, oldPrescale) = (period, prescale);
            LoadAll();
            if(oldPeriod != period || oldPrescale != prescale)
            {
                frozen = down ? period : 0;
                Reshape();
                Configure();
            }
            this[R.SR1] |= 1;
            UpdateInterrupts();
            ArmAll();
        }

        private void ArmAll()
        {
            foreach(var c in channels)
            {
                c.Arm();
            }
        }

        private void Outputs()
        {
            foreach(var c in channels)
            {
                c.Output();
            }
        }

        private void Break()
        {
            this[R.BKR] &= 0x7F;
            this[R.SR1] |= 0x80;
            Outputs();
        }

        private void UpdateInterrupts()
        {
            var active = this[R.SR1] & this[R.IER];
            if(compare < 0)
            {
                system.SetLine(update, active != 0);
                return;
            }
            system.SetLine(update, (active & 0xC1) != 0);
            system.SetLine(compare, (active & 0x1E) != 0);
        }

        private void Listen()
        {
            foreach(var letter in listeners.ToArray())
            {
                var port = system.Port(letter);
                if(port != null)
                {
                    listeners.Remove(letter);
                    port.PinChanged += (pin, level) => OnPin(letter, pin, level);
                }
            }
        }

        private bool Input(int channel)
        {
            var r = routes.FirstOrDefault(x => x.Signal == (channel + 1).ToString() && x.Applies(system));
            return r != null && (system.Port(r.Letter)?.GetPinLevel(r.Pin) ?? false);
        }

        private bool FallingPolarity(int channel) => (this[channel < 2 ? R.CCER1 : R.CCER2] >> (4 * (channel & 1)) & 2) != 0;

        private void OnPin(char letter, int pin, bool level)
        {
            foreach(var r in routes)
            {
                if(r.Letter != letter || r.Pin != pin || !r.Applies(system))
                {
                    continue;
                }
                if(r.Signal == "BKIN")
                {
                    var b = this[R.BKR];
                    if((b & 0x10) != 0 && level == ((b & 0x20) != 0))
                    {
                        Break();
                        UpdateInterrupts();
                    }
                }
                else if(r.Signal == "ETR")
                {
                    var rising = (this[R.ETR] & 0x80) == 0;
                    if(level == rising)
                    {
                        Trigger(7);
                    }
                }
                else if(r.Signal.Length == 1)
                {
                    OnInput(r.Signal[0] - '1', level);
                }
            }
        }

        private void OnInput(int source, bool level)
        {
            foreach(var i in new[] { source, source ^ 1 })
            {
                if(i >= channels.Length)
                {
                    continue;
                }
                var select = channels[i].Mode & 3;
                if(select == (i == source ? 1 : 2) && level != FallingPolarity(i) && channels[i].Enabled)
                {
                    channels[i].CaptureInput();
                }
            }
            if(kind != 1 || source > 1)
            {
                return;
            }
            var mode = SlaveMode;
            if(mode >= 1 && mode <= 3 && (this[R.CR1] & 1) != 0)
            {
                // encoder: TI2 edges (1), TI1 edges (2), both (3)
                if((source == 0 && mode != 1) || (source == 1 && mode != 2))
                {
                    var a = Input(0) ^ FallingPolarity(0);
                    var b = Input(1) ^ FallingPolarity(1);
                    var forward = source == 0 ? a != b : a == b;
                    var n = counter.Modulo;
                    var v = counter.Value;
                    counter.Set(forward ? (v + 1) % n : (v + n - 1) % n);
                    this[R.CR1] = (byte)(forward ? this[R.CR1] & ~0x10 : this[R.CR1] | 0x10);
                }
                return;
            }
            if(source == 0)
            {
                Trigger(4);
            }
            if(level != FallingPolarity(source))
            {
                Trigger(5 + source);
            }
        }

        private void Trigger(int source)
        {
            if((this[R.SMCR] >> 4 & 7) != source)
            {
                return;
            }
            switch(SlaveMode)
            {
            case 4:
                Generate(1);
                break;
            case 6:
                this[R.CR1] |= 1;
                Configure();
                break;
            case 7:
                if((this[R.CR1] & 1) != 0)
                {
                    counter.Count();
                }
                return;
            default: return;
            }
            this[R.SR1] |= 0x40;
            UpdateInterrupts();
        }

        private void OnReset()
        {
            Array.Clear(registers, 0, registers.Length);
            this[R.ARRH] = this[R.ARRL] = 0xFF;
            down = center = latched = false;
            frozen = 0;
            counter.Configure(false, 1);
            LoadAll();
            Reshape();
            foreach(var c in channels)
            {
                c.OnReset();
            }
        }

        private readonly IMachine machine;
        private readonly STM8_System system;
        private readonly int kind, gate, update, compare;
        private readonly R[] names;
        private readonly int[] index;
        private readonly byte[] registers = new byte[32];
        private readonly CycleCounter counter;
        private readonly Channel[] channels;
        private readonly List<PinRoute> routes;
        private readonly HashSet<char> listeners = new HashSet<char>();
        private uint period = 0xFFFF, frozen;
        private ulong prescale = 1;
        private int repeat;
        private bool down, center, latched;
        private byte lowLatch;

        private class Channel
        {
            internal Channel(STM8_Timer timer, int number)
            {
                t = timer;
                this.number = number;
                alarm = t.system.Master.NewAlarm("tim" + t.update + "-cc" + (number + 1), OnEdge);
            }

            internal byte Mode => t[R.CCMR1 + number];

            internal bool IsInput => (Mode & 3) != 0;

            internal bool Enabled => (Bits & 1) != 0;

            internal double Duty
            {
                get
                {
                    var part = t.center ? Math.Min(1, value / (double)Math.Max(1, t.period)) : Math.Min(1, (value + (t.down ? 1 : 0)) / (t.period + 1.0));
                    return (Mode >> 4 & 7) == 6 ? part : (Mode >> 4 & 7) == 7 ? 1 - part : 0;
                }
            }

            private int Bits => t[number < 2 ? R.CCER1 : R.CCER2] >> (4 * (number & 1)) & 15;

            internal void OnReset()
            {
                alarm.Cancel();
                reference = false;
                edges = 0;
                Load();
                Output();
            }

            internal void Load()
            {
                if(!IsInput)
                {
                    value = (uint)(t[R.CCR1H + 2 * number] << 8 | t[R.CCR1L + 2 * number]);
                }
            }

            internal void CaptureInput()
            {
                if(edges++ % (1 << (Mode >> 2 & 3)) == 0)
                {
                    Capture();
                    t.UpdateInterrupts();
                }
            }

            internal void Capture()
            {
                var c = t.Count();
                t[R.CCR1H + 2 * number] = (byte)(c >> 8);
                t[R.CCR1L + 2 * number] = (byte)c;
                var flag = (byte)(2 << number);
                if((t[R.SR1] & flag) != 0)
                {
                    t[R.SR2] |= flag;
                }
                t[R.SR1] |= flag;
            }

            // where the counter matches, in positions of the period
            private uint First => t.down ? t.period - Math.Min(value, t.period) : value;

            private uint Second => 2 * t.period - value;

            /// <summary>Prepares for the next match, and sets the output of a PWM mode as the count has it now.</summary>
            internal void Arm()
            {
                if(IsInput)
                {
                    alarm.Cancel();
                    Output();
                    return;
                }
                if(value <= t.period)
                {
                    var next = t.counter.CyclesUntil(First % t.counter.Modulo);
                    if(t.center && value > 0 && value < t.period)
                    {
                        var other = t.counter.CyclesUntil(Second);
                        next = other < next ? other : next;
                    }
                    if(next.HasValue)
                    {
                        alarm.In(next.Value);
                    }
                    else
                    {
                        alarm.Cancel();
                    }
                }
                else
                {
                    alarm.Cancel();
                }
                Level();
                Output();
            }

            internal void OnWrap()
            {
                if((Mode & 0x60) == 0x60)
                {
                    Level();
                    Output();
                }
            }

            private void Level()
            {
                switch(Mode >> 4 & 7)
                {
                case 4: reference = false; break;
                case 5: reference = true; break;
                case 6: reference = Active(); break;
                case 7: reference = !Active(); break;
                }
            }

            private bool Active()
            {
                var p = (uint)t.counter.Value;
                if(t.down)
                {
                    return value > t.period || t.Count() <= value;
                }
                return t.center && p > t.period ? 2 * t.period - p <= value && value > 0 : p < value;
            }

            private void OnEdge()
            {
                var flag = true;
                if(t.center)
                {
                    var rising = t.counter.Value < t.period;
                    var cms = t[R.CR1] >> 5 & 3;
                    flag = cms == 3 || (cms == 2) == rising;
                }
                if(flag)
                {
                    t[R.SR1] |= (byte)(2 << number);
                }
                switch(Mode >> 4 & 7)
                {
                case 1: reference = true; break;
                case 2: reference = false; break;
                case 3: reference = !reference; break;
                }
                Arm();
                if(flag)
                {
                    t.UpdateInterrupts();
                }
            }

            internal void Output()
            {
                var main = t.kind != 1 || (t[R.BKR] & 0x80) != 0;
                var bits = Bits;
                var idle = t[R.OISR] >> (2 * number);
                var name = (number + 1).ToString();
                Pin(name, !IsInput && (bits & 1) != 0, main ? reference ^ ((bits & 2) != 0) : (idle & 1) != 0);
                if(t.kind == 1 && number < 3)
                {
                    var both = (bits & 5) == 5;
                    Pin(name + "N", !IsInput && (bits & 4) != 0, main ? (both ? !reference : reference) ^ ((bits & 8) != 0) : (idle & 2) != 0);
                }
            }

            private void Pin(string name, bool enabled, bool level)
            {
                PinRoute.Drive(t.system, t.routes, name, enabled, level, this);
            }

            private readonly STM8_Timer t;
            private readonly int number;
            private readonly CycleClock.Alarm alarm;
            private uint value;
            private bool reference;
            private int edges;
        }

        private enum R
        {
            None, CR1, CR2, SMCR, ETR, IER, SR1, SR2, EGR, CCMR1, CCMR2, CCMR3, CCMR4, CCER1, CCER2, CNTRH, CNTRL, PSCRH, PSCRL, ARRH, ARRL, RCR,
            CCR1H, CCR1L, CCR2H, CCR2L, CCR3H, CCR3L, CCR4H, CCR4L, BKR, DTR, OISR, Count
        }

        private static readonly R[] Names1 =
        {
            R.CR1, R.CR2, R.SMCR, R.ETR, R.IER, R.SR1, R.SR2, R.EGR, R.CCMR1, R.CCMR2, R.CCMR3, R.CCMR4, R.CCER1, R.CCER2, R.CNTRH, R.CNTRL, R.PSCRH,
            R.PSCRL, R.ARRH, R.ARRL, R.RCR, R.CCR1H, R.CCR1L, R.CCR2H, R.CCR2L, R.CCR3H, R.CCR3L, R.CCR4H, R.CCR4L, R.BKR, R.DTR, R.OISR
        };
        private static readonly R[] Names2 =
        {
            R.CR1, R.None, R.None, R.IER, R.SR1, R.SR2, R.EGR, R.CCMR1, R.CCMR2, R.CCMR3, R.CCER1, R.CCER2, R.CNTRH, R.CNTRL, R.PSCRL, R.ARRH, R.ARRL,
            R.CCR1H, R.CCR1L, R.CCR2H, R.CCR2L, R.CCR3H, R.CCR3L
        };
        private static readonly R[] Names4 = { R.CR1, R.None, R.None, R.IER, R.SR1, R.EGR, R.CNTRL, R.PSCRL, R.ARRL };
    }
}
