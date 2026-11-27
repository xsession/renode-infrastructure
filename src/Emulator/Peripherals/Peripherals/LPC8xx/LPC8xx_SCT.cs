//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Miscellaneous;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Timers
{
    /// <summary>
    /// State Configurable Timer of the NXP LPC81x (UM10601 chapter 16): one 32-bit counter (CONFIG.UNIFY) or two
    /// 16-bit ones (L, H), 6 events, 2 states, 5 match registers with reload, 4 outputs.
    /// <list type="bullet">
    /// <item>Each counter has its prescaler (PRE), runs up or up/down (BIDIR), is halted or stopped by CTRL and by
    /// HALT/STOP/START events, and starts again from 0 or turns around at a LIMIT event or at its top.</item>
    /// <item>An event fires when its counter equals its match register (MATCHMEM: reaches or passes it), in a
    /// state its EV_STATE mask enables, in the direction EV_CTRL.DIRECTION allows. It sets its EVFLAG bit
    /// (interrupt when EVEN enables it) and changes the state (STATELD, STATEV).</item>
    /// <item>The outputs take the OUT_SET/OUT_CLR actions of the fired events. OUTPUTDIRCTRL swaps set and clear
    /// while the counter counts down. RES resolves a set and a clear by the same event.</item>
    /// <item>MATCH reloads from MATCHREL when the counter is at 0 (unless NORELOAD).</item>
    /// <item>Outputs 0-3 are the SCT outputs: connect them to the switch matrix (CTOUT_0-3).</item>
    /// <item>Inputs 0-3 are CTIN_0-3 (from the switch matrix). An I/O event (COMBMODE IO, or OR) fires on the input
    /// condition IOCOND (low, rise, fall, high) of IOSEL, when it happens; a match-and-I/O event (AND) needs the
    /// level at the match. INPUT shows the inputs.</item>
    /// <item>Registers that REGMODE makes capture registers take the counter value when an event of their CAPCTRL
    /// mask fires.</item>
    /// </list>
    /// The counters move between the values where something can happen (schedule actions in virtual time), so a
    /// PWM costs a few actions per period.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.WordToDoubleWord)]
    public class LPC8xx_SCT : BasicDoubleWordPeripheral, IKnownSize, INumberedGPIOOutput, IGPIOReceiver
    {
        public LPC8xx_SCT(IMachine machine, LPC8xx_SYSCON syscon = null, long frequency = 12000000) : base(machine)
        {
            this.syscon = syscon;
            this.frequency = frequency;
            IRQ = new GPIO();
            var outputs = new Dictionary<int, IGPIO>();
            for(var i = 0; i < Outputs; i++)
            {
                outputs[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(outputs);
            counters = new[] { new Counter(this, 0), new Counter(this, 1) };
            DefineRegisters();
        }

        public override void Reset()
        {
            base.Reset();
            foreach(var counter in counters)
            {
                counter.Reset();
            }
            outputState = 0;
            eventFlags = 0;
            Array.Clear(match, 0, match.Length);
            Array.Clear(matchReload, 0, matchReload.Length);
            UpdateOutputs();
            IRQ.Unset();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= Inputs || inputs[number] == value)
            {
                return;
            }
            inputs[number] = value;
            for(var half = 0; half < (Unified ? 1 : 2); half++)
            {
                uint fired = 0;
                for(var ev = 0; ev < Events; ev++)
                {
                    if(EventCounter(ev) != half || (eventState[ev].Value & (1UL << (int)counters[half].State)) == 0)
                    {
                        continue;
                    }
                    var control = eventControl[ev].Value;
                    var combination = (control >> 12) & 3;
                    // I/O only, or match OR I/O
                    if((combination != 2 && combination != 0) || (control & 0x20) != 0 || (int)((control >> 6) & 0xF) != number)
                    {
                        continue;
                    }
                    var condition = (control >> 10) & 3;
                    if((condition == 1 && value) || (condition == 2 && !value) || (condition == 0 && !value) || (condition == 3 && value))
                    {
                        fired |= 1u << ev;
                    }
                }
                if(fired != 0)
                {
                    counters[half].IoEvents(fired);
                }
            }
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        private long ClockFrequency => syscon?.SystemClock ?? frequency;

        private bool Unified => unify.Value;

        private ulong MatchValue(int register, int half)
        {
            if(Unified)
            {
                return match[register];
            }
            return half == 0 ? match[register] & 0xFFFF : match[register] >> 16;
        }

        private int EventCounter(int ev) => Unified ? 0 : (int)((eventControl[ev].Value >> 4) & 1);

        private void UpdateOutputs()
        {
            for(var i = 0; i < Outputs; i++)
            {
                Connections[i].Set((outputState & (1u << i)) != 0);
            }
        }

        private void UpdateInterrupt()
        {
            IRQ.Set((eventFlags & (uint)eventInterruptEnable.Value) != 0);
        }

        /// <summary>The events of counter <paramref name="half"/> that fire at <paramref name="value"/>.</summary>
        private uint FiringEvents(int half, ulong value, bool down, ulong previous, bool passing)
        {
            uint fired = 0;
            var state = counters[half].State;
            for(var ev = 0; ev < Events; ev++)
            {
                if(EventCounter(ev) != half || (eventState[ev].Value & (1UL << (int)state)) == 0)
                {
                    continue;
                }
                var control = eventControl[ev].Value;
                var combination = (control >> 12) & 3;
                if(combination == 2)
                {
                    // IO-only events need inputs
                    continue;
                }
                var direction = (control >> 21) & 3;
                if((direction == 1 && down) || (direction == 2 && !down))
                {
                    continue;
                }
                if(combination == 3 && !IoLevel(control))
                {
                    continue;
                }
                var target = MatchValue((int)(control & 0xF), half);
                var matchMemory = (control & (1UL << 20)) != 0;
                var hit = value == target;
                if(!hit && matchMemory)
                {
                    hit = down ? value <= target : value >= target;
                }
                if(hit)
                {
                    fired |= 1u << ev;
                }
            }
            return fired;
        }

        /// <summary>The nearest match value of counter <paramref name="half"/> strictly beyond <paramref name="value"/>.</summary>
        private ulong? NextMatch(int half, ulong value, bool down, ulong top)
        {
            ulong? best = null;
            var state = counters[half].State;
            for(var ev = 0; ev < Events; ev++)
            {
                if(EventCounter(ev) != half || (eventState[ev].Value & (1UL << (int)state)) == 0)
                {
                    continue;
                }
                var control = eventControl[ev].Value;
                if(((control >> 12) & 3) == 2)
                {
                    continue;
                }
                var target = MatchValue((int)(control & 0xF), half);
                if(down ? target < value : target > value && target <= top)
                {
                    if(best == null || (down ? target > best.Value : target < best.Value))
                    {
                        best = target;
                    }
                }
            }
            return best;
        }

        /// <summary>The I/O condition of an event as a level (for match-and-I/O events): high/rise need 1, low/fall 0.</summary>
        private bool IoLevel(ulong control)
        {
            var select = (int)((control >> 6) & 0xF);
            var level = (control & 0x20) != 0 ? (outputState & (1u << select)) != 0 : select < Inputs && inputs[select];
            var condition = (control >> 10) & 3;
            return condition == 1 || condition == 3 ? level : !level;
        }

        private void Capture(int half, uint fired, ulong value)
        {
            for(var i = 0; i < MatchRegisters; i++)
            {
                var captureMode = Unified || half == 0 ? (registerMode.Value & (1UL << i)) != 0 : (registerMode.Value & (1UL << (16 + i))) != 0;
                if(!captureMode)
                {
                    continue;
                }
                var events = Unified || half == 0 ? matchReload[i] & 0xFFFF : matchReload[i] >> 16;
                if((events & fired) == 0)
                {
                    continue;
                }
                if(Unified)
                {
                    match[i] = (uint)value;
                }
                else if(half == 0)
                {
                    match[i] = (match[i] & 0xFFFF0000) | ((uint)value & 0xFFFF);
                }
                else
                {
                    match[i] = (match[i] & 0xFFFF) | ((uint)value << 16);
                }
            }
        }

        private void ApplyEvents(int half, uint fired, bool down)
        {
            if(fired == 0)
            {
                return;
            }
            Capture(half, fired, counters[half].Value);
            eventFlags |= fired;
            // outputs
            var changed = false;
            for(var o = 0; o < Outputs; o++)
            {
                var set = (outputSet[o].Value & fired) != 0;
                var clear = (outputClear[o].Value & fired) != 0;
                var swap = (outputDirection.Value >> (2 * o)) & 3;
                if(down && ((swap == 1 && half == 0) || (swap == 2 && half == 1)))
                {
                    var t = set;
                    set = clear;
                    clear = t;
                }
                var bit = 1u << o;
                var before = outputState;
                if(set && clear)
                {
                    switch((conflictResolution.Value >> (2 * o)) & 3)
                    {
                    case 1:
                        outputState |= bit;
                        break;
                    case 2:
                        outputState &= ~bit;
                        break;
                    case 3:
                        outputState ^= bit;
                        break;
                    }
                }
                else if(set)
                {
                    outputState |= bit;
                }
                else if(clear)
                {
                    outputState &= ~bit;
                }
                changed |= before != outputState;
            }
            if(changed)
            {
                UpdateOutputs();
            }
            // state changes
            for(var ev = 0; ev < Events; ev++)
            {
                if((fired & (1u << ev)) == 0)
                {
                    continue;
                }
                var control = eventControl[ev].Value;
                var value = (control >> 15) & 0x1F;
                var counter = counters[EventCounter(ev)];
                counter.State = (control & (1UL << 14)) != 0 ? value : counter.State + value;
            }
            UpdateInterrupt();
        }

        private uint HalfMask(IValueRegisterField field, int half) => (uint)(Unified || half == 0 ? field.Value & 0xFFFF : field.Value >> 16);

        private void DefineRegisters()
        {
            Registers.Configuration.Define(this, 0x7E00)
                .WithFlag(0, out unify, name: "UNIFY")
                .WithValueField(1, 2, name: "CLKMODE")
                .WithValueField(3, 4, name: "CKSEL")
                .WithFlag(7, out noReloadLow, name: "NORELOAD_L")
                .WithFlag(8, out noReloadHigh, name: "NORELOAD_H")
                .WithValueField(9, 4, name: "INSYNC")
                .WithReservedBits(13, 4)
                .WithFlag(17, name: "AUTOLIMIT_L")
                .WithFlag(18, name: "AUTOLIMIT_H")
                .WithReservedBits(19, 13);
            Registers.Control.Define(this, 0x00040004)
                .WithValueField(0, 32, valueProviderCallback: _ => counters[0].ControlBits | ((ulong)counters[1].ControlBits << 16),
                    writeCallback: (_, val) =>
                    {
                        counters[0].WriteControl((uint)val & 0xFFFF);
                        counters[1].WriteControl((uint)val >> 16);
                    }, name: "CTRL");
            Registers.Limit.Define(this)
                .WithValueField(0, 32, out limitEvents, name: "LIMIT");
            Registers.Halt.Define(this)
                .WithValueField(0, 32, out haltEvents, name: "HALT");
            Registers.Stop.Define(this)
                .WithValueField(0, 32, out stopEvents, name: "STOP");
            Registers.Start.Define(this)
                .WithValueField(0, 32, out startEvents, name: "START");
            Registers.Count.Define(this)
                .WithValueField(0, 32, valueProviderCallback: _ => Unified ? counters[0].Value : (counters[0].Value & 0xFFFF) | (counters[1].Value << 16),
                    writeCallback: (_, val) =>
                    {
                        if(Unified)
                        {
                            counters[0].WriteValue(val);
                        }
                        else
                        {
                            counters[0].WriteValue(val & 0xFFFF);
                            counters[1].WriteValue(val >> 16);
                        }
                    }, name: "COUNT");
            Registers.State.Define(this)
                .WithValueField(0, 5, valueProviderCallback: _ => counters[0].State, writeCallback: (_, val) => counters[0].State = val, name: "STATE_L")
                .WithReservedBits(5, 11)
                .WithValueField(16, 5, valueProviderCallback: _ => counters[1].State, writeCallback: (_, val) => counters[1].State = val, name: "STATE_H")
                .WithReservedBits(21, 11);
            Registers.Input.Define(this)
                .WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ =>
                {
                    // AIN0-3 and their synchronized copies SIN0-3
                    uint value = 0;
                    for(var i = 0; i < Inputs; i++)
                    {
                        value |= inputs[i] ? (1u << i) | (1u << (16 + i)) : 0;
                    }
                    return value;
                }, name: "INPUT");
            Registers.RegisterMode.Define(this)
                .WithValueField(0, 32, out registerMode, name: "REGMODE");
            Registers.Output.Define(this)
                .WithValueField(0, Outputs, valueProviderCallback: _ => outputState, writeCallback: (_, val) =>
                {
                    outputState = (uint)val;
                    UpdateOutputs();
                }, name: "OUT")
                .WithReservedBits(Outputs, 32 - Outputs);
            Registers.OutputDirection.Define(this)
                .WithValueField(0, 32, out outputDirection, name: "OUTPUTDIRCTRL");
            Registers.ConflictResolution.Define(this)
                .WithValueField(0, 32, out conflictResolution, name: "RES");
            Registers.EventInterruptEnable.Define(this)
                .WithValueField(0, Events, out eventInterruptEnable, writeCallback: (_, __) => UpdateInterrupt(), name: "IEN")
                .WithReservedBits(Events, 32 - Events);
            Registers.EventFlag.Define(this)
                .WithValueField(0, Events, valueProviderCallback: _ => eventFlags, writeCallback: (_, val) =>
                {
                    eventFlags &= ~(uint)val;
                    UpdateInterrupt();
                }, name: "FLAG")
                .WithReservedBits(Events, 32 - Events);
            Registers.ConflictInterruptEnable.Define(this)
                .WithValueField(0, 32, name: "CONEN");
            Registers.ConflictFlag.Define(this)
                .WithValueField(0, 32, name: "CONFLAG");
            for(var i = 0; i < MatchRegisters; i++)
            {
                var register = i;
                RegistersCollection.DefineRegister(0x100 + 4 * register)
                    .WithValueField(0, 32, valueProviderCallback: _ => match[register], writeCallback: (_, val) =>
                    {
                        match[register] = (uint)val;
                        counters[0].Reschedule();
                        counters[1].Reschedule();
                    }, name: "MATCH" + register);
                RegistersCollection.DefineRegister(0x200 + 4 * register)
                    .WithValueField(0, 32, valueProviderCallback: _ => matchReload[register], writeCallback: (_, val) => matchReload[register] = (uint)val, name: "MATCHREL" + register);
            }
            for(var i = 0; i < Events; i++)
            {
                RegistersCollection.DefineRegister(0x300 + 8 * i)
                    .WithValueField(0, 32, out eventState[i], writeCallback: (_, __) => RescheduleAll(), name: "EV" + i + "_STATE");
                RegistersCollection.DefineRegister(0x304 + 8 * i)
                    .WithValueField(0, 32, out eventControl[i], writeCallback: (_, __) => RescheduleAll(), name: "EV" + i + "_CTRL");
            }
            for(var i = 0; i < Outputs; i++)
            {
                RegistersCollection.DefineRegister(0x500 + 8 * i)
                    .WithValueField(0, 32, out outputSet[i], name: "OUT" + i + "_SET");
                RegistersCollection.DefineRegister(0x504 + 8 * i)
                    .WithValueField(0, 32, out outputClear[i], name: "OUT" + i + "_CLR");
            }
        }

        private void RescheduleAll()
        {
            counters[0].Reschedule();
            counters[1].Reschedule();
        }

        private void ReloadMatches(int half)
        {
            if(half == 0 ? noReloadLow.Value : noReloadHigh.Value)
            {
                return;
            }
            for(var i = 0; i < MatchRegisters; i++)
            {
                if(Unified)
                {
                    match[i] = matchReload[i];
                }
                else if(half == 0)
                {
                    match[i] = (match[i] & 0xFFFF0000) | (matchReload[i] & 0xFFFF);
                }
                else
                {
                    match[i] = (match[i] & 0xFFFF) | (matchReload[i] & 0xFFFF0000);
                }
            }
        }

        private readonly bool[] inputs = new bool[Inputs];
        private IValueRegisterField registerMode;
        private uint outputState;
        private uint eventFlags;
        private readonly uint[] match = new uint[MatchRegisters];
        private readonly uint[] matchReload = new uint[MatchRegisters];
        private readonly Counter[] counters;

        private IFlagRegisterField unify;
        private IFlagRegisterField noReloadLow;
        private IFlagRegisterField noReloadHigh;
        private IValueRegisterField limitEvents;
        private IValueRegisterField haltEvents;
        private IValueRegisterField stopEvents;
        private IValueRegisterField startEvents;
        private IValueRegisterField outputDirection;
        private IValueRegisterField conflictResolution;
        private IValueRegisterField eventInterruptEnable;
        private readonly IValueRegisterField[] eventState = new IValueRegisterField[Events];
        private readonly IValueRegisterField[] eventControl = new IValueRegisterField[Events];
        private readonly IValueRegisterField[] outputSet = new IValueRegisterField[Outputs];
        private readonly IValueRegisterField[] outputClear = new IValueRegisterField[Outputs];

        private readonly LPC8xx_SYSCON syscon;
        private readonly long frequency;

        private const int Events = 6;
        private const int Outputs = 4;
        private const int MatchRegisters = 5;
        private const int Inputs = 4;

        private class Counter
        {
            public Counter(LPC8xx_SCT parent, int half)
            {
                this.parent = parent;
                this.half = half;
            }

            public void Reset()
            {
                token++;
                value = 0;
                down = false;
                halted = true;
                stopped = false;
                bidirectional = false;
                prescaler = 0;
                State = 0;
            }

            public ulong State { get; set; }

            public uint ControlBits => (down ? 1u : 0) | (stopped ? 2u : 0) | (halted ? 4u : 0)
                | (bidirectional ? 0x10u : 0) | (prescaler << 5);

            public ulong Value
            {
                get
                {
                    Sync();
                    return value;
                }
            }

            public void WriteControl(uint bits)
            {
                if(parent.Unified && half == 1)
                {
                    return;
                }
                Sync();
                down = (bits & 1) != 0;
                stopped = (bits & 2) != 0;
                halted = (bits & 4) != 0;
                bidirectional = (bits & 0x10) != 0;
                prescaler = (bits >> 5) & 0xFF;
                if((bits & 8) != 0)
                {
                    // CLRCTR
                    value = 0;
                }
                Rebase();
                Reschedule();
            }

            public void WriteValue(ulong newValue)
            {
                Sync();
                value = newValue & Top;
                Rebase();
                Reschedule();
            }

            /// <summary>Events that an input fired now: their actions, limit, halt/stop/start.</summary>
            public void IoEvents(uint fired)
            {
                Sync();
                parent.ApplyEvents(half, fired, down);
                if((fired & parent.HalfMask(parent.limitEvents, half)) != 0)
                {
                    if(bidirectional)
                    {
                        down = !down;
                    }
                    else
                    {
                        value = 0;
                        parent.ReloadMatches(half);
                    }
                }
                if((fired & parent.HalfMask(parent.haltEvents, half)) != 0)
                {
                    halted = true;
                }
                if((fired & parent.HalfMask(parent.stopEvents, half)) != 0)
                {
                    stopped = true;
                }
                if((fired & parent.HalfMask(parent.startEvents, half)) != 0)
                {
                    stopped = false;
                }
                Rebase();
                Reschedule();
            }

            public void Reschedule()
            {
                if(parent.Unified && half == 1)
                {
                    return;
                }
                Sync();
                token++;
                if(!Running || parent.ClockFrequency <= 0)
                {
                    return;
                }
                baseTime = parent.machine.ElapsedVirtualTime.TimeElapsed;
                baseValue = value;
                // the next value where something happens: a match beyond the current value, or the end of this
                // direction's run (top or 0)
                var next = parent.NextMatch(half, value, down, Top);
                ulong target;
                ulong ticks;
                if(down)
                {
                    target = next ?? 0;
                    ticks = value - target;
                }
                else
                {
                    target = next ?? Top;
                    ticks = target - value;
                }
                if(ticks == 0)
                {
                    ticks = 1;
                }
                var myToken = token;
                parent.machine.ScheduleAction(TimeInterval.FromSeconds(ticks * TickSeconds), _ =>
                {
                    if(myToken != token)
                    {
                        return;
                    }
                    value = target;
                    baseTime = parent.machine.ElapsedVirtualTime.TimeElapsed;
                    baseValue = value;
                    Point();
                });
            }

            private bool Running => !halted && !stopped;

            private ulong Top => parent.Unified ? 0xFFFFFFFFUL : 0xFFFFUL;

            private double TickSeconds => (prescaler + 1.0) / parent.ClockFrequency;

            /// <summary>The counter has reached <c>value</c>: fire its events and pick what comes next.</summary>
            private void Point()
            {
                var fired = parent.FiringEvents(half, value, down, value, false);
                parent.ApplyEvents(half, fired, down);
                var limit = (fired & parent.HalfMask(parent.limitEvents, half)) != 0;
                if((fired & parent.HalfMask(parent.haltEvents, half)) != 0)
                {
                    halted = true;
                }
                if((fired & parent.HalfMask(parent.stopEvents, half)) != 0)
                {
                    stopped = true;
                }
                if((fired & parent.HalfMask(parent.startEvents, half)) != 0)
                {
                    stopped = false;
                }
                if(!Running)
                {
                    token++;
                    return;
                }
                // what the counter does on the next tick
                if(down)
                {
                    if(value == 0)
                    {
                        // a bidirectional counter turns around at 0
                        down = false;
                        parent.ReloadMatches(half);
                        Step(1);
                    }
                    else
                    {
                        Step(-1);
                    }
                }
                else if(limit || value == Top)
                {
                    if(bidirectional)
                    {
                        down = true;
                        Step(-1);
                    }
                    else
                    {
                        // back to 0 on the next tick, where the matches reload
                        AdvanceTo(0, 1, true);
                    }
                }
                else
                {
                    Step(1);
                }
            }

            private void Step(int direction)
            {
                AdvanceTo(direction > 0 ? value + 1 : value - 1, 1, false);
            }

            /// <summary>Moves to <paramref name="next"/> after <paramref name="ticks"/> ticks and continues from there.</summary>
            private void AdvanceTo(ulong next, ulong ticks, bool reload)
            {
                token++;
                var myToken = token;
                parent.machine.ScheduleAction(TimeInterval.FromSeconds(ticks * TickSeconds), _ =>
                {
                    if(myToken != token)
                    {
                        return;
                    }
                    value = next;
                    Rebase();
                    if(reload)
                    {
                        parent.ReloadMatches(half);
                    }
                    // the new value may be a match itself
                    var fired = parent.FiringEvents(half, value, down, value, false);
                    if(fired != 0)
                    {
                        Point();
                        return;
                    }
                    Reschedule();
                });
            }

            private void Rebase()
            {
                baseTime = parent.machine.ElapsedVirtualTime.TimeElapsed;
                baseValue = value;
            }

            private void Sync()
            {
                if(!Running || parent.ClockFrequency <= 0)
                {
                    return;
                }
                var elapsed = (parent.machine.ElapsedVirtualTime.TimeElapsed - baseTime).TotalSeconds;
                var ticks = (ulong)Math.Max(0, elapsed / TickSeconds);
                // between scheduled points the counter moves in one direction without wrapping
                value = down ? (ticks > baseValue ? 0 : baseValue - ticks) : Math.Min(Top, baseValue + ticks);
            }

            private ulong value;
            private ulong baseValue;
            private TimeInterval baseTime;
            private bool down;
            private bool halted = true;
            private bool stopped;
            private bool bidirectional;
            private uint prescaler;
            private ulong token;

            private readonly LPC8xx_SCT parent;
            private readonly int half;
        }

        private enum Registers
        {
            Configuration = 0x000,
            Control = 0x004,
            Limit = 0x008,
            Halt = 0x00C,
            Stop = 0x010,
            Start = 0x014,
            Count = 0x040,
            State = 0x044,
            Input = 0x048,
            RegisterMode = 0x04C,
            Output = 0x050,
            OutputDirection = 0x054,
            ConflictResolution = 0x058,
            EventInterruptEnable = 0x0F0,
            EventFlag = 0x0F4,
            ConflictInterruptEnable = 0x0F8,
            ConflictFlag = 0x0FC,
        }
    }
}
