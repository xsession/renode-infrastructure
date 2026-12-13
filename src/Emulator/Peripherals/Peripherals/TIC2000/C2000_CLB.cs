//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.TIC2000
{
    /// <summary>
    /// Configurable logic blocks CLB1-4 of the F28004x (0x3000, four tiles of 0x400 words: LOGICCFG, LOGICCTL +0x100,
    /// PUSH FIFO +0x200, PULL FIFO +0x300). Each tile has three LUT4s, three state machines, three counters (load,
    /// add/shift, serializer, LFSR, taps), eight output LUTs with asynchronous output conditioning (AOC), the high
    /// level controller (HLC) with its 32 instructions, four registers and FIFOs, the input multiplexers,
    /// synchronizers and edge filters, and the prescaler.
    ///
    /// The tiles are simulated cycle by cycle at SYSCLK, in the order of TI's SystemC tile model (C2000Ware
    /// clb_tool), but only as far as something changes: while only counters run, the simulation jumps to the next
    /// match, and it sleeps when nothing moves. It runs ahead to the next visible change (an output in use or an interrupt)
    /// and a timer applies that change at its time; an input change or a register access recomputes from the present.
    ///
    /// Inputs: 0-127 global multiplexer signals (TI's CLB_GLOBAL_IN_MUX_x; 0-63 come from the ePWMs and 72-103 from the
    /// tiles themselves), 200 + 32 (n-1) + s local multiplexer signal s of tile n (CLB_LOCAL_IN_MUX_x: 11 ECAPIN, 18-21 eQEP
    /// pins, 26-29 SPI and SCI). Outputs: 8 (n-1) + k is output k of tile n (before OUT_EN); INT1-4, NMI.
    ///
    /// OUT_EN bits 0-7 drive the ePWM signals of the same number (EPWMnA, A_OE, B, B_OE, A_AQ, B_AQ, A_DB, B_DB); the overrides of
    /// eQEP, SPI, SCI and eCAP signals (bits 8-11, 14, 15) and the A_OE/B_OE ones are stored only.
    /// </summary>
    public class C2000_CLB : C2000_Peripheral, IGPIOReceiver, INumberedGPIOOutput
    {
        public C2000_CLB(IMachine machine, C2000_EPWM4 epwm1 = null, C2000_EPWM4 epwm2 = null, C2000_EPWM4 epwm3 = null, C2000_EPWM4 epwm4 = null)
            : base(machine, 0x1000)
        {
            epwms = new[] { epwm1, epwm2, epwm3, epwm4 };
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 32; i++)
            {
                c[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            INT1 = new GPIO();
            INT2 = new GPIO();
            INT3 = new GPIO();
            INT4 = new GPIO();
            NMI = new GPIO();
            interrupts = new[] { INT1, INT2, INT3, INT4 };
            for(var t = 0; t < 4; t++)
            {
                tiles[t] = new Tile(t);
                var first = 16 * t;
                var local = t;
                if(epwms[t] != null)
                {
                    epwms[t].ClbSignal += (signal, level, ticks) =>
                    {
                        if(signal < 16)
                        {
                            SetInput(first + signal, level, ticks);
                        }
                        else
                        {
                            SetInput(LocalInputs + 32 * local + signal - 16, level, ticks);
                        }
                    };
                }
            }
            timer = new LimitTimer(machine.ClockSource, 100000000, this, "clb", limit: 0x100000000UL, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            timer.LimitReached += OnTimer;
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public GPIO INT1 { get; }
        public GPIO INT2 { get; }
        public GPIO INT3 { get; }
        public GPIO INT4 { get; }
        public GPIO NMI { get; }

        /// <summary>Output LUT results of tile 1-4 after the AOC, one bit per output.</summary>
        public uint Outputs(int tile)
        {
            Settle();
            return tiles[tile - 1].State.Out;
        }

        public override void Reset()
        {
            timer.Enabled = false;
            future = null;
            now = 0;
            queue.Clear();
            Array.Clear(external, 0, external.Length);
            foreach(var t in tiles)
            {
                t.Reset();
            }
            for(var i = 0; i < 32; i++)
            {
                Connections[i].Unset();
            }
        }

        public void OnGPIO(int number, bool value)
        {
            if(number >= 0 && number < external.Length)
            {
                SetInput(number, value, 0);
            }
        }

        protected override void OnSystemConnected()
        {
            System.ClockChanged += () =>
            {
                Settle();
                Plan();
            };
        }

        protected override ushort Read(int word)
        {
            var t = tiles[word >> 10];
            var w = word & 0x3FF;
            if(!Gate(t.Index))
            {
                return 0;
            }
            if(w >= 0x100 && w < 0x340 && timer.Enabled)
            {
                Settle();
                Plan();
            }
            return (ushort)(t.Read(w & ~1) >> (16 * (w & 1)));
        }

        protected override void Write(int word, ushort value)
        {
            var t = tiles[word >> 10];
            var w = word & 0x3FF;
            if(!Gate(t.Index))
            {
                return;
            }
            Settle();
            var low = w & ~1;
            var old = t.Stored(low);
            t.Write(low, (w & 1) == 0 ? (old & 0xFFFF0000) | value : (old & 0xFFFF) | ((uint)value << 16), Eallow);
            Apply();
            Plan();
        }

        protected override void Write32(int word, uint value)
        {
            var t = tiles[word >> 10];
            if(!Gate(t.Index))
            {
                return;
            }
            Settle();
            t.Write(word & 0x3FF, value, Eallow);
            Apply();
            Plan();
        }

        private bool Gate(int tile) => System == null || System.ClockEnabled(17, tile);

        // ---------------------------------------------------------------- time

        private void SetInput(int signal, bool level, double seconds)
        {
            if(external[signal] == level && seconds <= 0)
            {
                return;
            }
            if(!AnyEnabled())
            {
                external[signal] = level && seconds <= 0;
                return;
            }
            Settle();
            external[signal] = level;
            if(seconds > 0)
            {
                // a strobe: the level returns after its width
                queue.RemoveAll(x => x.Signal == signal);
                queue.Add(new Change { At = now + (ulong)Math.Max(1, Math.Round(seconds * SysClk)), Signal = signal, Level = !level });
            }
            Apply();
            Plan();
        }

        private bool AnyEnabled()
        {
            foreach(var t in tiles)
            {
                if(t.Enabled)
                {
                    return true;
                }
            }
            return false;
        }

        /// <summary>Simulate up to the present.</summary>
        private void Settle()
        {
            if(!timer.Enabled)
            {
                return;
            }
            SyncTime(machine);
            if(!timer.Enabled)
            {
                return;
            }
            var elapsed = timer.Value;
            timer.Enabled = false;
            future = null;
            // inputs that come often make a long look ahead useless
            budget = (int)Math.Max(MinimumSteps, Math.Min((ulong)budget, 2 * elapsed));
            Advance(elapsed, false);
            Apply();
        }

        private void OnTimer()
        {
            timer.Enabled = false;
            budget = Math.Min(MaximumSteps, 2 * budget);
            if(future != null)
            {
                for(var t = 0; t < 4; t++)
                {
                    tiles[t].State = future[t];
                }
                now += planned;
                future = null;
                while(queue.Count > 0 && NextChange() <= now)
                {
                    TakeChanges();
                }
            }
            Apply();
            Plan();
        }

        private ulong NextChange()
        {
            var at = ulong.MaxValue;
            foreach(var c in queue)
            {
                at = Math.Min(at, c.At);
            }
            return at;
        }

        private void TakeChanges()
        {
            for(var i = queue.Count - 1; i >= 0; i--)
            {
                if(queue[i].At <= now)
                {
                    external[queue[i].Signal] = queue[i].Level;
                    queue.RemoveAt(i);
                }
            }
        }

        /// <summary>Find the next visible change and start the timer for it.</summary>
        private void Plan()
        {
            timer.Enabled = false;
            future = null;
            if(!AnyEnabled())
            {
                return;
            }
            var before = new State[4];
            for(var t = 0; t < 4; t++)
            {
                before[t] = tiles[t].State;
            }
            var start = now;
            var limit = queue.Count > 0 ? NextChange() - now : LookAhead;
            Evaluate();
            for(var t = 0; t < 4; t++)
            {
                before[t] = tiles[t].State;
            }
            planned = Advance(limit, true);
            var after = new State[4];
            for(var t = 0; t < 4; t++)
            {
                after[t] = tiles[t].State;
                tiles[t].State = before[t];
            }
            now = start;
            if(planned == ulong.MaxValue)
            {
                var same = true;
                for(var t = 0; t < 4; t++)
                {
                    same &= after[t].Equals(before[t]);
                }
                if(same)
                {
                    return;     // nothing moves until an input changes
                }
                planned = rest;     // the tiles come to rest after these cycles
            }
            future = after;
            timer.Frequency = Math.Max(1, SysClk);
            timer.Limit = Math.Max(1, planned);
            timer.Value = 0;
            timer.Enabled = true;
        }

        /// <summary>
        /// Simulate <paramref name="cycles"/> SYSCLK cycles; with <paramref name="stop"/> only to the first visible change.
        /// Returns the cycles done, or MaxValue when the tiles stand still for ever.
        /// </summary>
        private ulong Advance(ulong cycles, bool stop)
        {
            ulong done = 0;
            var steps = 0;
            if(!stop)
            {
                Evaluate();
            }
            while(done < cycles)
            {
                if(!stop && queue.Count > 0 && NextChange() <= now)
                {
                    TakeChanges();
                    Evaluate();
                }
                var still = Step();
                done++;
                now++;
                if(stop && Visible())
                {
                    break;
                }
                if(still)
                {
                    var room = cycles - done;
                    if(!stop && queue.Count > 0)
                    {
                        room = Math.Min(room, Math.Max(1, NextChange() - now));
                    }
                    var jump = ulong.MaxValue;
                    foreach(var t in tiles)
                    {
                        jump = Math.Min(jump, t.Quiet());
                    }
                    if(jump == ulong.MaxValue && stop && queue.Count == 0)
                    {
                        rest = done;
                        return ulong.MaxValue;
                    }
                    jump = Math.Min(jump, room);
                    if(jump > 0)
                    {
                        foreach(var t in tiles)
                        {
                            t.Skip(jump);
                        }
                        done += jump;
                        now += jump;
                    }
                }
                if(stop && ++steps >= budget)
                {
                    break;
                }
            }
            return done;
        }

        /// <summary>One clock edge of all tiles; true when nothing but running counters changed.</summary>
        private bool Step()
        {
            var still = true;
            for(var t = 0; t < 4; t++)
            {
                if(tiles[t].Enabled)
                {
                    still &= tiles[t].Clock();
                }
            }
            var changed = Evaluate();
            return still && !changed;
        }

        /// <summary>Settle the combinational paths (they can run from tile to tile).</summary>
        private bool Evaluate()
        {
            var any = false;
            for(var pass = 0; pass < 8; pass++)
            {
                var changed = false;
                for(var t = 0; t < 4; t++)
                {
                    if(tiles[t].Enabled || tiles[t].State.Bus != 0)
                    {
                        changed |= tiles[t].Evaluate(Level);
                    }
                }
                if(!changed)
                {
                    break;
                }
                any = true;
            }
            return any;
        }

        private bool Level(int signal)
        {
            if(signal >= 72 && signal < 104)
            {
                return Bit(tiles[(signal - 72) / 8].State.Out, (signal - 72) % 8);
            }
            return external[signal];
        }

        private bool Visible()
        {
            foreach(var t in tiles)
            {
                if(((t.State.Out ^ t.Shown) & (0x30u | t.OutEnable | (t.OutEnable >> 8))) != 0 || t.State.IntCount != t.Taken)
                {
                    return true;
                }
            }
            return false;
        }

        /// <summary>Put the present outputs and interrupts on the pins and signals.</summary>
        private void Apply()
        {
            foreach(var t in tiles)
            {
                var difference = t.State.Out ^ t.Shown;
                t.Shown = t.State.Out;
                for(var k = 0; k < 8; k++)
                {
                    if(Bit(difference, k))
                    {
                        Connections[8 * t.Index + k].Set(Bit(t.Shown, k));
                    }
                }
                if(epwms[t.Index] != null && (difference != 0 || t.OutEnable != t.ShownEnable))
                {
                    t.ShownEnable = t.OutEnable;
                    epwms[t.Index].Override((int)(t.Enabled || t.OutEnable != 0 ? t.OutEnable & 0xFF : 0), (int)t.Shown);
                }
                if(t.State.IntCount != t.Taken)
                {
                    t.Taken = t.State.IntCount;
                    interrupts[t.Index].Blink();
                    if(Bit(t.Control, 3))
                    {
                        NMI.Blink();
                    }
                }
            }
        }

        private const ulong LookAhead = 100000000;
        private const int MinimumSteps = 32, MaximumSteps = 50000;
        private const int LocalInputs = 200;

        private ulong now, planned, rest;
        private int budget = MinimumSteps;
        private State[] future;
        private readonly bool[] external = new bool[LocalInputs + 4 * 32];
        private readonly List<Change> queue = new List<Change>();
        private readonly C2000_EPWM4[] epwms;
        private readonly GPIO[] interrupts;
        private readonly Tile[] tiles = new Tile[4];
        private readonly LimitTimer timer;

        private struct Change
        {
            public ulong At;
            public int Signal;
            public bool Level;
        }

        /// <summary>Everything in a tile that the clock changes (a value type, so that planning can be undone).</summary>
        private struct State
        {
            public uint C0, C1, C2, M10, M11, M12, M20, M21, M22, R0, R1, R2, R3;
            public uint EventDelay, Fsm;                    // one bit per counter; two bits per state machine
            public uint In, D1, D2, D3;                     // the inputs and their synchronizer stages
            public uint Bus, Raw, Out;                      // static switch block, output LUTs, outputs after the AOC
            public uint AocTile, AocGate, AocRelease, AocStage3;
            public uint Prescale;
            public uint Active, ActiveDelay, SetPending, ClearPending, Pending;     // HLC events, one bit each
            public uint Pointer, NextPointer, RegisterWrites, LoadBus, LoadEnables;
            public bool Running, NextRunning, Dummy, NextDummy;
            public uint PullPointer, PushPointer, Push0, Push1, Push2, Push3, Tag, IntCount;

            public uint Counter(int n) => n == 0 ? C0 : n == 1 ? C1 : C2;
            public void Counter(int n, uint v) { if(n == 0) { C0 = v; } else if(n == 1) { C1 = v; } else { C2 = v; } }
            public uint Match1(int n) => n == 0 ? M10 : n == 1 ? M11 : M12;
            public void Match1(int n, uint v) { if(n == 0) { M10 = v; } else if(n == 1) { M11 = v; } else { M12 = v; } }
            public uint Match2(int n) => n == 0 ? M20 : n == 1 ? M21 : M22;
            public void Match2(int n, uint v) { if(n == 0) { M20 = v; } else if(n == 1) { M21 = v; } else { M22 = v; } }
            public uint Register(int n) => n == 0 ? R0 : n == 1 ? R1 : n == 2 ? R2 : R3;
            public void Register(int n, uint v) { if(n == 0) { R0 = v; } else if(n == 1) { R1 = v; } else if(n == 2) { R2 = v; } else { R3 = v; } }

            /// <summary>Same apart from the counters and the prescaler (which run on their own).</summary>
            public bool SameBesidesCounters(ref State o)
            {
                return EventDelay == o.EventDelay && Fsm == o.Fsm && D1 == o.D1 && D2 == o.D2 && D3 == o.D3 && Bus == o.Bus
                    && AocTile == o.AocTile && AocGate == o.AocGate && AocRelease == o.AocRelease && AocStage3 == o.AocStage3
                    && Active == o.Active && ActiveDelay == o.ActiveDelay && SetPending == o.SetPending && Pending == o.Pending
                    && !Running && !NextRunning && !o.Running && RegisterWrites == 0 && LoadEnables == 0 && o.LoadEnables == 0;
            }
        }

        private class Tile
        {
            public Tile(int index)
            {
                Index = index;
            }

            public int Index { get; }
            public State State;
            public uint Shown, ShownEnable, Taken;

            public uint Control => regs[0x100];
            public uint OutEnable => regs[0x112];
            public bool Enabled => (regs[0x100] & 2) != 0;

            public void Reset()
            {
                Array.Clear(regs, 0, regs.Length);
                Array.Clear(program, 0, program.Length);
                Array.Clear(load, 0, 3);
                State = default(State);
                Shown = ShownEnable = Taken = 0;
                Decode();
            }

            public uint Stored(int w) => regs[w];

            public uint Read(int w)
            {
                switch(w)
                {
                case 0x10E: return (State.PullPointer & 0xFF) | (State.PushPointer << 16);
                case 0x120: return State.Tag;
                case 0x12E: return (State.Out & 0xFF) | ((State.In & 0xFF) << 8);
                case 0x130: return State.R0;
                case 0x132: return State.R1;
                case 0x134: return State.R2;
                case 0x136: return State.R3;
                case 0x138: return State.C0;
                case 0x13A: return State.C1;
                case 0x13C: return State.C2;
                case 0x13E: return (State.Bus & 0x00FEFEFE) | (State.Raw << 24);
                case 0x200: return State.Push0;
                case 0x202: return State.Push1;
                case 0x204: return State.Push2;
                case 0x206: return State.Push3;
                default: return regs[w];
                }
            }

            public void Write(int w, uint value, bool eallow)
            {
                var locked = (regs[0x122] & 1) != 0;
                if(w < 0x100 && (!eallow || locked))
                {
                    return;
                }
                switch(w)
                {
                case 0x100:
                    if(!eallow)
                    {
                        return;
                    }
                    if((value & 2) == 0)
                    {
                        // the global enable off clears the state machines, the counters keep their values but show nothing
                        State.Fsm = 0;
                        State.Running = State.NextRunning = State.Dummy = State.NextDummy = false;
                        State.Pending = State.Active = State.ActiveDelay = State.SetPending = State.ClearPending = 0;
                        State.Pointer = State.NextPointer = State.RegisterWrites = State.LoadEnables = 0;
                        State.Bus = State.Raw = State.Out = 0;
                    }
                    regs[w] = value & 0x1E;
                    if((value & 1) != 0)
                    {
                        IndirectLoad((int)regs[0x102] & 0x3F, regs[0x104]);
                    }
                    break;
                case 0x10E:
                    State.PullPointer = value & 0xFF;
                    State.PushPointer = (value >> 16) & 0xFF;
                    break;
                case 0x120:
                    State.Tag = value & 0x3F;
                    break;
                case 0x122:
                    if(eallow && value >> 16 == 0x5A5A)
                    {
                        regs[w] |= value & 1;
                    }
                    break;
                case 0x102: case 0x104: case 0x118:     // the input selection, GP_REG and OUT_EN are not protected
                    if(!eallow)
                    {
                        return;
                    }
                    regs[w] = value;
                    break;
                case 0x12E: case 0x130: case 0x132: case 0x134: case 0x136: case 0x138: case 0x13A: case 0x13C: case 0x13E:
                case 0x200: case 0x202: case 0x204: case 0x206:
                    return;
                default:
                    if(w < regs.Length)
                    {
                        regs[w] = value;
                    }
                    break;
                }
                if(w < 0x120)
                {
                    Decode();
                }
            }

            private void IndirectLoad(int address, uint value)
            {
                if(address < 3)
                {
                    load[address] = value;
                    if((regs[0x2A] >> (3 * address) & 4) == 0)
                    {
                        State.Counter(address, value);      // not only the value for an event: TI's CRC example loads the message this way
                    }
                }
                else if(address >= 4 && address < 7)
                {
                    State.Match1(address - 4, value);
                }
                else if(address >= 8 && address < 11)
                {
                    State.Match2(address - 8, value);
                }
                else if(address >= 12 && address < 16)
                {
                    State.Register(address - 12, value);
                }
                else if(address >= 0x20)
                {
                    program[address - 0x20] = value & 0xFFF;
                }
            }

            /// <summary>Unpack the configuration registers.</summary>
            private void Decode()
            {
                for(var n = 0; n < 3; n++)
                {
                    int S(int w) => (int)(regs[w] >> (5 * n)) & 0x1F;
                    reset[n] = S(0x02);
                    mode1[n] = S(0x04);
                    mode0[n] = S(0x06);
                    evt[n] = S(0x08);
                    extra0[n] = S(0x0A);
                    e0[n] = S(0x0C);
                    e1[n] = S(0x0E);
                    extra1[n] = S(0x10);
                    for(var i = 0; i < 4; i++)
                    {
                        lut[4 * n + i] = S(0x12 + 2 * i);
                    }
                    lutFunction[n] = n == 2 ? regs[0x22] & 0xFFFF : (regs[0x20] >> (16 * n)) & 0xFFFF;
                    fsmFunction[n] = n == 2 ? regs[0x1E] & 0xFFFF : (regs[0x1C] >> (16 * n)) & 0xFFFF;
                    next[n] = regs[0x24 + 2 * n];
                }
                var usedGate = 0u;
                for(var k = 0; k < 8; k++)
                {
                    outLut[k] = regs[0x2C + 2 * k];
                    aoc[k] = regs[0x40 + 2 * k];
                    usedGate |= aoc[k];
                    local[k] = (int)(regs[k < 4 ? 0x10A : 0x10C] >> (5 * (k & 3))) & 0x1F;
                    global[k] = (int)(regs[k < 4 ? 0x114 : 0x116] >> (7 * (k & 3))) & 0x7F;
                }
                useAoc = usedGate != 0;
            }

            private bool On(int select) => (State.Bus >> select & 1) != 0;
            private static uint One(uint word, int bit) => (word >> bit) & 1;

            // ------------------------------------------------------------ combinational

            /// <summary>Inputs, LUTs and outputs from the registers; true when the switch block or an output changed.</summary>
            public bool Evaluate(Func<int, bool> level)
            {
                if(!Enabled)
                {
                    var was = State.Bus != 0 || State.Out != 0;
                    State.Bus = State.Raw = State.Out = 0;
                    return was;
                }
                uint raw = 0;
                for(var i = 0; i < 8; i++)
                {
                    bool v;
                    if(local[i] == 0)
                    {
                        v = level(global[i]);
                    }
                    else if(local[i] == 31)
                    {
                        v = PrescaledClock();
                    }
                    else
                    {
                        v = level(LocalInputs + 32 * Index + local[i]);
                    }
                    raw |= v ? 1u << i : 0;
                }
                input = raw;
                // synchronizer (two flops) and edge filter, then the general purpose register selection
                uint cell = 0;
                var filter = regs[0x106];
                for(var i = 0; i < 8; i++)
                {
                    uint x, y;
                    if((filter >> (16 + i) & 1) != 0)
                    {
                        x = One(State.D2, i);
                        y = One(State.D3, i);
                    }
                    else
                    {
                        x = One(raw, i);
                        y = One(State.D1, i);
                    }
                    switch((filter >> (2 * i)) & 3)
                    {
                    case 1: x = x & ~y & 1; break;
                    case 2: x = ~x & y & 1; break;
                    case 3: x = x ^ y; break;
                    }
                    cell |= x << i;
                }
                cell = (cell & ~regs[0x108]) | (regs[0x110] & regs[0x108] & 0xFF);
                State.In = cell & 0xFF;
                uint bus = State.In << 24 | 0x100;         // input 0 is the constant 0, input 8 the constant 1
                for(var n = 0; n < 3; n++)
                {
                    uint c = State.Counter(n), m1 = State.Match1(n), m2 = State.Match2(n);
                    var misc = regs[0x2A];
                    var tap = regs[0x3E];
                    var hit1 = (misc >> (18 + n) & 1) != 0 ? c >> (int)(tap >> (5 * n) & 0x1F) & 1 : c == m1 ? 1u : 0;
                    var hit2 = (misc >> (21 + n) & 1) != 0 ? c >> (int)(tap >> (16 + 5 * n) & 0x1F) & 1 : c == m2 ? 1u : 0;
                    bus |= (hit2 << 1 | (c == 0 ? 4u : 0) | hit1 << 3 | (State.Fsm >> (2 * n) & 3) << 4) << (8 * n);
                }
                // LUTs feed one another without a clock: repeat until they settle
                bus |= State.Bus & 0x00C0C0C0;
                for(var pass = 0; pass < 7; pass++)
                {
                    uint loose = 0;
                    for(var n = 0; n < 3; n++)
                    {
                        var misc = regs[0x2A] >> (12 + 2 * n);
                        uint s0 = State.Fsm >> (2 * n) & 1, s1 = State.Fsm >> (2 * n + 1) & 1;
                        var i = ((misc & 1) != 0 ? One(bus, extra0[n]) : s0) | ((misc & 2) != 0 ? One(bus, extra1[n]) : s1) << 1
                            | One(bus, e0[n]) << 2 | One(bus, e1[n]) << 3;
                        loose |= (fsmFunction[n] >> (int)i & 1) << (6 + 8 * n);
                        i = One(bus, lut[4 * n]) | One(bus, lut[4 * n + 1]) << 1 | One(bus, lut[4 * n + 2]) << 2 | One(bus, lut[4 * n + 3]) << 3;
                        loose |= (lutFunction[n] >> (int)i & 1) << (7 + 8 * n);
                    }
                    var settled = (bus & 0xFF3F3F3F) | loose;
                    if(settled == bus)
                    {
                        break;
                    }
                    bus = settled;
                }
                uint result = 0;
                for(var k = 0; k < 8; k++)
                {
                    var o = outLut[k];
                    var i = One(bus, (int)o & 0x1F) | One(bus, (int)(o >> 5) & 0x1F) << 1 | One(bus, (int)(o >> 10) & 0x1F) << 2;
                    result |= (o >> (int)(15 + i) & 1) << k;
                }
                var conditioned = useAoc ? Condition(result, raw) : result;
                var changed = bus != State.Bus || conditioned != State.Out || result != State.Raw;
                State.Bus = bus;
                State.Raw = result;
                State.Out = conditioned;
                return changed;
            }

            /// <summary>Asynchronous output conditioning: invert, gate (AND, OR, XOR), release (clear, set, delay).</summary>
            private uint Condition(uint result, uint raw)
            {
                uint o = 0;
                for(var k = 0; k < 8; k++)
                {
                    var c = aoc[k];
                    var direct = (c & 0x2000) != 0;
                    var v = One(direct ? raw : result, k);
                    if((c & 0x4000) != 0)
                    {
                        uint s1 = (direct ? One(raw, k) : One(State.AocTile, k)) ^ (c & 1);
                        var gate = (int)(c >> 5) & 7;
                        var release = (int)(c >> 8) & 7;
                        var g = (c & 0x800) != 0 ? One(State.AocTile, gate) : One(regs[0x110], 16 + gate);
                        var r = (c & 0x1000) != 0 ? One(State.AocTile, release) : One(regs[0x110], 24 + release);
                        var s2 = (c >> 1 & 3) == 1 ? s1 & g : (c >> 1 & 3) == 2 ? s1 | g : (c >> 1 & 3) == 3 ? s1 ^ g : s1;
                        stage2 = (stage2 & ~(1u << k)) | s2 << k;
                        v = r == 0 || (c >> 3 & 3) == 0 ? s2 : (c >> 3 & 3) == 1 ? 0 : (c >> 3 & 3) == 2 ? 1u : One(State.AocStage3, k);
                    }
                    o |= v << k;
                }
                return o;
            }

            // ------------------------------------------------------------ clocked

            /// <summary>One SYSCLK edge; true when only counters and the prescaler moved.</summary>
            public bool Clock()
            {
                var old = State;
                State.D3 = old.D2;
                State.D2 = old.D1;
                State.D1 = input;
                State.AocTile = old.Raw;
                State.AocStage3 = stage2;
                ClockPrescaler();
                for(var n = 0; n < 3; n++)
                {
                    ClockCounter(n, ref old);
                    var i = (int)(One(old.Bus, e1[n]) << 3 | One(old.Bus, e0[n]) << 2 | (old.Fsm >> (2 * n) & 3));
                    var s = (next[n] >> i & 1) | (next[n] >> (16 + i) & 1) << 1;
                    State.Fsm = (State.Fsm & ~(3u << (2 * n))) | s << (2 * n);
                }
                ClockController(ref old);
                return State.SameBesidesCounters(ref old);
            }

            private void ClockCounter(int n, ref State old)
            {
                uint c = old.Counter(n), misc = regs[0x2A] >> (3 * n);
                bool add = (misc & 1) != 0, up = (misc & 2) != 0, onEvent = (misc & 4) != 0;
                var serial = (regs[0x2A] >> (9 + n) & 1) != 0;
                var ev = One(old.Bus, evt[n]);
                var occurred = ev != 0 && One(old.EventDelay, n) == 0;
                uint m1 = One(old.Bus, mode1[n]), m0 = One(old.Bus, mode0[n]);
                if(One(old.Bus, reset[n]) != 0)
                {
                    c = 0;
                }
                else if((old.LoadEnables >> n & 1) != 0 && !onEvent)
                {
                    c = old.LoadBus;
                }
                else if(!serial && occurred)
                {
                    var v = load[n];
                    c = !onEvent ? v : add ? (up ? c + v : c - v) : up ? c << (int)(v & 0x1F) : c >> (int)(v & 0x1F);
                }
                else if(!serial)
                {
                    c = m0 == 0 ? c : m1 != 0 ? c + 1 : c - 1;
                }
                else if(m0 != 0)
                {
                    if((regs[0x2A] >> (24 + n) & 1) != 0)
                    {
                        // LFSR: match 1 selects the last stage, match 2 is the polynomial
                        var last = c >> (int)(old.Match1(n) & 0x1F) & 1;
                        var feedback = m1 == 0 ? last ^ ev : last;
                        c = (m1 == 0 ? c << 1 : (c << 1) | ev) ^ (feedback != 0 ? old.Match2(n) : 0);
                    }
                    else
                    {
                        c = m1 == 0 ? (c >> 1) | (ev << 31) : (c << 1) | ev;
                    }
                }
                State.Counter(n, c);
                if((old.LoadEnables >> (3 + n) & 1) != 0)
                {
                    State.Match1(n, old.LoadBus);
                }
                if((old.LoadEnables >> (6 + n) & 1) != 0)
                {
                    State.Match2(n, old.LoadBus);
                }
                State.EventDelay = (State.EventDelay & ~(1u << n)) | ev << n;
            }

            /// <summary>The high level controller, with the pipeline of TI's model (event to first instruction: three cycles).</summary>
            private void ClockController(ref State old)
            {
                State.ActiveDelay = old.Active;
                State.Pointer = old.NextPointer;
                State.Running = old.NextRunning;
                State.Dummy = old.NextDummy;
                for(var r = 0; r < 4; r++)
                {
                    if((old.RegisterWrites >> r & 1) != 0)
                    {
                        State.Register(r, old.LoadBus);
                    }
                }
                State.Pending = (old.Pending & ~old.ClearPending) | old.SetPending;
                uint active = 0;
                for(var i = 0; i < 4; i++)
                {
                    var select = (int)(regs[0x3C] >> (5 * i)) & 0x1F;
                    var alternative = (regs[0x3C] >> (20 + i) & 1) != 0;
                    var events = alternative
                        ? (old.Raw & 0xFF) | (~old.Raw & 0xFF) << 8 | (old.Out & 0xFF) << 16 | (~old.Out & 0xFF) << 24
                        : old.Bus;
                    active |= One(events, select) << i;
                }
                State.Active = active;
                State.SetPending = active & ~State.ActiveDelay;

                var instruction = program[State.Pointer & 0x1F];
                var opcode = State.Running ? (int)(instruction >> 6) & 0x1F : -1;
                int source = (int)(instruction >> 3) & 7, target = (int)instruction & 7;
                var last = (instruction >> 11 & 1) != 0;
                var push = opcode == 3 && !State.Dummy;
                var pull = opcode == 4;
                State.NextDummy = (push || pull) && !last;
                var first = State.Pending == 0 ? -1 : (State.Pending & 1) != 0 ? 0 : (State.Pending & 2) != 0 ? 1 : (State.Pending & 4) != 0 ? 2 : 3;
                State.NextPointer = State.Running && !last ? State.Pointer + 1 : State.Dummy ? State.Pointer : first >= 0 ? (uint)(8 * first) : State.Pointer;
                State.NextRunning = (first >= 0 && !State.Dummy) || (State.Running && !last && !State.NextDummy) || State.Dummy;
                State.ClearPending = first >= 0 && (State.NextPointer & 7) == 0 && State.NextPointer < 32 ? 1u << (int)(State.NextPointer >> 3) : 0;

                uint Port(int p, ref State s, ref State before) =>
                    p < 4 ? s.Register(p) : p < 7 ? before.Counter(p - 4) : 0;
                var from = Port(source, ref State, ref old);
                var operand = Port(target, ref State, ref old);
                if(pull)
                {
                    from = regs[0x300 + 2 * (int)(State.PullPointer & 3)];
                    State.PullPointer = (State.PullPointer + 1) & 0xFF;
                }
                if(push)
                {
                    switch(State.PushPointer & 3)
                    {
                    case 0: State.Push0 = from; break;
                    case 1: State.Push1 = from; break;
                    case 2: State.Push2 = from; break;
                    default: State.Push3 = from; break;
                    }
                    State.PushPointer = (State.PushPointer + 1) & 0xFF;
                }
                if(opcode == 7)
                {
                    State.Tag = instruction & 0x3F;
                    State.IntCount++;
                }
                var moves = opcode == 0 || opcode == 1 || opcode == 2 || pull;
                State.LoadBus = opcode == 5 ? operand + from : opcode == 6 ? operand - from : moves ? from : 0;
                State.RegisterWrites = target < 4 && (opcode == 0 || opcode == 5 || opcode == 6 || pull) ? 1u << target : 0;
                State.LoadEnables = target >= 4 && target < 7 && opcode >= 0 && opcode < 3 ? 1u << (target - 4 + 3 * opcode) : 0;
            }

            private void ClockPrescaler()
            {
                var c = regs[0x118];
                if((c & 1) != 0)
                {
                    State.Prescale = State.Prescale >= c >> 16 ? 0 : State.Prescale + 1;
                }
            }

            private bool PrescaledClock()
            {
                var c = regs[0x118];
                return (c & 1) != 0 && ((c & 2) != 0 ? State.Prescale == c >> 16 : (State.Prescale >> (int)(c >> 2 & 0xF) & 1) != 0);
            }

            // ------------------------------------------------------------ jumping over quiet cycles

            /// <summary>How many more cycles only the running counters change, without reaching anything.</summary>
            public ulong Quiet()
            {
                if(!Enabled)
                {
                    return ulong.MaxValue;
                }
                var best = ulong.MaxValue;
                var c = regs[0x118];
                if((c & 1) != 0 && Array.IndexOf(local, 31) >= 0)
                {
                    var period = c >> 16;
                    ulong d = State.Prescale >= period ? 1 : period - State.Prescale;
                    if((c & 2) == 0)
                    {
                        var size = 1u << (int)(c >> 2 & 0xF);
                        d = Math.Min(State.Prescale >= period ? 1 : period - State.Prescale + 1, size - (State.Prescale & (size - 1)));
                    }
                    best = d;
                }
                for(var n = 0; n < 3; n++)
                {
                    if((regs[0x2A] >> (9 + n) & 1) != 0)
                    {
                        if(On(mode0[n]))
                        {
                            return 0;           // a serializer moves every cycle
                        }
                        continue;
                    }
                    if(!On(mode0[n]) || On(reset[n]))
                    {
                        continue;
                    }
                    var up = On(mode1[n]);
                    var v = State.Counter(n);
                    ulong To(uint target)
                    {
                        var d = up ? target - v : v - target;
                        return d == 0 ? 1 : d;
                    }
                    ulong Toggle(int bit)
                    {
                        var size = 1ul << bit;
                        return up ? size - (v & (size - 1)) : (v & (size - 1)) + 1;
                    }
                    var misc = regs[0x2A];
                    best = Math.Min(best, To(0));
                    best = Math.Min(best, (misc >> (18 + n) & 1) != 0 ? Toggle((int)(regs[0x3E] >> (5 * n) & 0x1F)) : To(State.Match1(n)));
                    best = Math.Min(best, (misc >> (21 + n) & 1) != 0 ? Toggle((int)(regs[0x3E] >> (16 + 5 * n) & 0x1F)) : To(State.Match2(n)));
                }
                return best == ulong.MaxValue ? best : best - 1;
            }

            public void Skip(ulong cycles)
            {
                if(!Enabled)
                {
                    return;
                }
                var c = regs[0x118];
                if((c & 1) != 0)
                {
                    State.Prescale = (uint)((State.Prescale + cycles) % ((c >> 16) + 1));
                }
                for(var n = 0; n < 3; n++)
                {
                    if((regs[0x2A] >> (9 + n) & 1) == 0 && On(mode0[n]) && !On(reset[n]))
                    {
                        State.Counter(n, On(mode1[n]) ? State.Counter(n) + (uint)cycles : State.Counter(n) - (uint)cycles);
                    }
                }
            }

            private uint input, stage2;
            private bool useAoc;
            private readonly uint[] regs = new uint[0x340];         // by word address, 32-bit registers at the even words
            private readonly uint[] program = new uint[32], load = new uint[3];
            private readonly int[] reset = new int[3], mode0 = new int[3], mode1 = new int[3], evt = new int[3];
            private readonly int[] e0 = new int[3], e1 = new int[3], extra0 = new int[3], extra1 = new int[3], lut = new int[12];
            private readonly uint[] lutFunction = new uint[3], fsmFunction = new uint[3], next = new uint[3], outLut = new uint[8], aoc = new uint[8];
            private readonly int[] local = new int[8], global = new int[8];
        }
    }
}
