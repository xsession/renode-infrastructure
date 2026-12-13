//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.IO;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Logging.Profiling;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.TIC2000
{
    /// <summary>
    /// Embedded real-time analysis and diagnostic unit of the F28004x (0x5E800): eight enhanced bus comparators on the program address, data
    /// address (read, write) and write data buses, and four counters of cycles or events with start, stop and reset inputs.
    ///
    /// Comparators on program addresses use CPU hooks, the ones on data addresses the CPU's memory access hook (accesses get slower while one is
    /// enabled). Outputs: 0-7 comparator events (pulses, CLB inputs 104-111), RTOSINT. Inputs: 12-31 the counter event codes of
    /// TI's ERAD_EVENT_x (CPU interrupt lines, timers, CLA interrupts). A comparator or counter with STOP set pauses the emulation when the CPU's
    /// PauseOnEstop is set, as ESTOP0 does. Cycle counts are SYSCLK cycles of virtual time.
    /// </summary>
    public class C2000_ERAD : C2000_Peripheral, IGPIOReceiver, INumberedGPIOOutput
    {
        public C2000_ERAD(IMachine machine, CPU.C2000 cpu) : base(machine, 0x200)
        {
            this.cpu = cpu;
            RTOSINT = new GPIO();
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 8; i++)
            {
                c[i] = new GPIO();
                comparators[i] = new Comparator();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            for(var i = 0; i < 4; i++)
            {
                counters[i] = new Counter(this, i);
            }
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }
        public GPIO RTOSINT { get; }

        public override void Reset()
        {
            enable = 0;
            owner = 0;
            Array.Clear(levels, 0, levels.Length);
            foreach(var c in comparators)
            {
                c.Clear();
            }
            foreach(var c in counters)
            {
                c.Clear();
            }
            Connect();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number >= 12 && number < 32 && levels[number] != value)
            {
                levels[number] = value;
                Event(number, value);
            }
        }

        protected override ushort Read(int word)
        {
            if(word < 0x100)
            {
                switch(word)
                {
                case 0: return Collect(x => (x.Status & 1) != 0, x => (x.Status & 1) != 0);
                case 2: return Collect(x => x.Halted, x => x.Halted);
                case 4: return enable;
                case 0xA: return owner;
                default: return 0;
                }
            }
            if(word < 0x140)
            {
                var n = (word - 0x100) >> 3;
                var c = comparators[n];
                switch(word & 7)
                {
                case 0: return (ushort)c.Mask;
                case 1: return (ushort)(c.Mask >> 16);
                case 2: return (ushort)c.Reference;
                case 3: return (ushort)(c.Reference >> 16);
                case 6: return c.Control;
                case 7: return (ushort)(c.Status | (n + 1) << 8 | State((enable >> n & 1) != 0, (c.Status & 1) != 0) << 14);
                default: return 0;
                }
            }
            if(word >= 0x180 && word < 0x1C0)
            {
                var n = (word - 0x180) >> 4;
                var c = counters[n];
                switch(word & 0xF)
                {
                case 0: return c.Control;
                case 1: return (ushort)(c.Status | (n + 1) << 2 | State((enable >> (8 + n) & 1) != 0, (c.Status & 1) != 0) << 12);
                case 2: return (ushort)c.Reference;
                case 3: return (ushort)(c.Reference >> 16);
                case 4: held = c.Count; return (ushort)held;
                case 5: return (ushort)(held >> 16);
                case 6: return (ushort)c.Maximum;
                case 7: return (ushort)(c.Maximum >> 16);
                case 8: return c.Inputs;
                default: return 0;
                }
            }
            return 0;
        }

        protected override void Write(int word, ushort value)
        {
            if(!Eallow)
            {
                return;
            }
            if(word < 0x100)
            {
                switch(word)
                {
                case 4:
                    var changed = enable ^ value;
                    for(var i = 0; i < 4; i++)
                    {
                        if((changed >> (8 + i) & 1) != 0)
                        {
                            counters[i].Enabled((value >> (8 + i) & 1) != 0);
                        }
                    }
                    enable = (ushort)(value & 0xFFF);
                    Connect();
                    break;
                case 6:
                    for(var i = 0; i < 4; i++)
                    {
                        if((value >> i & 1) != 0)
                        {
                            counters[i].Count = 0;
                        }
                    }
                    break;
                case 0xA:
                    owner = (ushort)(value & 3);
                    break;
                }
                return;
            }
            if(word < 0x140)
            {
                var c = comparators[(word - 0x100) >> 3];
                switch(word & 7)
                {
                case 0: c.Mask = (c.Mask & 0xFFFF0000) | value; break;
                case 1: c.Mask = (c.Mask & 0xFFFF) | (uint)value << 16; break;
                case 2: c.Reference = (c.Reference & 0xFFFF0000) | value; break;
                case 3: c.Reference = (c.Reference & 0xFFFF) | (uint)value << 16; break;
                case 4:
                    if((value & 1) != 0)
                    {
                        c.Status = 0;
                        c.Halted = false;
                    }
                    return;
                case 6: c.Control = (ushort)(value & 0x3FC); break;
                default: return;
                }
                if((enable >> ((word - 0x100) >> 3) & 1) != 0)
                {
                    Connect();
                }
                return;
            }
            if(word >= 0x180 && word < 0x1C0)
            {
                var c = counters[(word - 0x180) >> 4];
                switch(word & 0xF)
                {
                case 0: c.Control = value; c.Update(); break;
                case 2: c.Reference = (c.Reference & 0xFFFF0000) | value; c.Update(); break;
                case 3: c.Reference = (c.Reference & 0xFFFF) | (uint)value << 16; c.Update(); break;
                case 4: c.Count = (c.Count & 0xFFFF0000) | value; break;
                case 5: c.Count = (c.Count & 0xFFFF) | (uint)value << 16; break;
                case 6: c.Maximum = (c.Maximum & 0xFFFF0000) | value; break;
                case 7: c.Maximum = (c.Maximum & 0xFFFF) | (uint)value << 16; break;
                case 8: c.Inputs = value; c.Update(); break;
                case 9:
                    c.Status &= (ushort)~(value & 3);
                    if((value & 1) != 0)
                    {
                        c.Halted = false;
                    }
                    break;
                }
            }
        }

        private static int State(bool enabled, bool fired) => !enabled ? 0 : fired ? 3 : 2;

        private ushort Collect(Func<Comparator, bool> ofComparator, Func<Counter, bool> ofCounter)
        {
            var v = 0;
            for(var i = 0; i < 8; i++)
            {
                v |= ofComparator(comparators[i]) ? 1 << i : 0;
            }
            for(var i = 0; i < 4; i++)
            {
                v |= ofCounter(counters[i]) ? 0x100 << i : 0;
            }
            return (ushort)v;
        }

        // ---------------------------------------------------------------- comparators

        /// <summary>Put hooks on the CPU for the enabled comparators.</summary>
        private void Connect()
        {
            foreach(var h in hooks)
            {
                cpu.RemoveHook(h, OnProgramAddress);
            }
            var before = hooks.Count;
            hooks.Clear();
            var data = false;
            var blocks = false;
            for(var i = 0; i < 8; i++)
            {
                if((enable >> i & 1) == 0)
                {
                    continue;
                }
                var c = comparators[i];
                if(c.Bus >= 2)
                {
                    data = true;
                }
                else if(c.Mode != 0 || c.Mask >= 0x100)
                {
                    blocks = true;          // a range: seen at the beginning of each block of instructions
                }
                else
                {
                    for(var a = 0u; a <= c.Mask; a++)
                    {
                        if((a & ~c.Mask) == 0)
                        {
                            var address = CPU.C2000.BusAddress((c.Reference & ~c.Mask) | a);
                            if(hooks.Add(address))
                            {
                                cpu.AddHook(address, OnProgramAddress);
                            }
                        }
                    }
                }
            }
            if(before + hooks.Count > 0)
            {
                cpu.RequestReturn();        // the CPU takes over new address hooks when it starts to run
            }
            if(data != dataHook)
            {
                dataHook = data;
                cpu.SetHookAtMemoryAccess(data ? OnAccess : (MemoryAccessHook)null);
            }
            if(blocks != blockHook)
            {
                blockHook = blocks;
                cpu.SetHookAtBlockBegin(blocks ? OnBlock : (Action<ulong, uint>)null);
            }
        }

        private void OnProgramAddress(ICpuSupportingGdb c, ulong address)
        {
            Compare(false, false, (uint)(address >> 1), 0, false);
        }

        private void OnBlock(ulong address, uint size)
        {
            Compare(false, false, (uint)(address >> 1), 0, true);
        }

        private void OnAccess(ulong pc, MemoryOperation operation, ulong virtualAddress, ulong address, uint width, ulong value)
        {
            if(operation == MemoryOperation.MemoryRead || operation == MemoryOperation.MemoryWrite)
            {
                Compare(true, operation == MemoryOperation.MemoryWrite, (uint)(virtualAddress >> 1), (uint)value, false);
            }
        }

        private void Compare(bool data, bool write, uint address, uint value, bool ranges)
        {
            for(var i = 0; i < 8; i++)
            {
                if((enable >> i & 1) == 0)
                {
                    continue;
                }
                var c = comparators[i];
                if(data != (c.Bus >= 2) || (data && write != (c.Bus != 3)) || (!data && ranges != (c.Mode != 0 || c.Mask >= 0x100)))
                {
                    continue;
                }
                if(c.Matches(c.Bus == 4 ? value : address))
                {
                    c.Status |= 1;
                    Connections[i].Blink();
                    Event(i, true);
                    Act((c.Control & 0x40) != 0, (c.Control & 0x20) != 0, ref c.Halted);
                }
            }
        }

        private void Act(bool interrupt, bool stop, ref bool halted)
        {
            if(interrupt)
            {
                RTOSINT.Blink();
            }
            if(stop)
            {
                halted = true;
                if(cpu.PauseOnEstop)
                {
                    machine.PauseAndRequestEmulationPause();
                }
            }
        }

        private void Event(int code, bool level)
        {
            for(var i = 0; i < 4; i++)
            {
                if((enable >> (8 + i) & 1) != 0)
                {
                    counters[i].OnEvent(code, level);
                }
            }
        }

        private ushort enable, owner;
        private uint held;
        private bool dataHook, blockHook;
        private readonly bool[] levels = new bool[32];
        private readonly HashSet<ulong> hooks = new HashSet<ulong>();
        private readonly Comparator[] comparators = new Comparator[8];
        private readonly Counter[] counters = new Counter[4];
        private readonly CPU.C2000 cpu;

        private class Comparator
        {
            public uint Mask, Reference;
            public ushort Control, Status;
            public bool Halted;

            public int Bus => (Control >> 2) & 7;
            public int Mode => (Control >> 7) & 7;

            public void Clear()
            {
                Mask = Reference = 0;
                Control = Status = 0;
                Halted = false;
            }

            public bool Matches(uint v)
            {
                uint a = v & ~Mask, b = Reference & ~Mask;
                switch(Mode)
                {
                case 4: return a > b;
                case 5: return a >= b;
                case 6: return a < b;
                case 7: return a <= b;
                default: return a == b;
                }
            }
        }

        private class Counter
        {
            public Counter(C2000_ERAD parent, int index)
            {
                this.parent = parent;
                timer = new LimitTimer(parent.machine.ClockSource, 100000000, parent, $"counter{index + 1}", limit: 0x100000000UL, direction: Direction.Ascending,
                    workMode: WorkMode.OneShot, eventEnabled: true);
                timer.LimitReached += () =>
                {
                    count = (uint)timer.Limit;
                    timer.Enabled = false;
                    if(timer.Limit > 0xFFFFFFFF)
                    {
                        count = 0;
                        Status |= 2;
                    }
                    else
                    {
                        Match();
                    }
                    Update();
                };
            }

            public ushort Control, Status, Inputs;
            public uint Reference, Maximum;
            public bool Halted;

            public uint Count
            {
                get
                {
                    Freeze();
                    Update();
                    return count;
                }
                set
                {
                    Freeze();
                    count = value;
                    Update();
                }
            }

            public void Clear()
            {
                timer.Enabled = false;
                Control = Status = Inputs = 0;
                Reference = Maximum = count = 0;
                Halted = enabled = started = active = false;
            }

            public void Enabled(bool value)
            {
                Freeze();
                enabled = value;
                started = false;
                Update();
            }

            public void OnEvent(int code, bool level)
            {
                if((Control & 0x400) != 0 && Control >> 11 == code && level)
                {
                    Freeze();
                    count = 0;
                }
                if(StartStop && level)
                {
                    if(!started && (Inputs >> 6 & 0x1F) == code)
                    {
                        Freeze();
                        started = true;
                        count = 0;
                    }
                    else if(started && Inputs >> 11 == code)
                    {
                        Freeze();
                        started = false;
                        Maximum = Math.Max(Maximum, count);
                    }
                }
                if((Inputs & 1) != 0 && (Inputs >> 1 & 0x1F) == code)
                {
                    Freeze();
                    active = level && code >= 12;       // comparator events last one cycle, the lines have a level
                    if(level && (!StartStop || started) && ((Control & 8) != 0 || code < 12))
                    {
                        count++;
                        Match();
                    }
                }
                Update();
            }

            /// <summary>Run the timer while the counter counts cycles.</summary>
            public void Update()
            {
                var counting = enabled && (!StartStop || started) && ((Inputs & 1) == 0 || ((Control & 8) == 0 && active));
                if(counting == timer.Enabled && !counting)
                {
                    return;
                }
                Freeze();
                if(counting)
                {
                    timer.Frequency = Math.Max(1, parent.SysClk);
                    timer.Limit = Reference > count ? Reference : 0x100000000UL;
                    timer.Value = count;
                    timer.Enabled = true;
                }
            }

            private bool StartStop => (Control & 4) != 0;

            private void Freeze()
            {
                if(timer.Enabled)
                {
                    SyncTime(parent.machine);
                }
                if(timer.Enabled)
                {
                    count = (uint)timer.Value;
                    timer.Enabled = false;
                }
            }

            private void Match()
            {
                if(Reference == 0 || count != Reference)
                {
                    return;
                }
                Status |= 1;
                if((Control & 0x10) != 0)
                {
                    count = 0;
                }
                parent.Act((Control & 0x80) != 0, (Control & 0x40) != 0, ref Halted);
            }

            private uint count;
            private bool enabled, started, active;
            private readonly LimitTimer timer;
            private readonly C2000_ERAD parent;
        }
    }

    /// <summary>
    /// CRC engine of the CLA program ROM (CLA1PROMCRC, 0x61C0): CRC-32 (0x04C11DB7) of 1 to 128 KB of the ROM, with golden value check and interrupt 7.15.
    /// TI's ROM contents are not part of the model: the ROM reads as zeros, unless <see cref="LoadRom"/> gets a file (16-bit words, low byte
    /// first, from word address 0), e.g. read out of your own device.
    /// </summary>
    public class C2000_CLAPromCrc : C2000_Peripheral
    {
        public C2000_CLAPromCrc(IMachine machine) : base(machine, 0x40)
        {
            INT = new GPIO();
            run = new LimitTimer(machine.ClockSource, 100000000, this, "crc", limit: 1, direction: Direction.Ascending, workMode: WorkMode.OneShot,
                eventEnabled: true);
            run.LimitReached += Done;
            Reset();
        }

        public GPIO INT { get; }

        public void LoadRom(string path)
        {
            rom = File.ReadAllBytes(path);
        }

        public override void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            run.Enabled = false;
            running = false;
            INT.Unset();
        }

        protected override ushort Read(int word)
        {
            if(word == 6 || word == 7)
            {
                var status = running ? 1u << 31 : 0;
                if(running)
                {
                    SyncTime(machine);
                    status = (running ? 1u << 31 : 0) | ((Start + (uint)(running ? run.Value : run.Limit)) & 0xFFFF);
                }
                status |= Pair(8) == Pair(0xA) ? 1u << 23 : 0;
                return (ushort)(status >> (16 * (word & 1)));
            }
            return regs[word];
        }

        protected override void Write(int word, ushort value)
        {
            if(!Eallow)
            {
                return;
            }
            switch(word)
            {
            case 0:
                regs[0] = (ushort)(value & 0x110);
                if((value & 0x100) != 0)
                {
                    run.Enabled = false;        // halt; START goes on
                }
                else if((value & 1) != 0)
                {
                    if(!running)
                    {
                        running = true;
                        run.Value = 0;
                        run.Limit = (ulong)Words;
                    }
                    run.Frequency = Math.Max(1, SysClk);
                    run.Enabled = true;
                }
                break;
            case 0x1C:
                regs[0x1A] &= (ushort)~(value & 3);
                if((regs[0x1A] & 3) == 2)
                {
                    Raise();
                }
                break;
            case 0x1E:
                if((value & 2) != 0)
                {
                    regs[0x1A] |= 2;
                    Raise();
                }
                break;
            case 6: case 7: case 8: case 9: case 0x1A: case 0x1B: case 0x1D: case 0x1F:
                break;
            default:
                regs[word] = value;
                break;
            }
        }

        private uint Pair(int w) => regs[w] | (uint)regs[w + 1] << 16;
        private uint Start => Pair(2);
        private int Words => ((regs[1] & 0x7F) + 1) * 512;

        private void Done()
        {
            run.Enabled = false;
            running = false;
            var crc = Pair(4);
            var at = 2L * Start;
            for(var n = 0; n < Words; n++, at += 2)
            {
                crc = Add(crc, at + 1 < rom.Length ? rom[at] : (byte)0);
                crc = Add(crc, at + 1 < rom.Length ? rom[at + 1] : (byte)0);
            }
            regs[8] = (ushort)crc;
            regs[9] = (ushort)(crc >> 16);
            regs[0x1A] |= 2;
            Raise();
        }

        private static uint Add(uint crc, byte b)
        {
            crc ^= (uint)b << 24;
            for(var k = 0; k < 8; k++)
            {
                crc = (crc & 0x80000000) != 0 ? crc << 1 ^ 0x04C11DB7 : crc << 1;
            }
            return crc;
        }

        private void Raise()
        {
            if((regs[0x18] & 2) != 0 && (regs[0x1A] & 1) == 0)
            {
                regs[0x1A] |= 1;
                INT.Blink();
            }
        }

        private bool running;
        private byte[] rom = new byte[0];
        private readonly ushort[] regs = new ushort[0x40];
        private readonly LimitTimer run;
    }
}
