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
    /// PIO (3): one block of four state machines sharing 32 instruction words and 8 IRQ flags. Registers: CTRL
    /// (SM_ENABLE, SM_RESTART, CLKDIV_RESTART), FSTAT, FDEBUG, FLEVEL, TXF0-3, RXF0-3, IRQ, IRQ_FORCE,
    /// INPUT_SYNC_BYPASS, DBG_PADOUT/PADOE, DBG_CFGINFO, INSTR_MEM0-31, per machine CLKDIV, EXECCTRL, SHIFTCTRL,
    /// ADDR, INSTR (executes at once), PINCTRL, and INTR, IRQ0/IRQ1 INTE/INTF/INTS.
    /// Machines execute JMP, WAIT, IN, OUT, PUSH, PULL, MOV, IRQ and SET with side-set (optional enable bit,
    /// pins or pindirs), delays, wrap, autopush/autopull thresholds, joined FIFOs, OUT/MOV EXEC and STATUS.
    /// Time: each machine steps at clk_sys / CLKDIV; the block catches up every <see cref="TickMicroseconds"/>
    /// of virtual time, running machines in cycle order (so machines of one block see each other's pins and
    /// IRQ flags exactly), and sleeps while every machine waits on a FIFO, an outside pin or an IRQ flag.
    /// Pins go out as GPIO function 6 (PIO0) or 7 (PIO1); DREQs: TX 0-3 / RX 4-7 (+8 for PIO1).
    /// </summary>
    public class RP2040_PIO : RP2040_Peripheral, IRP2040DreqSource
    {
        public RP2040_PIO(IMachine machine, RP2040_IOBank gpio = null, RP2040_Clocks clocks = null, int index = 0, int resetBit = 10)
            : base(machine, resetBit)
        {
            this.gpio = gpio;
            this.clocks = clocks;
            this.index = index;
            IRQ0 = new GPIO();
            IRQ1 = new GPIO();
            for(var i = 0; i < 4; i++)
            {
                sm[i] = new SM(this, i);
            }
            tick = new LimitTimer(machine.ClockSource, 1000000, this, "pio" + index, limit: 10, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            tick.LimitReached += OnTick;
            if(gpio != null)
            {
                gpio.InputChanged += (pin, level) => Wake(s => s.Blocked == Block.Pin);
                // an input changes at gpio.Now (the exact time of the edge): run the machines up to it first
                gpio.InputChanging += () =>
                {
                    if(!inTick && enabled != 0)
                    {
                        CatchUp(gpio.Now * SysHz);
                    }
                };
                gpio.Synchronizing += () => CatchUpNow();
            }
            Reset();
        }

        public GPIO IRQ0 { get; }
        public GPIO IRQ1 { get; }
        public event Action DreqChanged;

        /// <summary>Virtual time between catch-ups (default 10 us).</summary>
        public ulong TickMicroseconds
        {
            get => tick.Limit;
            set
            {
                tick.Value = 0;
                tick.Limit = Math.Max(1, value);
            }
        }

        public override void Reset()
        {
            tick.Enabled = false;
            Array.Clear(imem, 0, imem.Length);
            irq = 0;
            fdebug = 0;
            syncBypass = 0;
            padOut = padOe = 0;
            inte[0] = inte[1] = intf[0] = intf[1] = 0;
            foreach(var s in sm)
            {
                s.Reset();
            }
            lastCycles = 0;
            Push();
            Update();
        }

        public bool IsDreqActive(int dreq)
        {
            var local = dreq - 8 * index;
            if(local < 0 || local > 7)
            {
                return false;
            }
            var s = sm[local & 3];
            return local < 4 ? s.Tx.Count < s.TxDepth : s.Rx.Count > 0;
        }

        public void DreqAcknowledge(int dreq) { }

        protected override uint Read(long offset)
        {
            CatchUpNow();
            if(offset >= 0x0C8 && offset < 0x128)
            {
                return sm[(offset - 0x0C8) / 0x18].Read((int)((offset - 0x0C8) % 0x18));
            }
            switch(offset)
            {
            case 0x000: return enabled;
            case 0x004:
                uint fs = 0;
                for(var i = 0; i < 4; i++)
                {
                    var s = sm[i];
                    if(s.Rx.Count >= s.RxDepth) { fs |= 1u << i; }
                    if(s.Rx.Count == 0) { fs |= 1u << (8 + i); }
                    if(s.Tx.Count >= s.TxDepth) { fs |= 1u << (16 + i); }
                    if(s.Tx.Count == 0) { fs |= 1u << (24 + i); }
                }
                return fs;
            case 0x008: return fdebug;
            case 0x00C:
                uint fl = 0;
                for(var i = 0; i < 4; i++)
                {
                    fl |= (uint)Math.Min(15, sm[i].Tx.Count) << (8 * i);
                    fl |= (uint)Math.Min(15, sm[i].Rx.Count) << (8 * i + 4);
                }
                return fl;
            case 0x020: case 0x024: case 0x028: case 0x02C:
                return PopRx((int)(offset - 0x20) / 4);
            case 0x030: return irq;
            case 0x038: return syncBypass;
            case 0x03C: return padOut;
            case 0x040: return padOe;
            case 0x044: return 0x00200404;
            case 0x128: return Intr;
            case 0x12C: return inte[0];
            case 0x130: return intf[0];
            case 0x134: return Ints(0);
            case 0x138: return inte[1];
            case 0x13C: return intf[1];
            case 0x140: return Ints(1);
            default: return 0;
            }
        }

        protected override uint Peek(long offset) => offset >= 0x20 && offset < 0x30 ? 0 : Read(offset);

        protected override void Write(long offset, uint value, uint mask)
        {
            CatchUpNow();
            if(offset >= 0x048 && offset < 0x0C8)
            {
                imem[(offset - 0x48) / 4] = (ushort)Merge(imem[(offset - 0x48) / 4], value, mask);
                return;
            }
            if(offset >= 0x0C8 && offset < 0x128)
            {
                sm[(offset - 0x0C8) / 0x18].Write((int)((offset - 0x0C8) % 0x18), value, mask);
                Update();
                return;
            }
            switch(offset)
            {
            case 0x000:
                var v = Merge(enabled, value, mask);
                var restart = (v >> 4) & 0xF;
                var newEnabled = v & 0xF;
                for(var i = 0; i < 4; i++)
                {
                    if((restart & (1u << i)) != 0)
                    {
                        sm[i].Restart();
                    }
                    if((newEnabled & ~enabled & (1u << i)) != 0)
                    {
                        sm[i].NextAt = Math.Max(sm[i].NextAt, NowCycles());
                        sm[i].Blocked = Block.None;
                    }
                }
                enabled = newEnabled;
                Schedule();
                break;
            case 0x008: fdebug &= ~W1C(value, mask); break;
            case 0x010: case 0x014: case 0x018: case 0x01C:
                PushTx((int)(offset - 0x10) / 4, Merge(0, value, mask));
                break;
            case 0x030:
                SetIrq(irq & ~(W1C(value, mask) & 0xFF));
                break;
            case 0x034:
                SetIrq(irq | (value & mask & 0xFF));
                break;
            case 0x038: syncBypass = Merge(syncBypass, value, mask); break;
            case 0x12C: inte[0] = Merge(inte[0], value, mask) & 0xFFF; Update(); break;
            case 0x130: intf[0] = Merge(intf[0], value, mask) & 0xFFF; Update(); break;
            case 0x138: inte[1] = Merge(inte[1], value, mask) & 0xFFF; Update(); break;
            case 0x13C: intf[1] = Merge(intf[1], value, mask) & 0xFFF; Update(); break;
            }
        }

        private void PushTx(int n, uint v)
        {
            var s = sm[n];
            if(s.Tx.Count >= s.TxDepth)
            {
                fdebug |= 1u << (16 + n);
                return;
            }
            s.Tx.Enqueue(v);
            if(s.Blocked == Block.Tx)
            {
                Unblock(s);
            }
            Update();
            DreqChanged?.Invoke();
        }

        private uint PopRx(int n)
        {
            var s = sm[n];
            if(s.Rx.Count == 0)
            {
                fdebug |= 1u << (8 + n);
                return 0;
            }
            var v = s.Rx.Dequeue();
            if(s.Blocked == Block.Rx)
            {
                Unblock(s);
            }
            Update();
            DreqChanged?.Invoke();
            return v;
        }

        private void SetIrq(uint v)
        {
            if(v == irq)
            {
                return;
            }
            irq = v;
            Update();
            Wake(s => s.Blocked == Block.Irq);
        }

        private void Wake(Func<SM, bool> which)
        {
            var any = false;
            foreach(var s in sm)
            {
                if(which(s))
                {
                    s.Blocked = Block.None;
                    s.NextAt = Math.Max(s.NextAt, inTick ? stepTime : NowCycles());
                    any = true;
                }
            }
            if(any)
            {
                Schedule();
            }
        }

        private void Unblock(SM s)
        {
            s.Blocked = Block.None;
            s.NextAt = Math.Max(s.NextAt, inTick ? stepTime : NowCycles());
            Schedule();
        }

        private double SysHz
        {
            get
            {
                var hz = clocks?.SysHz ?? 125000000;
                return hz > 0 ? hz : 125000000;
            }
        }

        // the synchronised virtual time: a CPU running ahead inside its quantum must not pull the machines past timer
        // events (pin edges) that have not happened yet
        private double NowCycles() => machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds * SysHz;

        /// <summary>Runs the machines up to the present (before the CPU or a pin change observes or alters them).</summary>
        private void CatchUpNow()
        {
            if(inTick || enabled == 0)
            {
                return;
            }
            CatchUp(NowCycles());
        }

        private void Schedule()
        {
            var runnable = false;
            for(var i = 0; i < 4; i++)
            {
                if((enabled & (1u << i)) != 0 && sm[i].Blocked == Block.None)
                {
                    runnable = true;
                }
            }
            if(runnable && !tick.Enabled)
            {
                tick.Value = 0;
                tick.Enabled = true;
            }
        }

        private void OnTick()
        {
            CatchUp(NowCycles());
            var runnable = false;
            for(var i = 0; i < 4; i++)
            {
                if((enabled & (1u << i)) != 0 && sm[i].Blocked == Block.None)
                {
                    runnable = true;
                }
            }
            if(!runnable)
            {
                tick.Enabled = false;
            }
        }

        private void CatchUp(double end)
        {
            if(inTick)
            {
                return;
            }
            inTick = true;
            try
            {
                while(true)
                {
                    SM next = null;
                    for(var i = 0; i < 4; i++)
                    {
                        var s = sm[i];
                        if((enabled & (1u << i)) == 0 || s.Blocked != Block.None)
                        {
                            continue;
                        }
                        if(s.NextAt < end - 1e9)
                        {
                            s.NextAt = end - 1;                 // after a long sleep: do not replay old time
                        }
                        if(s.NextAt < end && (next == null || s.NextAt < next.NextAt))
                        {
                            next = s;
                        }
                    }
                    if(next == null)
                    {
                        break;
                    }
                    stepTime = next.NextAt;
                    next.Step();
                }
            }
            finally
            {
                inTick = false;
                if(gpio != null)
                {
                    gpio.TimeOverride = null;
                }
            }
            lastCycles = end;
        }

        // pins as the machine being stepped sees them (fast PWM pins evaluated at the step's time)
        private uint Inputs => gpio == null ? 0 : gpio.TimedPins == 0 ? gpio.Inputs : gpio.InputsAt((inTick ? stepTime : NowCycles()) / SysHz);

        private void WritePins(int baseIdx, int count, uint data, bool dirs)
        {
            for(var i = 0; i < count; i++)
            {
                var pin = (baseIdx + i) & 31;
                var b = 1u << pin;
                var bit = (data >> i) & 1;
                if(dirs)
                {
                    padOe = bit != 0 ? padOe | b : padOe & ~b;
                }
                else
                {
                    padOut = bit != 0 ? padOut | b : padOut & ~b;
                }
            }
            Push();
        }

        private void Push()
        {
            if(gpio == null)
            {
                return;
            }
            // pin changes made while catching up happen at the step's time, not at the end of the batch
            gpio.TimeOverride = inTick ? stepTime / SysHz : (double?)null;
            gpio.SetFunctionOutputs(6 + index, padOut & 0x3FFFFFFF, padOe & 0x3FFFFFFF);
            if(!inTick)
            {
                gpio.TimeOverride = null;
            }
        }

        private uint Intr
        {
            get
            {
                uint v = 0;
                for(var i = 0; i < 4; i++)
                {
                    if(sm[i].Rx.Count > 0) { v |= 1u << i; }
                    if(sm[i].Tx.Count < sm[i].TxDepth) { v |= 1u << (4 + i); }
                }
                return v | ((irq & 0xF) << 8);
            }
        }

        private uint Ints(int line) => (Intr & inte[line]) | intf[line];

        private void Update()
        {
            IRQ0.Set(Ints(0) != 0);
            IRQ1.Set(Ints(1) != 0);
        }

        private readonly RP2040_IOBank gpio;
        private readonly RP2040_Clocks clocks;
        private readonly int index;
        private readonly LimitTimer tick;
        private readonly ushort[] imem = new ushort[32];
        private readonly SM[] sm = new SM[4];
        private readonly uint[] inte = new uint[2], intf = new uint[2];
        private uint enabled, irq, fdebug, syncBypass, padOut, padOe;
        private double lastCycles, stepTime;
        private bool inTick;

        private enum Block
        {
            None,
            Tx,             // waiting for the TX FIFO (PULL, autopull)
            Rx,             // waiting for room in the RX FIFO (PUSH, autopush)
            Pin,            // WAIT on a pin this block does not drive
            Irq,            // WAIT IRQ, IRQ wait
        }

        private class SM
        {
            public SM(RP2040_PIO pio, int n)
            {
                this.pio = pio;
                this.n = n;
            }

            public readonly Queue<uint> Tx = new Queue<uint>();
            public readonly Queue<uint> Rx = new Queue<uint>();
            public double NextAt;
            public Block Blocked;

            public int TxDepth => (shiftctrl & (1u << 30)) != 0 ? 8 : (shiftctrl & (1u << 31)) != 0 ? 0 : 4;
            public int RxDepth => (shiftctrl & (1u << 31)) != 0 ? 8 : (shiftctrl & (1u << 30)) != 0 ? 0 : 4;

            public void Reset()
            {
                clkdiv = 0x10000;
                execctrl = 0x1F000;
                shiftctrl = 0xC0000;
                pinctrl = 0x14000000;
                pc = 0;
                Tx.Clear();
                Rx.Clear();
                Restart();
            }

            public void Restart()
            {
                x = y = isr = osr = 0;
                isrCount = 0;
                osrCount = 32;
                delay = 0;
                exec = null;
                stalled = false;
                irqArmed = false;
                Blocked = Block.None;
            }

            public uint Read(int off)
            {
                switch(off)
                {
                case 0x00: return clkdiv;
                case 0x04: return execctrl | (stalled ? 0x80000000u : 0);
                case 0x08: return shiftctrl;
                case 0x0C: return pc;
                case 0x10: return exec ?? pio.imem[pc];
                case 0x14: return pinctrl;
                default: return 0;
                }
            }

            public void Write(int off, uint value, uint mask)
            {
                switch(off)
                {
                case 0x00: clkdiv = Merge(clkdiv, value, mask) & 0xFFFFFF00; break;
                case 0x04: execctrl = Merge(execctrl, value, mask) & 0x7FFFFF9F; break;
                case 0x08:
                    var old = shiftctrl;
                    shiftctrl = Merge(shiftctrl, value, mask) & 0xFFFF0000;
                    if(((old ^ shiftctrl) & 0xC0000000) != 0)
                    {
                        Tx.Clear();
                        Rx.Clear();
                    }
                    break;
                case 0x10:
                    // instruction written here executes at once (its delay is ignored); if it stalls it stays
                    exec = (ushort)Merge(0, value, mask);
                    forced = true;
                    Step();
                    pio.Schedule();
                    break;
                case 0x14: pinctrl = Merge(pinctrl, value, mask); break;
                }
            }

            private double Div
            {
                get
                {
                    var i = clkdiv >> 16;
                    var f = (clkdiv >> 8) & 0xFF;
                    return (i == 0 ? 65536 : i) + f / 256.0;
                }
            }

            private int PullThresh => (int)((shiftctrl >> 25) & 0x1F) == 0 ? 32 : (int)((shiftctrl >> 25) & 0x1F);
            private int PushThresh => (int)((shiftctrl >> 20) & 0x1F) == 0 ? 32 : (int)((shiftctrl >> 20) & 0x1F);
            private bool OutRight => (shiftctrl & (1u << 19)) != 0;
            private bool InRight => (shiftctrl & (1u << 18)) != 0;
            private bool AutoPull => (shiftctrl & (1u << 17)) != 0;
            private bool AutoPush => (shiftctrl & (1u << 16)) != 0;
            private int OutBase => (int)(pinctrl & 0x1F);
            private int SetBase => (int)((pinctrl >> 5) & 0x1F);
            private int SideBase => (int)((pinctrl >> 10) & 0x1F);
            private int InBase => (int)((pinctrl >> 15) & 0x1F);
            private int OutCount => (int)((pinctrl >> 20) & 0x3F);
            private int SetCount => (int)((pinctrl >> 26) & 7);
            private int SideCount => (int)((pinctrl >> 29) & 7);

            public void Step()
            {
                var wasForced = forced;
                forced = false;
                NextAt += Div;
                if(delay > 0 && !wasForced)
                {
                    // the rest of a delay passes without effect: skip it in one go
                    NextAt += (delay - 1) * Div;
                    delay = 0;
                    return;
                }
                var fromExec = exec.HasValue;
                var ins = exec ?? pio.imem[pc];
                var field = (ins >> 8) & 0x1F;
                var sideBits = SideCount;
                var delayBits = 5 - sideBits;
                var d = delayBits > 0 ? field & ((1 << delayBits) - 1) : 0;
                if(sideBits > 0)
                {
                    var side = (uint)(field >> delayBits);
                    var count = sideBits;
                    var apply = true;
                    if((execctrl & (1u << 30)) != 0)
                    {
                        apply = (side >> (sideBits - 1) & 1) != 0;
                        count--;
                        side &= (1u << count) - 1;
                    }
                    if(apply && count > 0)
                    {
                        pio.WritePins(SideBase, count, side, (execctrl & (1u << 29)) != 0);
                    }
                }
                var jumped = false;
                var stall = Execute(ins, ref jumped);
                if(stall)
                {
                    stalled = true;
                    return;
                }
                stalled = false;
                if(fromExec && exec == ins)
                {
                    exec = null;
                }
                if(!jumped && !fromExec)
                {
                    Advance();
                }
                delay = wasForced ? 0 : d;
            }

            private void Advance()
            {
                var top = (execctrl >> 12) & 0x1F;
                var bottom = (execctrl >> 7) & 0x1F;
                pc = pc == top ? bottom : (pc + 1) & 31;
            }

            private bool Execute(ushort ins, ref bool jumped)
            {
                var op = ins >> 13;
                var arg = ins & 0xFF;
                switch(op)
                {
                case 0: // JMP
                {
                    var cond = (arg >> 5) & 7;
                    var addr = (uint)(arg & 0x1F);
                    bool take;
                    switch(cond)
                    {
                    case 0: take = true; break;
                    case 1: take = x == 0; break;
                    case 2: take = x != 0; x--; break;
                    case 3: take = y == 0; break;
                    case 4: take = y != 0; y--; break;
                    case 5: take = x != y; break;
                    case 6: take = ((pio.Inputs >> (int)((execctrl >> 24) & 0x1F)) & 1) != 0; break;
                    default: take = osrCount < PullThresh; break;
                    }
                    if(take)
                    {
                        pc = addr;
                        jumped = true;
                    }
                    return false;
                }
                case 1: // WAIT
                {
                    var pol = (arg >> 7) & 1;
                    var src = (arg >> 5) & 3;
                    var idx = arg & 0x1F;
                    bool level;
                    switch(src)
                    {
                    case 0:
                        level = ((pio.Inputs >> idx) & 1) != 0;
                        if(level != (pol != 0))
                        {
                            BlockOnPin(idx);
                            return true;
                        }
                        return false;
                    case 1:
                        var pin = (InBase + idx) & 31;
                        level = ((pio.Inputs >> pin) & 1) != 0;
                        if(level != (pol != 0))
                        {
                            BlockOnPin(pin);
                            return true;
                        }
                        return false;
                    case 2:
                        var irqN = IrqIndex(idx);
                        level = (pio.irq & (1u << irqN)) != 0;
                        if(level != (pol != 0))
                        {
                            Blocked = Block.Irq;
                            return true;
                        }
                        if(pol != 0)
                        {
                            pio.SetIrq(pio.irq & ~(1u << irqN));
                        }
                        return false;
                    default:
                        return false;
                    }
                }
                case 2: // IN
                {
                    var src = (arg >> 5) & 7;
                    var bits = arg & 0x1F;
                    if(bits == 0)
                    {
                        bits = 32;
                    }
                    if(AutoPush && isrCount >= PushThresh)
                    {
                        if(Rx.Count >= RxDepth)
                        {
                            Blocked = Block.Rx;
                            return true;
                        }
                        DoPush();
                    }
                    uint data;
                    switch(src)
                    {
                    case 0: data = Rotr(pio.Inputs, InBase); break;
                    case 1: data = x; break;
                    case 2: data = y; break;
                    case 6: data = isr; break;
                    case 7: data = osr; break;
                    default: data = 0; break;
                    }
                    var m = bits == 32 ? 0xFFFFFFFF : (1u << bits) - 1;
                    data &= m;
                    if(InRight)
                    {
                        isr = bits == 32 ? data : (isr >> bits) | (data << (32 - bits));
                    }
                    else
                    {
                        isr = bits == 32 ? data : (isr << bits) | data;
                    }
                    isrCount = Math.Min(32, isrCount + bits);
                    if(AutoPush && isrCount >= PushThresh && Rx.Count < RxDepth)
                    {
                        DoPush();
                    }
                    return false;
                }
                case 3: // OUT
                {
                    var dst = (arg >> 5) & 7;
                    var bits = arg & 0x1F;
                    if(bits == 0)
                    {
                        bits = 32;
                    }
                    if(AutoPull && osrCount >= PullThresh)
                    {
                        if(Tx.Count == 0)
                        {
                            Blocked = Block.Tx;
                            return true;
                        }
                        Refill();
                    }
                    uint data;
                    var m = bits == 32 ? 0xFFFFFFFF : (1u << bits) - 1;
                    if(OutRight)
                    {
                        data = osr & m;
                        osr = bits == 32 ? 0 : osr >> bits;
                    }
                    else
                    {
                        data = bits == 32 ? osr : osr >> (32 - bits);
                        osr = bits == 32 ? 0 : osr << bits;
                    }
                    osrCount = Math.Min(32, osrCount + bits);
                    switch(dst)
                    {
                    case 0: pio.WritePins(OutBase, OutCount, data, false); break;
                    case 1: x = data; break;
                    case 2: y = data; break;
                    case 4: pio.WritePins(OutBase, OutCount, data, true); break;
                    case 5: pc = data & 0x1F; jumped = true; break;
                    case 6: isr = data; isrCount = bits; break;
                    case 7:
                        Advance();
                        exec = (ushort)data;
                        jumped = true;
                        break;
                    }
                    if(AutoPull && osrCount >= PullThresh && Tx.Count > 0)
                    {
                        Refill();
                    }
                    return false;
                }
                case 4: // PUSH / PULL
                {
                    var pull = (arg & 0x80) != 0;
                    var ifFlag = (arg & 0x40) != 0;
                    var block = (arg & 0x20) != 0;
                    if(!pull)
                    {
                        if(ifFlag && isrCount < PushThresh)
                        {
                            return false;
                        }
                        if(Rx.Count >= RxDepth)
                        {
                            if(block)
                            {
                                Blocked = Block.Rx;
                                return true;
                            }
                            pio.fdebug |= 1u << n;
                            return false;
                        }
                        DoPush();
                        return false;
                    }
                    if(ifFlag && osrCount < PullThresh)
                    {
                        return false;
                    }
                    if(Tx.Count == 0)
                    {
                        if(block)
                        {
                            pio.fdebug |= 1u << (24 + n);
                            Blocked = Block.Tx;
                            return true;
                        }
                        osr = x;
                        osrCount = 0;
                        return false;
                    }
                    Refill();
                    return false;
                }
                case 5: // MOV
                {
                    var dst = (arg >> 5) & 7;
                    var mop = (arg >> 3) & 3;
                    var src = arg & 7;
                    uint v;
                    switch(src)
                    {
                    case 0: v = Rotr(pio.Inputs, InBase); break;
                    case 1: v = x; break;
                    case 2: v = y; break;
                    case 5:
                        var nlev = (int)(execctrl & 0xF);
                        var lvl = (execctrl & 0x10) != 0 ? Rx.Count : Tx.Count;
                        v = lvl < nlev ? 0xFFFFFFFF : 0;
                        break;
                    case 6: v = isr; break;
                    case 7: v = osr; break;
                    default: v = 0; break;
                    }
                    if(mop == 1)
                    {
                        v = ~v;
                    }
                    else if(mop == 2)
                    {
                        v = Rev(v);
                    }
                    switch(dst)
                    {
                    case 0: pio.WritePins(OutBase, OutCount, v, false); break;
                    case 1: x = v; break;
                    case 2: y = v; break;
                    case 4:
                        Advance();
                        exec = (ushort)v;
                        jumped = true;
                        break;
                    case 5: pc = v & 0x1F; jumped = true; break;
                    case 6: isr = v; isrCount = 0; break;
                    case 7: osr = v; osrCount = 0; break;
                    }
                    return false;
                }
                case 6: // IRQ
                {
                    var clr = (arg & 0x40) != 0;
                    var wait = (arg & 0x20) != 0;
                    var num = IrqIndex(arg & 0x1F);
                    var bit = 1u << num;
                    if(clr)
                    {
                        pio.SetIrq(pio.irq & ~bit);
                        return false;
                    }
                    if(!irqArmed)
                    {
                        pio.SetIrq(pio.irq | bit);
                        irqArmed = wait;
                        if(!wait)
                        {
                            return false;
                        }
                    }
                    if((pio.irq & bit) != 0)
                    {
                        Blocked = Block.Irq;
                        return true;
                    }
                    irqArmed = false;
                    return false;
                }
                default: // SET
                {
                    var dst = (arg >> 5) & 7;
                    var data = (uint)(arg & 0x1F);
                    switch(dst)
                    {
                    case 0: pio.WritePins(SetBase, SetCount, data, false); break;
                    case 1: x = data; break;
                    case 2: y = data; break;
                    case 4: pio.WritePins(SetBase, SetCount, data, true); break;
                    }
                    return false;
                }
                }
            }

            private void BlockOnPin(int pin)
            {
                // a pin this block drives may change from another machine's step, a fast PWM pin or a timed input
                // source changes without events: keep polling those
                if(pio.gpio != null && (((pio.padOe & (1u << pin)) != 0 && pio.gpio.FunctionOf(pin) == 6 + pio.index) ||
                    (pio.gpio.TimedPins & (1u << pin)) != 0))
                {
                    return;
                }
                Blocked = Block.Pin;
            }

            private int IrqIndex(int idx)
            {
                if((idx & 0x10) != 0)
                {
                    return (idx & 4) | ((idx + n) & 3);
                }
                return idx & 7;
            }

            private void DoPush()
            {
                Rx.Enqueue(isr);
                isr = 0;
                isrCount = 0;
                pio.Update();
                pio.DreqChanged?.Invoke();
            }

            private void Refill()
            {
                osr = Tx.Dequeue();
                osrCount = 0;
                pio.Update();
                pio.DreqChanged?.Invoke();
            }

            private static uint Rotr(uint v, int s) => s == 0 ? v : (v >> s) | (v << (32 - s));

            private static uint Rev(uint v)
            {
                uint r = 0;
                for(var i = 0; i < 32; i++)
                {
                    r = (r << 1) | (v & 1);
                    v >>= 1;
                }
                return r;
            }

            private readonly RP2040_PIO pio;
            private readonly int n;
            private uint clkdiv, execctrl, shiftctrl, pinctrl, pc, x, y, isr, osr;
            private int isrCount, osrCount, delay;
            private ushort? exec;
            private bool stalled, forced, irqArmed;
        }
    }
}
