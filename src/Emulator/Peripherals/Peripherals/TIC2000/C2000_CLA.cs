//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.TIC2000
{
    internal struct ClaEntry
    {
        public ClaEntry(ClaOp op, uint mask, uint value, string name, int a, int b, int c, int d, int e, int f, int n, int m, int s, int x)
        {
            Op = op;
            Mask = mask;
            Value = value;
            Name = name;
            A = a;
            B = b;
            C = c;
            D = d;
            E = e;
            F = f;
            N = n;
            M = m;
            S = s;
            X = x;
        }

        public readonly ClaOp Op;
        public readonly uint Mask, Value;
        public readonly string Name;
        public readonly int A, B, C, D, E, F, N, M, S, X;
    }

    /// <summary>
    /// Control Law Accelerator (CLA1, 0x1400, 0x40 words): MVECT1-8, MCTL, MMEMCFG, MPISRCSEL1,
    /// MIFR, MIOVF, MIFRC, MICLR, MICLROVF, MIER, MIRUN and the read-only MPC, MAR0/1, MSTF, MR0-3.
    ///
    /// The CLA is a 32-bit floating-point core (SPRUH18 section 10.6, type 0) interpreted here: all
    /// 76 instruction forms (decode table checked against the TI disassembler), direct and
    /// MAR0/MAR1 post-increment addressing of the low 64K words, MSTF flags (LVF, LUF, NF, ZF, TF,
    /// RNDF32 rounding to zero or to nearest, MEALLOW for writes to protected registers, RPC).
    /// Pipeline effects that compiled code can see are modelled: MBCNDD/MCCNDD/MRCNDD test the
    /// flags as left by the instruction four slots earlier and always execute the three
    /// instructions after them; MAR0/MAR1 loads take effect from the third following instruction
    /// (a post increment there wins); a write is seen by reads from the third following
    /// instruction on (the next two read the old value).
    ///
    /// Tasks: inputs 0-7 ADCINT1-8, 8-15 EPWM1-8_INT, 16 TINT0, 17 EQEP1_INT, 18 ECAP1_INT, selected
    /// per task by MPISRCSEL1 (ADCINTn, EPWMn_INT or TINT0 for task 8, EQEP1, ECAP1, none), or
    /// MIFRC. A flagged and enabled task (lowest number first) runs from program memory base +
    /// MVECTn to MSTOP. A task runs to completion at once (memory effects are immediate); MIRUN stays
    /// set for its cycle count (one cycle per instruction) at SYSCLKOUT, then the end-of-task
    /// interrupt (INT1-8 to PIE 11.1-11.8) fires and the next pending task starts.
    /// LVF/LUF pulse when the flag rises. The CPU's IACK #mask starts tasks while MCTL.IACKE is set.
    /// Not modelled: MMEMCFG access restrictions, debug halts (MDEBUGSTOP is a no-op), exact cycle counts and bus stalls.
    ///
    /// <c>type2</c> selects the CLA of the F28004x (0x80 words): the program space is the whole low 64K words
    /// (MVECTn and MPC are 16-bit absolute addresses), tasks are triggered by inputs 32-39 (task 1-8, from the CLA trigger
    /// selection of the crossbar), SOFTINTEN/SOFTINTFRC let a task raise its interrupt itself, and task 8 can be a
    /// background task (MVECTBGRND, MCTLBGRND, MSTSBGRND): it runs in slices of 200 instructions, the other tasks preempt it
    /// between slices unless it set BGINTM. The parity signature counters (MPSA) are stored only.
    /// MEINVF32/MEISQRTF32 give the correctly rounded value instead of the 8-bit estimate.
    /// </summary>
    public class C2000_CLA : C2000_Peripheral, IGPIOReceiver
    {
        public C2000_CLA(IMachine machine, long programBase = 0x9000, bool type2 = false) : base(machine, type2 ? 0x80 : 0x40)
        {
            this.programBase = type2 ? 0 : (uint)programBase;
            this.type2 = type2;
            pcMask = type2 ? 0xFFFFu : 0xFFFu;
            INT1 = new GPIO();
            INT2 = new GPIO();
            INT3 = new GPIO();
            INT4 = new GPIO();
            INT5 = new GPIO();
            INT6 = new GPIO();
            INT7 = new GPIO();
            INT8 = new GPIO();
            LVF = new GPIO();
            LUF = new GPIO();
            taskIrq = new[] { INT1, INT2, INT3, INT4, INT5, INT6, INT7, INT8 };
            Reset();
        }

        public GPIO INT1 { get; }
        public GPIO INT2 { get; }
        public GPIO INT3 { get; }
        public GPIO INT4 { get; }
        public GPIO INT5 { get; }
        public GPIO INT6 { get; }
        public GPIO INT7 { get; }
        public GPIO INT8 { get; }
        public GPIO LVF { get; }
        public GPIO LUF { get; }

        /// <summary>Instructions executed by the last task (0 when it hit the step limit).</summary>
        public ulong LastTaskInstructions { get; private set; }
        public int MaxTaskInstructions { get; set; } = 1000000;

        public override void Reset()
        {
            Array.Clear(mvect, 0, 8);
            mctl = mmemcfg = 0;
            pisrcsel = 0;
            mifr = miovf = mier = mirun = 0;
            Array.Clear(mr, 0, 4);
            mar0 = mar1 = 0;
            mstf = 0;
            mpc = 0;
            Array.Clear(extra, 0, extra.Length);
            bgRunning = false;
            bgContext = null;
            busy = false;
            generation++;
        }

        public void OnGPIO(int number, bool value)
        {
            if(!value)
            {
                return;
            }
            if(type2)
            {
                if(number >= 32 && number < 40)
                {
                    var task = number - 32;
                    if(task == 7 && Bit(extra[Bgctl], 15))
                    {
                        if(Bit(extra[Bgctl], 1))
                        {
                            StartBackground();
                        }
                        return;
                    }
                    Flag(task);
                    TryStart();
                }
                return;
            }
            for(var t = 0; t < 8; t++)
            {
                var sel = (int)(pisrcsel >> (4 * t)) & 0xF;
                int source;
                switch(sel)
                {
                case 0x0: source = t; break;                       // ADCINTn
                case 0x2: source = t == 7 ? 16 : 8 + t; break;     // EPWMn_INT, task 8: TINT0
                case 0x4: source = 17; break;                      // EQEP1_INT
                case 0x8: source = 18; break;                      // ECAP1_INT
                default: source = -1; break;
                }
                if(source == number)
                {
                    Flag(t);
                }
            }
            TryStart();
        }

        protected override ushort Read(int word)
        {
            if(word < 8)
            {
                return mvect[word];
            }
            switch(word)
            {
            case 0x10: return mctl;
            case 0x11: return mmemcfg;
            case 0x14: return (ushort)pisrcsel;
            case 0x15: return (ushort)(pisrcsel >> 16);
            case 0x20: return mifr;
            case 0x21: return miovf;
            case 0x25: return mier;
            case 0x26: return mirun;
            case 0x28: return mpc;
            case 0x2A: return mar0;
            case 0x2B: return mar1;
            case 0x2E: return (ushort)mstf;
            case 0x2F: return (ushort)(mstf >> 16);
            default:
                if(word >= 0x30 && word < 0x40 && (word & 3) < 2)
                {
                    var r = mr[(word - 0x30) >> 2];
                    return (word & 1) == 0 ? (ushort)r : (ushort)(r >> 16);
                }
                if(type2)
                {
                    return word == 0x1D ? (ushort)((bgRunning ? 1 : 0) | (extra[0x1D] & 6)) : extra[word];
                }
                return 0;
            }
        }

        protected override void Write(int word, ushort value)
        {
            if(word < 8)
            {
                if(Eallow)
                {
                    mvect[word] = (ushort)(value & pcMask);
                }
                return;
            }
            switch(word)
            {
            case 0x10:
                if(!Eallow)
                {
                    break;
                }
                mctl = (ushort)(value & 4);
                if(Bit(value, 0))
                {
                    Reset();
                }
                else if(Bit(value, 1))
                {
                    // soft reset: stop, clear MIRUN and MIER
                    busy = false;
                    bgRunning = false;
                    bgContext = null;
                    mirun = 0;
                    mier = 0;
                    generation++;
                }
                break;
            case 0x11: if(Eallow) { mmemcfg = (ushort)(value & 0x0771); } break;
            case 0x14: if(Eallow) { pisrcsel = (pisrcsel & 0xFFFF0000) | value; } break;
            case 0x15: if(Eallow) { pisrcsel = (pisrcsel & 0xFFFF) | ((uint)value << 16); } break;
            case 0x22:
                if(Eallow)
                {
                    for(var t = 0; t < 8; t++)
                    {
                        if(Bit(value, t))
                        {
                            Flag(t);
                        }
                    }
                    TryStart();
                }
                break;
            case 0x23: if(Eallow) { mifr &= (ushort)~value; } break;
            case 0x24: if(Eallow) { miovf &= (ushort)~value; } break;
            case 0x25: if(Eallow) { mier = (ushort)(value & 0xFF); TryStart(); } break;
            default:
                if(type2 && Eallow)
                {
                    WriteType2(word, value);
                }
                break;
            }
        }

        private void WriteType2(int word, ushort value)
        {
            switch(word)
            {
            case 0x1D:
                extra[0x1D] &= (ushort)~(value & 4);
                break;
            case Bgctl:
                extra[Bgctl] = (ushort)(value & 0x8002);
                if(Bit(value, 0) && Bit(value, 15))
                {
                    StartBackground();
                }
                break;
            case 0x1F: case 0xC0: case 0xC2: case 0xC3: case 0xC4: case 0xC5:
                extra[word] = value;
                break;
            case 0xE0:
                extra[word] = (ushort)(value & 0xFF);
                break;
            case 0xE2:
                for(var t = 0; t < 8; t++)
                {
                    if(Bit(value, t) && Bit(extra[0xE0], t))
                    {
                        taskIrq[t].Blink();
                    }
                }
                break;
            }
        }

        private void StartBackground()
        {
            if(bgRunning)
            {
                extra[0x1D] |= 4;       // BGOVF
                return;
            }
            bgRunning = true;
            extra[0x1D] &= 4;
            extra[0x80] = extra[0x1F];
            bgContext = null;
            bgDue = true;
            if(!busy)
            {
                RunBackground();
            }
        }

        /// <summary>One slice of the background task; the next one follows after its cycles.</summary>
        private void RunBackground()
        {
            if(!bgRunning || busy || !bgDue)
            {
                return;
            }
            bgDue = false;
            if(bgContext == null)
            {
                Enter(extra[0x1F]);
            }
            else
            {
                bgContext.Restore(this);
            }
            backgroundActive = true;
            var before = runIndex;
            var stopped = Run(runIndex + BackgroundSlice);
            backgroundActive = false;
            var cycles = runIndex - before;
            bgContext = new Context(this);
            var gen = generation;
            machine.ScheduleAction(TimeInterval.FromSeconds(Math.Max(1, cycles) / (double)Math.Max(1UL, SysClk)), _ =>
            {
                if(gen != generation)
                {
                    return;
                }
                if(stopped)
                {
                    bgRunning = false;
                    bgContext = null;
                    extra[0x1D] &= 4;
                    taskIrq[7].Blink();
                    return;
                }
                bgDue = true;
                TryStart();
                RunBackground();
            });
        }

        private void Acknowledge(int value)
        {
            if(!Bit(mctl, 2))
            {
                return;
            }
            for(var t = 0; t < 8; t++)
            {
                if(Bit((uint)value, t))
                {
                    Flag(t);
                }
            }
            TryStart();
        }

        private void Flag(int t)
        {
            if(Bit(mifr, t))
            {
                miovf |= (ushort)(1 << t);
            }
            mifr |= (ushort)(1 << t);
        }

        private void TryStart()
        {
            if(busy || backgroundActive || (bgRunning && Bit(extra[0x1D], 1)))
            {
                return;
            }
            var pending = mifr & mier;
            if(pending == 0)
            {
                return;
            }
            var t = 0;
            while(!Bit((uint)pending, t))
            {
                t++;
            }
            mifr &= (ushort)~(1 << t);
            mirun = (ushort)(1 << t);
            busy = true;
            var cycles = RunTask(t);
            var gen = generation;
            machine.ScheduleAction(TimeInterval.FromSeconds(cycles / (double)Math.Max(1UL, SysClk)), _ =>
            {
                if(gen != generation)
                {
                    return;     // reset meanwhile
                }
                busy = false;
                mirun = 0;
                if(!type2 || !Bit(extra[0xE0], t))
                {
                    taskIrq[t].Blink();
                }
                TryStart();
                RunBackground();
            });
        }

        // ---------------------------------------------------------------- execution

        private ulong RunTask(int task)
        {
            Enter(mvect[task]);
            if(!Run(MaxTaskInstructions))
            {
                this.Log(LogLevel.Error, "task {0}: no MSTOP after {1} instructions (MPC 0x{2:X3})", task + 1, runIndex, mpc);
                LastTaskInstructions = 0;
            }
            else
            {
                LastTaskInstructions = (ulong)runIndex;
            }
            CommitWrites(int.MaxValue);
            return (ulong)runIndex + 4;     // a few cycles to fetch the vector and fill the pipeline
        }

        private void Enter(ushort address)
        {
            mpc = address;
            pendingWrites.Clear();
            marPending = -1;
            for(var i = 0; i < hist.Length; i++)
            {
                hist[i] = mstf;
            }
            runIndex = 0;
            branchDelay = -1;
            branchTarget = 0;
        }

        /// <summary>Run until MSTOP (true) or instruction number <paramref name="limit"/> of this task.</summary>
        private bool Run(int limit)
        {
            var oldFlags = mstf;
            while(runIndex < limit)
            {
                CommitWrites(runIndex);
                var pc = mpc;
                var w = Fetch(pc);
                if(!Decode(w, out var e))
                {
                    this.Log(LogLevel.Warning, "illegal instruction 0x{0:X8} at MPC 0x{1:X3}", w, pc);
                    CommitWrites(int.MaxValue);
                    return true;
                }
                ResolveMar(runIndex, w, e);
                curIndex = runIndex;
                var flow = Execute(w, e, pc, runIndex, out var dest);
                hist[runIndex & 7] = mstf;
                RaiseFlagInterrupts(ref oldFlags);
                runIndex++;
                if(flow == Flow.Stop)
                {
                    CommitWrites(int.MaxValue);
                    return true;
                }
                var next = (ushort)((pc + 2) & pcMask);
                if(flow == Flow.Branch)
                {
                    branchDelay = 3;
                    branchTarget = dest;
                }
                else if(branchDelay > 0)
                {
                    branchDelay--;
                    if(branchDelay == 0)
                    {
                        next = branchTarget;
                        branchDelay = -1;
                    }
                }
                mpc = next;
            }
            return false;
        }

        /// <summary>Execution state of the preempted background task.</summary>
        private class Context
        {
            public Context(C2000_CLA c)
            {
                // instruction numbers stay small in an endless task
                var shift = c.runIndex > 1 << 24 ? c.runIndex & ~7 : 0;
                mpc = c.mpc;
                mar0 = c.mar0;
                mar1 = c.mar1;
                mstf = c.mstf;
                mr = (uint[])c.mr.Clone();
                hist = (uint[])c.hist.Clone();
                index = c.runIndex - shift;
                delay = c.branchDelay;
                target = c.branchTarget;
                marPending = c.marPending;
                marIndex = c.marPendingIndex - shift;
                marValue = c.marPendingValue;
                foreach(var w in c.pendingWrites)
                {
                    var copy = w;
                    copy.Due -= shift;
                    writes.Add(copy);
                }
            }

            public void Restore(C2000_CLA c)
            {
                c.mpc = mpc;
                c.mar0 = mar0;
                c.mar1 = mar1;
                c.mstf = mstf;
                Array.Copy(mr, c.mr, 4);
                Array.Copy(hist, c.hist, hist.Length);
                c.runIndex = index;
                c.branchDelay = delay;
                c.branchTarget = target;
                c.marPending = marPending;
                c.marPendingIndex = marIndex;
                c.marPendingValue = marValue;
                c.pendingWrites.Clear();
                c.pendingWrites.AddRange(writes);
            }

            private readonly ushort mpc, mar0, mar1, target, marValue;
            private readonly uint mstf;
            private readonly uint[] mr, hist;
            private readonly int index, delay, marPending, marIndex;
            private readonly List<PendingWrite> writes = new List<PendingWrite>();
        }

        private enum Flow
        {
            Next,
            Branch,
            Stop
        }

        private uint Fetch(ushort pc)
        {
            var addr = 2UL * (programBase + (pc & pcMask & ~1u));
            return machine.SystemBus.ReadDoubleWord(addr);
        }

        private bool Decode(uint w, out ClaEntry entry)
        {
            if(cache.TryGetValue(w, out var idx))
            {
                entry = idx >= 0 ? ClaTable.Entries[idx] : default(ClaEntry);
                return idx >= 0;
            }
            idx = -1;
            for(var i = 0; i < ClaTable.Entries.Length; i++)
            {
                if((w & ClaTable.Entries[i].Mask) == ClaTable.Entries[i].Value)
                {
                    idx = i;
                    break;
                }
            }
            cache[w] = idx;
            entry = idx >= 0 ? ClaTable.Entries[idx] : default(ClaEntry);
            return idx >= 0;
        }

        private static int Fld(uint w, int shift, int bits) => shift < 0 ? 0 : (int)((w >> shift) & ((1u << bits) - 1));

        private bool Cond(int n, uint flags)
        {
            var zf = Bit(flags, 3);
            var nf = Bit(flags, 2);
            switch(n)
            {
            case 0: return !zf;
            case 1: return zf;
            case 2: return !zf && !nf;
            case 3: return !nf;
            case 4: return nf;
            case 5: return zf || nf;
            case 10: return Bit(flags, 6);
            case 11: return !Bit(flags, 6);
            case 12: return Bit(flags, 1);
            case 13: return Bit(flags, 0);
            case 14:
            case 15: return true;
            default: return false;
            }
        }

        private Flow Execute(uint w, ClaEntry e, ushort pc, int index, out ushort dest)
        {
            dest = 0;
            var imm = (ushort)w;
            var a = Fld(w, e.A, 2);
            var b = Fld(w, e.B, 2);
            var c = Fld(w, e.C, 2);
            var d = Fld(w, e.D, 2);
            var ee = Fld(w, e.E, 2);
            var f = Fld(w, e.F, 2);
            var n = Fld(w, e.N, 4);
            var x = Fld(w, e.X, 1);
            uint t;
            switch(e.Op)
            {
            case ClaOp.MPY_LD:
            case ClaOp.ADD_LD:
            case ClaOp.SUB_LD:
            {
                var addr = Address(w, e, true);
                var v = Read32(addr);
                var r = Arith(e.Op == ClaOp.MPY_LD ? '*' : e.Op == ClaOp.ADD_LD ? '+' : '-', mr[ee], mr[f]);
                mr[d] = r;
                mr[a] = v;
                SetNZF(v);
                return Flow.Next;
            }
            case ClaOp.MAC_LD:
            {
                var addr = Address(w, e, true);
                var v = Read32(addr);
                var sum = Arith('+', mr[3], mr[2]);
                var prod = Arith('*', mr[ee], mr[f]);
                mr[3] = sum;
                mr[d] = prod;
                mr[a] = v;
                SetNZF(v);
                return Flow.Next;
            }
            case ClaOp.MPY_ST:
            case ClaOp.ADD_ST:
            case ClaOp.SUB_ST:
            {
                var addr = Address(w, e, true);
                var old = mr[a];
                var r = Arith(e.Op == ClaOp.MPY_ST ? '*' : e.Op == ClaOp.ADD_ST ? '+' : '-', mr[ee], mr[f]);
                mr[d] = r;
                Write32(addr, old);
                return Flow.Next;
            }
            case ClaOp.MOV32_LD:
            {
                var addr = Address(w, e, true);
                var v = Read32(addr);
                if(Cond(n, mstf))
                {
                    mr[a] = v;
                }
                if(n == 15)
                {
                    SetNZF(mr[a]);
                }
                return Flow.Next;
            }
            case ClaOp.MOVD32:
            {
                var addr = Address(w, e, true);
                var v = Read32(addr);
                mr[a] = v;
                Write32((ushort)(addr + 2), v);
                SetNZF(v);
                return Flow.Next;
            }
            case ClaOp.I32TOF32_M: mr[a] = FloatBits((float)(int)Read32(Address(w, e, true))); return Flow.Next;
            case ClaOp.UI32TOF32_M: mr[a] = FloatBits((float)Read32(Address(w, e, true))); return Flow.Next;
            case ClaOp.MOV32_ST: Write32(Address(w, e, true), mr[a]); return Flow.Next;
            case ClaOp.I16TOF32_M: mr[a] = FloatBits((short)Read16(Address(w, e, false))); return Flow.Next;
            case ClaOp.UI16TOF32_M: mr[a] = FloatBits(Read16(Address(w, e, false))); return Flow.Next;
            case ClaOp.MOVZ16:
                mr[a] = Read16(Address(w, e, false));
                SetNZI(mr[a]);
                return Flow.Next;
            case ClaOp.MOV16_ST: Write16(Address(w, e, false), (ushort)mr[a]); return Flow.Next;
            case ClaOp.MAR_LD: LoadMar(x, Read16(Address(w, e, false)), index); return Flow.Next;
            case ClaOp.MAR_ST: Write16(Address(w, e, false), x == 0 ? mar0 : mar1); return Flow.Next;
            case ClaOp.MSTF_LD: mstf = Read32(Address(w, e, true)) & (0xA4Fu | pcMask << 12); return Flow.Next;
            case ClaOp.MSTF_ST: Write32(Address(w, e, true), mstf); return Flow.Next;
            case ClaOp.MPYF_I: mr[a] = Arith('*', (uint)imm << 16, mr[b]); return Flow.Next;
            case ClaOp.ADDF_I: mr[a] = Arith('+', (uint)imm << 16, mr[b]); return Flow.Next;
            case ClaOp.SUBF_I: mr[a] = Arith('-', (uint)imm << 16, mr[b]); return Flow.Next;
            case ClaOp.MOVIZ: mr[a] = (uint)imm << 16; return Flow.Next;
            case ClaOp.MOVXI: mr[a] = (mr[a] & 0xFFFF0000) | imm; return Flow.Next;
            case ClaOp.CMPF_I: Compare(mr[a], (uint)imm << 16); return Flow.Next;
            case ClaOp.MAXF_I: MaxMin(a, (uint)imm << 16, true); return Flow.Next;
            case ClaOp.MINF_I: MaxMin(a, (uint)imm << 16, false); return Flow.Next;
            case ClaOp.BCNDD:
                if(Cond(n, FlagsForBranch(index)))
                {
                    dest = (ushort)((pc + imm) & pcMask);
                    return Flow.Branch;
                }
                return Flow.Next;
            case ClaOp.CCNDD:
                if(Cond(n, FlagsForBranch(index)))
                {
                    var ret = (uint)((pc + 8) & pcMask);
                    mstf = (mstf & ~(pcMask << 12)) | (ret << 12);
                    dest = (ushort)((pc + imm) & pcMask);
                    return Flow.Branch;
                }
                return Flow.Next;
            case ClaOp.RCNDD:
                if(Cond(n, FlagsForBranch(index)))
                {
                    dest = (ushort)((mstf >> 12) & pcMask);
                    return Flow.Branch;
                }
                return Flow.Next;
            case ClaOp.SETFLG:
            {
                var fm = (imm >> 8) & 0xFF;
                var fv = imm & 0xFF;
                for(var k = 0; k < 8; k++)
                {
                    if(!Bit((uint)fm, k))
                    {
                        continue;
                    }
                    var bit = k == 7 ? 9 : k;
                    mstf = Bit((uint)fv, k) ? mstf | (1u << bit) : mstf & ~(1u << bit);
                }
                return Flow.Next;
            }
            case ClaOp.MPY_ADD:
            case ClaOp.MPY_SUB:
            {
                var p = Arith('*', mr[b], mr[c]);
                var s = Arith(e.Op == ClaOp.MPY_ADD ? '+' : '-', mr[ee], mr[f]);
                mr[a] = p;
                mr[d] = s;
                return Flow.Next;
            }
            case ClaOp.NEGF:
                t = mr[b];
                mr[a] = Cond(n, mstf) ? (((t >> 23) & 0xFF) == 0 ? 0 : t ^ 0x80000000) : t;
                if(n == 15)
                {
                    SetNZF(mr[a]);
                }
                return Flow.Next;
            case ClaOp.MOV32_RR:
                if(Cond(n, mstf))
                {
                    mr[a] = mr[b];
                }
                if(n == 15)
                {
                    SetNZF(mr[a]);
                }
                return Flow.Next;
            case ClaOp.SWAPF:
                if(Cond(n, mstf))
                {
                    t = mr[a];
                    mr[a] = mr[b];
                    mr[b] = t;
                }
                return Flow.Next;
            case ClaOp.ASR:
            {
                var sh = Fld(w, e.S, 4) + 1;
                mr[a] = sh >= 32 ? (uint)((int)mr[a] >> 31) : (uint)((int)mr[a] >> sh);
                SetNZI(mr[a]);
                return Flow.Next;
            }
            case ClaOp.LSR:
            {
                var sh = Fld(w, e.S, 4) + 1;
                mr[a] = sh >= 32 ? 0 : mr[a] >> sh;
                SetNZI(mr[a]);
                return Flow.Next;
            }
            case ClaOp.LSL:
            {
                var sh = Fld(w, e.S, 4) + 1;
                mr[a] = sh >= 32 ? 0 : mr[a] << sh;
                SetNZI(mr[a]);
                return Flow.Next;
            }
            case ClaOp.MPYF: mr[a] = Arith('*', mr[b], mr[c]); return Flow.Next;
            case ClaOp.ADDF: mr[a] = Arith('+', mr[b], mr[c]); return Flow.Next;
            case ClaOp.SUBF: mr[a] = Arith('-', mr[b], mr[c]); return Flow.Next;
            case ClaOp.AND: mr[a] = mr[b] & mr[c]; SetNZI(mr[a]); return Flow.Next;
            case ClaOp.OR: mr[a] = mr[b] | mr[c]; SetNZI(mr[a]); return Flow.Next;
            case ClaOp.XOR: mr[a] = mr[b] ^ mr[c]; SetNZI(mr[a]); return Flow.Next;
            case ClaOp.ADD: mr[a] = mr[b] + mr[c]; SetNZI(mr[a]); return Flow.Next;
            case ClaOp.SUB: mr[a] = mr[b] - mr[c]; SetNZI(mr[a]); return Flow.Next;
            case ClaOp.CMPF: Compare(mr[a], mr[b]); return Flow.Next;
            case ClaOp.MAXF: MaxMin(a, mr[b], true); return Flow.Next;
            case ClaOp.MINF: MaxMin(a, mr[b], false); return Flow.Next;
            case ClaOp.F32TOI32: mr[a] = (uint)(int)ToInt(Fin(mr[b]), int.MinValue, int.MaxValue, false); return Flow.Next;
            case ClaOp.I32TOF32: mr[a] = FloatBits((float)(int)mr[b]); return Flow.Next;
            case ClaOp.F32TOUI32: mr[a] = (uint)ToInt(Fin(mr[b]), 0, uint.MaxValue, false); return Flow.Next;
            case ClaOp.UI32TOF32: mr[a] = FloatBits((float)mr[b]); return Flow.Next;
            case ClaOp.F32TOI16: mr[a] = (uint)(int)(short)ToInt(Fin(mr[b]), short.MinValue, short.MaxValue, false); return Flow.Next;
            case ClaOp.F32TOI16R: mr[a] = (uint)(int)(short)ToInt(Fin(mr[b]), short.MinValue, short.MaxValue, true); return Flow.Next;
            case ClaOp.F32TOUI16: mr[a] = (uint)ToInt(Fin(mr[b]), 0, ushort.MaxValue, false); return Flow.Next;
            case ClaOp.F32TOUI16R: mr[a] = (uint)ToInt(Fin(mr[b]), 0, ushort.MaxValue, true); return Flow.Next;
            case ClaOp.I16TOF32: mr[a] = FloatBits((short)mr[b]); return Flow.Next;
            case ClaOp.UI16TOF32: mr[a] = FloatBits((ushort)mr[b]); return Flow.Next;
            case ClaOp.FRACF:
            {
                var v = Fin(mr[b]);
                mr[a] = Fout(double.IsInfinity(v) ? 0.0 : v - Math.Truncate(v), false);
                return Flow.Next;
            }
            case ClaOp.ABSF:
                t = mr[b] & 0x7FFFFFFF;
                mr[a] = ((t >> 23) & 0xFF) == 0 ? 0 : t;
                mstf &= ~0xCu;
                if(mr[a] == 0)
                {
                    mstf |= 8;
                }
                return Flow.Next;
            case ClaOp.EINVF:
            {
                var v = Fin(mr[b]);
                if(v == 0)
                {
                    mstf |= 1;
                }
                mr[a] = Fout(v == 0 ? double.PositiveInfinity : 1.0 / v, true);
                return Flow.Next;
            }
            case ClaOp.EISQRTF:
            {
                var v = Fin(mr[b]);
                mr[a] = Fout(v <= 0 ? double.PositiveInfinity : 1.0 / Math.Sqrt(v), true);
                return Flow.Next;
            }
            case ClaOp.CMP:
                t = mr[a] - mr[b];          // the documented hardware behaviour: flags of the wrapped difference
                SetNZI(t);
                return Flow.Next;
            case ClaOp.TESTTF:
                mstf = Cond(n, mstf) ? mstf | 0x40 : mstf & ~0x40u;
                return Flow.Next;
            case ClaOp.STOP:
                return Flow.Stop;
            case ClaOp.EALLOW: mstf |= 0x800; return Flow.Next;
            case ClaOp.EDIS: mstf &= ~0x800u; return Flow.Next;
            case ClaOp.MARI: LoadMar(x, imm, index); return Flow.Next;
            case ClaOp.MAR_RI: LoadMar(x, (ushort)(mr[a] + imm), index); return Flow.Next;
            default:
                if(type2 && backgroundActive && (w == 0x7F500000 || w == 0x7F700000))
                {
                    extra[0x1D] = (ushort)((extra[0x1D] & ~2) | (w == 0x7F500000 ? 2 : 0));     // MSETC, MCLRC BGINTM
                }
                return Flow.Next;   // MNOP, MDEBUGSTOP
            }
        }

        private uint FlagsForBranch(int index)
        {
            // the condition is evaluated in D2: only instructions up to four slots back count
            return hist[(index - 4) & 7];
        }

        // ---------------------------------------------------------------- addressing and memory

        private ushort Address(uint w, ClaEntry e, bool wide)
        {
            var mode = Fld(w, e.M, 4);
            var imm = (ushort)w;
            if(mode == 0)
            {
                return imm;
            }
            var reg = mode & 3;
            if(reg == 0 || reg == 3)
            {
                this.Log(LogLevel.Warning, "addressing mode {0} is not available on this CLA, using direct", mode);
                return imm;
            }
            var cur = reg == 1 ? mar0 : mar1;
            if((mode & 4) != 0)
            {
                return (ushort)(cur + imm);         // offset form (later CLA types)
            }
            if(reg == 1)
            {
                mar0 = (ushort)(mar0 + imm);
            }
            else
            {
                mar1 = (ushort)(mar1 + imm);
            }
            return cur;
        }

        private void LoadMar(int which, ushort value, int index)
        {
            marPending = which;
            marPendingValue = value;
            marPendingIndex = index;
        }

        private void ResolveMar(int index, uint w, ClaEntry e)
        {
            if(marPending < 0 || index < marPendingIndex + 3)
            {
                return;
            }
            if(index == marPendingIndex + 3 && e.M >= 0)
            {
                var mode = Fld(w, e.M, 4);
                if(mode != 0 && (mode & 4) == 0 && (mode & 3) == marPending + 1)
                {
                    marPending = -1;        // post increment in the same cycle wins
                    return;
                }
            }
            if(marPending == 0)
            {
                mar0 = marPendingValue;
            }
            else
            {
                mar1 = marPendingValue;
            }
            marPending = -1;
        }

        /// <summary>CLA-only registers: 0xC80-0xCFF of the type 2 CLA's data space (the PIE for the CPU).</summary>
        private bool Own(ushort addr) => type2 && addr >= 0xC80 && addr < 0xD00;

        private uint Read32(ushort addr)
        {
            if(Own(addr))
            {
                return extra[(addr & 0xFE)] | ((uint)extra[(addr & 0xFE) + 1] << 16);
            }
            return machine.SystemBus.ReadDoubleWord(2UL * (addr & 0xFFFEu));
        }

        private ushort Read16(ushort addr)
        {
            if(Own(addr))
            {
                return extra[addr & 0xFF];
            }
            return machine.SystemBus.ReadWord(2UL * addr);
        }

        private void Write32(ushort addr, uint value)
        {
            pendingWrites.Add(new PendingWrite { Due = curIndex + 3, Address = (ushort)(addr & 0xFFFE), Value = value, Wide = true, Eallow = Bit(mstf, 11) });
        }

        private void Write16(ushort addr, ushort value)
        {
            pendingWrites.Add(new PendingWrite { Due = curIndex + 3, Address = addr, Value = value, Wide = false, Eallow = Bit(mstf, 11) });
        }

        private void CommitWrites(int index)
        {
            if(pendingWrites.Count == 0)
            {
                return;
            }
            var cpu = Cpu;
            var i = 0;
            while(i < pendingWrites.Count && pendingWrites[i].Due <= index)
            {
                var p = pendingWrites[i];
                if(Own(p.Address))
                {
                    if(p.Eallow)
                    {
                        WriteType2(p.Address & 0xFF, (ushort)p.Value);
                    }
                    i++;
                    continue;
                }
                if(cpu != null)
                {
                    cpu.EallowOverride = p.Eallow;
                }
                try
                {
                    if(p.Wide)
                    {
                        machine.SystemBus.WriteDoubleWord(2UL * p.Address, p.Value);
                    }
                    else
                    {
                        machine.SystemBus.WriteWord(2UL * p.Address, (ushort)p.Value);
                    }
                }
                finally
                {
                    if(cpu != null)
                    {
                        cpu.EallowOverride = null;
                    }
                }
                i++;
            }
            pendingWrites.RemoveRange(0, i);
        }

        private CPU.C2000 Cpu
        {
            get
            {
                if(cpuRef == null)
                {
                    foreach(var c in machine.SystemBus.GetCPUs())
                    {
                        cpuRef = c as CPU.C2000;
                        if(cpuRef != null)
                        {
                            break;
                        }
                    }
                }
                return cpuRef;
            }
        }

        // ---------------------------------------------------------------- floating point

        private static float AsFloat(uint u) => BitConverter.ToSingle(BitConverter.GetBytes(u), 0);
        private static uint AsBits(float f) => BitConverter.ToUInt32(BitConverter.GetBytes(f), 0);
        private static uint FloatBits(float f) => AsBits(f);

        /// <summary>Operand as the CLA sees it: zero, -0 and denormals read as +0, NaN as infinity.</summary>
        private static double Fin(uint u)
        {
            var exp = (u >> 23) & 0xFF;
            if(exp == 0)
            {
                return 0.0;
            }
            if(exp == 0xFF)
            {
                return (u >> 31) != 0 ? double.NegativeInfinity : double.PositiveInfinity;
            }
            return AsFloat(u);
        }

        private uint Arith(char op, uint ua, uint ub)
        {
            var x = Fin(ua);
            var y = Fin(ub);
            double s, err = 0;
            switch(op)
            {
            case '*':
                s = x * y;              // exact: 24 x 24 bits fit a double
                break;
            default:
                if(op == '-')
                {
                    y = -y;
                }
                s = x + y;
                if(!double.IsInfinity(s) && !double.IsNaN(s))
                {
                    var bb = s - x;
                    err = (x - (s - bb)) + (y - bb);    // TwoSum: x + y = s + err exactly
                }
                break;
            }
            if(double.IsNaN(s))
            {
                return 0x7F800000;
            }
            if(double.IsInfinity(s))
            {
                if(!double.IsInfinity(x) && !double.IsInfinity(y))
                {
                    mstf |= 1;
                }
                return AsBits((float)s);
            }
            var nearest = Bit(mstf, 9);
            var f = RoundToFloat(s, err, nearest);
            if(float.IsInfinity(f) || (Math.Abs(s) > float.MaxValue))
            {
                mstf |= 1;              // LVF
                if(!nearest)
                {
                    f = s > 0 ? float.MaxValue : -float.MaxValue;
                }
            }
            return Fout(f, true);
        }

        /// <summary>Rounds the exact value s + err (|err| tiny against s) to float.</summary>
        private static float RoundToFloat(double s, double err, bool nearest)
        {
            if(s == 0)
            {
                return 0f;
            }
            var f = (float)s;           // nearest of s
            if(float.IsInfinity(f))
            {
                return f;
            }
            if(nearest)
            {
                // |err| is below half a double ulp: rounding s once more is only wrong when s
                // sits exactly on the midpoint between two floats
                if(err == 0)
                {
                    return f;
                }
                var lo = (double)f <= s ? f : NextToward(f, float.NegativeInfinity);
                var hi = NextToward(lo, float.PositiveInfinity);
                if(s != ((double)lo + hi) / 2)
                {
                    return f;
                }
                return err > 0 ? hi : lo;
            }
            // toward zero
            if(Math.Abs((double)f) > Math.Abs(s))
            {
                f = NextToward(f, 0f);
            }
            if((double)f == s && err != 0 && (err > 0) != (s > 0))
            {
                f = NextToward(f, 0f);
            }
            return f;
        }

        private static float NextToward(float f, float toward)
        {
            if(f == toward)
            {
                return f;
            }
            var u = AsBits(f);
            if(f == 0)
            {
                return toward > 0 ? AsFloat(1) : AsFloat(0x80000001);
            }
            var up = (f < toward) == (f > 0);
            return AsFloat(up ? u + 1 : u - 1);
        }

        /// <summary>Result as stored: denormals flush to zero (LUF), NaN becomes +infinity.</summary>
        private uint Fout(double v, bool flags)
        {
            var f = (float)v;
            if(float.IsNaN(f))
            {
                return 0x7F800000;
            }
            var u = AsBits(f);
            if(((u >> 23) & 0xFF) == 0 && (u & 0x7FFFFF) != 0)
            {
                if(flags)
                {
                    mstf |= 2;
                }
                return 0;
            }
            if(((u >> 23) & 0xFF) == 0)
            {
                if(flags && v != 0)
                {
                    mstf |= 2;      // underflowed to zero
                }
                return 0;
            }
            return u;
        }

        private static double ToInt(double v, double lo, double hi, bool round)
        {
            v = round ? Math.Round(v, MidpointRounding.ToEven) : Math.Truncate(v);
            return v < lo ? lo : v > hi ? hi : v;
        }

        private void SetNZF(uint v)
        {
            mstf &= ~0xCu;
            if(((v >> 23) & 0xFF) == 0)
            {
                mstf |= 8;
            }
            else if((v >> 31) != 0)
            {
                mstf |= 4;
            }
        }

        private void SetNZI(uint v)
        {
            mstf &= ~0xCu;
            if(v == 0)
            {
                mstf |= 8;
            }
            if((v >> 31) != 0)
            {
                mstf |= 4;
            }
        }

        private void Compare(uint ua, uint ub)
        {
            var x = Fin(ua);
            var y = Fin(ub);
            mstf &= ~0xCu;
            if(x == y)
            {
                mstf |= 8;
            }
            else if(x < y)
            {
                mstf |= 4;
            }
        }

        private void MaxMin(int a, uint ub, bool max)
        {
            var x = Fin(mr[a]);
            var y = Fin(ub);
            Compare(mr[a], ub);
            if(max ? x < y : x > y)
            {
                mr[a] = Fout(y, false);
            }
        }

        private void RaiseFlagInterrupts(ref uint old)
        {
            if(Bit(mstf, 0) && !Bit(old, 0))
            {
                LVF.Blink();
            }
            if(Bit(mstf, 1) && !Bit(old, 1))
            {
                LUF.Blink();
            }
            old = mstf;
        }

        protected override void OnSystemConnected()
        {
            var cpu = Cpu;
            if(cpu != null)
            {
                cpu.InterruptAcknowledged += Acknowledge;
            }
        }

        private const int Bgctl = 0x1E, BackgroundSlice = 200;

        private struct PendingWrite
        {
            public int Due;
            public ushort Address;
            public uint Value;
            public bool Wide;
            public bool Eallow;
        }

        private readonly uint programBase;
        private readonly GPIO[] taskIrq;
        private readonly ushort[] mvect = new ushort[8];
        private ushort mctl, mmemcfg, mifr, miovf, mier, mirun, mpc, mar0, mar1;
        private uint pisrcsel, mstf;
        private readonly uint[] mr = new uint[4];
        private readonly uint[] hist = new uint[8];
        private readonly uint pcMask;
        private readonly bool type2;
        private readonly ushort[] extra = new ushort[0x100];
        private bool busy, bgRunning, bgDue, backgroundActive;
        private Context bgContext;
        private int runIndex, branchDelay;
        private ushort branchTarget;
        private int generation;
        private int marPending = -1, marPendingIndex, curIndex;
        private ushort marPendingValue;
        private readonly List<PendingWrite> pendingWrites = new List<PendingWrite>();
        private readonly Dictionary<uint, int> cache = new Dictionary<uint, int>();
        private CPU.C2000 cpuRef;
    }
}
