//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.CPU;

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>
    /// dsPIC30F interrupt controller: INTCON2, IFS0-2, IEC0-2, IPC0-10, INTTREG (register at 0x0082;
    /// INTCON1 lives in the CPU). GPIO inputs 0-47 are the interrupt sources in vector order
    /// (0 INT0, 1 IC1, 2 OC1, 3 T1, ... see the device data sheet): a rising edge sets the flag.
    /// Inputs 64-68 are the INT0-INT4 pins, edge-selected by INTCON2.INTxEP.
    /// The highest-priority pending, enabled source (ties: lower vector) is published to the CPU.
    /// </summary>
    public class dsPIC30_InterruptController : dsPIC30_Sfr, IGPIOReceiver
    {
        public dsPIC30_InterruptController(IMachine machine, dsPIC33 cpu, int sources = 48) : base(machine, 0x30)
        {
            this.cpu = cpu;
            this.sources = sources;
            IRQ = new GPIO();
            Reset();
        }

        public GPIO IRQ { get; }

        public override void Reset()
        {
            intcon2 = 0;
            Array.Clear(ifs, 0, ifs.Length);
            Array.Clear(iec, 0, iec.Length);
            for(var i = 0; i < ipc.Length; i++)
            {
                ipc[i] = 0x4444;
            }
            Array.Clear(pinState, 0, pinState.Length);
            Array.Clear(sourceState, 0, sourceState.Length);
            foreach(var l in lazy)
            {
                l.Item3(false);
            }
            Update();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number >= 64 && number < 64 + IntPins.Length)
            {
                var pin = number - 64;
                var old = pinState[pin];
                pinState[pin] = value;
                var falling = Bit(intcon2, pin);
                if(old != value && value != falling)
                {
                    SetFlag(IntPins[pin]);
                }
                return;
            }
            if(number < 0 || number >= sources)
            {
                this.Log(LogLevel.Warning, "Interrupt source {0} out of range", number);
                return;
            }
            var was = sourceState[number];
            sourceState[number] = value;
            if(value && !was)
            {
                SetFlag(number);
            }
        }

        /// <summary>Set the interrupt flag of <paramref name="source"/> (vector order).</summary>
        public void SetFlag(int source)
        {
            ifs[source / 16] |= (ushort)(1 << (source % 16));
            Update();
        }

        public bool IsFlagSet(int source) => (ifs[source / 16] & (1 << (source % 16))) != 0;

        public int Priority(int source) => (ipc[source / 4] >> (4 * (source % 4))) & 7;

        public bool IsEnabled(int source) => (iec[source / 16] & (1 << (source % 16))) != 0;

        /// <summary>
        /// A source whose flag is computed on demand (timers while their interrupt is disabled):
        /// <paramref name="poll"/> runs before IFS/INTTREG reads and may call <see cref="SetFlag"/>;
        /// <paramref name="enableChanged"/> reports IEC changes of the source.
        /// </summary>
        public void RegisterLazySource(int source, Action poll, Action<bool> enableChanged)
        {
            lazy.Add(Tuple.Create(source, poll, enableChanged));
            enableChanged(IsEnabled(source));
        }

        private void PollLazy()
        {
            foreach(var l in lazy)
            {
                l.Item2();
            }
        }

        protected override ushort Read(long offset)
        {
            if(((offset >= 0x02 && offset <= 0x06) || offset == 0x2E) && lazy.Count > 0)
            {
                SyncTime(machine);
                PollLazy();
            }
            switch(offset)
            {
            case 0x00: return (ushort)((intcon2 & 0x801F) | ((ulong)cpu.GetRegister((int)dsPIC33Registers.DISICNT) != 0 ? 0x4000 : 0));
            case 0x02: case 0x04: case 0x06: return ifs[(offset - 0x02) / 2];
            case 0x0A: case 0x0C: case 0x0E: return iec[(offset - 0x0A) / 2];
            case 0x2E: return inttreg;
            default:
                if(offset >= 0x12 && offset <= 0x26)
                {
                    return ipc[(offset - 0x12) / 2];
                }
                return 0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0x00:
                intcon2 = (ushort)(Merge(intcon2, value, mask) & 0x801F);
                cpu.SetAlternateVectorTable(Bit(intcon2, 15));
                break;
            case 0x02: case 0x04: case 0x06: ifs[(offset - 0x02) / 2] = Merge(ifs[(offset - 0x02) / 2], value, mask); break;
            case 0x0A: case 0x0C: case 0x0E:
            {
                var r = (int)(offset - 0x0A) / 2;
                var old = iec[r];
                iec[r] = Merge(old, value, mask);
                var changed = old ^ iec[r];
                if(changed != 0)
                {
                    foreach(var l in lazy)
                    {
                        if(l.Item1 / 16 == r && (changed & (1 << (l.Item1 % 16))) != 0)
                        {
                            if(IsEnabled(l.Item1))
                            {
                                l.Item2();          // catch up the flag before switching to events
                            }
                            l.Item3(IsEnabled(l.Item1));
                        }
                    }
                }
                break;
            }
            case 0x2E: break;
            default:
                if(offset >= 0x12 && offset <= 0x26)
                {
                    ipc[(offset - 0x12) / 2] = (ushort)(Merge(ipc[(offset - 0x12) / 2], value, mask) & 0x7777);
                }
                break;
            }
            Update();
        }

        private void Update()
        {
            int best = -1, bestPriority = 0;
            for(var s = 0; s < sources; s++)
            {
                var bit = 1 << (s % 16);
                if((ifs[s / 16] & bit) == 0 || (iec[s / 16] & bit) == 0)
                {
                    continue;
                }
                var p = Priority(s);
                if(p > bestPriority)
                {
                    best = s;
                    bestPriority = p;
                }
            }
            inttreg = best < 0 ? (ushort)0 : (ushort)((bestPriority << 8) | (best + 8));
            cpu.SetPendingInterrupt(best, bestPriority);
            IRQ.Set(best >= 0);
        }

        private readonly List<Tuple<int, Action, Action<bool>>> lazy = new List<Tuple<int, Action, Action<bool>>>();
        private ushort intcon2, inttreg;
        private readonly ushort[] ifs = new ushort[3];
        private readonly ushort[] iec = new ushort[3];
        private readonly ushort[] ipc = new ushort[11];
        private readonly bool[] pinState = new bool[5];
        private readonly bool[] sourceState = new bool[64];
        private readonly dsPIC33 cpu;
        private readonly int sources;

        // vector numbers of INT0..INT4 (dsPIC30F5011)
        private static readonly int[] IntPins = { 0, 16, 23, 36, 37 };
    }
}
