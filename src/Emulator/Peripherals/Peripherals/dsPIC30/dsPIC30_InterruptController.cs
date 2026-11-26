//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.CPU;

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>
    /// dsPIC30F/dsPIC33F interrupt controller at 0x0082: INTCON2, IFSx, IECx, IPCx, INTTREG
    /// (INTCON1 lives in the CPU). The layout is a parameter:
    /// dsPIC30F5011 (defaults): 3 IFS/IEC, IEC at +0x0A, IPC0-10 at +0x12, INTTREG at +0x2E, INT0-4 at
    /// vectors 0, 16, 23, 36, 37;
    /// dsPIC33E (registered at 0x0800): <c>ifsOffset: 0</c>, <c>iecOffset: 0x20</c>, <c>ipcOffset: 0x40</c>,
    /// <c>intcon2Offset: 0xC2</c>, <c>inttregOffset: 0xC8</c> (INTCON1 at 0x08C0 belongs to the CPU);
    /// dsPIC33FJ128MC802: <c>flagRegisters: 5</c>, <c>iecOffset: 0x12</c>, <c>ipcOffset: 0x22</c>,
    /// <c>ipcCount: 19</c>, <c>inttregOffset: 0x5E</c>, <c>intPins: "0,20,29"</c>, <c>size: 0x60</c>.
    /// GPIO inputs 0..sources-1 are the interrupt sources in vector order: a rising edge sets the flag.
    /// Inputs 128.. (<c>pinInputBase</c>; or 64.. when that is above the sources) are the INTx pins, edge-selected by
    /// INTCON2.INTxEP. The highest-priority pending, enabled source (ties: lower vector) is published
    /// to the CPU. <see cref="SourceEvent"/> reports every hardware flag event (the dsPIC33F DMA
    /// controller triggers on them).
    /// </summary>
    public class dsPIC30_InterruptController : dsPIC30_Sfr, IGPIOReceiver
    {
        public dsPIC30_InterruptController(IMachine machine, dsPIC33 cpu, int sources = 48, int flagRegisters = 3,
            int iecOffset = 0x0A, int ipcOffset = 0x12, int ipcCount = 11, int inttregOffset = 0x2E,
            string intPins = "0,16,23,36,37", long size = 0x30, int ifsOffset = 2, int intcon2Offset = 0, int pinInputBase = 128) : base(machine, size)
        {
            PinInputBase = pinInputBase;
            this.ifsOffset = ifsOffset;
            this.intcon2Offset = intcon2Offset;
            this.cpu = cpu;
            this.sources = Math.Min(sources, 16 * flagRegisters);
            this.iecOffset = iecOffset;
            this.ipcOffset = ipcOffset;
            this.inttregOffset = inttregOffset;
            ifs = new ushort[flagRegisters];
            iec = new ushort[flagRegisters];
            ipc = new ushort[ipcCount];
            this.intPins = intPins.Split(',').Select(x => int.Parse(x.Trim())).ToArray();
            pinState = new bool[this.intPins.Length];
            intconMask = (ushort)(0x8000 | ((1 << this.intPins.Length) - 1));
            IRQ = new GPIO();
            Reset();
        }

        public GPIO IRQ { get; }

        /// <summary>A peripheral raised source n (whether or not its interrupt is enabled).</summary>
        public event Action<int> SourceEvent;

        /// <summary>First GPIO input number of the INTx pins (<c>pinInputBase</c>, default 128; 64 is also
        /// accepted when it is above the sources). Devices with more than 128 sources use 256.</summary>
        public int PinInputBase { get; }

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
            var pinBase = number >= PinInputBase ? PinInputBase : (number >= sources && number >= 64 ? 64 : -1);
            if(pinBase >= 0 && number - pinBase < intPins.Length)
            {
                var pin = number - pinBase;
                var old = pinState[pin];
                pinState[pin] = value;
                var falling = Bit(intcon2, pin);
                if(old != value && value != falling)
                {
                    SetFlag(intPins[pin]);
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
            if(source < 0 || source >= sources)
            {
                return;
            }
            ifs[source / 16] |= (ushort)(1 << (source % 16));
            Update();
            SourceEvent?.Invoke(source);
        }

        public bool IsFlagSet(int source) => (ifs[source / 16] & (1 << (source % 16))) != 0;

        public int Priority(int source) => source / 4 < ipc.Length ? (ipc[source / 4] >> (4 * (source % 4))) & 7 : 0;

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

        private int FlagIndex(long offset) => offset >= ifsOffset && offset < ifsOffset + 2 * ifs.Length ? (int)(offset - ifsOffset) / 2 : -1;
        private int EnableIndex(long offset) => offset >= iecOffset && offset < iecOffset + 2 * iec.Length ? (int)(offset - iecOffset) / 2 : -1;
        private int PriorityIndex(long offset) => offset >= ipcOffset && offset < ipcOffset + 2 * ipc.Length ? (int)(offset - ipcOffset) / 2 : -1;

        protected override ushort Read(long offset)
        {
            if((FlagIndex(offset) >= 0 || offset == inttregOffset) && lazy.Count > 0)
            {
                SyncTime(machine);
                PollLazy();
            }
            if(offset == intcon2Offset)
            {
                return (ushort)((intcon2 & intconMask) | ((ulong)cpu.GetRegister((int)dsPIC33Registers.DISICNT) != 0 ? 0x4000 : 0));
            }
            if(offset == inttregOffset)
            {
                return inttreg;
            }
            int i;
            if((i = FlagIndex(offset)) >= 0)
            {
                return ifs[i];
            }
            if((i = EnableIndex(offset)) >= 0)
            {
                return iec[i];
            }
            if((i = PriorityIndex(offset)) >= 0)
            {
                return ipc[i];
            }
            return 0;
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            int i;
            if(offset == intcon2Offset)
            {
                intcon2 = (ushort)(Merge(intcon2, value, mask) & intconMask);
                cpu.SetAlternateVectorTable(Bit(intcon2, 15));
            }
            else if((i = FlagIndex(offset)) >= 0)
            {
                ifs[i] = Merge(ifs[i], value, mask);
            }
            else if((i = EnableIndex(offset)) >= 0)
            {
                var old = iec[i];
                iec[i] = Merge(old, value, mask);
                var changed = old ^ iec[i];
                if(changed != 0)
                {
                    foreach(var l in lazy)
                    {
                        if(l.Item1 / 16 == i && (changed & (1 << (l.Item1 % 16))) != 0)
                        {
                            if(IsEnabled(l.Item1))
                            {
                                l.Item2();          // catch up the flag before switching to events
                            }
                            l.Item3(IsEnabled(l.Item1));
                        }
                    }
                }
            }
            else if((i = PriorityIndex(offset)) >= 0)
            {
                ipc[i] = (ushort)(Merge(ipc[i], value, mask) & 0x7777);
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
        private readonly ushort intconMask;
        private readonly ushort[] ifs, iec, ipc;
        private readonly bool[] pinState;
        private readonly bool[] sourceState = new bool[256];
        private readonly int[] intPins;
        private readonly int sources, iecOffset, ipcOffset, inttregOffset;
        private readonly int ifsOffset, intcon2Offset;
        private readonly dsPIC33 cpu;
    }
}
