//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.STM32
{
    /// <summary>
    /// STM32 touch sensing controller (TSC, RM0367 §16 / RM0351 §27): CR (TSCE, START, AM, IODEF, MCV, PGPSC,
    /// CTPH/CTPL), IER/ICR/ISR (EOA, MCE), IOHCR, IOASCR, IOSCR, IOCCR, IOGCSR (group enable and status) and the
    /// IOGxCR counters of 8 groups × 4 I/Os. An acquisition (START) measures, for every enabled group, the channel
    /// I/O selected in IOCCR: the counter becomes that electrode's count (<see cref="SetCount"/>, default
    /// <see cref="UntouchedCount"/>, lower while <see cref="Touch"/>ed — a finger adds capacitance, so fewer charge
    /// transfers fill the sampling capacitor). The group status bit is set, then EOA; a count above the max count
    /// value MCV gives MCE instead. The acquisition takes count × 2 charge-transfer pulses of the CTPH/CTPL
    /// lengths at the PGPSC-divided AHB clock (<see cref="AhbHz"/>) of the longest group.
    /// </summary>
    public class STM32_TSC : IDoubleWordPeripheral, IKnownSize
    {
        public STM32_TSC(IMachine machine, long ahbHz = 32000000)
        {
            this.machine = machine;
            AhbHz = ahbHz;
            IRQ = new GPIO();
            for(var i = 0; i < counts.Length; i++)
            {
                counts[i] = UntouchedCount;
            }
            Reset();
        }

        public void Reset()
        {
            token++;
            cr = ier = isr = 0;
            iohcr = 0xFFFFFFFF;
            ioascr = ioscr = ioccr = iogcsr = 0;
            Array.Clear(groupCount, 0, groupCount.Length);
            IRQ.Unset();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x00: return cr;
            case 0x04: return ier;
            case 0x0C: return isr;
            case 0x10: return iohcr;
            case 0x18: return ioascr;
            case 0x20: return ioscr;
            case 0x28: return ioccr;
            case 0x30: return iogcsr;
            }
            if(offset >= 0x34 && offset < 0x54)
            {
                return groupCount[(offset - 0x34) / 4];
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00:
                cr = value;
                if((cr & 1) != 0 && (cr & 2) != 0)
                {
                    Acquire();
                }
                return;
            case 0x04: ier = value & 3; Update(); return;
            case 0x08: isr &= ~(value & 3); Update(); return;
            case 0x10: iohcr = value; return;
            case 0x18: ioascr = value; return;
            case 0x20: ioscr = value; return;
            case 0x28: ioccr = value; return;
            case 0x30: iogcsr = (iogcsr & 0xFF0000) | (value & 0xFF); return;
            }
            this.Log(LogLevel.Warning, "Write 0x{0:X} to unhandled offset 0x{1:X}", value, offset);
        }

        /// <summary>Count measured on group 1-8, I/O 1-4 when not touched.</summary>
        public void SetCount(int group, int io, uint count)
        {
            counts[Index(group, io)] = count;
        }

        /// <summary>Touch (true) or release (false) the electrode on group 1-8, I/O 1-4.</summary>
        public void Touch(int group, int io, bool touched)
        {
            touchedMask = touched ? touchedMask | (1u << Index(group, io)) : touchedMask & ~(1u << Index(group, io));
        }

        public uint UntouchedCount { get; set; } = 1000;

        /// <summary>Fraction of the count left while touched.</summary>
        public double TouchRatio { get; set; } = 0.7;

        public long AhbHz { get; set; }

        public GPIO IRQ { get; }

        public long Size => 0x400;

        private static int Index(int group, int io) => (group - 1) * 4 + (io - 1);

        private void Acquire()
        {
            token++;
            var t = token;
            iogcsr &= 0xFF;
            var maxCount = (uint)((1 << (int)(((cr >> 5) & 7) + 8)) - 1);
            uint longest = 0;
            var results = new uint[8];
            for(var g = 0; g < 8; g++)
            {
                if((iogcsr & (1u << g)) == 0)
                {
                    continue;
                }
                uint count = 0;
                for(var io = 0; io < 4; io++)
                {
                    var i = g * 4 + io;
                    if((ioccr & (1u << i)) != 0)
                    {
                        count = (touchedMask & (1u << i)) != 0 ? (uint)(counts[i] * TouchRatio) : counts[i];
                    }
                }
                results[g] = count;
                longest = Math.Max(longest, count);
            }
            var pulseClock = AhbHz / (double)(1 << (int)((cr >> 12) & 7));
            var pulses = ((cr >> 28) & 0xF) + 1 + ((cr >> 24) & 0xF) + 1;
            var seconds = Math.Max(1e-6, Math.Min(longest, maxCount + 1) * pulses / pulseClock);
            machine.ScheduleAction(TimeInterval.FromSeconds(seconds), _ =>
            {
                if(t != token)
                {
                    return;
                }
                cr &= ~2u; // START clears at the end of the acquisition
                var overflow = false;
                for(var g = 0; g < 8; g++)
                {
                    if((iogcsr & (1u << g)) == 0)
                    {
                        continue;
                    }
                    if(results[g] > maxCount)
                    {
                        overflow = true;
                        groupCount[g] = maxCount + 1;
                    }
                    else
                    {
                        groupCount[g] = results[g];
                        iogcsr |= 1u << (16 + g);
                    }
                }
                isr |= overflow ? 3u : 1u;
                Update();
            });
        }

        private void Update()
        {
            IRQ.Set((isr & ier & 3) != 0);
        }

        private readonly IMachine machine;
        private readonly uint[] counts = new uint[32];
        private readonly uint[] groupCount = new uint[8];
        private uint touchedMask;
        private uint cr, ier, isr, iohcr, ioascr, ioscr, ioccr, iogcsr;
        private int token;
    }
}
