//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.CPU
{
    /// <summary>
    /// The 8051 family. Program memory is at 0, external data memory at 0x200000; the internal RAM is inside the core, and
    /// the special function registers are asked from the <c>MCS51.MCS51_System</c> at 0x300000 (+ 0x80 to 0xFF; at 0x300100 the
    /// port latches, for instructions that read, change and write back).
    /// </summary>
    public class MCS51 : Interp8CPU
    {
        public MCS51(string cpuType, IMachine machine, bool dualDataPointer = false)
            : base(cpuType, machine, ("A", 8), ("B", 8), ("PSW", 8), ("SP", 8), ("DPTR", 16), ("PC", 32))
        {
            SetOption(0, dualDataPointer ? 1u : 0);
        }

        public override string Architecture => "mcs51";
    }
}
