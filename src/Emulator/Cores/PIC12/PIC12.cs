//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.CPU
{
    /// <summary>A PIC16 core with <see cref="Trace"/>, which records and plots what a small program does.</summary>
    public class PIC12 : PIC16
    {
        public PIC12(string cpuType, IMachine machine, string core = "midrange", uint words = 1024) : base(cpuType, machine, core, words)
        {
            Trace = new Pic12Trace(this, machine);
            machine.MachineReset += Trace.OnMachineReset;
        }

        /// <summary>
        /// Use it from a script: <c>cpu.Trace.Start(...)</c>, <c>emulation RunFor "..."</c>, <c>cpu.Trace.Stop()</c>,
        /// <c>cpu.Trace.WriteCsv("out")</c>, <c>cpu.Trace.WritePng("out/viz.png")</c>.
        /// </summary>
        public Pic12Trace Trace { get; }
    }
}
