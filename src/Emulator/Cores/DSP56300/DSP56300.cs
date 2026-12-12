//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Utilities.Binding;

using Endianess = ELFSharp.ELF.Endianess;

namespace Antmicro.Renode.Peripherals.CPU
{
    /// <summary>
    /// Motorola/Freescale DSP56300 family core (DSP56301/303/311/321/362/367...; cpuType "dsp56300"). Instructions run
    /// in the dsp563_core interpreter (tlib), written from the DSP56300 Family Manual.
    ///
    /// The core has three 24-bit word memory spaces. On the system bus every word takes 4 bytes (bits 23-0 of a
    /// little-endian 32-bit access): P:a is at a * 4, X:a at 0x04000000 + a * 4 and Y:a at 0x08000000 + a * 4, so the
    /// on-chip peripherals at X:$FFFF80-$FFFFFF are at 0x07FFFE00-0x07FFFFFF (<see cref="BusAddress"/>). PC is the bus
    /// address of the next instruction; WPC is the P word address.
    ///
    /// Interrupts come from an interrupt controller (Miscellaneous.DSP56300_InterruptController): it calls
    /// <see cref="RequestInterrupt"/> with the vector offset from VBA (in words) and the priority level of its highest
    /// pending request; the core takes it when the level is at least the SR mask I1:I0 (level 3 always), runs the two
    /// vector words (a JSR among them makes a long interrupt) and reports it through <see cref="Acknowledged"/>.
    /// Illegal instructions, TRAP and stack errors are the core's own level-3 interrupts (VBA + $04, $08, $02).
    /// </summary>
    public partial class DSP56300 : TranslationCPU
    {
        public DSP56300(string cpuType, IMachine machine) : base(cpuType, machine, Endianess.LittleEndian)
        {
        }

        public override string Architecture => "dsp56300";
        public override string GDBArchitecture => "dsp56300";
        public override string[] AllLLVMTriples => new[] { "dsp56300" };
        public override string LLVMModel => "dsp56300";
        public override string GetLLVMTriple(uint flags) => AllLLVMTriples[0];
        public override Endianess DisassemblyHexFormatting => Endianess.LittleEndian;
        public override List<GDBFeatureDescriptor> GDBFeatures => new List<GDBFeatureDescriptor>();

        /// <summary>Memory space of a DSP56300 address.</summary>
        public enum Space
        {
            P = 0,
            X = 1,
            Y = 2,
        }

        /// <summary>System bus address of word <paramref name="address"/> of <paramref name="space"/>.</summary>
        public static ulong BusAddress(Space space, uint address)
        {
            return ((ulong)space << 26) | ((ulong)(address & 0xFFFFFF) << 2);
        }

        /// <summary>The interrupt controller's highest request: vector offset from VBA (words) and level, or vector &lt; 0.</summary>
        public void RequestInterrupt(int vector, int level)
        {
            TlibDsp563SetIrq(vector, level);
            // also through the IRQ line, so that a CPU waiting in WAIT/STOP wakes up
            OnGPIO(0, vector >= 0);
        }

        /// <summary>The CPU took the interrupt with this vector offset.</summary>
        public event Action<int> Acknowledged;

        /// <summary>WAIT (false) or STOP (true) executed.</summary>
        public event Action<bool> Standby;

        public void WakeUp()
        {
            TlibClearWfi();
        }

        /// <summary>Reset entry point (P word address): $FF0000 for boot ROM parts in their usual mode, or 0.</summary>
        public uint ResetAddress { get; set; }

        public override void Reset()
        {
            base.Reset();
            TlibDsp563Reset(ResetAddress);
        }

        /// <summary>Restart the core at P:<paramref name="address"/> with its registers in their reset state.</summary>
        public void ResetAt(uint address)
        {
            TlibDsp563Reset(address);
        }

        protected override Interrupt DecodeInterrupt(int number)
        {
            return Interrupt.Hard;
        }

        protected override string GetExceptionDescription(ulong exceptionIndex)
        {
            return exceptionIndex == 1 ? "Illegal instruction" : base.GetExceptionDescription(exceptionIndex);
        }

        [Export]
        private void OnCpuHalted()
        {
        }

        [Export]
        private void OnStandby(int stop)
        {
            Standby?.Invoke(stop != 0);
        }

        [Export]
        private void OnAcknowledge(int vector)
        {
            Acknowledged?.Invoke(vector);
        }

#pragma warning disable 649
        [Import]
        private readonly Action TlibClearWfi;
        [Import]
        private readonly Action<int, int> TlibDsp563SetIrq;
        [Import]
        private readonly Action<uint> TlibDsp563Reset;
#pragma warning restore 649
    }
}
