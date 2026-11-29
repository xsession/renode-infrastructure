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
    /// Renesas RL78 CPU (RL78-S2 core, as in the RL78/G13; cpuType "rl78-s2"). Instructions run in the rl78_core
    /// interpreter (tlib). The address space is 20 bits; the general registers (banks 0-3) are RAM at
    /// 0xFFEE0-0xFFEFF and SP, PSW, CS, ES, PMC and MEM the SFRs at 0xFFFF8-0xFFFFF: the core keeps both and serves
    /// instructions that address them (other bus masters do not see them).
    ///
    /// Interrupts come from an interrupt controller (Miscellaneous.RL78_InterruptController): it calls
    /// <see cref="RequestInterrupt"/> with the vector table address and priority level of its highest pending,
    /// unmasked request; the CPU takes it when PSW.IE is set and PSW.ISP lets the level through (ISP 3: every level;
    /// otherwise levels above ISP's), pushes PSW and PC, and tells the controller through <see cref="Acknowledged"/>.
    /// A request ends HALT even with IE clear. <see cref="MirrorStart"/>..<see cref="MirrorEnd"/> is the flash mirror.
    /// </summary>
    public partial class RL78 : TranslationCPU
    {
        public RL78(string cpuType, IMachine machine) : base(cpuType, machine, Endianess.LittleEndian)
        {
        }

        public override string Architecture => "rl78";
        public override string GDBArchitecture => "rl78";
        public override string[] AllLLVMTriples => new[] { "rl78" };
        public override string LLVMModel => "rl78";
        public override string GetLLVMTriple(uint flags) => AllLLVMTriples[0];
        public override Endianess DisassemblyHexFormatting => Endianess.LittleEndian;
        public override List<GDBFeatureDescriptor> GDBFeatures => new List<GDBFeatureDescriptor>();

        /// <summary>The interrupt controller's highest request: vector table address and level, or vector &lt; 0.</summary>
        public void RequestInterrupt(int vector, int level)
        {
            TlibRl78SetIrq(vector, level);
        }

        /// <summary>First address of the flash mirror (it reads flash at address - 0xF0000).</summary>
        public uint MirrorStart
        {
            get => mirrorStart;
            set
            {
                mirrorStart = value;
                TlibRl78SetMirror(mirrorStart, mirrorEnd);
            }
        }

        /// <summary>Last address of the flash mirror (0: no mirror).</summary>
        public uint MirrorEnd
        {
            get => mirrorEnd;
            set
            {
                mirrorEnd = value;
                TlibRl78SetMirror(mirrorStart, mirrorEnd);
            }
        }

        /// <summary>The CPU took the interrupt with this vector table address.</summary>
        public event Action<int> Acknowledged;

        /// <summary>HALT (false) or STOP (true) executed.</summary>
        public event Action<bool> Standby;

        public void WakeUp()
        {
            TlibClearWfi();
        }

        public override void Reset()
        {
            base.Reset();
            ResetFromVector();
        }

        /// <summary>Restart the core from the reset vector (the 16-bit address at 0), as after a reset.</summary>
        public void ResetFromVector()
        {
            uint vector = 0;
            if(machine.SystemBus.WhatIsAt(0, this) != null)
            {
                vector = machine.SystemBus.ReadWord(0, this);
            }
            TlibRl78Reset(vector);
            TlibRl78SetMirror(mirrorStart, mirrorEnd);
        }

        protected override Interrupt DecodeInterrupt(int number)
        {
            return Interrupt.Hard;
        }

        protected override string GetExceptionDescription(ulong exceptionIndex)
        {
            return exceptionIndex == 1 ? "Invalid instruction" : base.GetExceptionDescription(exceptionIndex);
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
        private readonly Action<int, int> TlibRl78SetIrq;
        [Import]
        private readonly Action<uint, uint> TlibRl78SetMirror;
        [Import]
        private readonly Action<uint> TlibRl78Reset;
#pragma warning restore 649

        private uint mirrorStart, mirrorEnd;
    }
}
