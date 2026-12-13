//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Utilities.Binding;

using Endianess = ELFSharp.ELF.Endianess;

namespace Antmicro.Renode.Peripherals.CPU
{
    /// <summary>
    /// Motorola CPU32 core of the 68300 microcontrollers (MC68331, MC68332, MC68336, MC68340...; cpuType "cpu32"), and with a
    /// cpuType "mcf..." a ColdFire V2 with ISA_A, MAC and hardware divide (MCF5206e).
    /// Instructions run in the cpu32_core interpreter (tlib architecture "m68k", big-endian), written from the CPU32
    /// Reference Manual: the 68020 user instruction set without bit fields, CAS, CALLM/RTM, PACK/UNPK, coprocessors and
    /// memory indirect addressing, plus TBLS/TBLU/TBLSN/TBLUN and LPSTOP.
    ///
    /// At reset the core reads the supervisor stack pointer and the PC from vectors 0 and 1 when it starts (after the
    /// memory is loaded); a PC set beforehand (an ELF entry, 'cpu PC') is kept.
    ///
    /// Interrupts: the system integration module calls <see cref="SetInterruptLevel"/> with the highest requested level
    /// (IRQ7 is edge triggered); the core takes a level above the SR mask and runs the acknowledge cycle through
    /// <see cref="InterruptAcknowledge"/>, which returns the vector number (or -1 for the autovector 24 + level).
    /// Not modelled: bus errors, the background debug mode (BGND and BKPT take the illegal instruction exception),
    /// function codes (accesses go to the system bus whatever the space; CPU space only for the acknowledge cycle).
    /// </summary>
    public partial class CPU32 : TranslationCPU
    {
        public CPU32(string cpuType, IMachine machine) : base(cpuType, machine, Endianess.BigEndian)
        {
        }

        public override string Architecture => "m68k";
        public override string GDBArchitecture => "m68k";
        public override string[] AllLLVMTriples => new[] { "m68k" };
        public override string LLVMModel => "M68020";
        public override string GetLLVMTriple(uint flags) => AllLLVMTriples[0];
        public override Endianess DisassemblyHexFormatting => Endianess.BigEndian;
        public override List<GDBFeatureDescriptor> GDBFeatures => new List<GDBFeatureDescriptor>();

        /// <summary>The interrupt request level 0..7 (the highest one requested).</summary>
        public void SetInterruptLevel(int level)
        {
            interruptLevel = level & 7;
            TlibCpu32SetIrqLevel(interruptLevel);
            // also through the IRQ line, so that a CPU in STOP/LPSTOP wakes up
            OnGPIO(0, interruptLevel > 0);
        }

        public int InterruptLevel => interruptLevel;

        /// <summary>The interrupt acknowledge cycle: level in, vector number out (-1: autovector).</summary>
        public Func<int, int> InterruptAcknowledge { get; set; }

        /// <summary>STOP (false) or LPSTOP (true) executed.</summary>
        public event Action<bool> Stopped;

        /// <summary>The RESET instruction drove the reset line: peripherals reset.</summary>
        public event Action ResetInstruction;

        public override void Reset()
        {
            base.Reset();
            interruptLevel = 0;
        }

        protected override Interrupt DecodeInterrupt(int number)
        {
            return Interrupt.Hard;
        }

        [Export]
        private void OnCpuHalted()
        {
        }

        [Export]
        private void OnStopped(int lowPower)
        {
            Stopped?.Invoke(lowPower != 0);
        }

        [Export]
        private int OnAcknowledge(int level)
        {
            var vector = InterruptAcknowledge?.Invoke(level) ?? -1;
            this.Log(LogLevel.Noisy, "Interrupt level {0} acknowledged, vector {1}", level, vector);
            return vector;
        }

        /// <summary>A ColdFire's MOVEC wrote a control register: number, value.</summary>
        public event Action<uint, uint> ControlRegisterWritten;

        [Export]
        private void OnControlRegister(uint register, uint value)
        {
            ControlRegisterWritten?.Invoke(register, value);
        }

        [Export]
        private void OnResetInstruction()
        {
            ResetInstruction?.Invoke();
        }

        private int interruptLevel;

#pragma warning disable 649
        [Import]
        private readonly Action<int> TlibCpu32SetIrqLevel;
#pragma warning restore 649
    }
}
