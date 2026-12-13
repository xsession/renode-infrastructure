//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Utilities.Binding;

using Endianess = ELFSharp.ELF.Endianess;

namespace Antmicro.Renode.Peripherals.CPU
{
    /// <summary>
    /// The common side of the small 8-bit cores (PIC, 8051, STM8), whose instructions run in an interpreter in tlib
    /// (tlib/include/interp8). A platform sets no PerformanceInMips: the chip's clock model sets
    /// <see cref="CyclesPerSecond"/>, also while the program runs, and virtual time follows the core's cycle counts.
    /// The chip's interrupt logic calls <see cref="SetInterrupt"/>.
    /// </summary>
    [GPIO(NumberOfInputs = 1)]
    public abstract class Interp8CPU : TranslationCPU
    {
        protected Interp8CPU(string cpuType, IMachine machine, params (string Name, int Width)[] registers)
            : base(cpuType, machine, Endianess.LittleEndian)
        {
            mapping = registers.Select((r, i) => new CPURegister(i, r.Width, isGeneral: r.Name != "PC", isReadonly: false, aliases: new[] { r.Name }))
                .ToDictionary(r => r.Index);
            pcIndex = Array.FindIndex(registers, r => r.Name == "PC");
            // a bus hook (watchpoint) that stops the CPU inside an instruction: leave the block after it
            Halted += _ =>
            {
                if(OnPossessedThread)
                {
                    TlibSetReturnRequest();
                }
            };
        }

        public override string GDBArchitecture => Architecture;

        public override string[] AllLLVMTriples => new[] { Architecture };

        public override string LLVMModel => Architecture;

        public override string GetLLVMTriple(uint flags) => Architecture;

        public override Endianess DisassemblyHexFormatting => Endianess.LittleEndian;

        public override List<GDBFeatureDescriptor> GDBFeatures => new List<GDBFeatureDescriptor>();

        /// <summary>How many of its own cycles (as its data sheet counts them) the core runs in a second.</summary>
        public double CyclesPerSecond
        {
            get => cyclesPerSecond;
            set
            {
                cyclesPerSecond = value;
                TlibSetTicksPerCycle((uint)Math.Min(uint.MaxValue, Math.Max(1, PerformanceInMips * 1e6 * 65536 / value)));
            }
        }

        /// <summary>The core entered an interrupt.</summary>
        public event Action<int> InterruptEntered;

        /// <summary>Events of the core: see the EV_ constants of its interpreter.</summary>
        public event Action<uint> CoreEvent;

        /// <summary>The program is about to run (again): read configuration words here.</summary>
        public event Action Starting;

        public event Action WasReset;

        /// <summary>
        /// The interrupt to take as soon as the core allows it (-1: none), and whether an interrupt is there that ends
        /// a sleep, also when it is not taken.
        /// </summary>
        public void SetInterrupt(int vector, uint level, bool wakes)
        {
            TlibSetPendingVector(vector, level);
            if(wakes != wakeLine)
            {
                wakeLine = wakes;
                base.OnGPIO(0, wakes);
            }
        }

        /// <summary>Stop after this instruction, until an interrupt (chips that sleep by writing a register).</summary>
        public void RequestSleep()
        {
            TlibRequestSleep();
        }

        /// <summary>Memory and registers inside the core, by data address, without side effects.</summary>
        public uint Peek(uint address) => TlibPeek(address);

        public void Poke(uint address, uint value) => TlibPoke(address, value);

        public void SetOption(uint key, uint value) => TlibSetOption(key, value);

        protected override void OnLeavingResetState()
        {
            base.OnLeavingResetState();
            Starting?.Invoke();
        }

        public override void Reset()
        {
            base.Reset();
            wakeLine = false;
            if(cyclesPerSecond > 0)
            {
                CyclesPerSecond = cyclesPerSecond;
            }
            WasReset?.Invoke();
        }

        public override void OnGPIO(int number, bool value)
        {
            this.Log(LogLevel.Warning, "Interrupts of this core come from the chip's own interrupt logic, not from input {0}", number);
        }

        public override void SetRegister(int register, RegisterValue value)
        {
            if(!mapping.TryGetValue(register, out var r))
            {
                throw new RecoverableException($"Wrong register index: {register}");
            }
            SetRegisterValue32(r.Index, checked((uint)value));
        }

        public override RegisterValue GetRegister(int register)
        {
            if(!mapping.TryGetValue(register, out var r))
            {
                throw new RecoverableException($"Wrong register index: {register}");
            }
            return RegisterValue.Create(GetRegisterValue32(r.Index), (uint)r.Width);
        }

        public override IEnumerable<CPURegister> GetRegisters()
        {
            return mapping.Values.OrderBy(x => x.Index);
        }

        [Register]
        public override RegisterValue PC
        {
            get => GetRegisterValue32(pcIndex);
            set => SetRegisterValue32(pcIndex, value);
        }

        protected override void InitializeRegisters()
        {
        }

        protected override Interrupt DecodeInterrupt(int number)
        {
            if(number == 0)
            {
                return Interrupt.Hard;
            }
            throw InvalidInterruptNumberException;
        }

        [Export]
        private void AcknowledgeInterrupt(int vector)
        {
            InterruptEntered?.Invoke(vector);
        }

        [Export]
        private void OnCpuPowerDown()
        {
        }

        [Export]
        private void OnCoreEvent(uint events)
        {
            CoreEvent?.Invoke(events);
        }

        [Export]
        private void OnUndefined(uint pc, uint opcode)
        {
            this.Log(LogLevel.Warning, "Undefined instruction 0x{0:X} at 0x{1:X}, executed as NOP", opcode, pc);
        }

        private readonly Dictionary<int, CPURegister> mapping;
        private readonly int pcIndex;
        private double cyclesPerSecond;
        private bool wakeLine;

#pragma warning disable 649
        [Import(Name = "tlib_set_register_value_32")]
        protected Action<int, uint> SetRegisterValue32;

        [Import(Name = "tlib_get_register_value_32")]
        protected Func<int, uint> GetRegisterValue32;

        [Import]
        private readonly Action<int, uint> TlibSetPendingVector;

        [Import]
        private readonly Action<uint> TlibSetTicksPerCycle;

        [Import]
        private readonly Action TlibRequestSleep;

        [Import]
        private readonly Func<uint, uint> TlibPeek;

        [Import]
        private readonly Action<uint, uint> TlibPoke;

        [Import]
        private readonly Action<uint, uint> TlibSetOption;
#pragma warning restore 649
    }
}
