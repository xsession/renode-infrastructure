//
// Copyright (c) Antmicro, (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.IO;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Utilities;
using Antmicro.Renode.Utilities.Binding;

using Endianess = ELFSharp.ELF.Endianess;

namespace Antmicro.Renode.Peripherals.CPU
{
    /// <summary>
    /// TMS320C28x CPU with the FPU32 and VCU-I extensions (cpuType "tms320f28069"; "c28x" for
    /// the fixed-point core only, "c28x-fpu" without the VCU). Instructions run in the
    /// c28x_core interpreter (tlib).
    ///
    /// The C28x is word addressed: word address a is bus byte address 2a, so peripherals see
    /// their 16-bit registers at byte offsets 2 x (word offset). The PC register is the bus
    /// address; WPC is the architectural (word) program counter.
    ///
    /// Interrupts: GPIO inputs 0..13 are INT1..INT14, 14 DLOGINT, 15 RTOSINT (a rising edge
    /// latches the IFR bit), 16 NMI. When an interrupt is taken the CPU asks
    /// <see cref="VectorProvider"/> (the PIE) for the vector; without one it reads the vector
    /// table at 0x3FFFC0 (VMAP = 1) or 0x000000.
    /// </summary>
    [GPIO(NumberOfInputs = 17)]
    public partial class C2000 : TranslationCPU
    {
        public C2000(string cpuType, IMachine machine) : base(cpuType, machine, Endianess.LittleEndian)
        {
        }

        public override string Architecture => "c2000";
        public override string GDBArchitecture => "c2000";
        public override string[] AllLLVMTriples => new[] { "c2000" };
        public override string LLVMModel => "c2000";
        public override string GetLLVMTriple(uint flags) => AllLLVMTriples[0];
        public override Endianess DisassemblyHexFormatting => Endianess.LittleEndian;
        /// <summary>
        /// GDB register description (feature org.gnu.gdb.c28x.core), in register-index order. PC is the
        /// bus address (2 x the word PC), every other register is the architectural value; the c28x-elf
        /// GDB uses the same layout for OpenOCD through its proxy.
        /// </summary>
        public override List<GDBFeatureDescriptor> GDBFeatures
        {
            get
            {
                var core = new GDBFeatureDescriptor("org.gnu.gdb.c28x.core");
                for(var i = 0u; i < 8; i++)
                {
                    core.Registers.Add(new GDBRegisterDescriptor((uint)C2000Registers.XAR0 + i, 32, $"xar{i}", "uint32", "general"));
                }
                core.Registers.Add(new GDBRegisterDescriptor((uint)C2000Registers.ACC, 32, "acc", "uint32", "general"));
                core.Registers.Add(new GDBRegisterDescriptor((uint)C2000Registers.P, 32, "p", "uint32", "general"));
                core.Registers.Add(new GDBRegisterDescriptor((uint)C2000Registers.XT, 32, "xt", "uint32", "general"));
                core.Registers.Add(new GDBRegisterDescriptor((uint)C2000Registers.SP, 16, "sp", "uint16", "general"));
                core.Registers.Add(new GDBRegisterDescriptor((uint)C2000Registers.DP, 16, "dp", "uint16", "general"));
                core.Registers.Add(new GDBRegisterDescriptor((uint)C2000Registers.ST0, 16, "st0", "uint16", "general"));
                core.Registers.Add(new GDBRegisterDescriptor((uint)C2000Registers.ST1, 16, "st1", "uint16", "general"));
                core.Registers.Add(new GDBRegisterDescriptor((uint)C2000Registers.IER, 16, "ier", "uint16", "general"));
                core.Registers.Add(new GDBRegisterDescriptor((uint)C2000Registers.IFR, 16, "ifr", "uint16", "general"));
                core.Registers.Add(new GDBRegisterDescriptor((uint)C2000Registers.DBGIER, 16, "dbgier", "uint16", "general"));
                core.Registers.Add(new GDBRegisterDescriptor((uint)C2000Registers.PC, 32, "pc", "code_ptr", "general"));
                core.Registers.Add(new GDBRegisterDescriptor((uint)C2000Registers.RPC, 32, "rpc", "uint32", "general"));
                for(var i = 0u; i < 8; i++)
                {
                    core.Registers.Add(new GDBRegisterDescriptor((uint)C2000Registers.R0H + i, 32, $"r{i}h", "ieee_single", "float"));
                }
                core.Registers.Add(new GDBRegisterDescriptor((uint)C2000Registers.STF, 32, "stf", "uint32", "float"));
                core.Registers.Add(new GDBRegisterDescriptor((uint)C2000Registers.RB, 32, "rb", "uint32", "float"));
                return new List<GDBFeatureDescriptor> { core };
            }
        }

        /// <summary>Bus address of word address <paramref name="word"/>.</summary>
        public static ulong BusAddress(ulong word) => word << 1;

        /// <summary>Supplies interrupt vectors (vector number -> 22-bit address, or -1).</summary>
        public Func<int, long> VectorProvider { get; set; }

        /// <summary>ST1.EALLOW: protected registers are writable (or the override of another bus
        /// master, e.g. the CLA's MSTF.MEALLOW while it writes).</summary>
        public bool Eallow => EallowOverride ?? (TlibC2000GetSt1() & 0x40) != 0;

        /// <summary>Set by another bus master around its own accesses (null: the CPU's EALLOW).</summary>
        public bool? EallowOverride { get; set; }

        public uint StatusRegister1 => TlibC2000GetSt1();

        /// <summary>IDLE executed (the system control decides IDLE/STANDBY/HALT from LPMCR0).</summary>
        public event Action Idle;
        /// <summary>The CPU left IDLE.</summary>
        public event Action Woken;
        /// <summary>ESTOP0 (0) / ESTOP1 (1) executed.</summary>
        public event Action<int> EmulationStop;

        /// <summary>IACK #value executed (the CLA can take its tasks from it).</summary>
        public event Action<int> InterruptAcknowledged;

        /// <summary>Pause the emulation on ESTOP0 (software breakpoint); otherwise it is a no-op.</summary>
        public bool PauseOnEstop { get; set; }

        public override void OnGPIO(int number, bool value)
        {
            if(number < 0 || number > 16)
            {
                this.Log(LogLevel.Warning, "C2000: GPIO index {0} out of range", number);
                return;
            }
            lock(lineLock)
            {
                var old = (lines >> number) & 1;
                lines = value ? lines | (1u << number) : lines & ~(1u << number);
                if(value && old == 0)
                {
                    if(number == 16)
                    {
                        TlibC2000Nmi();
                    }
                    else
                    {
                        TlibC2000Raise(1u << number);
                    }
                }
            }
        }

        /// <summary>Latch interrupt flags directly (bit n-1 = INTn).</summary>
        public void RaiseInterrupts(uint ifrMask)
        {
            TlibC2000Raise(ifrMask);
        }

        public void WakeUp()
        {
            TlibClearWfi();
        }

        /// <summary>
        /// Load a TI C28x program (.out): ELF (EABI; program headers carry word addresses) or TI COFF
        /// (initialized sections; DSECT, NOLOAD and COPY sections are skipped). Data is written at
        /// 2 x word address and the PC set to the entry point (when <paramref name="setPc"/>). Only data
        /// within word addresses [<paramref name="minWord"/>, <paramref name="maxWord"/>] is loaded (e.g.
        /// the boot ROM image also describes register DSECTs).
        /// </summary>
        public void LoadTIProgram(ReadFilePath path, bool setPc = true, ulong minWord = 0, ulong maxWord = 0x3FFFFF)
        {
            var e = File.ReadAllBytes(path);
            if(e.Length >= 22 && e[0] == 0xC2 && e[1] == 0x00)
            {
                LoadTICoff(e, setPc, minWord, maxWord);
                return;
            }
            if(e.Length < 52 || e[0] != 0x7F || e[1] != (byte)'E' || e[2] != (byte)'L' || e[3] != (byte)'F')
            {
                throw new RecoverableException("neither an ELF nor a TI COFF file: " + (string)path);
            }
            uint Le32(int o) => (uint)(e[o] | (e[o + 1] << 8) | (e[o + 2] << 16) | (e[o + 3] << 24));
            int Le16(int o) => e[o] | (e[o + 1] << 8);
            var entry = Le32(24);
            var phoff = (int)Le32(28);
            var phnum = Le16(44);
            var sysbus = machine.SystemBus;
            for(var i = 0; i < phnum; i++)
            {
                var ph = phoff + 32 * i;
                if(Le32(ph) != 1)
                {
                    continue;
                }
                var off = (int)Le32(ph + 4);
                var paddr = Le32(ph + 12);
                var filesz = (int)Le32(ph + 16);
                if(filesz == 0 || paddr < minWord || paddr + (ulong)filesz / 2 - 1 > maxWord)
                {
                    continue;
                }
                var data = new byte[filesz];
                Array.Copy(e, off, data, 0, filesz);
                sysbus.WriteBytes(data, BusAddress(paddr), context: this);
            }
            if(setPc)
            {
                PC = (uint)BusAddress(entry);
            }
        }

        // TI COFF version 2 (SPRAAO8; cl2000 --abi=coffabi, the default of older projects): a 22-byte file
        // header, an optional header with the entry point, 48-byte section headers. C28x section sizes are
        // in 16-bit words; each word is stored as two bytes.
        private void LoadTICoff(byte[] e, bool setPc, ulong minWord, ulong maxWord)
        {
            uint Le32(int o) => (uint)(e[o] | (e[o + 1] << 8) | (e[o + 2] << 16) | (e[o + 3] << 24));
            int Le16(int o) => e[o] | (e[o + 1] << 8);
            var sections = Le16(2);
            var optSize = Le16(16);
            uint entry = optSize >= 28 ? Le32(22 + 16) : 0;
            var sysbus = machine.SystemBus;
            for(var i = 0; i < sections; i++)
            {
                var sh = 22 + optSize + 48 * i;
                if(sh + 48 > e.Length)
                {
                    break;
                }
                // s_paddr (+8) is the run address, s_vaddr (+12) the load address: sections that run from RAM
                // (.TI.ramfunc) load into flash and are copied by the program
                var paddr = Le32(sh + 12);
                var words = Le32(sh + 16);
                var raw = (int)Le32(sh + 20);
                var flags = Le32(sh + 40);
                // DSECT, NOLOAD, COPY, BSS: no data to place
                if(words == 0 || raw == 0 || (flags & 0x93) != 0 || paddr < minWord || paddr + words - 1 > maxWord)
                {
                    continue;
                }
                var length = (int)Math.Min(2 * words, (uint)(e.Length - raw));
                var data = new byte[length];
                Array.Copy(e, raw, data, 0, length);
                sysbus.WriteBytes(data, BusAddress(paddr), context: this);
            }
            if(setPc && entry != 0)
            {
                PC = (uint)BusAddress(entry);
            }
        }

        /// <summary>After a reset the C28x fetches the reset vector at 0x3FFFC0 (VMAP = 1).</summary>
        public override void Reset()
        {
            base.Reset();
            var vectorAddress = BusAddress(0x3FFFC0);
            if(machine.SystemBus.WhatIsAt(vectorAddress, this) != null)
            {
                var vector = machine.SystemBus.ReadDoubleWord(vectorAddress, this) & 0x3FFFFF;
                if(vector != 0)
                {
                    PC = (uint)BusAddress(vector);
                }
            }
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
            Idle?.Invoke();
        }

        [Export]
        private void OnCpuPowerDown()
        {
            Idle?.Invoke();
        }

        [Export]
        private void OnWake()
        {
            Woken?.Invoke();
        }

        [Export]
        private int GetVector(int vector)
        {
            var provider = VectorProvider;
            if(provider == null)
            {
                return -1;
            }
            var v = provider(vector);
            return v < 0 ? -1 : (int)(v & 0x3FFFFF);
        }

        [Export]
        private void OnEstop(int which)
        {
            this.Log(LogLevel.Info, "C2000: ESTOP{0} at 0x{1:X6}", which, (uint)GetRegister((int)C2000Registers.WPC));
            EmulationStop?.Invoke(which);
            if(PauseOnEstop && which == 0)
            {
                machine.PauseAndRequestEmulationPause();
            }
        }

        [Export]
        private void OnIack(int value)
        {
            InterruptAcknowledged?.Invoke(value);
        }

        [Export]
        private void OnResetRequest()
        {
            this.Log(LogLevel.Info, "C2000: RESET instruction");
            machine.RequestReset();
        }

#pragma warning disable 649
        [Import]
        private readonly Action<uint> TlibSetEntryPoint;
        [Import]
        private readonly Action TlibClearWfi;
        [Import]
        private readonly Action TlibSetWfi;
        [Import]
        private readonly Action<uint> TlibC2000Raise;
        [Import]
        private readonly Action TlibC2000Nmi;
        [Import]
        private readonly Func<uint> TlibC2000GetSt1;
#pragma warning restore 649

        private uint lines;
        private readonly object lineLock = new object();
    }
}
