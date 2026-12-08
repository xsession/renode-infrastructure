//
// Copyright (c) Antmicro, (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Utilities.Binding;
using Antmicro.Renode.Utilities.GDB;

using Endianess = ELFSharp.ELF.Endianess;

namespace Antmicro.Renode.Peripherals.CPU
{
    /// <summary>
    /// dsPIC30F / dsPIC33F CPU. Instructions run in the dspic30_core interpreter (tlib).
    ///
    /// Bus layout: data space at 0x0000-0xFFFF; program word at ISA address a at
    /// <see cref="ProgramBase"/> + 2*a (4 bytes: 24-bit instruction + phantom byte, the byte
    /// layout of XC16 HEX files). The core registers 0x0000-0x0053 and INTCON1 (0x0080) are
    /// inside the CPU. Interrupts: the interrupt controller calls <see cref="SetPendingInterrupt"/>
    /// with its best pending, enabled source and drives GPIO 0 while one exists.
    /// </summary>
    [GPIO(NumberOfInputs = 1)]
    public partial class dsPIC33 : TranslationCPU, IGdbMemoryView
    {
        public dsPIC33(string cpuType, IMachine machine)
            : base(cpuType, machine, Endianess.LittleEndian)
        {
        }

        public const ulong ProgramBase = 0x01000000;

        public static ulong ProgramAddress(ulong isaAddress) => ProgramBase + 2 * isaAddress;

        public override string Architecture     => "dspic33";
        public override string GDBArchitecture  => "dspic33";
        public override string[] AllLLVMTriples => new[] { "dspic33" };
        public override string LLVMModel        => "dspic33";
        public override string GetLLVMTriple(uint flags) => AllLLVMTriples[0];
        public override Endianess DisassemblyHexFormatting => Endianess.LittleEndian;

        public override List<GDBFeatureDescriptor> GDBFeatures =>
            new List<GDBFeatureDescriptor>();

        /// <summary>Publish the highest-priority pending, enabled interrupt (irq = IVT entry - 8), or irq &lt; 0.</summary>
        public void SetPendingInterrupt(int irq, int priority)
        {
            TlibSetPendingInterrupt(irq, priority);
        }

        public void SetAlternateVectorTable(bool enabled)
        {
            TlibSetAltivt(enabled ? 1 : 0);
        }

        public int CpuPriority => TlibGetCpuPriority();

        /// <summary>
        /// GDB sees data space as the CPU does: the core registers mapped at 0x0000-0x0053 (and
        /// INTCON1) live inside the CPU, and with PSV on an address from 0x8000 reads the low 16
        /// bits of a program word.
        /// </summary>
        public bool TryReadForGdb(ulong address, out byte value)
        {
            value = 0;
            if(address > 0xFFFF)
            {
                return false;
            }
            var word = TlibDebugReadCore16((uint)address & ~1u);
            if(word >= 0)
            {
                value = (byte)((address & 1) != 0 ? word >> 8 : word);
                return true;
            }
            var isa = TlibDebugPsvAddress((uint)address);
            if(isa < 0)
            {
                return false;
            }
            var programAddress = ProgramAddress((ulong)isa) + (address & 1);
            if(machine.SystemBus.WhatIsAt(programAddress, context: this) == null)
            {
                return false;
            }
            value = machine.SystemBus.ReadByte(programAddress, context: this);
            return true;
        }

        public bool TryWriteForGdb(ulong address, byte value)
        {
            if(address > 0xFFFF)
            {
                return false;
            }
            var even = (uint)address & ~1u;
            var word = TlibDebugReadCore16(even);
            if(word < 0)
            {
                return false;
            }
            var updated = (address & 1) != 0 ? (word & 0x00FF) | (value << 8) : (word & 0xFF00) | value;
            return TlibDebugWriteCore16(even, (uint)updated) != 0;
        }

        /// <summary>Request hardware trap n (1 oscillator fail, 2 address error, 3 stack error, 4 math error).</summary>
        public void RaiseTrap(int n)
        {
            TlibRaiseTrap(n);
        }

        /// <summary>Leave Sleep/Idle without vectoring (e.g. a watchdog timeout).</summary>
        public void WakeUp()
        {
            TlibClearWfi();
        }

        /// <summary>RESET instruction (0), illegal opcode (1) or trap conflict (2); the reset controller resets the machine.</summary>
        public event Action<int> ResetRequested;
        public event Action ClearWatchdog;
        /// <summary>Table write: ISA address, value, flags (bit 0 TBLWTH, bit 1 byte).</summary>
        public event Action<uint, uint, int> TableWrite;
        /// <summary>PWRSAV: true for Sleep, false for Idle.</summary>
        public event Action<bool> PowerSave;
        /// <summary>The CPU left Sleep/Idle (interrupt or wake-up).</summary>
        public event Action Woken;

        public override void OnGPIO(int number, bool value)
        {
            if(number != 0)
            {
                this.Log(LogLevel.Warning, "dsPIC: GPIO index {0} out of range", number);
                return;
            }
            base.OnGPIO(number, value);
        }

        protected override Interrupt DecodeInterrupt(int number)
        {
            if(number == 0)
            {
                return Interrupt.Hard;
            }
            throw InvalidInterruptNumberException;
        }

        protected override string GetExceptionDescription(ulong exceptionIndex)
        {
            return ExceptionDescriptionsMap.TryGetValue(exceptionIndex, out var result)
                ? result
                : base.GetExceptionDescription(exceptionIndex);
        }

        [Export]
        private void OnCpuHalted()
        {
            PowerSave?.Invoke(false);
        }

        [Export]
        private void OnCpuPowerDown()
        {
            PowerSave?.Invoke(true);
        }

        [Export]
        private void OnWake()
        {
            Woken?.Invoke();
        }

        [Export]
        private void OnResetRequest(int reason)
        {
            this.Log(LogLevel.Info, "dsPIC: reset requested ({0})", reason == 0 ? "RESET instruction" : reason == 1 ? "illegal opcode" : "trap conflict");
            if(ResetRequested != null)
            {
                ResetRequested(reason);
            }
            else
            {
                machine.RequestReset();
            }
        }

        [Export]
        private void OnClearWatchdog()
        {
            ClearWatchdog?.Invoke();
        }

        [Export]
        private void OnTableWrite(uint address, uint value, int flags)
        {
            if(TableWrite != null)
            {
                TableWrite(address, value, flags);
            }
            else
            {
                this.Log(LogLevel.Warning, "dsPIC: table write 0x{0:X4} to 0x{1:X6} with no NVM controller", value, address);
            }
        }

#pragma warning disable 649
        [Import]
        private readonly Action<uint> TlibSetEntryPoint;

        [Import]
        private readonly Action TlibClearWfi;

        [Import]
        private readonly Action TlibSetWfi;

        [Import]
        private readonly Action<int, int> TlibSetPendingInterrupt;

        [Import]
        private readonly Action<int> TlibSetAltivt;

        [Import]
        private readonly Func<int> TlibGetCpuPriority;

        [Import]
        private readonly Action<int> TlibRaiseTrap;

        [Import]
        private readonly Func<uint, int> TlibDebugReadCore16;

        [Import]
        private readonly Func<uint, uint, int> TlibDebugWriteCore16;

        [Import]
        private readonly Func<uint, int> TlibDebugPsvAddress;
#pragma warning restore 649

        private readonly Dictionary<ulong, string> ExceptionDescriptionsMap =
            new Dictionary<ulong, string>
        {
            { 1, "Illegal opcode" },
            { 2, "BREAK" },
        };
    }
}
