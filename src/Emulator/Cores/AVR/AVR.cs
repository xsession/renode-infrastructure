//
// Copyright (c) Antmicro, (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Utilities.Binding;

using Endianess = ELFSharp.ELF.Endianess;

namespace Antmicro.Renode.Peripherals.CPU
{
    /// <summary>
    /// A peripheral whose interrupt flag the hardware clears when the CPU enters its vector (e.g. timer
    /// overflow, USART TX complete), or that must know when its vector was taken.
    /// </summary>
    public interface IAVRInterruptAcknowledge : IPeripheral
    {
        void InterruptAcknowledged(int vector);
    }

    /// <summary>
    /// 8-bit AVR CPU (classic megaAVR "AVRe/AVRe+" and megaAVR-0 "AVRxt"). Instructions run in the
    /// avr_core interpreter in tlib; cpuType selects the device (atmega328p, atmega32u4, atmega2560,
    /// atmega1280, atmega1284(p), atmega644(p), atmega324p, atmega164p, atmega16(a), atmega32(a), atmega8,
    /// atmega88, atmega48, atmega168, the 0-series atmega4809/4808/3209/3208/1609/1608/809/808, attiny85).
    ///
    /// Bus layout: program memory at 0x000000 (byte addresses; the PC is a byte address), data-space
    /// address a at 0x800000 + a. R0-R31, SREG, SP, RAMPZ and EIND are inside the CPU.
    ///
    /// Interrupts: GPIO input n is interrupt vector n (1 = INT0 on classic parts, NMI on AVRxt). The
    /// lowest-numbered active input is taken when SREG.I is set; then every peripheral implementing
    /// <see cref="IAVRInterruptAcknowledge"/> is told the vector. On AVRxt parts SREG.I is not cleared on
    /// entry; instead no other level-0 interrupt is taken until RETI (CPUINT.STATUS.LVL0EX).
    ///
    /// Timing: each instruction declares its AVR cycle count, so set <c>PerformanceInMips</c> to the clock
    /// frequency in MHz (16 for a 16 MHz Uno).
    /// </summary>
    [GPIO(NumberOfInputs = 128)]
    public partial class AVR : TranslationCPU
    {
        public AVR(string cpuType, IMachine machine)
            : base(cpuType, machine, Endianess.LittleEndian)
        {
            // the device table in tlib knows the core: AVRxt (megaAVR 0-series, tinyAVR 0/1/2-series), AVRrc
            // (ATtiny4/5/9/10/20/40/102/104) or classic
            var variant = TlibGetCoreVariant();
            if(variant == 0xFF)
            {
                throw new ConstructionException($"Unknown AVR device '{cpuType}'");
            }
            IsAVRxt = variant == 1;
            IsAVRrc = variant == 2;
            // SLPCTRL.CTRLA (AVRxt), SMCR (AVRrc: I/O 0x3A; classic: 0x53); parts that keep SE in MCUCR set
            // SleepControlAddress and SleepEnableMask in their platform
            sleepControlAddress = IsAVRxt ? 0x800050u : IsAVRrc ? 0x80003Au : 0x800053u;
            // A watchpoint hit halts the CPU from inside an instruction (a bus hook); ask tlib to leave the
            // translation block after that instruction, so the debugger sees the PC right after the access.
            Halted += _ =>
            {
                if(OnPossessedThread)
                {
                    TlibSetReturnRequest();
                }
            };
        }

        public const ulong DataBase = 0x800000;

        public override string Architecture     => "avr";
        public override string GDBArchitecture  => "avr";
        public override string[] AllLLVMTriples => new[] { "avr" };
        public override string LLVMModel        => "avr";
        public override string GetLLVMTriple(uint flags) => AllLLVMTriples[0];
        public override Endianess DisassemblyHexFormatting => Endianess.LittleEndian;

        public override List<GDBFeatureDescriptor> GDBFeatures =>
            new List<GDBFeatureDescriptor>();

        public bool IsAVRxt { get; }

        /// <summary>Reduced core (AVRrc): 16 registers, no OCD.</summary>
        public bool IsAVRrc { get; }

        /// <summary>AVRxt: a level-0 interrupt is executing (CPUINT.STATUS.LVL0EX).</summary>
        public bool Level0Executing => level0Executing;

        /// <summary>The vector being executed (AVRxt), or -1.</summary>
        public int ExecutingVector { get; private set; } = -1;

        /// <summary>
        /// Start of the application section (megaAVR 0-series BOOTEND fuse · 256, e.g. 0x200 on the Arduino Uno WiFi
        /// Rev2): the CPU starts there after a reset and takes its interrupt vectors from there.
        /// </summary>
        public uint ApplicationStart
        {
            get => applicationStart;
            set
            {
                applicationStart = value;
                TlibSetApplicationStart(value);
            }
        }

        /// <summary>
        /// Bus address of the register whose bit <see cref="SleepEnableMask"/> enables SLEEP: SMCR (0x800053) on
        /// classic parts, SLPCTRL.CTRLA (0x800050) on AVRxt. The older parts (ATmega16/32/8) keep SE in MCUCR.
        /// </summary>
        public ulong SleepControlAddress
        {
            get => sleepControlAddress;
            set => sleepControlAddress = value;
        }

        public byte SleepEnableMask { get; set; } = 1;

        /// <summary>Vector table at the start of the boot section (MCUCR.IVSEL) or at 0.</summary>
        public void SetVectorBase(uint byteAddress)
        {
            TlibSetVectorBase(byteAddress);
        }

        /// <summary>Raised when the CPU enters an interrupt vector.</summary>
        public event Action<int> InterruptEntered;
        public event Action WatchdogReset;
        /// <summary>SPM: byte address (Z with RAMPZ) and R1:R0.</summary>
        public event Action<uint, ushort> StoreProgramMemory;
        /// <summary>SLEEP with sleep enabled: the CPU stopped.</summary>
        public event Action Sleeping;
        public event Action Woken;

        public override void Reset()
        {
            base.Reset();
            lock(pending)
            {
                level0Executing = false;
                ExecutingVector = -1;
                Publish();
            }
        }

        public override void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= 128)
            {
                this.Log(LogLevel.Warning, "AVR: interrupt vector {0} out of range", number);
                return;
            }
            lock(pending)
            {
                if(value)
                {
                    pending.Add(number);
                }
                else
                {
                    pending.Remove(number);
                }
                Publish();
            }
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
            return exceptionIndex == 1 ? "Undefined opcode" : base.GetExceptionDescription(exceptionIndex);
        }

        // the lowest pending vector, held back on AVRxt while a level-0 interrupt executes
        private void Publish()
        {
            var best = pending.Count > 0 ? pending.Min : -1;
            if(IsAVRxt && level0Executing)
            {
                best = -1;
            }
            TlibSetPendingVector(best);
            base.OnGPIO(0, best > 0);
        }

        [Export]
        private void AcknowledgeInterrupt(int vector)
        {
            if(IsAVRxt)
            {
                lock(pending)
                {
                    level0Executing = true;
                    ExecutingVector = vector;
                    Publish();
                }
            }
            if(acknowledgers == null)
            {
                acknowledgers = machine.GetPeripheralsOfType<IAVRInterruptAcknowledge>().ToList();
            }
            foreach(var p in acknowledgers)
            {
                p.InterruptAcknowledged(vector);
            }
            InterruptEntered?.Invoke(vector);
        }

        [Export]
        private void AvrReti()
        {
            if(IsAVRxt)
            {
                lock(pending)
                {
                    level0Executing = false;
                    ExecutingVector = -1;
                    Publish();
                }
            }
        }

        [Export]
        private int AvrSleep()
        {
            var enabled = (machine.SystemBus.ReadByte(sleepControlAddress, this) & SleepEnableMask) != 0;
            if(enabled)
            {
                Sleeping?.Invoke();
            }
            return enabled ? 1 : 0;
        }

        [Export]
        private void AvrWake()
        {
            Woken?.Invoke();
        }

        [Export]
        private void AvrWdr()
        {
            WatchdogReset?.Invoke();
        }

        [Export]
        private void AvrSpm(uint address, uint data)
        {
            if(StoreProgramMemory != null)
            {
                StoreProgramMemory(address, (ushort)data);
            }
            else
            {
                this.Log(LogLevel.Warning, "AVR: SPM to 0x{0:X5} with no NVM controller", address);
            }
        }

        [Export]
        private void AvrUndefined(uint pc, uint opcode)
        {
            this.Log(LogLevel.Warning, "AVR: undefined opcode 0x{0:X4} at 0x{1:X5}, executed as NOP", opcode, pc);
        }

        [Export]
        private void OnCpuHalted()
        {
        }

        [Export]
        private void OnCpuPowerDown()
        {
        }

        private readonly SortedSet<int> pending = new SortedSet<int>();
        private ulong sleepControlAddress;
        private bool level0Executing;
        private uint applicationStart;
        private List<IAVRInterruptAcknowledge> acknowledgers;

#pragma warning disable 649
        [Import]
        private readonly Action<uint> TlibSetEntryPoint;

        [Import]
        private readonly Action TlibClearWfi;

        [Import]
        private readonly Action TlibSetWfi;

        [Import]
        private readonly Action<int> TlibSetPendingVector;

        [Import]
        private readonly Action<uint> TlibSetVectorBase;

        [Import]
        private readonly Action<uint> TlibSetApplicationStart;

        [Import]
        private readonly Func<uint> TlibGetCoreVariant;
#pragma warning restore 649
    }
}
