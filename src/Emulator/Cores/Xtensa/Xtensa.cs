//
// Copyright (c) 2010-2026 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Peripherals.UART;
using Antmicro.Renode.Utilities.Binding;

using Endianess = ELFSharp.ELF.Endianess;

namespace Antmicro.Renode.Peripherals.CPU
{
    public partial class Xtensa : TranslationCPU, IRegisterablePeripheral<SemihostingUart, NullRegistrationPoint>
    {
        public Xtensa(string cpuType, IMachine machine, uint cpuId = 0, ulong frequency = 10000000)
                : base(cpuId, cpuType, machine, Endianess.LittleEndian)
        {
            innerTimers = new ComparingTimer[InnerTimersCount];
            for(var i = 0; i < innerTimers.Length; i++)
            {
                var j = i;
                innerTimers[i] = new ComparingTimer(machine.ClockSource, frequency, this, "", enabled: true, eventEnabled: true);
                innerTimers[i].CompareReached += () => HandleCompareReached(j);
            }
            Reset();
        }

        public override void OnGPIO(int number, bool value)
        {
            TlibSetIrqPendingBit((uint)number, value ? 1u : 0u);
            // The core keeps the state of every interrupt line in INTSET and works out from it, PS and INTENABLE
            // whether to interrupt. A line going low must therefore not withdraw the CPU's interrupt request
            // (another line may still be pending): always ask the core to re-check instead.
            base.OnGPIO(number, true);
        }

        public void Register(SemihostingUart peripheral, NullRegistrationPoint registrationPoint)
        {
            if(semihostingUart != null)
            {
                throw new RegistrationException("A semihosting uart is already registered.");
            }
            semihostingUart = peripheral;
            machine.RegisterAsAChildOf(this, peripheral, registrationPoint);
        }

        public override void Reset()
        {
            base.Reset();
            ShouldEnterDebugMode = true;
            timeCacheValid = false;
            ApplyProcessorId();
        }

        /// <summary>Reads of CCOUNT use the timer value cached at the last time sync plus the instructions executed
        /// since, instead of a full time sync per read (much faster when several cores poll CCOUNT; the ESP32 sets it).
        /// Off: every read syncs time.</summary>
        public bool FastCycleCounter { get; set; }

        /// <summary>Value of the PRID special register (the ESP32 uses 0xCDCD for its PRO CPU and 0xABAB for its APP CPU).</summary>
        public uint ProcessorId
        {
            get => processorId;
            set
            {
                processorId = value;
                ApplyProcessorId();
            }
        }

        public void Unregister(SemihostingUart peripheral)
        {
            semihostingUart = null;
            machine.UnregisterAsAChildOf(this, peripheral);
        }

        /// <summary>Divider between the frequency the core was built with and its cycle counter (CCOUNT) and
        /// CCOMPARE timers, for parts that switch their CPU clock at run time (the ESP8266's 80/160 MHz).</summary>
        public ulong CycleCounterDivider
        {
            get => innerTimers[0].Divider;
            set
            {
                foreach(var t in innerTimers)
                {
                    t.Divider = value;
                }
                timeCacheValid = false;
            }
        }

        /// <summary>The translation library schedules CCOMPARE in units 1000 times those it counts CCOUNT in;
        /// a platform whose cycle timer runs in the units CCOUNT uses (ESP8266: ns) sets this to 1000 so both agree.
        /// 1 keeps the original behaviour.</summary>
        public ulong CompareTimeScale { get; set; } = 1;

        public override string GetLLVMTriple(uint flags) => AllLLVMTriples[0];

        public override string Architecture { get { return "xtensa"; } }

        public override ExecutionMode ExecutionMode
        {
            get
            {
                return base.ExecutionMode;
            }

            set
            {
                base.ExecutionMode = value;
                TlibSetSingleStep(IsSingleStepMode ? 1u : 0u);
            }
        }

        public override string GDBArchitecture { get { return "xtensa"; } }

        public override List<GDBFeatureDescriptor> GDBFeatures => new List<GDBFeatureDescriptor>();

        public override string[] AllLLVMTriples => new[] { "xtensa" };

        public override string LLVMModel => Model == "sample_controller" ? "mocked-sample-controller" : Model;

        public override Endianess DisassemblyHexFormatting => Endianess.BigEndian;

        protected override Interrupt DecodeInterrupt(int number)
        {
            return Interrupt.Hard;
        }

        [Export]
        /* AKA SIMCALL. After the simcall: "a return code will be stored to a2 and an error number to a3." */
        private void DoSemihosting()
        {
            uint op = A[2];

            switch((XtensaSimcallOperation)op)
            {
            case XtensaSimcallOperation.Write:
                uint fd = A[3];
                uint vaddr = A[4];
                uint len = A[5];
                this.Log(LogLevel.Debug, "WRITE SIMCALL: fd={0}; vaddr=0x{1:X}; len={2}", fd, vaddr, len);

                if(semihostingUart == null)
                {
                    this.Log(LogLevel.Warning, "WRITE SIMCALL: Semihosting UART not available!");
                    break;
                }
                if(fd != 1 && fd != 2)
                {
                    this.Log(LogLevel.Warning, "WRITE SIMCALL: Only writing to fd=1 or fd=2 is supported!", fd);
                    break;
                }

                var buf = Bus.ReadBytes(vaddr, (int)len);
                var bufString = System.Text.Encoding.ASCII.GetString(buf);
                using(ObtainGenericPauseGuard())
                {
                    semihostingUart.SemihostingWriteString(bufString);
                }

                A[2] = bufString.Length;
                A[3] = 0; // errno
                return;
            default:
                var opType = typeof(XtensaSimcallOperation);
                this.Log(LogLevel.Warning, "Unimplemented simcall op={0} ({1})!", op,
                    Enum.IsDefined(opType, op) ? Enum.GetName(opType, op) : "UNKNOWN");
                break;
            }
            A[2] = uint.MaxValue;
            A[3] = 88; // ENOSYS
        }

        [Export]
        private ulong GetCPUTime()
        {
            if(!FastCycleCounter)
            {
                SyncTime();
                return innerTimers[0].Value;
            }
            // Firmware polls CCOUNT in tight loops (delays); a full time sync per read is very slow with several
            // cores, so add the instructions executed since the last sync to the timer value instead.
            // The timer value only moves at time syncs, and reading it takes the clock source's lock (contended when
            // several cores poll CCOUNT), so it is cached until this core's time handle advances or the pending
            // instruction count drops (a sync happened), and refreshed every 64 reads in any case.
            var pending = TlibPeekExecutedInstructions();
            var elapsed = TimeHandle?.TotalElapsedTime.Ticks ?? 0;
            if(!timeCacheValid || pending < lastPending || elapsed != cachedElapsed || ++timeCacheReads >= 64)
            {
                cachedElapsed = elapsed;
                cachedTimerValue = innerTimers[0].Value;
                cachedDivider = Math.Max(1UL, innerTimers[0].Divider);
                timeCacheReads = 0;
                timeCacheValid = true;
            }
            lastPending = pending;
            var mips = Math.Max(1u, PerformanceInMips);
            return cachedTimerValue + pending * 1000 / mips / cachedDivider;
        }

        private void HandleCompareReached(int id)
        {
            // CCOMPARE0..2 interrupt numbers of the core configuration (sample_controller by default)
            var intMap = Model == "esp32" || Model == "esp32s2" || Model == "esp32s3" || Model == "esp8266"
                ? new uint[] { 6, 15, 16 }
                : new uint[] { 6, 10, 13 };

            // this is a mapping for baytrail
            // var intMap = new uint[] { 1, 5, 7 };
            // through OnGPIO so the core is also asked to take the interrupt (setting INTSET alone waits until
            // the program happens to run an instruction that re-checks interrupts)
            OnGPIO((int)intMap[id], true);
        }

        [Export]
        private void TimerMod(uint id, ulong value)
        {
            if(id >= InnerTimersCount)
            {
                throw new Exception($"Unsupported compare #{id}");
            }

            if(CompareTimeScale > 1)
            {
                var now = innerTimers[id].Value;
                value = value > now ? now + (value - now) / CompareTimeScale : value;
            }
            innerTimers[id].Compare = value;
        }

        private void ApplyProcessorId()
        {
            if(processorId != 0)
            {
                SetRegisterValue32((int)XtensaRegisters.PRID, processorId);
            }
        }

        private uint processorId;
        private bool timeCacheValid;
        private ulong cachedTimerValue;
        private ulong cachedDivider = 1;
        private ulong lastPending;
        private ulong cachedElapsed;
        private int timeCacheReads;
        private SemihostingUart semihostingUart = null;

#pragma warning disable 649
        // 649:  Field '...' is never assigned to, and will always have its default value null
        [Import]
        private readonly Action<uint, uint> TlibSetIrqPendingBit;

        [Import]
        private readonly Action<uint> TlibSetSingleStep;

        [Import]
        private readonly Func<ulong> TlibPeekExecutedInstructions;
#pragma warning restore 649

        private readonly ComparingTimer[] innerTimers;

        private const int InnerTimersCount = 3;

        private enum XtensaSimcallOperation : uint
        {
            Exit = 1,
            Read = 3,
            Write = 4,
            Open = 5,
            Close = 6,
            Lseek = 19,
            SelectOne = 29,
            ReadArgc = 1000,
            ReadArgvSize = 1001,
            ReadArgv = 1002,
            Memset = 1004,
        }
    }
}