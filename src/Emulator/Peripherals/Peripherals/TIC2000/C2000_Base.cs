//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;

namespace Antmicro.Renode.Peripherals.TIC2000
{
    /// <summary>What C2000 peripherals need from the system control: clocks, clock gates, power.</summary>
    public interface IC2000_System : IPeripheral
    {
        /// <summary>SYSCLKOUT (CPU clock) in Hz.</summary>
        ulong SysClk { get; }
        /// <summary>Low-speed peripheral clock (SCI, SPI, McBSP) in Hz.</summary>
        ulong LspClk { get; }
        /// <summary>OSCCLK in Hz (watchdog, CPU timer 2 options).</summary>
        ulong OscClk { get; }
        event Action ClockChanged;
        /// <summary>Peripheral clock enable: PCLKCR register number (0-3, up to 21 on the F28004x) and bit.</summary>
        bool ClockEnabled(int register, int bit);
        C2000_PowerMode PowerMode { get; }
        event Action<C2000_PowerMode> PowerChanged;
        /// <summary>ePWM time-base clocks run (PCLKCR0.TBCLKSYNC).</summary>
        bool TimeBaseSync { get; }
        event Action TimeBaseSyncChanged;
    }

    /// <summary>System control that detects a missing oscillator clock (NMI source).</summary>
    public interface IC2000_ClockFailSource : IPeripheral
    {
        event Action ClockFailed;
        /// <summary>The NMI watchdog resets the device (reset cause).</summary>
        void NmiWatchdogReset();
    }

    /// <summary>System control with software reset bits (SOFTPRESn, numbered like the clock gates).</summary>
    public interface IC2000_SoftReset : IPeripheral
    {
        event Action<int, int> SoftReset;
    }

    /// <summary>A GPIO block that reports pin changes and selects the XINT1-3 source pins.</summary>
    public interface IC2000_PinSource : IPeripheral
    {
        event Action<int, bool> PinChanged;
        /// <summary>Source pin of XINT<paramref name="n"/>+1.</summary>
        int XintSource(int n);
    }

    public enum C2000_PowerMode
    {
        Run,
        Idle,
        Standby,
        Halt
    }

    /// <summary>
    /// Base of the C2000 register blocks. The C28x bus maps word address a to byte address 2a,
    /// so word register n of a block is at byte offset 2n. 32-bit accesses are split into the
    /// low word (even) then the high word. Registers marked EALLOW-protected ignore writes while
    /// ST1.EALLOW is clear.
    /// </summary>
    public abstract class C2000_Peripheral : IWordPeripheral, IDoubleWordPeripheral, IKnownSize
    {
        protected C2000_Peripheral(IMachine machine, int words)
        {
            this.machine = machine;
            Size = 2L * words;
        }

        public long Size { get; }

        /// <summary>System control (clocks); optional.</summary>
        public IC2000_System System
        {
            get => system;
            set
            {
                system = value;
                if(system is IC2000_SoftReset resets)
                {
                    resets.SoftReset += (register, bit) =>
                    {
                        if(register == ClockRegister && bit == ClockBit)
                        {
                            Reset();
                        }
                    };
                }
                OnSystemConnected();
            }
        }

        /// <summary>Called when <see cref="System"/> is set (subscribe to clock changes here).</summary>
        protected virtual void OnSystemConnected()
        {
        }
        /// <summary>Clock gate of this block: PCLKCR register and bit; -1 for none.</summary>
        public int ClockRegister { get; set; } = -1;
        public int ClockBit { get; set; } = -1;

        public ushort ReadWord(long offset)
        {
            return Clocked ? Read((int)(offset >> 1)) : (ushort)0;
        }

        public void WriteWord(long offset, ushort value)
        {
            if(Clocked)
            {
                SyncTime(machine);      // what the write starts is timed from now, not from the last time the CPU reported its progress
                Write((int)(offset >> 1), value);
            }
        }

        public uint ReadDoubleWord(long offset)
        {
            if(!Clocked)
            {
                return 0;
            }
            var w = (int)(offset >> 1) & ~1;
            var lo = Read(w);
            var hi = Read(w + 1);
            return lo | ((uint)hi << 16);
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(!Clocked)
            {
                return;
            }
            SyncTime(machine);
            var w = (int)(offset >> 1) & ~1;
            Write32(w, value);
        }

        public abstract void Reset();

        protected abstract ushort Read(int word);
        protected abstract void Write(int word, ushort value);

        /// <summary>32-bit write at even word <paramref name="word"/> (default: low then high).</summary>
        protected virtual void Write32(int word, uint value)
        {
            Write(word, (ushort)value);
            Write(word + 1, (ushort)(value >> 16));
        }

        protected bool Clocked => System == null || ClockRegister < 0 || System.ClockEnabled(ClockRegister, ClockBit);

        /// <summary>ST1.EALLOW of the CPU (true when no CPU, e.g. in tests).</summary>
        protected bool Eallow
        {
            get
            {
                if(cpu == null)
                {
                    foreach(var c in machine.SystemBus.GetCPUs())
                    {
                        cpu = c as CPU.C2000;
                        if(cpu != null)
                        {
                            break;
                        }
                    }
                }
                return cpu == null || cpu.Eallow;
            }
        }

        protected ulong SysClk => System?.SysClk ?? defaultSysClk;
        protected ulong LspClk => System?.LspClk ?? defaultSysClk / 4;

        internal static void SyncTime(IMachine machine)
        {
            if(machine.SystemBus.TryGetCurrentCPU(out var c) && c is BaseCPU b && b.OnPossessedThread)
            {
                b.SyncTime();
            }
        }

        protected static bool Bit(uint value, int bit) => (value & (1u << bit)) != 0;

        protected readonly IMachine machine;
        private IC2000_System system;
        private CPU.C2000 cpu;
        private const ulong defaultSysClk = 90000000;
    }
}
