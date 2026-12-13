//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Timers
{
    /// <summary>
    /// System timer of the Nuclei RISC-V cores (GD32VF103): mtime at 0x0, mtimecmp at 0x8, mstop at 0xFF8, msip at 0xFFC.
    /// TimerIRQ is asserted while mtime is at or above mtimecmp; SoftwareIRQ follows msip.
    /// </summary>
    public class Nuclei_SysTimer : IDoubleWordPeripheral, IKnownSize
    {
        public Nuclei_SysTimer(IMachine machine, ulong frequency)
        {
            this.machine = machine;
            TimerIRQ = new GPIO();
            SoftwareIRQ = new GPIO();
            timer = new ComparingTimer(machine.ClockSource, frequency, this, "mtime", enabled: true, workMode: WorkMode.Periodic,
                eventEnabled: true);
            timer.CompareReached += Update;
        }

        public void Reset()
        {
            timer.Reset();
            stopped = false;
            SoftwareIRQ.Unset();
            Update();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x0: return (uint)Now;
            case 0x4: return (uint)(Now >> 32);
            case 0x8: return (uint)timer.Compare;
            case 0xC: return (uint)(timer.Compare >> 32);
            case 0xFF8: return stopped ? 1u : 0;
            case 0xFFC: return SoftwareIRQ.IsSet ? 1u : 0;
            }
            this.LogUnhandledRead(offset);
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x0: timer.Value = (Now & High) | value; break;
            case 0x4: timer.Value = (Now & Low) | ((ulong)value << 32); break;
            case 0x8: timer.Compare = (timer.Compare & High) | value; break;
            case 0xC: timer.Compare = (timer.Compare & Low) | ((ulong)value << 32); break;
            case 0xFF8:
                stopped = (value & 1) != 0;
                timer.Enabled = !stopped;
                break;
            case 0xFFC: SoftwareIRQ.Set((value & 1) != 0); break;
            default: this.LogUnhandledWrite(offset, value); return;
            }
            Update();
        }

        public GPIO TimerIRQ { get; }

        public GPIO SoftwareIRQ { get; }

        public long Size => 0x1000;

        private void Update()
        {
            TimerIRQ.Set(timer.Value >= timer.Compare);
        }

        private ulong Now
        {
            get
            {
                if(machine.SystemBus.TryGetCurrentCPU(out var cpu))
                {
                    cpu.SyncTime();
                }
                return timer.Value;
            }
        }

        private bool stopped;

        private readonly IMachine machine;
        private readonly ComparingTimer timer;

        private const ulong High = 0xFFFFFFFF00000000;
        private const ulong Low = 0xFFFFFFFF;
    }
}
