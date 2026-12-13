//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.AVR
{
    /// <summary>A peripheral with registers outside its main address block (classic megaAVR TIMSKn, TIFRn, ...).</summary>
    public interface IAVRRegisterAliasOwner : IPeripheral
    {
        byte ReadAlias(string register);
        void WriteAlias(string register, byte value);
    }

    /// <summary>
    /// One byte of AVR data space forwarded to a register of another peripheral, e.g.
    /// <c>tifr0: AVR.AVR_RegisterAlias @ sysbus 0x800035 { owner: timer0; register: "TIFR" }</c>.
    /// </summary>
    public class AVR_RegisterAlias : IBytePeripheral, IKnownSize
    {
        public AVR_RegisterAlias(IAVRRegisterAliasOwner owner, string register)
        {
            this.owner = owner;
            this.register = register;
        }

        public long Size => 1;

        public byte ReadByte(long offset)
        {
            return owner.ReadAlias(register);
        }

        public void WriteByte(long offset, byte value)
        {
            owner.WriteAlias(register, value);
        }

        public void Reset()
        {
        }

        private readonly IAVRRegisterAliasOwner owner;
        private readonly string register;
    }

    /// <summary>
    /// CPU-clock time base for AVR peripherals: <see cref="Now"/> counts CPU cycles of virtual time, and one
    /// event can be scheduled a number of cycles ahead.
    /// </summary>
    public class AVR_CycleClock
    {
        public AVR_CycleClock(IMachine machine, IPeripheral owner, long frequency, string name)
        {
            this.machine = machine;
            Frequency = frequency;
            clock = new LimitTimer(machine.ClockSource, (ulong)frequency, owner, name + "-clock", limit: ulong.MaxValue,
                                   direction: Direction.Ascending, enabled: true, workMode: WorkMode.Periodic);
            alarm = new LimitTimer(machine.ClockSource, (ulong)frequency, owner, name + "-alarm", limit: ulong.MaxValue,
                                   direction: Direction.Ascending, enabled: false, workMode: WorkMode.OneShot, eventEnabled: true);
            alarm.LimitReached += () =>
            {
                alarm.Enabled = false;
                var a = action;
                action = null;
                a?.Invoke();
            };
        }

        public long Frequency { get; }

        /// <summary>CPU cycles since the start of the emulation, exact also in the middle of the CPU's time
        /// quantum (the CPU reports the cycles it has executed before an I/O access).</summary>
        public ulong Now
        {
            get
            {
                var ahead = 0UL;
                if(machine.SystemBus.TryGetCurrentCPU(out var c) && c is BaseCPU b && b.OnPossessedThread)
                {
                    b.SyncTime();
                    ahead = b.InstructionsAheadOfTime * (ulong)Frequency / (b.PerformanceInMips * 1000000UL);
                }
                // never backwards: an event of the same moment comes without the cycles the CPU is ahead
                return last = Math.Max(last, clock.Value + ahead);
            }
        }

        public bool Pending => action != null;

        public void Schedule(ulong cyclesFromNow, Action onAlarm)
        {
            ScheduleAt(Now + cyclesFromNow, onAlarm);
        }

        // the alarm counts from the reported time, which Now has just brought up to date
        private void Start(ulong cyclesFromNow, Action onAlarm)
        {
            alarm.Enabled = false;
            alarm.Value = 0;
            alarm.Limit = Math.Max(1UL, cyclesFromNow);
            action = onAlarm;
            alarm.Enabled = true;
        }

        public void ScheduleAt(ulong cycle, Action onAlarm)
        {
            var now = Now;
            now = Math.Min(now, clock.Value);
            Start(cycle > now ? cycle - now : 1, onAlarm);
        }

        public void Cancel()
        {
            alarm.Enabled = false;
            action = null;
        }

        public void Reset()
        {
            // the cycle count keeps running across resets (it is virtual time)
            Cancel();
        }

        private readonly LimitTimer clock;
        private readonly LimitTimer alarm;
        private readonly IMachine machine;
        private Action action;
        private ulong last;
    }
}
