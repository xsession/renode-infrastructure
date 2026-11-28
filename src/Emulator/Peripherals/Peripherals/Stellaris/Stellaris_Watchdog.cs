//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Miscellaneous;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Timers
{
    /// <summary>
    /// Watchdog timer of the TI Stellaris LM3S family: a 32-bit down counter at the system clock from LOAD.
    /// CTL.INTEN starts it (and cannot be cleared again); the first time-out sets RIS and asserts the interrupt and
    /// reloads, the second resets the chip when CTL.RESEN (RESC.WDT). Writing LOAD reloads; ICR clears the interrupt
    /// and reloads. LOCK: 0x1ACCE551 unlocks, anything else locks the registers (LOCK reads 1 while locked).
    /// TEST.STALL is kept.
    /// </summary>
    public class Stellaris_Watchdog : BasicDoubleWordPeripheral, IKnownSize
    {
        public Stellaris_Watchdog(IMachine machine, Stellaris_SYSCTL sysctl) : base(machine)
        {
            this.sysctl = sysctl;
            IRQ = new GPIO();
            timer = new LimitTimer(machine.ClockSource, 12000000, this, "watchdog", limit: uint.MaxValue, direction: Direction.Descending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            timer.LimitReached += OnTimeout;
            Registers.Load.Define(this, 0xFFFFFFFF).WithValueField(0, 32, out load, writeCallback: (_, __) => { if(!locked) { Reload(); } }, name: "LOAD");
            Registers.Value.Define(this).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => (uint)timer.Value, name: "VALUE");
            Registers.Control.Define(this)
                .WithFlag(0, out interruptEnable, writeCallback: (old, value) =>
                {
                    if(locked)
                    {
                        interruptEnable.Value = old;
                        return;
                    }
                    // once set, INTEN stays set until reset
                    if(old)
                    {
                        interruptEnable.Value = true;
                    }
                    else if(value)
                    {
                        Reload();
                        timer.Enabled = true;
                    }
                }, name: "INTEN")
                .WithFlag(1, out resetEnable, name: "RESEN")
                .WithReservedBits(2, 30);
            Registers.InterruptClear.Define(this).WithValueField(0, 32, FieldMode.Write, writeCallback: (_, __) =>
            {
                if(locked)
                {
                    return;
                }
                timedOut = false;
                IRQ.Unset();
                Reload();
            }, name: "ICR");
            Registers.RawInterrupt.Define(this).WithFlag(0, FieldMode.Read, valueProviderCallback: _ => timedOut, name: "RIS").WithReservedBits(1, 31);
            Registers.MaskedInterrupt.Define(this).WithFlag(0, FieldMode.Read, valueProviderCallback: _ => timedOut && interruptEnable.Value, name: "MIS").WithReservedBits(1, 31);
            Registers.Test.Define(this).WithValueField(0, 32, name: "TEST");
            Registers.Lock.Define(this).WithValueField(0, 32, valueProviderCallback: _ => locked ? 1u : 0u,
                writeCallback: (_, value) => locked = value != 0x1ACCE551, name: "LOCK");
            sysctl.SystemClockChanged += () => timer.Frequency = (ulong)System.Math.Max(1, sysctl.SystemClock);
        }

        public override void Reset()
        {
            base.Reset();
            timer.Reset();
            timedOut = false;
            locked = false;
            IRQ.Unset();
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        private void Reload()
        {
            timer.Frequency = (ulong)System.Math.Max(1, sysctl.SystemClock);
            timer.Limit = System.Math.Max(1, load.Value);
            timer.Value = timer.Limit;
        }

        private void OnTimeout()
        {
            if(timedOut && resetEnable.Value)
            {
                this.Log(LogLevel.Info, "Second time-out: reset");
                timer.Enabled = false;
                sysctl.SetResetCause(3);
                machine.RequestReset();
                return;
            }
            timedOut = true;
            this.Log(LogLevel.Debug, "Time-out");
            IRQ.Set(interruptEnable.Value);
        }

        private bool timedOut;
        private bool locked;
        private readonly LimitTimer timer;
        private readonly IValueRegisterField load;
        private readonly IFlagRegisterField interruptEnable;
        private readonly IFlagRegisterField resetEnable;
        private readonly Stellaris_SYSCTL sysctl;

        private enum Registers
        {
            Load = 0x000,
            Value = 0x004,
            Control = 0x008,
            InterruptClear = 0x00C,
            RawInterrupt = 0x010,
            MaskedInterrupt = 0x014,
            Test = 0x418,
            Lock = 0xC00,
        }
    }
}
