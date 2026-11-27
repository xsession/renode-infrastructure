//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Timers
{
    /// <summary>
    /// Real Time Clock of the Kinetis family (KL05 RM chapter 34): the 32-bit seconds counter TSR with its 15-bit
    /// 32.768 kHz prescaler TPR, the alarm TAR, the time-invalid/overflow/alarm flags and their interrupts on
    /// <c>IRQ</c>, and the seconds interrupt on <c>SecondsIRQ</c>. The counter runs while SR.TCE is set; TIF is set
    /// at power-on and cleared by a TSR write. Counting follows the virtual time.
    /// </summary>
    public class KinetisL_RTC : BasicDoubleWordPeripheral, IKnownSize
    {
        public KinetisL_RTC(IMachine machine) : base(machine)
        {
            IRQ = new GPIO();
            SecondsIRQ = new GPIO();
            secondsTimer = new LimitTimer(machine.ClockSource, Frequency, this, "rtc", limit: Frequency, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            secondsTimer.LimitReached += OnSecond;
            DefineRegisters();
        }

        public override void Reset()
        {
            base.Reset();
            secondsTimer.Reset();
            seconds = 0;
            IRQ.Unset();
            SecondsIRQ.Unset();
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        public GPIO SecondsIRQ { get; }

        private void OnSecond()
        {
            seconds++;
            if(seconds == 0)
            {
                overflowFlag.Value = true;
                counterEnable.Value = false;
                secondsTimer.Enabled = false;
            }
            // TAF is set when TSR equals TAR and increments
            if(seconds - 1 == alarm.Value)
            {
                alarmFlag.Value = true;
            }
            if(secondsInterruptEnable.Value)
            {
                SecondsIRQ.Blink();
            }
            UpdateInterrupt();
        }

        private void UpdateInterrupt()
        {
            IRQ.Set((invalidFlag.Value && invalidInterruptEnable.Value) || (overflowFlag.Value && overflowInterruptEnable.Value)
                || (alarmFlag.Value && alarmInterruptEnable.Value));
        }

        private void DefineRegisters()
        {
            Registers.Seconds.Define(this)
                .WithValueField(0, 32, valueProviderCallback: _ => seconds, writeCallback: (_, val) =>
                {
                    if(counterEnable.Value)
                    {
                        this.Log(LogLevel.Warning, "TSR written while the counter runs: ignored");
                        return;
                    }
                    seconds = (uint)val;
                    invalidFlag.Value = false;
                    overflowFlag.Value = false;
                    UpdateInterrupt();
                }, name: "TSR");
            Registers.Prescaler.Define(this)
                .WithValueField(0, 16, valueProviderCallback: _ => secondsTimer.Value & 0x7FFF, writeCallback: (_, val) =>
                {
                    if(!counterEnable.Value)
                    {
                        secondsTimer.Value = val & 0x7FFF;
                    }
                }, name: "TPR")
                .WithReservedBits(16, 16);
            Registers.Alarm.Define(this)
                .WithValueField(0, 32, out alarm, writeCallback: (_, __) =>
                {
                    alarmFlag.Value = false;
                    UpdateInterrupt();
                }, name: "TAR");
            Registers.Compensation.Define(this)
                .WithValueField(0, 32, name: "TCR");
            Registers.Control.Define(this)
                .WithFlag(0, writeCallback: (_, val) =>
                {
                    if(val)
                    {
                        // software reset of everything but the control register itself
                        seconds = 0;
                        secondsTimer.Value = 0;
                        alarm.Value = 0;
                        invalidFlag.Value = true;
                    }
                }, name: "SWR")
                .WithFlag(1, name: "WPE")
                .WithFlag(2, name: "SUP")
                .WithFlag(3, name: "UM")
                .WithFlag(4, name: "WPS")
                .WithReservedBits(5, 3)
                .WithFlag(8, name: "OSCE")
                .WithFlag(9, name: "CLKO")
                .WithValueField(10, 4, name: "SCxP")
                .WithReservedBits(14, 18);
            Registers.Status.Define(this, 0x00000001)
                .WithFlag(0, out invalidFlag, FieldMode.Read, name: "TIF")
                .WithFlag(1, out overflowFlag, FieldMode.Read, name: "TOF")
                .WithFlag(2, out alarmFlag, FieldMode.Read, name: "TAF")
                .WithReservedBits(3, 1)
                .WithFlag(4, out counterEnable, writeCallback: (_, value) =>
                {
                    if(value && (invalidFlag.Value || overflowFlag.Value))
                    {
                        this.Log(LogLevel.Warning, "TCE set while TIF/TOF is set: the counter stays stopped");
                        counterEnable.Value = false;
                        return;
                    }
                    secondsTimer.Enabled = value;
                }, name: "TCE")
                .WithReservedBits(5, 27);
            Registers.Lock.Define(this, 0x000000FF)
                .WithValueField(0, 32, name: "LR");
            Registers.InterruptEnable.Define(this, 0x00000007)
                .WithFlag(0, out invalidInterruptEnable, name: "TIIE")
                .WithFlag(1, out overflowInterruptEnable, name: "TOIE")
                .WithFlag(2, out alarmInterruptEnable, name: "TAIE")
                .WithReservedBits(3, 1)
                .WithFlag(4, out secondsInterruptEnable, name: "TSIE")
                .WithReservedBits(5, 27)
                .WithWriteCallback((_, __) => UpdateInterrupt());
        }

        private uint seconds;

        private IValueRegisterField alarm;
        private IFlagRegisterField invalidFlag;
        private IFlagRegisterField overflowFlag;
        private IFlagRegisterField alarmFlag;
        private IFlagRegisterField counterEnable;
        private IFlagRegisterField invalidInterruptEnable;
        private IFlagRegisterField overflowInterruptEnable;
        private IFlagRegisterField alarmInterruptEnable;
        private IFlagRegisterField secondsInterruptEnable;

        private readonly LimitTimer secondsTimer;

        private const ulong Frequency = 32768;

        private enum Registers
        {
            Seconds = 0x00,
            Prescaler = 0x04,
            Alarm = 0x08,
            Compensation = 0x0C,
            Control = 0x10,
            Status = 0x14,
            Lock = 0x18,
            InterruptEnable = 0x1C,
        }
    }
}
