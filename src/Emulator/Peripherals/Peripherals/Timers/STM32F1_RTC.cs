//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Timers
{
    /// <summary>
    /// STM32F1 real-time clock (RM0008 §18): a 20-bit prescaler (PRL) dividing the RTC clock (set by the RCC's
    /// RTCSEL through <see cref="Frequency"/>; 32.768 kHz by default) into the seconds tick of a 32-bit counter, with
    /// an alarm and the second, alarm and overflow flags (CRL) and interrupt enables (CRH). PRL, CNT and ALR are
    /// written in configuration mode (CNF) and take effect when it is left; RTOFF is always 1 (writes complete at
    /// once) and RSF, once cleared, is set again two RTCCLK cycles later. <see cref="IRQ"/> is the RTC global interrupt (SECF/ALRF/OWF
    /// with their enables), <see cref="AlarmIRQ"/> the alarm event (EXTI line 17).
    /// </summary>
    public class STM32F1_RTC : BasicDoubleWordPeripheral, IKnownSize, IHasFrequency
    {
        public STM32F1_RTC(IMachine machine, ulong frequency = 32768) : base(machine)
        {
            prescaler = new LimitTimer(machine.ClockSource, frequency, this, "prescaler", limit: 0x8000, enabled: true,
                eventEnabled: true, autoUpdate: true);
            prescaler.LimitReached += Tick;
            DefineRegisters();
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            synchronised = true;
            reload = 0x8000;
            counter = 0;
            alarm = 0xFFFFFFFF;
            prescaler.Limit = reload;
            prescaler.Value = 0;
            prescaler.Enabled = true;
            IRQ.Unset();
            AlarmIRQ.Unset();
        }

        public long Size => 0x400;

        public ulong Frequency
        {
            get => prescaler.Frequency;
            set => prescaler.Frequency = value;
        }

        public uint Counter
        {
            get => counter;
            set => counter = value;
        }

        public GPIO IRQ { get; } = new GPIO();

        public GPIO AlarmIRQ { get; } = new GPIO();

        private void Tick()
        {
            counter++;
            secondFlag.Value = true;
            if(counter == 0)
            {
                overflowFlag.Value = true;
            }
            if(counter == alarm)
            {
                alarmFlag.Value = true;
                AlarmIRQ.Blink();
            }
            UpdateInterrupts();
        }

        private void UpdateInterrupts()
        {
            IRQ.Set((secondFlag.Value && secondInterrupt.Value) || (alarmFlag.Value && alarmInterrupt.Value)
                    || (overflowFlag.Value && overflowInterrupt.Value));
        }

        private void LeaveConfiguration()
        {
            // the values written in configuration mode are transferred when CNF is cleared
            reload = (pendingReload & 0xFFFFF) + 1;
            prescaler.Limit = reload;
            prescaler.Value = 0;
            counter = pendingCounter;
            alarm = pendingAlarm;
        }

        private void DefineRegisters()
        {
            Registers.ControlHigh.Define(this)
                .WithFlag(0, out secondInterrupt, name: "SECIE")
                .WithFlag(1, out alarmInterrupt, name: "ALRIE")
                .WithFlag(2, out overflowInterrupt, name: "OWIE")
                .WithReservedBits(3, 29)
                .WithWriteCallback((_, __) => UpdateInterrupts());

            Registers.ControlLow.Define(this, 0x20)
                .WithFlag(0, out secondFlag, FieldMode.Read | FieldMode.WriteZeroToClear, name: "SECF")
                .WithFlag(1, out alarmFlag, FieldMode.Read | FieldMode.WriteZeroToClear, name: "ALRF")
                .WithFlag(2, out overflowFlag, FieldMode.Read | FieldMode.WriteZeroToClear, name: "OWF")
                // registers synchronised: cleared by software, set again at the next RTCCLK edge (two cycles later)
                .WithFlag(3, FieldMode.Read | FieldMode.WriteZeroToClear, writeCallback: (_, value) =>
                {
                    if(!value && synchronised)
                    {
                        synchronised = false;
                        var cycles = 2.0 / System.Math.Max(1UL, Frequency);
                        machine.ScheduleAction(TimeInterval.FromMicroseconds((ulong)System.Math.Max(1.0, cycles * 1e6)), __ => synchronised = true);
                    }
                }, valueProviderCallback: _ => synchronised, name: "RSF")
                .WithFlag(4, out configuration, name: "CNF")
                .WithFlag(5, FieldMode.Read, valueProviderCallback: _ => true, name: "RTOFF")
                .WithReservedBits(6, 26)
                .WithWriteCallback((oldValue, value) =>
                {
                    if((oldValue & 0x10) != 0 && (value & 0x10) == 0)
                    {
                        LeaveConfiguration();
                    }
                    UpdateInterrupts();
                });

            Registers.PrescalerLoadHigh.Define(this)
                .WithValueField(0, 4, writeCallback: (_, value) => pendingReload = (pendingReload & 0xFFFF) | ((uint)value << 16),
                    valueProviderCallback: _ => 0, name: "PRL[19:16]")
                .WithReservedBits(4, 28);
            Registers.PrescalerLoadLow.Define(this)
                .WithValueField(0, 16, writeCallback: (_, value) => pendingReload = (pendingReload & 0xF0000) | (uint)value,
                    valueProviderCallback: _ => 0, name: "PRL[15:0]")
                .WithReservedBits(16, 16);
            Registers.DividerHigh.Define(this)
                .WithValueField(0, 4, FieldMode.Read, valueProviderCallback: _ => ((reload - 1 - prescaler.Value) >> 16) & 0xF, name: "DIV[19:16]")
                .WithReservedBits(4, 28);
            Registers.DividerLow.Define(this)
                .WithValueField(0, 16, FieldMode.Read, valueProviderCallback: _ => (reload - 1 - prescaler.Value) & 0xFFFF, name: "DIV[15:0]")
                .WithReservedBits(16, 16);
            Registers.CounterHigh.Define(this)
                .WithValueField(0, 16, writeCallback: (_, value) => pendingCounter = (pendingCounter & 0xFFFF) | ((uint)value << 16),
                    valueProviderCallback: _ => counter >> 16, name: "CNT[31:16]")
                .WithReservedBits(16, 16);
            Registers.CounterLow.Define(this)
                .WithValueField(0, 16, writeCallback: (_, value) => pendingCounter = (pendingCounter & 0xFFFF0000) | (uint)value,
                    valueProviderCallback: _ => counter & 0xFFFF, name: "CNT[15:0]")
                .WithReservedBits(16, 16);
            Registers.AlarmHigh.Define(this)
                .WithValueField(0, 16, FieldMode.Write, writeCallback: (_, value) => pendingAlarm = (pendingAlarm & 0xFFFF) | ((uint)value << 16), name: "ALR[31:16]")
                .WithReservedBits(16, 16);
            Registers.AlarmLow.Define(this)
                .WithValueField(0, 16, FieldMode.Write, writeCallback: (_, value) => pendingAlarm = (pendingAlarm & 0xFFFF0000) | (uint)value, name: "ALR[15:0]")
                .WithReservedBits(16, 16);
        }

        private readonly LimitTimer prescaler;
        private ulong reload;
        private uint counter;
        private uint alarm;
        private uint pendingReload = 0x7FFF;
        private uint pendingCounter;
        private uint pendingAlarm = 0xFFFFFFFF;
        private bool synchronised = true;
        private IFlagRegisterField secondInterrupt, alarmInterrupt, overflowInterrupt, secondFlag, alarmFlag, overflowFlag, configuration;

        private enum Registers
        {
            ControlHigh = 0x00,
            ControlLow = 0x04,
            PrescalerLoadHigh = 0x08,
            PrescalerLoadLow = 0x0C,
            DividerHigh = 0x10,
            DividerLow = 0x14,
            CounterHigh = 0x18,
            CounterLow = 0x1C,
            AlarmHigh = 0x20,
            AlarmLow = 0x24,
        }
    }
}
