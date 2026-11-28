//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Miscellaneous;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Timers
{
    /// <summary>
    /// General-purpose timer module of the TI Stellaris LM3S family (GPTM), clocked by the system clock.
    /// <list type="bullet">
    /// <item>CFG 0: one 32-bit timer (timer A: TAILR, TAR, TAMATCHR); CFG 1: 32-bit RTC counting seconds up from
    /// RTCEN (RTC interrupt at TAMATCHR); CFG 4: two 16-bit timers A and B with 8-bit prescalers (TnPR).</item>
    /// <item>TnMR: one-shot or periodic down counting (time-out interrupt TnTO); capture mode from the CCP inputs
    /// (GPIO inputs 0 = CCP of A, 1 = CCP of B; edge selected by CTL.TnEVENT): edge count (TnR counts down to
    /// TnMATCHR, then CnM) or edge time (TnR captures the counter, CnE); PWM mode (TnAMS): output n (CCP pin) high
    /// from the reload until the count reaches TnMATCHR (duty (TnILR - TnMATCHR) / TnILR), inverted by CTL.TnPWML.</item>
    /// <item>IMR / RIS / MIS / ICR; CTL.TnEN starts and stops; IRQ A and IRQ B are the module's two lines.</item>
    /// </list>
    /// </summary>
    public class Stellaris_GPTM : BasicDoubleWordPeripheral, IKnownSize, IGPIOReceiver, INumberedGPIOOutput
    {
        public Stellaris_GPTM(IMachine machine, Stellaris_SYSCTL sysctl) : base(machine)
        {
            this.sysctl = sysctl;
            IRQA = new GPIO();
            IRQB = new GPIO();
            Connections = new ReadOnlyDictionary<int, IGPIO>(new Dictionary<int, IGPIO> { { 0, new GPIO() }, { 1, new GPIO() } });
            for(var i = 0; i < 2; i++)
            {
                var half = i;
                timers[i] = new LimitTimer(machine.ClockSource, 12000000, this, half == 0 ? "A" : "B", limit: uint.MaxValue,
                    direction: Direction.Descending, workMode: WorkMode.Periodic, eventEnabled: true);
                timers[i].LimitReached += () => OnTimeout(half);
                matchTimers[i] = new LimitTimer(machine.ClockSource, 12000000, this, (half == 0 ? "A" : "B") + "match", limit: 1,
                    direction: Direction.Ascending, workMode: WorkMode.OneShot, eventEnabled: true);
                matchTimers[i].LimitReached += () => SetPwm(half, false);
            }
            rtcTimer = new LimitTimer(machine.ClockSource, 1, this, "rtc", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            rtcTimer.LimitReached += OnSecond;
            Registers.Config.Define(this).WithValueField(0, 3, out configuration, name: "CFG").WithReservedBits(3, 29);
            Registers.ModeA.Define(this).WithValueField(0, 12, out mode[0], name: "TAMR").WithReservedBits(12, 20);
            Registers.ModeB.Define(this).WithValueField(0, 12, out mode[1], name: "TBMR").WithReservedBits(12, 20);
            Registers.Control.Define(this).WithValueField(0, 16, out control, writeCallback: (old, value) => ControlChanged((uint)old, (uint)value), name: "CTL");
            Registers.InterruptMask.Define(this).WithValueField(0, 16, out interruptMask, writeCallback: (_, __) => UpdateInterrupts(), name: "IMR");
            Registers.RawInterrupt.Define(this).WithValueField(0, 16, FieldMode.Read, valueProviderCallback: _ => raw, name: "RIS");
            Registers.MaskedInterrupt.Define(this).WithValueField(0, 16, FieldMode.Read, valueProviderCallback: _ => raw & (uint)interruptMask.Value, name: "MIS");
            Registers.InterruptClear.Define(this).WithValueField(0, 16, FieldMode.Write, writeCallback: (_, value) => { raw &= ~(uint)value; UpdateInterrupts(); }, name: "ICR");
            Registers.IntervalA.Define(this, 0xFFFFFFFF).WithValueField(0, 32, out interval[0], writeCallback: (_, __) => Reload(0), name: "TAILR");
            Registers.IntervalB.Define(this, 0xFFFF).WithValueField(0, 32, out interval[1], writeCallback: (_, __) => Reload(1), name: "TBILR");
            Registers.MatchA.Define(this, 0xFFFFFFFF).WithValueField(0, 32, out match[0], name: "TAMATCHR");
            Registers.MatchB.Define(this, 0xFFFF).WithValueField(0, 32, out match[1], name: "TBMATCHR");
            Registers.PrescaleA.Define(this).WithValueField(0, 8, out prescale[0], name: "TAPR").WithReservedBits(8, 24);
            Registers.PrescaleB.Define(this).WithValueField(0, 8, out prescale[1], name: "TBPR").WithReservedBits(8, 24);
            Registers.PrescaleMatchA.Define(this).WithValueField(0, 8, name: "TAPMR").WithReservedBits(8, 24);
            Registers.PrescaleMatchB.Define(this).WithValueField(0, 8, name: "TBPMR").WithReservedBits(8, 24);
            Registers.ValueA.Define(this).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => Value(0), name: "TAR");
            Registers.ValueB.Define(this).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => Value(1), name: "TBR");
            sysctl.SystemClockChanged += () =>
            {
                for(var i = 0; i < 2; i++)
                {
                    timers[i].Frequency = Frequency(i);
                }
            };
        }

        public override void Reset()
        {
            base.Reset();
            timers[0].Reset();
            timers[1].Reset();
            matchTimers[0].Reset();
            matchTimers[1].Reset();
            rtcTimer.Reset();
            raw = 0;
            rtcCount = 0;
            captured[0] = captured[1] = 0;
            edgeCount[0] = edgeCount[1] = 0;
            ccp[0] = ccp[1] = false;
            IRQA.Unset();
            IRQB.Unset();
        }

        public long Size => 0x1000;

        public GPIO IRQA { get; }

        public GPIO IRQB { get; }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number > 1)
            {
                return;
            }
            var previous = ccp[number];
            ccp[number] = value;
            if(previous == value || !Enabled(number) || (mode[number].Value & 3) != 3)
            {
                return;
            }
            // CTL.TnEVENT: 0 rising, 1 falling, 3 both
            var eventSelect = (control.Value >> (number == 0 ? 2 : 10)) & 3;
            var wanted = eventSelect == 3 || (eventSelect == 0 && value) || (eventSelect == 1 && !value);
            if(!wanted)
            {
                return;
            }
            if((mode[number].Value & 4) != 0)
            {
                // edge time: TnR captures the counter
                captured[number] = (uint)timers[number].Value;
                raw |= number == 0 ? 4u : 0x400u;
            }
            else
            {
                // edge count: TnR counts the edges down to TnMATCHR
                if(edgeCount[number] > 0)
                {
                    edgeCount[number]--;
                }
                if(edgeCount[number] == (uint)match[number].Value)
                {
                    raw |= number == 0 ? 2u : 0x200u;
                    control.Value &= ~(number == 0 ? 1u : 0x100u);
                }
            }
            UpdateInterrupts();
        }

        private bool Is32Bit => configuration.Value < 4;

        private bool IsRtc => configuration.Value == 1;

        private bool Enabled(int half) => (control.Value & (half == 0 ? 1u : 0x100u)) != 0;

        private ulong Frequency(int half)
        {
            var clock = (ulong)Math.Max(1, sysctl.SystemClock);
            return Is32Bit ? clock : clock / (prescale[half].Value + 1);
        }

        private uint Value(int half)
        {
            if(IsRtc && half == 0)
            {
                return rtcCount;
            }
            if((mode[half].Value & 3) == 3 && (mode[half].Value & 8) == 0)
            {
                return (mode[half].Value & 4) != 0 ? captured[half] : edgeCount[half];
            }
            return (uint)timers[half].Value;
        }

        private ulong Limit(int half)
        {
            var value = interval[half].Value;
            if(!Is32Bit)
            {
                value &= 0xFFFF;
            }
            return Math.Max(1, value);
        }

        private void Reload(int half)
        {
            edgeCount[half] = (uint)(Is32Bit ? interval[half].Value : interval[half].Value & 0xFFFF);
            timers[half].Frequency = Frequency(half);
            timers[half].Limit = Limit(half);
            timers[half].Value = timers[half].Limit;
        }

        private void ControlChanged(uint old, uint value)
        {
            if(IsRtc)
            {
                rtcTimer.Enabled = (value & 0x10) != 0 && (value & 1) != 0;
                return;
            }
            for(var half = 0; half < (Is32Bit ? 1 : 2); half++)
            {
                var bit = half == 0 ? 1u : 0x100u;
                if((value & bit) != 0 && (old & bit) == 0)
                {
                    var timerMode = mode[half].Value & 3;
                    timers[half].Mode = timerMode == 1 ? WorkMode.OneShot : WorkMode.Periodic;
                    Reload(half);
                    // capture modes without PWM count edges, not time
                    timers[half].Enabled = timerMode != 3 || (mode[half].Value & 8) != 0 || (mode[half].Value & 4) != 0;
                    UpdatePwm(half);
                }
                else if((value & bit) == 0)
                {
                    timers[half].Enabled = false;
                    matchTimers[half].Enabled = false;
                }
            }
        }

        private void OnTimeout(int half)
        {
            if((mode[half].Value & 8) != 0)
            {
                // PWM: the period ends, the output goes back to its start level
                UpdatePwm(half);
                return;
            }
            raw |= half == 0 ? 1u : 0x100u;
            if((mode[half].Value & 3) == 1)
            {
                control.Value &= ~(half == 0 ? 1u : 0x100u);
            }
            UpdateInterrupts();
        }

        /// <summary>A PWM period starts (at the reload): the output rises and falls when the count reaches TnMATCHR.</summary>
        private void UpdatePwm(int half)
        {
            if((mode[half].Value & 8) == 0)
            {
                return;
            }
            var load = Limit(half);
            var matchValue = Is32Bit ? match[half].Value : match[half].Value & 0xFFFF;
            matchTimers[half].Enabled = false;
            if(matchValue >= load)
            {
                // the count never gets down to the match: low all the period
                SetPwm(half, false);
                return;
            }
            SetPwm(half, true);
            matchTimers[half].Frequency = Frequency(half);
            matchTimers[half].Value = 0;
            matchTimers[half].Limit = Math.Max(1, load - matchValue);
            matchTimers[half].Enabled = true;
        }

        private void SetPwm(int half, bool level)
        {
            // CTL.TnPWML inverts the output
            if((control.Value & (half == 0 ? 0x40u : 0x4000u)) != 0)
            {
                level = !level;
            }
            Connections[half].Set(level);
        }

        private void OnSecond()
        {
            rtcCount++;
            if(rtcCount == (uint)match[0].Value)
            {
                raw |= 8;
                UpdateInterrupts();
            }
        }

        private void UpdateInterrupts()
        {
            var masked = raw & (uint)interruptMask.Value;
            IRQA.Set((masked & 0xFF) != 0);
            IRQB.Set((masked & 0xFF00) != 0);
        }

        private uint raw;
        private uint rtcCount;
        private readonly uint[] captured = new uint[2];
        private readonly uint[] edgeCount = new uint[2];
        private readonly bool[] ccp = new bool[2];
        private readonly LimitTimer[] timers = new LimitTimer[2];
        private readonly LimitTimer[] matchTimers = new LimitTimer[2];
        private readonly LimitTimer rtcTimer;
        private readonly IValueRegisterField configuration;
        private readonly IValueRegisterField[] mode = new IValueRegisterField[2];
        private readonly IValueRegisterField control;
        private readonly IValueRegisterField interruptMask;
        private readonly IValueRegisterField[] interval = new IValueRegisterField[2];
        private readonly IValueRegisterField[] match = new IValueRegisterField[2];
        private readonly IValueRegisterField[] prescale = new IValueRegisterField[2];
        private readonly Stellaris_SYSCTL sysctl;

        private enum Registers
        {
            Config = 0x00,
            ModeA = 0x04,
            ModeB = 0x08,
            Control = 0x0C,
            InterruptMask = 0x18,
            RawInterrupt = 0x1C,
            MaskedInterrupt = 0x20,
            InterruptClear = 0x24,
            IntervalA = 0x28,
            IntervalB = 0x2C,
            MatchA = 0x30,
            MatchB = 0x34,
            PrescaleA = 0x38,
            PrescaleB = 0x3C,
            PrescaleMatchA = 0x40,
            PrescaleMatchB = 0x44,
            ValueA = 0x48,
            ValueB = 0x4C,
        }
    }
}
