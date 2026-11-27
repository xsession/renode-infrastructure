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
    /// Low-Power Timer of the Kinetis family (KL05 RM chapter 33) in time-counter mode: a 16-bit counter on the
    /// clock selected by PSR.PCS (MCGIRCLK, LPO 1 kHz, ERCLK32K, OSCERCLK) through the prescaler (2^(PRESCALE+1),
    /// or none with PBYP). TCF is set when the counter matches CMR; the counter then restarts (TFC = 0) or runs
    /// on to 0xFFFF (TFC = 1). TIE raises <c>IRQ</c>. Pulse-counter mode (TMS = 1) is not modelled.
    /// </summary>
    public class KinetisL_LPTMR : BasicDoubleWordPeripheral, IKnownSize
    {
        public KinetisL_LPTMR(IMachine machine, KinetisL_MCG mcg, KinetisL_SIM sim) : base(machine)
        {
            this.mcg = mcg;
            this.sim = sim;
            IRQ = new GPIO();
            timer = new LimitTimer(machine.ClockSource, 1000, this, "lptmr", limit: 0x10000, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            timer.LimitReached += OnCompare;
            mcg.ClocksChanged += UpdateFrequency;
            sim.ClocksChanged += UpdateFrequency;
            DefineRegisters();
        }

        public override void Reset()
        {
            base.Reset();
            timer.Reset();
            latchedCounter = 0;
            IRQ.Unset();
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        private long SourceFrequency
        {
            get
            {
                switch(clockSelect.Value)
                {
                case 0:
                    return mcg.IrcClock;
                case 1:
                    return KinetisL_SIM.LowPowerOscillator;
                case 2:
                    return sim.Erclk32k;
                default:
                    return mcg.ExternalClock;
                }
            }
        }

        private void UpdateFrequency()
        {
            var frequency = SourceFrequency;
            if(!bypass.Value)
            {
                frequency >>= (int)prescale.Value + 1;
            }
            if(frequency <= 0)
            {
                if(enable.Value)
                {
                    this.Log(LogLevel.Warning, "The selected clock (PCS {0}) is off: the timer stops", clockSelect.Value);
                }
                timer.Enabled = false;
                return;
            }
            timer.Frequency = (ulong)frequency;
            timer.Enabled = enable.Value;
        }

        private void UpdateLimit()
        {
            // TCF is set when CNR equals CMR, CMR + 1 increments after the start (CMR = 0: at the first increment)
            timer.Limit = (ulong)compare.Value + 1;
        }

        private void OnCompare()
        {
            compareFlag.Value = true;
            UpdateInterrupt();
            if(freeRunning.Value)
            {
                // TFC = 1: the counter goes on to 0xFFFF before it wraps; the next match is a full turn later
                timer.Limit = 0x10000;
            }
        }

        private void UpdateInterrupt()
        {
            IRQ.Set(interruptEnable.Value && compareFlag.Value);
        }

        private void DefineRegisters()
        {
            Registers.ControlStatus.Define(this)
                .WithFlag(0, out enable, writeCallback: (previous, value) =>
                {
                    if(!value)
                    {
                        // disabling resets the counter and the flag
                        timer.Enabled = false;
                        timer.Value = 0;
                        compareFlag.Value = false;
                    }
                    else if(!previous)
                    {
                        timer.Value = 0;
                        UpdateLimit();
                        UpdateFrequency();
                    }
                }, name: "TEN")
                .WithFlag(1, name: "TMS")
                .WithFlag(2, out freeRunning, name: "TFC")
                .WithFlag(3, name: "TPP")
                .WithValueField(4, 2, name: "TPS")
                .WithFlag(6, out interruptEnable, name: "TIE")
                .WithFlag(7, out compareFlag, FieldMode.Read | FieldMode.WriteOneToClear, name: "TCF")
                .WithReservedBits(8, 24)
                .WithWriteCallback((_, __) => UpdateInterrupt());
            Registers.Prescale.Define(this)
                .WithValueField(0, 2, out clockSelect, name: "PCS")
                .WithFlag(2, out bypass, name: "PBYP")
                .WithValueField(3, 4, out prescale, name: "PRESCALE")
                .WithReservedBits(7, 25)
                .WithWriteCallback((_, __) => UpdateFrequency());
            Registers.Compare.Define(this)
                .WithValueField(0, 16, out compare, writeCallback: (_, __) =>
                {
                    if(!enable.Value)
                    {
                        UpdateLimit();
                    }
                }, name: "COMPARE")
                .WithReservedBits(16, 16);
            // CNR reads the value latched by the last write to CNR
            Registers.Counter.Define(this)
                .WithValueField(0, 16, valueProviderCallback: _ => latchedCounter, writeCallback: (_, __) =>
                {
                    latchedCounter = enable.Value ? (ulong)timer.Value & 0xFFFF : 0;
                }, name: "COUNTER")
                .WithReservedBits(16, 16);
        }

        private ulong latchedCounter;

        private IFlagRegisterField enable;
        private IFlagRegisterField freeRunning;
        private IFlagRegisterField interruptEnable;
        private IFlagRegisterField compareFlag;
        private IValueRegisterField clockSelect;
        private IFlagRegisterField bypass;
        private IValueRegisterField prescale;
        private IValueRegisterField compare;

        private readonly LimitTimer timer;
        private readonly KinetisL_MCG mcg;
        private readonly KinetisL_SIM sim;

        private enum Registers
        {
            ControlStatus = 0x0,
            Prescale = 0x4,
            Compare = 0x8,
            Counter = 0xC,
        }
    }
}
