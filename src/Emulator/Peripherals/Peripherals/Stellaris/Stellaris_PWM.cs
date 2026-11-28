//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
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
    /// PWM module of the TI Stellaris LM3S family: <c>generators</c> PWM generators (three on the LM3S2965), each
    /// with a 16-bit counter at the PWM clock (system clock, or divided by SYSCTL RCC.PWMDIV).
    /// <list type="bullet">
    /// <item>Generator CTL: ENABLE, MODE (count down from LOAD, or up and down), DEBUG; LOAD, COUNT, CMPA, CMPB.
    /// GENA / GENB give the action on each event (counter zero, load, compare A or B up or down): nothing, invert,
    /// low, high, for outputs A and B (PWM 2n, 2n+1).</item>
    /// <item>Dead band (DBCTL.ENABLE): output A rises DBRISE clocks after the generated signal, output B is its
    /// inverse rising DBFALL clocks after the generated signal falls.</item>
    /// <item>Module: ENABLE (output enables), INVERT, FAULT (the FAULTVAL... outputs low while the FAULT input is
    /// active: GPIO input 0), INTEN / RIS / ISC with the generators' INTEN / RIS / ISC (zero, load, compares), one
    /// interrupt line per generator (IRQ0-IRQ3) and IRQFault. Outputs 0-7 are PWM0-PWM7.</item>
    /// </list>
    /// </summary>
    public class Stellaris_PWM : BasicDoubleWordPeripheral, IKnownSize, INumberedGPIOOutput, IGPIOReceiver
    {
        public Stellaris_PWM(IMachine machine, Stellaris_SYSCTL sysctl, int generators = 3) : base(machine)
        {
            this.sysctl = sysctl;
            generatorCount = generators;
            IRQ0 = new GPIO();
            IRQ1 = new GPIO();
            IRQ2 = new GPIO();
            IRQ3 = new GPIO();
            IRQFault = new GPIO();
            var outputs = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 8; i++)
            {
                outputs[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(outputs);
            Registers.Control.Define(this).WithValueField(0, 4, name: "CTL").WithReservedBits(4, 28);
            Registers.Sync.Define(this).WithValueField(0, 4, FieldMode.Write, writeCallback: (_, value) =>
            {
                for(var g = 0; g < generatorCount; g++)
                {
                    if((value & (1u << g)) != 0)
                    {
                        this.generators[g].Core.Retrigger();
                    }
                }
            }, name: "SYNC").WithReservedBits(4, 28);
            Registers.Enable.Define(this).WithValueField(0, 8, out outputEnable, writeCallback: (_, __) => UpdateOutputs(), name: "ENABLE").WithReservedBits(8, 24);
            Registers.Invert.Define(this).WithValueField(0, 8, out invert, writeCallback: (_, __) => UpdateOutputs(), name: "INVERT").WithReservedBits(8, 24);
            Registers.Fault.Define(this).WithValueField(0, 8, out faultEnable, writeCallback: (_, __) => UpdateOutputs(), name: "FAULT").WithReservedBits(8, 24);
            Registers.InterruptEnable.Define(this).WithValueField(0, 20, out moduleInterruptEnable, writeCallback: (_, __) => UpdateInterrupts(), name: "INTEN").WithReservedBits(20, 12);
            Registers.RawInterrupt.Define(this).WithValueField(0, 20, FieldMode.Read, valueProviderCallback: _ => ModuleRaw, name: "RIS").WithReservedBits(20, 12);
            Registers.InterruptStatus.Define(this).WithValueField(0, 20, valueProviderCallback: _ => ModuleRaw & (uint)moduleInterruptEnable.Value,
                writeCallback: (_, value) =>
                {
                    if((value & 0x10000) != 0)
                    {
                        faultInterrupt = false;
                    }
                    UpdateInterrupts();
                }, name: "ISC").WithReservedBits(20, 12);
            Registers.Status.Define(this).WithFlag(0, FieldMode.Read, valueProviderCallback: _ => faultInput, name: "FAULT").WithReservedBits(1, 31);
            for(var g = 0; g < generatorCount; g++)
            {
                DefineGenerator(g);
            }
            sysctl.SystemClockChanged += () =>
            {
                for(var g = 0; g < generatorCount; g++)
                {
                    this.generators[g].Configure();
                }
            };
        }

        public override void Reset()
        {
            base.Reset();
            for(var g = 0; g < generatorCount; g++)
            {
                generators[g]?.Reset();
            }
            faultInput = false;
            faultInterrupt = false;
            UpdateOutputs();
            UpdateInterrupts();
        }

        public long Size => 0x1000;

        public GPIO IRQ0 { get; }

        public GPIO IRQ1 { get; }

        public GPIO IRQ2 { get; }

        public GPIO IRQ3 { get; }

        public GPIO IRQFault { get; }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        /// <summary>Input 0: the FAULT pin (active high).</summary>
        public void OnGPIO(int number, bool value)
        {
            if(number != 0)
            {
                return;
            }
            if(value && !faultInput)
            {
                faultInterrupt = true;
            }
            faultInput = value;
            UpdateOutputs();
            UpdateInterrupts();
        }

        private uint ModuleRaw
        {
            get
            {
                uint raw = faultInterrupt ? 0x10000u : 0;
                for(var g = 0; g < generatorCount; g++)
                {
                    if((generators[g].Raw & generators[g].InterruptEnable) != 0)
                    {
                        raw |= 1u << g;
                    }
                }
                return raw;
            }
        }

        private void DefineGenerator(int g)
        {
            var generator = new Generator(this, g);
            generators[g] = generator;
            var baseOffset = 0x40 + 0x40 * g;
            RegistersCollection.DefineRegister(baseOffset + 0x00).WithValueField(0, 6, out generator.ControlField,
                writeCallback: (old, value) => generator.ControlChanged((uint)old, (uint)value), name: "CTL" + g).WithReservedBits(6, 26);
            RegistersCollection.DefineRegister(baseOffset + 0x04).WithValueField(0, 14, out generator.InterruptEnableField, writeCallback: (_, __) => UpdateInterrupts(), name: "INTEN" + g).WithReservedBits(14, 18);
            RegistersCollection.DefineRegister(baseOffset + 0x08).WithValueField(0, 6, FieldMode.Read, valueProviderCallback: _ => generator.Raw, name: "RIS" + g).WithReservedBits(6, 26);
            RegistersCollection.DefineRegister(baseOffset + 0x0C).WithValueField(0, 6, valueProviderCallback: _ => generator.Raw & generator.InterruptEnable,
                writeCallback: (_, value) => { generator.Raw &= ~(uint)value; UpdateInterrupts(); }, name: "ISC" + g).WithReservedBits(6, 26);
            RegistersCollection.DefineRegister(baseOffset + 0x10).WithValueField(0, 16, out generator.LoadField, writeCallback: (_, __) => generator.Configure(), name: "LOAD" + g).WithReservedBits(16, 16);
            RegistersCollection.DefineRegister(baseOffset + 0x14).WithValueField(0, 16, FieldMode.Read, valueProviderCallback: _ => (uint)generator.Core.Count, name: "COUNT" + g).WithReservedBits(16, 16);
            RegistersCollection.DefineRegister(baseOffset + 0x18).WithValueField(0, 16, out generator.CompareAField, writeCallback: (_, __) => generator.Configure(), name: "CMPA" + g).WithReservedBits(16, 16);
            RegistersCollection.DefineRegister(baseOffset + 0x1C).WithValueField(0, 16, out generator.CompareBField, writeCallback: (_, __) => generator.Configure(), name: "CMPB" + g).WithReservedBits(16, 16);
            RegistersCollection.DefineRegister(baseOffset + 0x20).WithValueField(0, 12, out generator.GenerateA, name: "GENA" + g).WithReservedBits(12, 20);
            RegistersCollection.DefineRegister(baseOffset + 0x24).WithValueField(0, 12, out generator.GenerateB, name: "GENB" + g).WithReservedBits(12, 20);
            RegistersCollection.DefineRegister(baseOffset + 0x28).WithValueField(0, 1, out generator.DeadBand, writeCallback: (_, __) => UpdateOutputs(), name: "DBCTL" + g).WithReservedBits(1, 31);
            RegistersCollection.DefineRegister(baseOffset + 0x2C).WithValueField(0, 12, out generator.DeadBandRise, name: "DBRISE" + g).WithReservedBits(12, 20);
            RegistersCollection.DefineRegister(baseOffset + 0x30).WithValueField(0, 12, out generator.DeadBandFall, name: "DBFALL" + g).WithReservedBits(12, 20);
        }

        private void UpdateOutputs()
        {
            for(var g = 0; g < generatorCount; g++)
            {
                var generator = generators[g];
                if(generator == null)
                {
                    continue;
                }
                var a = generator.DeadBand.Value != 0 ? generator.DelayedA : generator.OutputA;
                var b = generator.DeadBand.Value != 0 ? generator.DelayedB : generator.OutputB;
                SetOutput(2 * g, a);
                SetOutput(2 * g + 1, b);
            }
        }

        private void SetOutput(int output, bool level)
        {
            var bit = 1u << output;
            if((outputEnable.Value & bit) == 0)
            {
                level = false;
            }
            else
            {
                if((invert.Value & bit) != 0)
                {
                    level = !level;
                }
                if(faultInput && (faultEnable.Value & bit) != 0)
                {
                    level = false;
                }
            }
            Connections[output].Set(level);
        }

        private void UpdateInterrupts()
        {
            var raw = ModuleRaw & (uint)moduleInterruptEnable.Value;
            IRQ0.Set((raw & 1) != 0);
            IRQ1.Set((raw & 2) != 0);
            IRQ2.Set((raw & 4) != 0);
            IRQ3.Set((raw & 8) != 0);
            IRQFault.Set((raw & 0x10000) != 0);
        }

        private bool faultInput;
        private bool faultInterrupt;
        private readonly int generatorCount;
        private readonly Generator[] generators = new Generator[4];
        private readonly IValueRegisterField outputEnable;
        private readonly IValueRegisterField invert;
        private readonly IValueRegisterField faultEnable;
        private readonly IValueRegisterField moduleInterruptEnable;
        private readonly Stellaris_SYSCTL sysctl;

        private class Generator
        {
            public Generator(Stellaris_PWM owner, int index)
            {
                this.owner = owner;
                riseTimer = new LimitTimer(owner.machine.ClockSource, 1000000, owner, "gen" + index + "rise", limit: 1,
                    direction: Direction.Ascending, workMode: WorkMode.OneShot, eventEnabled: true);
                riseTimer.LimitReached += () => { DelayedA = OutputA; owner.UpdateOutputs(); };
                fallTimer = new LimitTimer(owner.machine.ClockSource, 1000000, owner, "gen" + index + "fall", limit: 1,
                    direction: Direction.Ascending, workMode: WorkMode.OneShot, eventEnabled: true);
                fallTimer.LimitReached += () => { DelayedB = !OutputA; owner.UpdateOutputs(); };
                Core = new SAMD1x_CounterCore(owner.machine, owner, "gen" + index, 3);
                Core.Match += OnMatch;
                Core.Overflow += OnOverflow;
            }

            public void Reset()
            {
                Core.Reset();
                riseTimer.Reset();
                fallTimer.Reset();
                Raw = 0;
                OutputA = false;
                OutputB = false;
                DelayedA = false;
                DelayedB = false;
            }

            public SAMD1x_CounterCore Core { get; }

            public uint Raw;
            public bool OutputA;
            public bool OutputB;
            // the dead-band outputs: A with its rising edges DBRISE clocks late, the inverse of A with its rising
            // edges DBFALL clocks late
            public bool DelayedA;
            public bool DelayedB;
            public IValueRegisterField DeadBandRise;
            public IValueRegisterField DeadBandFall;
            public IValueRegisterField ControlField;
            public IValueRegisterField InterruptEnableField;
            public IValueRegisterField LoadField;
            public IValueRegisterField CompareAField;
            public IValueRegisterField CompareBField;
            public IValueRegisterField GenerateA;
            public IValueRegisterField GenerateB;
            public IValueRegisterField DeadBand;

            public uint InterruptEnable => (uint)InterruptEnableField.Value & 0x3F;

            private bool UpDown => (ControlField.Value & 2) != 0;

            public void ControlChanged(uint old, uint value)
            {
                Configure();
                if((value & 1) != 0 && (old & 1) == 0)
                {
                    // count down starts at LOAD, up/down at zero
                    Core.Down = !UpDown;
                    Core.Retrigger();
                }
                else if((value & 1) == 0)
                {
                    Core.Stop();
                }
            }

            public void Configure()
            {
                Core.Frequency = owner.sysctl.PwmClock;
                Core.Top = LoadField.Value;
                Core.DualSlope = UpDown;
                Core.Compare[0] = CompareAField.Value;
                Core.Compare[1] = CompareBField.Value;
                // count down: the zero event is a compare point
                Core.Compare[2] = UpDown ? ulong.MaxValue : 0;
                Core.Reschedule();
            }

            private void OnMatch(int channel, bool down)
            {
                switch(channel)
                {
                case 0:
                    Event(down ? 3 : 2, down ? 8u : 4u);
                    break;
                case 1:
                    Event(down ? 5 : 4, down ? 32u : 16u);
                    break;
                case 2:
                    Event(0, 1u);
                    break;
                }
            }

            private void OnOverflow(bool atTop)
            {
                if(UpDown)
                {
                    Event(atTop ? 1 : 0, atTop ? 2u : 1u);
                }
                else
                {
                    // count down: the reload after zero
                    Event(1, 2u);
                }
            }

            /// <summary>Applies the GENA / GENB actions of event <paramref name="slot"/> (0 zero, 1 load, 2 A up,
            /// 3 A down, 4 B up, 5 B down).</summary>
            private void Event(int slot, uint flag)
            {
                var previousA = OutputA;
                OutputA = Apply(OutputA, (uint)(GenerateA.Value >> (2 * slot)) & 3);
                if(OutputA != previousA)
                {
                    DeadBandEdge();
                }
                OutputB = Apply(OutputB, (uint)(GenerateB.Value >> (2 * slot)) & 3);
                Raw |= flag;
                owner.UpdateOutputs();
                owner.UpdateInterrupts();
            }

            private void DeadBandEdge()
            {
                var clock = (ulong)System.Math.Max(1, owner.sysctl.PwmClock);
                if(OutputA)
                {
                    // A rises: the inverse output falls at once, A follows DBRISE clocks later
                    DelayedB = false;
                    fallTimer.Enabled = false;
                    StartDelay(riseTimer, clock, DeadBandRise.Value, () => DelayedA = true);
                }
                else
                {
                    DelayedA = false;
                    riseTimer.Enabled = false;
                    StartDelay(fallTimer, clock, DeadBandFall.Value, () => DelayedB = true);
                }
            }

            private static void StartDelay(LimitTimer timer, ulong clock, ulong cycles, System.Action now)
            {
                timer.Enabled = false;
                if(cycles == 0)
                {
                    now();
                    return;
                }
                timer.Frequency = clock;
                timer.Value = 0;
                timer.Limit = cycles;
                timer.Enabled = true;
            }

            private readonly LimitTimer riseTimer;
            private readonly LimitTimer fallTimer;

            private static bool Apply(bool level, uint action)
            {
                switch(action)
                {
                case 1:
                    return !level;
                case 2:
                    return false;
                case 3:
                    return true;
                default:
                    return level;
                }
            }

            private readonly Stellaris_PWM owner;
        }

        private enum Registers
        {
            Control = 0x00,
            Sync = 0x04,
            Enable = 0x08,
            Invert = 0x0C,
            Fault = 0x10,
            InterruptEnable = 0x14,
            RawInterrupt = 0x18,
            InterruptStatus = 0x1C,
            Status = 0x20,
        }
    }
}
