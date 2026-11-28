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
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.Memory;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// <summary>
    /// Flash memory controller of the TI Stellaris LM3S family: FMA, FMD, FMC (WRKEY 0xA442 with WRITE, ERASE,
    /// MERASE), FCRIS / FCIM / FCMISC. WRITE programs the word FMD at FMA (programming can only clear bits), ERASE
    /// erases the 1 KB page at FMA, MERASE the whole flash; the PRIS flag (and the interrupt when FCIM.PMASK) marks the
    /// end. A wrong key is ignored. <c>flash</c> is a Stellaris_Flash (the core cannot store to it).
    /// </summary>
    public class Stellaris_FlashController : BasicDoubleWordPeripheral, IKnownSize
    {
        public Stellaris_FlashController(IMachine machine, Stellaris_Flash flash) : base(machine)
        {
            this.flash = flash;
            IRQ = new GPIO();
            Registers.Address.Define(this).WithValueField(0, 32, out address, name: "FMA");
            Registers.Data.Define(this).WithValueField(0, 32, out data, name: "FMD");
            Registers.Control.Define(this).WithValueField(0, 32, valueProviderCallback: _ => 0, writeCallback: (_, value) => Command((uint)value), name: "FMC");
            Registers.RawInterrupt.Define(this).WithValueField(0, 2, FieldMode.Read, valueProviderCallback: _ => raw, name: "FCRIS").WithReservedBits(2, 30);
            Registers.InterruptMask.Define(this).WithValueField(0, 2, out mask, writeCallback: (_, __) => Update(), name: "FCIM").WithReservedBits(2, 30);
            Registers.MaskedInterrupt.Define(this).WithValueField(0, 2, valueProviderCallback: _ => raw & (uint)mask.Value,
                writeCallback: (_, value) => { raw &= ~(uint)value; Update(); }, name: "FCMISC").WithReservedBits(2, 30);
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        private void Command(uint value)
        {
            if((value >> 16) != 0xA442)
            {
                this.Log(LogLevel.Warning, "FMC write without the key: 0x{0:X}", value);
                return;
            }
            var target = (long)(address.Value & ~3u);
            if((value & 1) != 0)
            {
                if(target + 4 <= flash.Size)
                {
                    flash.Program(target, (uint)data.Value);
                }
                else
                {
                    raw |= 1;   // ARIS: access outside the flash
                }
            }
            if((value & 2) != 0)
            {
                var page = target & ~(long)(PageSize - 1);
                if(page + PageSize <= flash.Size)
                {
                    flash.Erase(page, PageSize);
                }
            }
            if((value & 4) != 0)
            {
                flash.Erase(0, flash.Size);
            }
            raw |= 2;   // PRIS
            Update();
        }

        private void Update()
        {
            IRQ.Set((raw & mask.Value) != 0);
        }

        private uint raw;
        private readonly IValueRegisterField address;
        private readonly IValueRegisterField data;
        private readonly IValueRegisterField mask;
        private readonly Stellaris_Flash flash;

        private const int PageSize = 1024;

        private enum Registers
        {
            Address = 0x00,
            Data = 0x04,
            Control = 0x08,
            RawInterrupt = 0x0C,
            InterruptMask = 0x10,
            MaskedInterrupt = 0x14,
        }
    }

    /// <summary>
    /// ADC of the TI Stellaris LM3S "Fury" class: 10-bit, 1 Msps, 3.0 V internal reference, <c>channels</c> inputs and
    /// the temperature sensor, four sample sequencers (8, 4, 4, 1 steps).
    /// <list type="bullet">
    /// <item>ACTSS enables a sequencer; EMUX picks its trigger: processor (PSSI), comparators, external, timer
    /// (<see cref="TimerTrigger"/>), PWM (<see cref="PwmTrigger"/>), always (continuous).</item>
    /// <item>SSMUXn picks each step's input, SSCTLn the step's D (differential pair), END, IE and TS (temperature);
    /// results go to the sequencer's FIFO (SSFIFOn, SSFSTATn: EMPTY, FULL, pointers); OSTAT / USTAT for over- and
    /// underflow. RIS / IM / ISC per sequencer, one interrupt line each (IRQ0-IRQ3). SAC averaging is accepted.</item>
    /// <item><see cref="SetInputVoltage"/> sets an input (volts); <see cref="Temperature"/> the die (C):
    /// TEMP = 147.5 - 225 x code / 1023.</item>
    /// </list>
    /// </summary>
    public class Stellaris_ADC : BasicDoubleWordPeripheral, IKnownSize
    {
        public Stellaris_ADC(IMachine machine, int channels = 4) : base(machine)
        {
            voltages = new double[Math.Max(channels, 8)];
            IRQ0 = new GPIO();
            IRQ1 = new GPIO();
            IRQ2 = new GPIO();
            IRQ3 = new GPIO();
            Temperature = 25;
            for(var i = 0; i < 4; i++)
            {
                fifos[i] = new Queue<uint>();
            }
            Registers.ActiveSampleSequencer.Define(this).WithValueField(0, 4, out active, writeCallback: (_, __) => ScheduleContinuous(), name: "ACTSS").WithReservedBits(4, 28);
            Registers.RawInterrupt.Define(this).WithValueField(0, 4, FieldMode.Read, valueProviderCallback: _ => raw, name: "RIS").WithReservedBits(4, 28);
            Registers.InterruptMask.Define(this).WithValueField(0, 4, out mask, writeCallback: (_, __) => Update(), name: "IM").WithReservedBits(4, 28);
            Registers.InterruptStatus.Define(this).WithValueField(0, 4, valueProviderCallback: _ => raw & (uint)mask.Value,
                writeCallback: (_, value) => { raw &= ~(uint)value; Update(); }, name: "ISC").WithReservedBits(4, 28);
            Registers.OverflowStatus.Define(this).WithValueField(0, 4, valueProviderCallback: _ => overflow, writeCallback: (_, value) => overflow &= ~(uint)value, name: "OSTAT").WithReservedBits(4, 28);
            Registers.EventMux.Define(this).WithValueField(0, 16, out eventMux, writeCallback: (_, __) => ScheduleContinuous(), name: "EMUX").WithReservedBits(16, 16);
            Registers.UnderflowStatus.Define(this).WithValueField(0, 4, valueProviderCallback: _ => underflow, writeCallback: (_, value) => underflow &= ~(uint)value, name: "USTAT").WithReservedBits(4, 28);
            Registers.Priority.Define(this, 0x3210).WithValueField(0, 16, name: "SSPRI").WithReservedBits(16, 16);
            Registers.ProcessorInitiate.Define(this).WithValueField(0, 4, FieldMode.Write, writeCallback: (_, value) =>
            {
                for(var s = 0; s < 4; s++)
                {
                    if((value & (1u << s)) != 0 && Field(eventMux, s) == 0)
                    {
                        Sample(s);
                    }
                }
            }, name: "PSSI").WithReservedBits(4, 28);
            Registers.Averaging.Define(this).WithValueField(0, 3, name: "SAC").WithReservedBits(3, 29);
            for(var s = 0; s < 4; s++)
            {
                var sequencer = s;
                var offset = 0x40 + 0x20 * s;
                RegistersCollection.DefineRegister(offset).WithValueField(0, 32, out multiplexer[s], name: "SSMUX" + s);
                RegistersCollection.DefineRegister(offset + 4).WithValueField(0, 32, out stepControl[s], name: "SSCTL" + s);
                RegistersCollection.DefineRegister(offset + 8).WithValueField(0, 10, FieldMode.Read, valueProviderCallback: _ =>
                {
                    if(fifos[sequencer].Count == 0)
                    {
                        underflow |= 1u << sequencer;
                        return 0;
                    }
                    return fifos[sequencer].Dequeue();
                }, name: "SSFIFO" + s).WithReservedBits(10, 22);
                RegistersCollection.DefineRegister(offset + 0xC).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ =>
                    (fifos[sequencer].Count == 0 ? 0x100u : 0) | (fifos[sequencer].Count >= Depth(sequencer) ? 0x1000u : 0), name: "SSFSTAT" + s);
            }
        }

        public override void Reset()
        {
            base.Reset();
            raw = 0;
            overflow = 0;
            underflow = 0;
            foreach(var fifo in fifos)
            {
                fifo.Clear();
            }
            Update();
        }

        public long Size => 0x1000;

        public GPIO IRQ0 { get; }

        public GPIO IRQ1 { get; }

        public GPIO IRQ2 { get; }

        public GPIO IRQ3 { get; }

        public double Temperature { get; set; }

        public double Reference { get; set; } = 3.0;

        public void SetInputVoltage(int channel, double volts)
        {
            if(channel >= 0 && channel < voltages.Length)
            {
                voltages[channel] = volts;
            }
        }

        /// <summary>A timer's ADC trigger (GPTM CTL.TnOTE): sequencers with the timer trigger sample.</summary>
        public void TimerTrigger() => Trigger(5);

        /// <summary>PWM generator <paramref name="generator"/>'s ADC trigger.</summary>
        public void PwmTrigger(int generator) => Trigger((uint)(6 + generator));

        private static uint Field(IValueRegisterField field, int sequencer) => (uint)(field.Value >> (4 * sequencer)) & 0xF;

        private static int Depth(int sequencer) => sequencer == 0 ? 8 : sequencer == 3 ? 1 : 4;

        private void Trigger(uint source)
        {
            for(var s = 0; s < 4; s++)
            {
                if(Field(eventMux, s) == source)
                {
                    Sample(s);
                }
            }
        }

        private uint Code(uint input, bool temperature, bool differential)
        {
            double volts;
            if(temperature)
            {
                volts = (147.5 - Temperature) / 225 * Reference;
            }
            else if(differential)
            {
                var pair = (int)(input & 3) * 2;
                volts = Reference / 2 + (Voltage(pair) - Voltage(pair + 1)) / 2;
            }
            else
            {
                volts = Voltage((int)input);
            }
            return (uint)Math.Max(0, Math.Min(1023, Math.Round(volts / Reference * 1023)));
        }

        private double Voltage(int channel) => channel < voltages.Length ? voltages[channel] : 0;

        private void Sample(int sequencer)
        {
            if((active.Value & (1u << sequencer)) == 0)
            {
                return;
            }
            var steps = Depth(sequencer);
            for(var step = 0; step < steps; step++)
            {
                var controlBits = (uint)(stepControl[sequencer].Value >> (4 * step)) & 0xF;
                var input = (uint)(multiplexer[sequencer].Value >> (4 * step)) & 0xF;
                var value = Code(input, (controlBits & 8) != 0, (controlBits & 1) != 0);
                if(fifos[sequencer].Count >= Depth(sequencer))
                {
                    overflow |= 1u << sequencer;
                }
                else
                {
                    fifos[sequencer].Enqueue(value);
                }
                if((controlBits & 4) != 0)
                {
                    raw |= 1u << sequencer;
                }
                if((controlBits & 2) != 0)
                {
                    break;
                }
            }
            Update();
        }

        private void ScheduleContinuous()
        {
            for(var s = 0; s < 4; s++)
            {
                if((active.Value & (1u << s)) != 0 && Field(eventMux, s) == 0xF && !continuous[s])
                {
                    continuous[s] = true;
                    var sequencer = s;
                    ContinuousStep(sequencer);
                }
            }
        }

        private void ContinuousStep(int sequencer)
        {
            if((active.Value & (1u << sequencer)) == 0 || Field(eventMux, sequencer) != 0xF)
            {
                continuous[sequencer] = false;
                return;
            }
            Sample(sequencer);
            machine.ScheduleAction(TimeInterval.FromMicroseconds((ulong)Depth(sequencer)), _ => ContinuousStep(sequencer));
        }

        private void Update()
        {
            var masked = raw & mask.Value;
            IRQ0.Set((masked & 1) != 0);
            IRQ1.Set((masked & 2) != 0);
            IRQ2.Set((masked & 4) != 0);
            IRQ3.Set((masked & 8) != 0);
        }

        private uint raw;
        private uint overflow;
        private uint underflow;
        private readonly bool[] continuous = new bool[4];
        private readonly double[] voltages;
        private readonly Queue<uint>[] fifos = new Queue<uint>[4];
        private readonly IValueRegisterField active;
        private readonly IValueRegisterField mask;
        private readonly IValueRegisterField eventMux;
        private readonly IValueRegisterField[] multiplexer = new IValueRegisterField[4];
        private readonly IValueRegisterField[] stepControl = new IValueRegisterField[4];

        private enum Registers
        {
            ActiveSampleSequencer = 0x00,
            RawInterrupt = 0x04,
            InterruptMask = 0x08,
            InterruptStatus = 0x0C,
            OverflowStatus = 0x10,
            EventMux = 0x14,
            UnderflowStatus = 0x18,
            Priority = 0x20,
            ProcessorInitiate = 0x28,
            Averaging = 0x30,
        }
    }

    /// <summary>
    /// Analog comparators of the TI Stellaris LM3S family (<c>comparators</c>, three on the LM3S2965).
    /// ACCTLn: CINV, ISEN (level, falling, rising, both) and ISLVAL for the interrupt, ASRCP (+ input: own pin, C0+,
    /// or the internal reference). ACREFCTL: EN, RNG, VREF (high range 0.825 V + VREF x 0.103 V, low range VREF x
    /// 0.1375 V). ACSTATn.OVAL is the output; ACRIS / ACINTEN / ACMIS (write one to clear). Outputs 0-2 are C0o-C2o.
    /// <see cref="SetPositive"/> / <see cref="SetNegative"/> set the pin voltages.
    /// </summary>
    public class Stellaris_Comparator : BasicDoubleWordPeripheral, IKnownSize, INumberedGPIOOutput
    {
        public Stellaris_Comparator(IMachine machine, int comparators = 3) : base(machine)
        {
            count = comparators;
            IRQ0 = new GPIO();
            IRQ1 = new GPIO();
            IRQ2 = new GPIO();
            var outputs = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 3; i++)
            {
                outputs[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(outputs);
            Registers.MaskedInterrupt.Define(this).WithValueField(0, 3, valueProviderCallback: _ => raw & (uint)interruptEnable.Value,
                writeCallback: (_, value) => { raw &= ~(uint)value; Evaluate(); }, name: "ACMIS").WithReservedBits(3, 29);
            Registers.RawInterrupt.Define(this).WithValueField(0, 3, FieldMode.Read, valueProviderCallback: _ => raw, name: "ACRIS").WithReservedBits(3, 29);
            Registers.InterruptEnable.Define(this).WithValueField(0, 3, out interruptEnable, writeCallback: (_, __) => Evaluate(), name: "ACINTEN").WithReservedBits(3, 29);
            Registers.ReferenceControl.Define(this).WithValueField(0, 10, out reference, writeCallback: (_, __) => Evaluate(), name: "ACREFCTL").WithReservedBits(10, 22);
            for(var i = 0; i < 3; i++)
            {
                var comparator = i;
                RegistersCollection.DefineRegister(0x20 + 0x20 * i).WithValueField(0, 32, FieldMode.Read,
                    valueProviderCallback: _ => output[comparator] ? 2u : 0u, name: "ACSTAT" + i);
                RegistersCollection.DefineRegister(0x24 + 0x20 * i).WithValueField(0, 12, out control[i],
                    writeCallback: (_, __) => Evaluate(), name: "ACCTL" + i).WithReservedBits(12, 20);
            }
        }

        public override void Reset()
        {
            base.Reset();
            raw = 0;
            Array.Clear(output, 0, 3);
            Evaluate();
        }

        public long Size => 0x1000;

        public GPIO IRQ0 { get; }

        public GPIO IRQ1 { get; }

        public GPIO IRQ2 { get; }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public void SetPositive(int comparator, double volts)
        {
            positive[comparator] = volts;
            Evaluate();
        }

        public void SetNegative(int comparator, double volts)
        {
            negative[comparator] = volts;
            Evaluate();
        }

        private double ReferenceVoltage
        {
            get
            {
                if((reference.Value & 0x200) == 0)
                {
                    return 0;
                }
                var code = reference.Value & 0xF;
                return (reference.Value & 0x100) != 0 ? code * 0.1375 : 0.825 + code * 0.103;
            }
        }

        private void Evaluate()
        {
            for(var i = 0; i < count; i++)
            {
                var c = (uint)control[i].Value;
                double plus;
                switch((c >> 9) & 3)
                {
                case 1:
                    plus = positive[0];
                    break;
                case 2:
                    plus = ReferenceVoltage;
                    break;
                default:
                    plus = positive[i];
                    break;
                }
                var value = plus > negative[i];
                if((c & 2) != 0)
                {
                    value = !value;
                }
                var previous = output[i];
                output[i] = value;
                Connections[i].Set(value);
                var interrupt = false;
                switch((c >> 2) & 3)
                {
                case 0:
                    interrupt = value == ((c & 0x10) != 0);
                    break;
                case 1:
                    interrupt = previous && !value;
                    break;
                case 2:
                    interrupt = !previous && value;
                    break;
                case 3:
                    interrupt = previous != value;
                    break;
                }
                if(interrupt)
                {
                    raw |= 1u << i;
                }
            }
            var masked = raw & interruptEnable.Value;
            IRQ0.Set((masked & 1) != 0);
            IRQ1.Set((masked & 2) != 0);
            IRQ2.Set((masked & 4) != 0);
        }

        private uint raw;
        private readonly int count;
        private readonly bool[] output = new bool[3];
        private readonly double[] positive = new double[3];
        private readonly double[] negative = new double[3];
        private readonly IValueRegisterField interruptEnable;
        private readonly IValueRegisterField reference;
        private readonly IValueRegisterField[] control = new IValueRegisterField[3];

        private enum Registers
        {
            MaskedInterrupt = 0x00,
            RawInterrupt = 0x04,
            InterruptEnable = 0x08,
            ReferenceControl = 0x10,
        }
    }

    /// <summary>
    /// Quadrature encoder interface of the TI Stellaris LM3S family. GPIO inputs 0, 1, 2 are PhA, PhB, IDX.
    /// CTL: ENABLE, SWAP, SIGMODE (PhA clock / PhB direction), CAPMODE (both phases' edges), RESMODE (reset at IDX),
    /// VELEN with VELDIV, INVA / INVB / INVI. POS counts within 0..MAXPOS; STAT.DIRECTION; velocity: COUNT edges in
    /// LOAD + 1 system clocks, then SPEED. INTEN / RIS / ISC: INDEX, TIMER, DIR, ERROR (both phases changing at once).
    /// <see cref="Rotate"/> plays quadrature steps.
    /// </summary>
    public class Stellaris_QEI : BasicDoubleWordPeripheral, IKnownSize, IGPIOReceiver
    {
        public Stellaris_QEI(IMachine machine, Stellaris_SYSCTL sysctl) : base(machine)
        {
            this.sysctl = sysctl;
            IRQ = new GPIO();
            velocityTimer = new LimitTimer(machine.ClockSource, 1000000, this, "velocity", limit: 1000, direction: Direction.Descending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            velocityTimer.LimitReached += () =>
            {
                speed = edgeCount;
                edgeCount = 0;
                raw |= 2;
                Update();
            };
            Registers.Control.Define(this).WithValueField(0, 14, out control, writeCallback: (_, __) => Configure(), name: "CTL").WithReservedBits(14, 18);
            Registers.Status.Define(this).WithValueField(0, 2, FieldMode.Read, valueProviderCallback: _ => (error ? 1u : 0) | (reverse ? 2u : 0), name: "STAT").WithReservedBits(2, 30);
            Registers.Position.Define(this).WithValueField(0, 32, valueProviderCallback: _ => position, writeCallback: (_, value) => position = (uint)value, name: "POS");
            Registers.MaxPosition.Define(this).WithValueField(0, 32, out maxPosition, name: "MAXPOS");
            Registers.Load.Define(this).WithValueField(0, 32, out load, writeCallback: (_, __) => Configure(), name: "LOAD");
            Registers.Time.Define(this).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => (uint)velocityTimer.Value, name: "TIME");
            Registers.Count.Define(this).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => edgeCount, name: "COUNT");
            Registers.Speed.Define(this).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => speed, name: "SPEED");
            Registers.InterruptEnable.Define(this).WithValueField(0, 4, out interruptEnable, writeCallback: (_, __) => Update(), name: "INTEN").WithReservedBits(4, 28);
            Registers.RawInterrupt.Define(this).WithValueField(0, 4, FieldMode.Read, valueProviderCallback: _ => raw, name: "RIS").WithReservedBits(4, 28);
            Registers.InterruptClear.Define(this).WithValueField(0, 4, valueProviderCallback: _ => raw & (uint)interruptEnable.Value,
                writeCallback: (_, value) => { raw &= ~(uint)value; Update(); }, name: "ISC").WithReservedBits(4, 28);
        }

        public override void Reset()
        {
            base.Reset();
            velocityTimer.Reset();
            position = 0;
            edgeCount = 0;
            speed = 0;
            raw = 0;
            error = false;
            reverse = false;
            phaseA = phaseB = false;
            IRQ.Unset();
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        public void OnGPIO(int number, bool value)
        {
            var c = control.Value;
            switch(number)
            {
            case 0:
                value ^= (c & 0x200) != 0;
                if(value != phaseA)
                {
                    phaseA = value;
                    Edge(true);
                }
                break;
            case 1:
                value ^= (c & 0x400) != 0;
                if(value != phaseB)
                {
                    phaseB = value;
                    Edge(false);
                }
                break;
            case 2:
                value ^= (c & 0x800) != 0;
                if(value && Enabled)
                {
                    raw |= 1;
                    if((c & 0x10) != 0)
                    {
                        position = 0;
                    }
                    Update();
                }
                break;
            }
        }

        /// <summary>Plays <paramref name="steps"/> quadrature steps (negative: backwards).</summary>
        public void Rotate(int steps)
        {
            for(var i = 0; i < Math.Abs(steps); i++)
            {
                // the Gray sequence A B: 00 10 11 01 forwards
                var state = (phaseA ? 2 : 0) | (phaseB ? 1 : 0);
                int[] forward = { 2, 0, 3, 1 };
                int[] backward = { 1, 3, 0, 2 };
                var next = steps > 0 ? forward[state] : backward[state];
                var newA = (next & 2) != 0;
                var newB = (next & 1) != 0;
                if(newA != phaseA)
                {
                    OnGPIO(0, newA ^ ((control.Value & 0x200) != 0));
                }
                if(newB != phaseB)
                {
                    OnGPIO(1, newB ^ ((control.Value & 0x400) != 0));
                }
            }
        }

        private bool Enabled => (control.Value & 1) != 0;

        private void Configure()
        {
            var clock = (ulong)Math.Max(1, sysctl.SystemClock);
            velocityTimer.Frequency = clock;
            velocityTimer.Limit = Math.Max(1, load.Value + 1);
            velocityTimer.Enabled = Enabled && (control.Value & 0x20) != 0;
        }

        private void Edge(bool onA)
        {
            if(!Enabled)
            {
                return;
            }
            var c = control.Value;
            var swap = (c & 2) != 0;
            var a = swap ? phaseB : phaseA;
            var b = swap ? phaseA : phaseB;
            int step;
            if((c & 4) != 0)
            {
                // clock / direction: a rising PhA edge counts, PhB is the direction
                if(!(onA ^ swap) || !a)
                {
                    return;
                }
                step = b ? -1 : 1;
            }
            else
            {
                if((c & 8) == 0 && (onA ^ swap) == false)
                {
                    return;   // CAPMODE 0: only PhA edges count
                }
                step = (onA ^ swap) ? (a != b ? 1 : -1) : (a == b ? 1 : -1);
            }
            var wasReverse = reverse;
            reverse = step < 0;
            if(wasReverse != reverse)
            {
                raw |= 4;
            }
            var max = (uint)maxPosition.Value;
            if(step > 0)
            {
                position = position >= max ? 0 : position + 1;
            }
            else
            {
                position = position == 0 ? max : position - 1;
            }
            edgeCount++;
            Update();
        }

        private void Update()
        {
            IRQ.Set((raw & interruptEnable.Value) != 0);
        }

        private uint position;
        private uint edgeCount;
        private uint speed;
        private uint raw;
        private bool error;
        private bool reverse;
        private bool phaseA;
        private bool phaseB;
        private readonly LimitTimer velocityTimer;
        private readonly IValueRegisterField control;
        private readonly IValueRegisterField maxPosition;
        private readonly IValueRegisterField load;
        private readonly IValueRegisterField interruptEnable;
        private readonly Stellaris_SYSCTL sysctl;

        private enum Registers
        {
            Control = 0x00,
            Status = 0x04,
            Position = 0x08,
            MaxPosition = 0x0C,
            Load = 0x10,
            Time = 0x14,
            Count = 0x18,
            Speed = 0x1C,
            InterruptEnable = 0x20,
            RawInterrupt = 0x24,
            InterruptClear = 0x28,
        }
    }

    /// <summary>
    /// Hibernation module of the TI Stellaris LM3S family: a seconds counter (RTCC, loaded by RTCLD) with two
    /// matches (RTCM0/1), 64 battery-backed words (DATA, kept over resets), CTL (RTCEN, HIBREQ, RTCWEN, PINWEN, ...),
    /// IM / RIS / MIS / IC (RTCALT0/1, LOWBAT, EXTW). HIBREQ powers the core down (halted) until an RTC match (RTCWEN)
    /// or the WAKE pin (GPIO input 0, PINWEN); waking resets the chip, with the cause in RIS.
    /// </summary>
    public class Stellaris_Hibernate : BasicDoubleWordPeripheral, IKnownSize, IGPIOReceiver
    {
        public Stellaris_Hibernate(IMachine machine, ICPU cpu = null) : base(machine)
        {
            this.cpu = cpu;
            IRQ = new GPIO();
            secondTimer = new LimitTimer(machine.ClockSource, 1, this, "rtc", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            secondTimer.LimitReached += OnSecond;
            Registers.Counter.Define(this).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => counter, name: "RTCC");
            Registers.Match0.Define(this, 0xFFFFFFFF).WithValueField(0, 32, out match[0], name: "RTCM0");
            Registers.Match1.Define(this, 0xFFFFFFFF).WithValueField(0, 32, out match[1], name: "RTCM1");
            Registers.Load.Define(this, 0xFFFFFFFF).WithValueField(0, 32, valueProviderCallback: _ => counter, writeCallback: (_, value) => counter = (uint)value, name: "RTCLD");
            Registers.Control.Define(this, 0x80000000).WithValueField(0, 32, out control, writeCallback: (_, value) =>
            {
                secondTimer.Enabled = (value & 1) != 0;
                if((value & 2) != 0)
                {
                    Hibernate();
                }
            }, name: "CTL");
            Registers.InterruptMask.Define(this).WithValueField(0, 4, out mask, writeCallback: (_, __) => Update(), name: "IM").WithReservedBits(4, 28);
            Registers.RawInterrupt.Define(this).WithValueField(0, 4, FieldMode.Read, valueProviderCallback: _ => raw, name: "RIS").WithReservedBits(4, 28);
            Registers.MaskedInterrupt.Define(this).WithValueField(0, 4, FieldMode.Read, valueProviderCallback: _ => raw & (uint)mask.Value, name: "MIS").WithReservedBits(4, 28);
            Registers.InterruptClear.Define(this).WithValueField(0, 4, FieldMode.Write, writeCallback: (_, value) => { raw &= ~(uint)value; Update(); }, name: "IC").WithReservedBits(4, 28);
            Registers.Trim.Define(this, 0x7FFF).WithValueField(0, 16, name: "RTCT").WithReservedBits(16, 16);
            for(var i = 0; i < 64; i++)
            {
                var index = i;
                RegistersCollection.DefineRegister(0x30 + 4 * i).WithValueField(0, 32, valueProviderCallback: _ => backup[index],
                    writeCallback: (_, value) => backup[index] = (uint)value, name: "DATA" + i);
            }
        }

        public override void Reset()
        {
            // the counter, the backed-up words and the wake cause live on the battery
            var keepCounter = counter;
            var keepControl = control?.Value ?? 0x80000000;
            var keepRaw = raw;
            base.Reset();
            counter = keepCounter;
            raw = keepRaw;
            control.Value = keepControl & ~2u;
            secondTimer.Enabled = (control.Value & 1) != 0;
            hibernating = false;
            Update();
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        /// <summary>Input 0: the WAKE pin (active low).</summary>
        public void OnGPIO(int number, bool value)
        {
            if(number == 0 && !value)
            {
                raw |= 8;
                if(hibernating && (control.Value & 0x10) != 0)
                {
                    Wake();
                }
                Update();
            }
        }

        private void OnSecond()
        {
            counter++;
            for(var i = 0; i < 2; i++)
            {
                if(counter == (uint)match[i].Value)
                {
                    raw |= 1u << i;
                    if(hibernating && (control.Value & 8) != 0)
                    {
                        Wake();
                        return;
                    }
                }
            }
            Update();
        }

        private void Hibernate()
        {
            this.Log(LogLevel.Info, "Hibernating at RTC {0}", counter);
            hibernating = true;
            if(cpu is IHaltable haltable)
            {
                haltable.IsHalted = true;
            }
        }

        private void Wake()
        {
            this.Log(LogLevel.Info, "Wake from hibernation at RTC {0}", counter);
            hibernating = false;
            machine.RequestReset();
        }

        private void Update()
        {
            IRQ.Set((raw & mask.Value) != 0);
        }

        private uint counter;
        private uint raw;
        private bool hibernating;
        private readonly uint[] backup = new uint[64];
        private readonly LimitTimer secondTimer;
        private readonly IValueRegisterField[] match = new IValueRegisterField[2];
        private readonly IValueRegisterField control;
        private readonly IValueRegisterField mask;
        private readonly ICPU cpu;

        private enum Registers
        {
            Counter = 0x00,
            Match0 = 0x04,
            Match1 = 0x08,
            Load = 0x0C,
            Control = 0x10,
            InterruptMask = 0x14,
            RawInterrupt = 0x18,
            MaskedInterrupt = 0x1C,
            InterruptClear = 0x20,
            Trim = 0x24,
        }
    }
}
