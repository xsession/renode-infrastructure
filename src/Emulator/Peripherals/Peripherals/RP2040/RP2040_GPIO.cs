//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;

namespace Antmicro.Renode.Peripherals.RP2040
{
    /// <summary>
    /// PADS_BANK0 (2.19.6.3): VOLTAGE_SELECT, GPIO0-29, SWCLK, SWD. Bits: SLEWFAST, SCHMITT, PDE, PUE, DRIVE, IE, OD.
    /// The pulls decide the level of an undriven pin; IE = 0 reads the input as 0.
    /// </summary>
    public class RP2040_Pads : RP2040_Peripheral
    {
        public RP2040_Pads(IMachine machine, int pins = 30, int resetBit = 8) : base(machine, resetBit)
        {
            regs = new uint[pins + 3];
            Reset();
        }

        public event Action Changed;

        public override void Reset()
        {
            regs[0] = 0;
            for(var i = 1; i < regs.Length; i++)
            {
                regs[i] = 0x56;
            }
            Changed?.Invoke();
        }

        public bool PullUp(int pin) => (regs[pin + 1] & 0x08) != 0;
        public bool PullDown(int pin) => (regs[pin + 1] & 0x04) != 0;
        public bool InputEnabled(int pin) => (regs[pin + 1] & 0x40) != 0;
        public bool OutputDisabled(int pin) => (regs[pin + 1] & 0x80) != 0;

        protected override uint Read(long offset) => offset / 4 < regs.Length ? regs[offset / 4] : 0;

        protected override void Write(long offset, uint value, uint mask)
        {
            if(offset / 4 < regs.Length)
            {
                regs[offset / 4] = Merge(regs[offset / 4], value, mask) & (offset == 0 ? 1u : 0xFFu);
                Changed?.Invoke();
            }
        }

        private readonly uint[] regs;
    }

    /// <summary>
    /// IO_BANK0 (2.19.6.1): GPIO0-29 STATUS/CTRL (FUNCSEL, OUTOVER, OEOVER, INOVER, IRQOVER), INTR0-3 (edge bits
    /// write-1-to-clear, level bits live), PROC0/PROC1/DORMANT_WAKE INTE/INTF/INTS. Owns the pins: peripherals
    /// drive them through <see cref="SetFunctionOutput"/> (function 5 = SIO, 4 = PWM, 6/7 = PIO0/1, 8 = clock out),
    /// the selected function and the overrides decide each pad. A pad reads its own output while output is
    /// enabled, else the level driven from outside (GPIO inputs 0-29, e.g. `gpio OnGPIO 15 true`), else its pull.
    /// Outputs 0-29 follow the pad levels; IRQ0/IRQ1 are IO_IRQ_BANK0 for core 0 and core 1.
    /// </summary>
    public class RP2040_IOBank : RP2040_Peripheral, INumberedGPIOOutput, IGPIOReceiver,
        IRegisterablePeripheral<IGPIOReceiver, NumberRegistrationPoint<int>>, IRegisterablePeripheral<IGPIOReceiver, NullRegistrationPoint>,
        IRegisterablePeripheral<IGPIOSender, NumberRegistrationPoint<int>>, IRegisterablePeripheral<IGPIOSender, NullRegistrationPoint>,
        IPinDriveSource
    {
        public RP2040_IOBank(IMachine machine, RP2040_Pads pads = null, int resetBit = 5) : base(machine, resetBit)
        {
            this.pads = pads;
            clock = new Antmicro.Renode.Peripherals.Timers.LimitTimer(machine.ClockSource, 1000000000, this, "ns", limit: ulong.MaxValue,
                direction: Antmicro.Renode.Time.Direction.Ascending, enabled: true, eventEnabled: false);
            var d = new Dictionary<int, IGPIO>();
            for(var i = 0; i < Pins; i++)
            {
                d[i] = new GPIO();
            }
            Connections = d;
            IRQ0 = new GPIO();
            IRQ1 = new GPIO();
            if(pads != null)
            {
                pads.Changed += Update;
            }
            Reset();
        }

        public const int Pins = 30;
        public IReadOnlyDictionary<int, IGPIO> Connections { get; }
        public GPIO IRQ0 { get; }
        public GPIO IRQ1 { get; }
        /// <summary>Raised with (pin, level) when a pad's input level changes.</summary>
        public event Action<int, bool> InputChanged;
        /// <summary>Raised just before pad inputs change (a PIO block catches up to the present first).</summary>
        public event Action InputChanging;
        /// <summary>Raised by <see cref="Synchronize"/>: blocks that run ahead in batches (PIO) catch up to now.</summary>
        public event Action Synchronizing;

        /// <summary>Virtual time (seconds) of the pin change being made: exact, also for changes a PIO block makes while
        /// catching up (it sets <see cref="TimeOverride"/>).</summary>
        public double Now => TimeOverride ?? clock.Value / 1e9;
        public double PreciseNow => clock.Value / 1e9;
        public double? TimeOverride { get; set; }

        /// <summary>Lets batch-run blocks catch up before somebody samples the pins.</summary>
        public void Synchronize()
        {
            Synchronizing?.Invoke();
        }

        public override void Reset()
        {
            for(var i = 0; i < Pins; i++)
            {
                ctrl[i] = 0x1F;
            }
            Array.Clear(intr, 0, intr.Length);
            Array.Clear(inte, 0, inte.Length);
            Array.Clear(intf, 0, intf.Length);
            Update();
        }

        // devices hanging on the pins (LEDs, buttons) can be registered here for the peripheral tree
        public void Register(IGPIOReceiver peripheral, NumberRegistrationPoint<int> registrationPoint) => machine.RegisterAsAChildOf(this, peripheral, registrationPoint);
        public void Register(IGPIOReceiver peripheral, NullRegistrationPoint registrationPoint) => machine.RegisterAsAChildOf(this, peripheral, registrationPoint);
        public void Unregister(IGPIOReceiver peripheral) => machine.UnregisterAsAChildOf(this, peripheral);
        public void Register(IGPIOSender peripheral, NumberRegistrationPoint<int> registrationPoint) => machine.RegisterAsAChildOf(this, peripheral, registrationPoint);
        public void Register(IGPIOSender peripheral, NullRegistrationPoint registrationPoint) => machine.RegisterAsAChildOf(this, peripheral, registrationPoint);
        public void Unregister(IGPIOSender peripheral) => machine.UnregisterAsAChildOf(this, peripheral);

        /// <summary>A peripheral's view of a pin (function number per the GPIO function table).</summary>
        public void SetFunctionOutput(int function, int pin, bool level, bool enable)
        {
            if(pin < 0 || pin >= Pins || function < 0 || function > 9)
            {
                return;
            }
            var bit = 1u << pin;
            var o = level ? funcOut[function] | bit : funcOut[function] & ~bit;
            var e = enable ? funcOe[function] | bit : funcOe[function] & ~bit;
            if(o == funcOut[function] && e == funcOe[function])
            {
                return;
            }
            funcOut[function] = o;
            funcOe[function] = e;
            if((ctrl[pin] & 0x1F) == function)
            {
                Update();
            }
        }

        /// <summary>Sets all of a function's outputs and enables at once (SIO, PIO).</summary>
        public void SetFunctionOutputs(int function, uint levels, uint enables)
        {
            if(funcOut[function] == levels && funcOe[function] == enables)
            {
                return;
            }
            funcOut[function] = levels;
            funcOe[function] = enables;
            Update();
        }

        public int FunctionOf(int pin) => (int)(ctrl[pin] & 0x1F);

        /// <summary>Input levels of all pads as seen by peripherals (after INOVER).</summary>
        public uint Inputs => inputs;

        /// <summary>Pins whose level changes too fast to be drawn as edges (fast PWM): their level at a given
        /// time comes from <see cref="FastLevel"/>.</summary>
        public uint FastPins
        {
            get => fastPins;
            set
            {
                fastPins = value;
                TimedPins = value | inputSources.Keys.Aggregate(0u, (m, p) => m | 1u << p);
            }
        }

        private uint fastPins;
        public Func<int, double, bool?> FastLevel { get; set; }

        /// <summary>Attach a time-varying input (a PDM microphone's bit stream, ...): <paramref name="source"/> gives
        /// the level of <paramref name="pin"/> at a time in seconds whenever a peripheral samples the pin (PIO IN, WAIT),
        /// while the MCU does not drive it. Null detaches.</summary>
        public void AttachInputSource(int pin, Func<double, bool> source)
        {
            if(source == null)
            {
                inputSources.Remove(pin);
            }
            else
            {
                inputSources[pin] = source;
            }
            TimedPins = FastPins | inputSources.Keys.Aggregate(0u, (m, p) => m | 1u << p);
        }

        /// <summary>Pins whose level must be asked for at the sampling time (<see cref="InputsAt"/>).</summary>
        public uint TimedPins { get; private set; }

        /// <summary>Inputs at time <paramref name="t"/> (seconds): <see cref="Inputs"/> with fast pins and attached
        /// input sources evaluated at t.</summary>
        public uint InputsAt(double t)
        {
            var v = inputs;
            var fast = FastPins;
            if(fast != 0 && FastLevel != null)
            {
                for(var pin = 0; pin < Pins; pin++)
                {
                    var b = 1u << pin;
                    if((fast & b) == 0 || FunctionOf(pin) != 4 || (oes & b) == 0)
                    {
                        continue;
                    }
                    var l = FastLevel(pin, t);
                    if(l.HasValue)
                    {
                        v = l.Value ? v | b : v & ~b;
                    }
                }
            }
            foreach(var kv in inputSources)
            {
                var b = 1u << kv.Key;
                if((oes & b) == 0)
                {
                    v = kv.Value(t) ? v | b : v & ~b;
                }
            }
            return v;
        }

        private readonly Dictionary<int, Func<double, bool>> inputSources = new Dictionary<int, Func<double, bool>>();

        /// <summary>Levels on the pads (for the outside world).</summary>
        public uint PadLevels => padLevels;

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= Pins)
            {
                return;
            }
            extDriven |= 1u << number;
            ext = value ? ext | (1u << number) : ext & ~(1u << number);
            Update();
        }

        /// <summary>A jumper wire: the level on pad <paramref name="from"/> drives pin <paramref name="to"/> from outside
        /// (pico-examples that loop a transmitter back to a receiver ask for these).</summary>
        public void Wire(int from, int to)
        {
            if(from < 0 || from >= Pins || to < 0 || to >= Pins || from == to)
            {
                return;
            }
            wires.RemoveAll(w => w.Item2 == to);
            wires.Add(Tuple.Create(from, to));
            Update();
        }

        /// <summary>Removes the jumper wires that drive <paramref name="to"/>.</summary>
        public void Unwire(int to)
        {
            wires.RemoveAll(w => w.Item2 == to);
            Release(to);
        }

        /// <summary>Starts recording the level changes of a pad (times in virtual seconds, see <see cref="PinEdges"/>).</summary>
        public void RecordPin(int pin)
        {
            recorded[pin] = new List<double>();
        }

        /// <summary>Times (virtual seconds) of the recorded level changes of a pad, space separated.</summary>
        public string PinEdges(int pin)
        {
            return recorded.TryGetValue(pin, out var l) ? string.Join(" ", l.Select(t => t.ToString("0.000000", System.Globalization.CultureInfo.InvariantCulture))) : "";
        }

        /// <summary>Level of a pad (0/1).</summary>
        public int PinLevel(int pin) => (int)((padLevels >> pin) & 1);

        /// <summary>Stops driving a pin from outside (it then reads its pull or its own output).</summary>
        public void Release(int pin)
        {
            extDriven &= ~(1u << pin);
            Update();
        }

        protected override uint Read(long offset)
        {
            if(offset < 0xF0)
            {
                var pin = (int)(offset / 8);
                if((offset & 4) != 0)
                {
                    return ctrl[pin];
                }
                var b = 1u << pin;
                var f = FunctionOf(pin);
                uint s = 0;
                if(f < 10 && (funcOut[f] & b) != 0) { s |= 1u << 8; }
                if((outs & b) != 0) { s |= 1u << 9; }
                if(f < 10 && (funcOe[f] & b) != 0) { s |= 1u << 12; }
                if((oes & b) != 0) { s |= 1u << 13; }
                if((raw & b) != 0) { s |= 1u << 17; }
                if((inputs & b) != 0) { s |= 1u << 19; }
                if((raw & b) != 0) { s |= 1u << 24; }
                if((IrqLevel(pin)) != 0) { s |= 1u << 26; }
                return s;
            }
            if(offset < 0x100) { return intr[(offset - 0xF0) / 4] | LevelBits((int)(offset - 0xF0) / 4); }
            if(offset < 0x110) { return inte[(offset - 0x100) / 4]; }
            if(offset < 0x120) { return intf[(offset - 0x110) / 4]; }
            if(offset < 0x130) { return Ints(0, (int)(offset - 0x120) / 4); }
            if(offset < 0x140) { return inte[4 + (offset - 0x130) / 4]; }
            if(offset < 0x150) { return intf[4 + (offset - 0x140) / 4]; }
            if(offset < 0x160) { return Ints(1, (int)(offset - 0x150) / 4); }
            if(offset < 0x170) { return inte[8 + (offset - 0x160) / 4]; }
            if(offset < 0x180) { return intf[8 + (offset - 0x170) / 4]; }
            if(offset < 0x190) { return Ints(2, (int)(offset - 0x180) / 4); }
            return 0;
        }

        protected override uint Peek(long offset) => offset >= 0xF0 && offset < 0x100 ? intr[(offset - 0xF0) / 4] : Read(offset);

        protected override void Write(long offset, uint value, uint mask)
        {
            if(offset < 0xF0)
            {
                if((offset & 4) != 0)
                {
                    var pin = (int)(offset / 8);
                    ctrl[pin] = Merge(ctrl[pin], value, mask) & 0x3033331F;
                    Update();
                }
                return;
            }
            if(offset < 0x100)
            {
                intr[(offset - 0xF0) / 4] &= ~(W1C(value, mask) & 0xCCCCCCCC);
            }
            else if(offset < 0x110) { inte[(offset - 0x100) / 4] = Merge(inte[(offset - 0x100) / 4], value, mask); }
            else if(offset < 0x120) { intf[(offset - 0x110) / 4] = Merge(intf[(offset - 0x110) / 4], value, mask); }
            else if(offset >= 0x130 && offset < 0x140) { inte[4 + (offset - 0x130) / 4] = Merge(inte[4 + (offset - 0x130) / 4], value, mask); }
            else if(offset >= 0x140 && offset < 0x150) { intf[4 + (offset - 0x140) / 4] = Merge(intf[4 + (offset - 0x140) / 4], value, mask); }
            else if(offset >= 0x160 && offset < 0x170) { inte[8 + (offset - 0x160) / 4] = Merge(inte[8 + (offset - 0x160) / 4], value, mask); }
            else if(offset >= 0x170 && offset < 0x180) { intf[8 + (offset - 0x170) / 4] = Merge(intf[8 + (offset - 0x170) / 4], value, mask); }
            UpdateIrq();
        }

        private uint IrqLevel(int pin)
        {
            var b = (raw & (1u << pin)) != 0;
            switch((ctrl[pin] >> 28) & 3)
            {
            case 1: b = !b; break;
            case 2: b = false; break;
            case 3: b = true; break;
            }
            return b ? 1u : 0;
        }

        private uint LevelBits(int reg)
        {
            uint v = 0;
            for(var k = 0; k < 8; k++)
            {
                var pin = reg * 8 + k;
                if(pin >= Pins)
                {
                    break;
                }
                v |= (IrqLevel(pin) != 0 ? 2u : 1u) << (4 * k);
            }
            return v;
        }

        private uint Ints(int proc, int reg)
        {
            return ((intr[reg] | LevelBits(reg)) & inte[proc * 4 + reg]) | intf[proc * 4 + reg];
        }

        private void Update()
        {
            for(var pass = 0; pass < 4; pass++)
            {
                UpdateOnce();
                var changed = false;
                foreach(var w in wires)
                {
                    var b = 1u << w.Item2;
                    // only a driven pad drives the wire; an undriven one leaves the far pin to its own pull
                    if((oes & (1u << w.Item1)) == 0)
                    {
                        if((extDriven & b) != 0)
                        {
                            extDriven &= ~b;
                            changed = true;
                        }
                        continue;
                    }
                    var level = (padLevels & (1u << w.Item1)) != 0;
                    if((extDriven & b) == 0 || ((ext & b) != 0) != level)
                    {
                        extDriven |= b;
                        ext = level ? ext | b : ext & ~b;
                        changed = true;
                    }
                }
                if(!changed)
                {
                    return;
                }
            }
        }

        private void UpdateOnce()
        {
            uint o = 0, e = 0;
            for(var pin = 0; pin < Pins; pin++)
            {
                var b = 1u << pin;
                var f = FunctionOf(pin);
                var po = f < 10 && (funcOut[f] & b) != 0;
                var pe = f < 10 && (funcOe[f] & b) != 0;
                switch((ctrl[pin] >> 8) & 3)
                {
                case 1: po = !po; break;
                case 2: po = false; break;
                case 3: po = true; break;
                }
                switch((ctrl[pin] >> 12) & 3)
                {
                case 1: pe = !pe; break;
                case 2: pe = false; break;
                case 3: pe = true; break;
                }
                if(pads != null && pads.OutputDisabled(pin))
                {
                    pe = false;
                }
                if(po) { o |= b; }
                if(pe) { e |= b; }
            }
            var driveChanged = outs != o || oes != e;
            outs = o;
            oes = e;
            if(driveChanged)
            {
                DriveChanged?.Invoke();
            }
            uint level = 0;
            for(var pin = 0; pin < Pins; pin++)
            {
                var b = 1u << pin;
                bool l;
                if((e & b) != 0)
                {
                    l = (o & b) != 0;
                }
                else if((extDriven & b) != 0)
                {
                    l = (ext & b) != 0;
                }
                else
                {
                    // pull-up only: 1; pull-down only or none: 0; both: bus keeper (holds the last level)
                    l = pads != null && pads.PullUp(pin) && (!pads.PullDown(pin) || (padLevels & b) != 0);
                }
                if(l)
                {
                    level |= b;
                }
            }
            var newRaw = level;
            uint inp = 0;
            for(var pin = 0; pin < Pins; pin++)
            {
                var b = 1u << pin;
                var l = (newRaw & b) != 0;
                if(pads != null && !pads.InputEnabled(pin))
                {
                    l = false;
                }
                switch((ctrl[pin] >> 16) & 3)
                {
                case 1: l = !l; break;
                case 2: l = false; break;
                case 3: l = true; break;
                }
                if(l)
                {
                    inp |= b;
                }
            }
            if(inp != inputs && InputChanging != null && !changing)
            {
                changing = true;
                try
                {
                    InputChanging();
                }
                finally
                {
                    changing = false;
                }
            }
            var oldRaw = raw;
            var oldInputs = inputs;
            var oldPads = padLevels;
            raw = newRaw;
            inputs = inp;
            padLevels = level;
            for(var pin = 0; pin < Pins; pin++)
            {
                var b = 1u << pin;
                var wasIrq = (oldRaw & b) != 0;
                var nowIrq = (raw & b) != 0;
                var irqOver = (ctrl[pin] >> 28) & 3;
                if(irqOver == 1)
                {
                    wasIrq = !wasIrq;
                    nowIrq = !nowIrq;
                }
                if(irqOver < 2 && wasIrq != nowIrq)
                {
                    intr[pin / 8] |= (nowIrq ? 8u : 4u) << (4 * (pin % 8));
                }
                if(((oldPads ^ level) & b) != 0)
                {
                    Connections[pin].Set((level & b) != 0);
                    if(recorded.TryGetValue(pin, out var rec))
                    {
                        rec.Add(Now);
                    }
                }
            }
            var changed = oldInputs ^ inp;
            if(changed != 0 && InputChanged != null)
            {
                for(var pin = 0; pin < Pins; pin++)
                {
                    if((changed & (1u << pin)) != 0)
                    {
                        InputChanged(pin, (inp & (1u << pin)) != 0);
                    }
                }
            }
            UpdateIrq();
        }

        private void UpdateIrq()
        {
            bool p0 = false, p1 = false;
            for(var r = 0; r < 4; r++)
            {
                p0 |= Ints(0, r) != 0;
                p1 |= Ints(1, r) != 0;
            }
            IRQ0.Set(p0);
            IRQ1.Set(p1);
        }

        private readonly uint[] ctrl = new uint[Pins];
        private readonly uint[] intr = new uint[4];
        private readonly uint[] inte = new uint[12];
        private readonly uint[] intf = new uint[12];
        private readonly uint[] funcOut = new uint[10];
        private readonly uint[] funcOe = new uint[10];
        /// <summary>+1: the pad is driven high, -1: driven low, 0: output disabled.</summary>
        public int PinDrive(int pin) => pin < 0 || pin >= Pins || (oes & (1u << pin)) == 0 ? 0 : ((outs & (1u << pin)) != 0 ? 1 : -1);

        public event Action DriveChanged;

        private uint outs, oes, raw, inputs, padLevels, ext, extDriven;
        private readonly RP2040_Pads pads;
        private readonly Dictionary<int, List<double>> recorded = new Dictionary<int, List<double>>();
        private readonly List<Tuple<int, int>> wires = new List<Tuple<int, int>>();
        private readonly Antmicro.Renode.Peripherals.Timers.LimitTimer clock;
        private bool changing;
    }

    /// <summary>
    /// SIO (2.3.1) at 0xD0000000, the single-cycle IO block seen separately by each core: CPUID, GPIO_IN/OUT/OE
    /// (with SET/CLR/XOR registers; GPIO function 5), the inter-core FIFOs (FIFO_ST VLD/RDY/WOF/ROE, FIFO_WR,
    /// FIFO_RD; 8 entries each way, SIO_IRQ_PROC0/1 on <see cref="IRQ0"/>/<see cref="IRQ1"/>), 32 spinlocks, the
    /// per-core hardware divider (results at once, CSR READY/DIRTY) and the per-core interpolators INTERP0/1
    /// (shift, mask, sign, cross input/result, add raw, force MSB, blend on INTERP0, clamp on INTERP1).
    /// </summary>
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord | AllowedTranslation.WordToDoubleWord)]
    public class RP2040_SIO : IDoubleWordPeripheral, IKnownSize
    {
        public RP2040_SIO(IMachine machine, RP2040_IOBank gpio, ICPU cpu1 = null)
        {
            this.machine = machine;
            this.gpio = gpio;
            this.cpu1 = cpu1;
            IRQ0 = new GPIO();
            IRQ1 = new GPIO();
            for(var c = 0; c < 2; c++)
            {
                interp[c, 0] = new Interp(false, false);
                interp[c, 1] = new Interp(true, true);
                interp[c, 0].IsInterp0 = true;
                interp[c, 1].IsInterp0 = false;
            }
            Reset();
        }

        public long Size => 0x1000;
        public GPIO IRQ0 { get; }
        public GPIO IRQ1 { get; }

        public void Reset()
        {
            gpioOut = gpioOe = 0;
            hiOut = hiOe = 0;
            fifo[0].Clear();
            fifo[1].Clear();
            wof[0] = wof[1] = roe[0] = roe[1] = false;
            spinlocks = 0;
            for(var c = 0; c < 2; c++)
            {
                dividend[c] = divisor[c] = quotient[c] = remainder[c] = 0;
                dirty[c] = false;
                interp[c, 0].Reset();
                interp[c, 1].Reset();
            }
            Push();
            UpdateIrq();
        }

        public uint ReadDoubleWord(long offset)
        {
            var core = Core;
            if(offset >= 0x100 && offset < 0x180)
            {
                var n = (int)(offset - 0x100) / 4;
                if((spinlocks & (1u << n)) != 0)
                {
                    return 0;
                }
                spinlocks |= 1u << n;
                return 1u << n;
            }
            if(offset >= 0x80 && offset < 0x100)
            {
                return interp[core, (offset - 0x80) / 0x40].Read((int)((offset - 0x80) % 0x40));
            }
            switch(offset)
            {
            case 0x00: return (uint)core;
            case 0x04: return gpio.Inputs;
            case 0x08: return 0x02;                     // QSPI: SS high
            case 0x10: case 0x14: case 0x18: case 0x1C: return gpioOut;
            case 0x20: case 0x24: case 0x28: case 0x2C: return gpioOe;
            case 0x30: case 0x34: case 0x38: case 0x3C: return hiOut;
            case 0x40: case 0x44: case 0x48: case 0x4C: return hiOe;
            case 0x50:
                return (fifo[core].Count > 0 ? 1u : 0) | (fifo[1 - core].Count < 8 ? 2u : 0) | (wof[core] ? 4u : 0) | (roe[core] ? 8u : 0);
            case 0x58:
                if(fifo[core].Count == 0)
                {
                    roe[core] = true;
                    UpdateIrq();
                    return 0;
                }
                var v = fifo[core].Dequeue();
                UpdateIrq();
                return v;
            case 0x5C: return spinlocks;
            case 0x60: case 0x68: return dividend[core];
            case 0x64: case 0x6C: return divisor[core];
            case 0x70:
                dirty[core] = false;
                return quotient[core];
            case 0x74: return remainder[core];
            case 0x78: return 1u | (dirty[core] ? 2u : 0);
            default: return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            var core = Core;
            if(offset >= 0x100 && offset < 0x180)
            {
                spinlocks &= ~(1u << (int)((offset - 0x100) / 4));
                return;
            }
            if(offset >= 0x80 && offset < 0x100)
            {
                interp[core, (offset - 0x80) / 0x40].Write((int)((offset - 0x80) % 0x40), value);
                return;
            }
            switch(offset)
            {
            case 0x10: gpioOut = value & Mask; Push(); break;
            case 0x14: gpioOut |= value & Mask; Push(); break;
            case 0x18: gpioOut &= ~value; Push(); break;
            case 0x1C: gpioOut ^= value & Mask; Push(); break;
            case 0x20: gpioOe = value & Mask; Push(); break;
            case 0x24: gpioOe |= value & Mask; Push(); break;
            case 0x28: gpioOe &= ~value; Push(); break;
            case 0x2C: gpioOe ^= value & Mask; Push(); break;
            case 0x30: hiOut = value & 0x3F; break;
            case 0x34: hiOut |= value & 0x3F; break;
            case 0x38: hiOut &= ~value; break;
            case 0x3C: hiOut ^= value & 0x3F; break;
            case 0x40: hiOe = value & 0x3F; break;
            case 0x44: hiOe |= value & 0x3F; break;
            case 0x48: hiOe &= ~value; break;
            case 0x4C: hiOe ^= value & 0x3F; break;
            case 0x50:
                wof[core] = false;
                roe[core] = false;
                UpdateIrq();
                break;
            case 0x54:
                if(fifo[1 - core].Count >= 8)
                {
                    wof[core] = true;
                }
                else
                {
                    fifo[1 - core].Enqueue(value);
                }
                UpdateIrq();
                break;
            case 0x60: dividend[core] = value; Divide(core, false); break;
            case 0x64: divisor[core] = value; Divide(core, false); break;
            case 0x68: dividend[core] = value; Divide(core, true); break;
            case 0x6C: divisor[core] = value; Divide(core, true); break;
            case 0x70: quotient[core] = value; dirty[core] = true; break;
            case 0x74: remainder[core] = value; dirty[core] = true; break;
            }
        }

        private int Core
        {
            get
            {
                if(cpu1 != null && machine.SystemBus.TryGetCurrentCPU(out var cpu) && cpu == cpu1)
                {
                    return 1;
                }
                return 0;
            }
        }

        private void Divide(int c, bool signed)
        {
            dirty[c] = true;
            if(signed)
            {
                var a = (int)dividend[c];
                var b = (int)divisor[c];
                if(b == 0)
                {
                    quotient[c] = a < 0 ? 1u : 0xFFFFFFFF;
                    remainder[c] = (uint)a;
                }
                else if(a == int.MinValue && b == -1)
                {
                    quotient[c] = 0x80000000;
                    remainder[c] = 0;
                }
                else
                {
                    quotient[c] = (uint)(a / b);
                    remainder[c] = (uint)(a % b);
                }
            }
            else
            {
                var a = dividend[c];
                var b = divisor[c];
                if(b == 0)
                {
                    quotient[c] = 0xFFFFFFFF;
                    remainder[c] = a;
                }
                else
                {
                    quotient[c] = a / b;
                    remainder[c] = a % b;
                }
            }
        }

        private void Push()
        {
            gpio?.SetFunctionOutputs(5, gpioOut, gpioOe);
        }

        private void UpdateIrq()
        {
            IRQ0.Set(fifo[0].Count > 0 || wof[0] || roe[0]);
            IRQ1.Set(fifo[1].Count > 0 || wof[1] || roe[1]);
        }

        private const uint Mask = 0x3FFFFFFF;
        private readonly IMachine machine;
        private readonly RP2040_IOBank gpio;
        private readonly ICPU cpu1;
        private uint gpioOut, gpioOe, hiOut, hiOe, spinlocks;
        private readonly Queue<uint>[] fifo = { new Queue<uint>(), new Queue<uint>() };
        private readonly bool[] wof = new bool[2], roe = new bool[2], dirty = new bool[2];
        private readonly uint[] dividend = new uint[2], divisor = new uint[2], quotient = new uint[2], remainder = new uint[2];
        private readonly Interp[,] interp = new Interp[2, 2];

        private class Interp
        {
            public Interp(bool clamp, bool unused)
            {
                hasClamp = clamp;
            }

            public bool IsInterp0 { get; set; }

            public void Reset()
            {
                accum[0] = accum[1] = 0;
                bases[0] = bases[1] = bases[2] = 0;
                ctrl[0] = ctrl[1] = 0;
            }

            public uint Read(int off)
            {
                switch(off)
                {
                case 0x00: return accum[0];
                case 0x04: return accum[1];
                case 0x08: return bases[0];
                case 0x0C: return bases[1];
                case 0x10: return bases[2];
                case 0x14: { var r = Compute(); WriteBack(r); return r.Lane0; }
                case 0x18: { var r = Compute(); WriteBack(r); return r.Lane1; }
                case 0x1C: { var r = Compute(); WriteBack(r); return r.Full; }
                case 0x20: return Compute().Lane0;
                case 0x24: return Compute().Lane1;
                case 0x28: return Compute().Full;
                case 0x2C: return ctrl[0] | Overflow(0);
                case 0x30: return ctrl[1];
                case 0x34: return Compute().Sm0;
                case 0x38: return Compute().Sm1;
                default: return 0;
                }
            }

            public void Write(int off, uint v)
            {
                switch(off)
                {
                case 0x00: accum[0] = v; break;
                case 0x04: accum[1] = v; break;
                case 0x08: bases[0] = v; break;
                case 0x0C: bases[1] = v; break;
                case 0x10: bases[2] = v; break;
                case 0x2C: ctrl[0] = v & (IsInterp0 ? 0x01BFFFFFu : 0x01DFFFFFu); break;
                case 0x30: ctrl[1] = v & 0x001FFFFF; break;
                case 0x34: accum[0] += v; break;
                case 0x38: accum[1] += v; break;
                case 0x3C:
                    // in blend mode BASE0 follows lane 1's SIGNED too
                    var blending = IsInterp0 && (ctrl[0] & 0x200000) != 0;
                    bases[0] = Ext(v & 0xFFFF, ((blending ? ctrl[1] : ctrl[0]) & 0x8000) != 0);
                    bases[1] = Ext(v >> 16, (ctrl[1] & 0x8000) != 0);
                    break;
                }
            }

            private static uint Ext(uint h, bool signed) => signed ? (uint)(int)(short)h : h;

            private struct Result
            {
                public uint Lane0, Lane1, Full, Sm0, Sm1;
            }

            private uint Overflow(int lane)
            {
                uint o0 = LaneOverflow(0) ? 1u : 0, o1 = LaneOverflow(1) ? 1u : 0;
                return (o0 << 23) | (o1 << 24) | ((o0 | o1) << 25);
            }

            private bool LaneOverflow(int lane)
            {
                var c = ctrl[lane];
                var input = (c & 0x10000) != 0 ? accum[1 - lane] : accum[lane];
                var shift = (int)(c & 0x1F);
                var shifted = input >> shift;
                var msb = (int)((c >> 10) & 0x1F);
                var lsb = (int)((c >> 5) & 0x1F);
                var above = msb == 31 ? 0u : ~((1u << (msb + 1)) - 1);
                return (shifted & above) != 0;
            }

            private static uint Mask(int lsb, int msb)
            {
                if(msb < lsb)
                {
                    return 0;
                }
                var width = msb - lsb + 1;
                var m = width >= 32 ? 0xFFFFFFFF : ((1u << width) - 1);
                return m << lsb;
            }

            private uint ShiftMask(int lane)
            {
                var c = ctrl[lane];
                var input = (c & 0x10000) != 0 ? accum[1 - lane] : accum[lane];
                var shift = (int)(c & 0x1F);
                var lsb = (int)((c >> 5) & 0x1F);
                var msb = (int)((c >> 10) & 0x1F);
                var v = (input >> shift) & Mask(lsb, msb);
                if((c & 0x8000) != 0 && msb < 31 && (v & (1u << msb)) != 0)
                {
                    v |= ~((1u << (msb + 1)) - 1);
                }
                return v;
            }

            private Result Compute()
            {
                var sm0 = ShiftMask(0);
                var sm1 = ShiftMask(1);
                var raw0 = (ctrl[0] & 0x10000) != 0 ? accum[1] : accum[0];
                var raw1 = (ctrl[1] & 0x10000) != 0 ? accum[0] : accum[1];
                var add0 = (ctrl[0] & 0x40000) != 0 ? raw0 : sm0;
                var add1 = (ctrl[1] & 0x40000) != 0 ? raw1 : sm1;
                var blend = IsInterp0 && (ctrl[0] & 0x200000) != 0;
                var clamp = !IsInterp0 && hasClamp && (ctrl[0] & 0x400000) != 0;
                uint lane0, lane1, full;
                if(blend)
                {
                    // lane 1: BASE0 + floor(alpha x (BASE1 - BASE0) / 256), the difference taken without wrapping,
                    // signed or unsigned by lane 1's SIGNED; lane 0 gives alpha; FULL leaves lane 1 out
                    var alpha = sm1 & 0xFF;
                    long b0, b1;
                    if((ctrl[1] & 0x8000) != 0)
                    {
                        b0 = (int)bases[0];
                        b1 = (int)bases[1];
                    }
                    else
                    {
                        b0 = bases[0];
                        b1 = bases[1];
                    }
                    var diff = (b1 - b0) * alpha;
                    var step = diff >= 0 ? diff / 256 : -((-diff + 255) / 256);
                    lane1 = (uint)(b0 + (int)step);
                    lane0 = alpha;
                    full = bases[2] + sm0;
                    lane1 |= ((ctrl[1] >> 19) & 3) << 28;
                    return new Result { Lane0 = lane0, Lane1 = lane1, Full = full, Sm0 = sm0, Sm1 = sm1 };
                }
                else
                {
                    lane0 = bases[0] + add0;
                    lane1 = bases[1] + add1;
                    full = bases[2] + sm0 + sm1;
                    if(clamp)
                    {
                        if((ctrl[0] & 0x8000) != 0)
                        {
                            var s = (int)sm0;
                            lane0 = (uint)(s < (int)bases[0] ? (int)bases[0] : s > (int)bases[1] ? (int)bases[1] : s);
                        }
                        else
                        {
                            lane0 = sm0 < bases[0] ? bases[0] : sm0 > bases[1] ? bases[1] : sm0;
                        }
                    }
                }
                lane0 |= ((ctrl[0] >> 19) & 3) << 28;
                lane1 |= ((ctrl[1] >> 19) & 3) << 28;
                return new Result { Lane0 = lane0, Lane1 = lane1, Full = full, Sm0 = sm0, Sm1 = sm1 };
            }

            private void WriteBack(Result r)
            {
                var a0 = (ctrl[0] & 0x20000) != 0 ? r.Lane1 : r.Lane0;
                var a1 = (ctrl[1] & 0x20000) != 0 ? r.Lane0 : r.Lane1;
                accum[0] = a0;
                accum[1] = a1;
            }

            private readonly bool hasClamp;
            private readonly uint[] accum = new uint[2];
            private readonly uint[] bases = new uint[3];
            private readonly uint[] ctrl = new uint[2];
        }
    }
}
