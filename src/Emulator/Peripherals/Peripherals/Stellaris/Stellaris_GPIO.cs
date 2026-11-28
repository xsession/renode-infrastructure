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
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.GPIOPort
{
    /// <summary>
    /// GPIO port of the TI Stellaris LM3S family ("General-Purpose Input/Outputs"): eight pins.
    /// <list type="bullet">
    /// <item>DATA at 0x000-0x3FC: address bits 9:2 mask the pins an access reads or writes. DIR, AFSEL, ODR, PUR,
    /// PDR, DEN, the drive and slew settings; LOCK (0x4C4F434B unlocks) and CR guard the commit-protected pins
    /// (<c>committedPins</c>, the JTAG pins of port C and NMI).</item>
    /// <item>Interrupts: IS (level), IBE (both edges), IEV (rising / high), IM, RIS, MIS, ICR; IRQ is the port's
    /// line.</item>
    /// <item>A pin's level: the peripheral (input 8 + pin) when AFSEL is set and a model drives it, else DATA when
    /// it is an output, else what is outside (inputs 0-7, buttons), else its pull (PUR high, PDR low), else low.
    /// Outputs 0-7 are the pin levels; <see cref="PinChanged"/> serves models that watch pins.</item>
    /// </list>
    /// </summary>
    public class Stellaris_GPIO : BaseGPIOPort, IDoubleWordPeripheral, IBytePeripheral, IKnownSize
    {
        public Stellaris_GPIO(IMachine machine, uint committedPins = 0) : base(machine, Pins)
        {
            this.committedPins = committedPins;
            IRQ = new GPIO();
            registers = new DoubleWordRegisterCollection(this);
            DefineRegisters();
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            registers.Reset();
            data = 0;
            Array.Clear(function, 0, Pins);
            Array.Clear(functionDriven, 0, Pins);
            rawInterrupt = 0;
            locked = true;
            Update();
            IRQ.Unset();
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        public event Action<int, bool> PinChanged;

        public override void OnGPIO(int number, bool value)
        {
            if(number >= 0 && number < Pins)
            {
                external[number] = value;
            }
            else if(number >= Pins && number < 2 * Pins)
            {
                function[number - Pins] = value;
                functionDriven[number - Pins] = true;
            }
            else
            {
                this.Log(LogLevel.Warning, "Input {0} out of range", number);
                return;
            }
            Update();
        }

        public bool GetPinLevel(int pin) => (levels & (1u << pin)) != 0;

        /// <summary>True when the pin is handed to its peripheral (AFSEL).</summary>
        public bool IsAlternate(int pin) => (alternate.Value & (1u << pin)) != 0;

        public uint ReadDoubleWord(long offset)
        {
            if(offset < 0x400)
            {
                var mask = (uint)(offset >> 2) & 0xFF;
                // outputs read their latch, inputs and open-drain outputs the pin
                var driven = (uint)direction.Value & ~(uint)openDrain.Value;
                return ((levels & ~driven) | (data & driven)) & mask;
            }
            return registers.Read(offset);
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset < 0x400)
            {
                var mask = (uint)(offset >> 2) & 0xFF;
                data = (data & ~mask) | (value & mask);
                Update();
                return;
            }
            registers.Write(offset, value);
        }

        public byte ReadByte(long offset) => (byte)(ReadDoubleWord(offset & ~3L) >> (int)(8 * (offset & 3)));

        public void WriteByte(long offset, byte value)
        {
            if(offset < 0x400 && (offset & 3) == 0)
            {
                WriteDoubleWord(offset, value);
                return;
            }
            this.Log(LogLevel.Warning, "Byte write to 0x{0:X} ignored", offset);
        }

        private void DefineRegisters()
        {
            direction = Define(0x400, "DIR");
            interruptSense = Define(0x404, "IS");
            bothEdges = Define(0x408, "IBE");
            interruptEvent = Define(0x40C, "IEV");
            interruptMask = Define(0x410, "IM");
            registers.DefineRegister(0x414).WithValueField(0, 8, FieldMode.Read, valueProviderCallback: _ => rawInterrupt, name: "RIS");
            registers.DefineRegister(0x418).WithValueField(0, 8, FieldMode.Read, valueProviderCallback: _ => rawInterrupt & interruptMask.Value, name: "MIS");
            registers.DefineRegister(0x41C).WithValueField(0, 8, FieldMode.Write, writeCallback: (_, value) =>
            {
                rawInterrupt &= ~(uint)value;
                // a level that holds is pending again
                Detect(-1, false);
            }, name: "ICR");
            alternate = Define(0x420, "AFSEL", committedPins);
            foreach(var offset in new long[] { 0x500, 0x504, 0x508, 0x50C, 0x510, 0x514, 0x518, 0x51C, 0x528, 0x52C })
            {
                var field = Define(offset, "PAD" + offset.ToString("X"), offset == 0x500 ? 0xFFu : offset == 0x51C ? committedPins : 0u);
                if(offset == 0x510)
                {
                    pullUp = field;
                }
                else if(offset == 0x514)
                {
                    pullDown = field;
                }
                else if(offset == 0x50C)
                {
                    openDrain = field;
                }
            }
            registers.DefineRegister(0x520).WithValueField(0, 32, valueProviderCallback: _ => locked ? 1u : 0u,
                writeCallback: (_, value) => locked = value != 0x4C4F434B, name: "LOCK");
            registers.DefineRegister(0x524).WithValueField(0, 8, out commit, name: "CR");
            // peripheral and PrimeCell identification
            uint[] id = { 0x00, 0x00, 0x00, 0x00, 0x61, 0x00, 0x18, 0x01, 0x0D, 0xF0, 0x05, 0xB1 };
            for(var i = 0; i < id.Length; i++)
            {
                var value = id[i];
                registers.DefineRegister(0xFD0 + 4 * i).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => value);
            }
        }

        private IValueRegisterField Define(long offset, string name, uint reset = 0)
        {
            IValueRegisterField field = null;
            registers.DefineRegister(offset, reset).WithValueField(0, 8, out field, writeCallback: (old, value) =>
            {
                // commit-protected pins keep AFSEL, PUR, PDR, DEN unless unlocked and committed
                var guarded = committedPins & ~(uint)commit.Value;
                if(guarded != 0 && (offset == 0x420 || offset == 0x510 || offset == 0x514 || offset == 0x51C))
                {
                    field.Value = (old & guarded) | (value & ~guarded);
                }
                Update();
            }, name: name);
            return field;
        }

        private bool ComputeLevel(int pin)
        {
            var bit = 1u << pin;
            if((alternate.Value & bit) != 0 && functionDriven[pin])
            {
                return function[pin];
            }
            if((direction.Value & bit) != 0)
            {
                if((data & bit) != 0 && (openDrain.Value & bit) != 0)
                {
                    // open drain (ODR) driving 1 releases the line: what the outside pulls it to, high by default
                    // (an I2C bus's pull-up)
                    return external[pin] ?? true;
                }
                return (data & bit) != 0;
            }
            if(external[pin].HasValue)
            {
                return external[pin].Value;
            }
            if((pullUp.Value & bit) != 0)
            {
                return true;
            }
            return false;
        }

        private void Update()
        {
            for(var pin = 0; pin < Pins; pin++)
            {
                var level = ComputeLevel(pin);
                var bit = 1u << pin;
                if(level == ((levels & bit) != 0))
                {
                    continue;
                }
                levels = level ? levels | bit : levels & ~bit;
                Connections[pin].Set(level);
                PinChanged?.Invoke(pin, level);
                Detect(pin, level);
            }
            Detect(-1, false);
        }

        /// <summary>Interrupt detection: an edge on <paramref name="pin"/> (-1: re-check the levels).</summary>
        private void Detect(int pin, bool level)
        {
            for(var i = 0; i < Pins; i++)
            {
                var bit = 1u << i;
                var current = i == pin ? level : (levels & bit) != 0;
                if((interruptSense.Value & bit) != 0)
                {
                    if(current == ((interruptEvent.Value & bit) != 0))
                    {
                        rawInterrupt |= bit;
                    }
                }
                else if(i == pin)
                {
                    if((bothEdges.Value & bit) != 0 || level == ((interruptEvent.Value & bit) != 0))
                    {
                        rawInterrupt |= bit;
                    }
                }
            }
            IRQ.Set((rawInterrupt & interruptMask.Value) != 0);
        }

        private uint data;
        private uint levels;
        private uint rawInterrupt;
        private bool locked = true;
        private IValueRegisterField direction;
        private IValueRegisterField interruptSense;
        private IValueRegisterField bothEdges;
        private IValueRegisterField interruptEvent;
        private IValueRegisterField interruptMask;
        private IValueRegisterField alternate;
        private IValueRegisterField pullUp;
        private IValueRegisterField openDrain;
        private IValueRegisterField pullDown;
        private IValueRegisterField commit;
        private readonly bool?[] external = new bool?[Pins];
        private readonly bool[] function = new bool[Pins];
        private readonly bool[] functionDriven = new bool[Pins];
        private readonly DoubleWordRegisterCollection registers;
        private readonly uint committedPins;

        private const int Pins = 8;
    }
}
