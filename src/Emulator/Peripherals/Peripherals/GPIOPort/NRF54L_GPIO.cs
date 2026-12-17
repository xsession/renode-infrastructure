//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.GPIOPort
{
    /// <summary>
    /// nRF54L GPIO port (P0 at 0x5010A000, P1 0x500D8200, P2 0x50050400; size 0x300). Register layout from the nRF54L15
    /// MDK SVD (GLOBAL_P2_NS): OUT 0x000, OUTSET 0x004, OUTCLR 0x008, IN 0x00C, DIR 0x010, DIRSET 0x014, DIRCLR 0x018,
    /// LATCH 0x020, DETECTMODE 0x024, PIN_CNF[n] 0x080 + 4n (reset 0x00000002: input buffer disconnected).
    /// The nRF52 port (NRF52840_GPIO) has the same registers 0x500 higher and PIN_CNF at 0x700, so it cannot be reused.
    ///
    /// PIN_CNF: DIR bit 0, INPUT bit 1 (1 = input buffer disconnected: IN reads 0), PULL bits 3:2 (1 down, 3 up), SENSE
    /// bits 17:16 (2 high, 3 low). A pin with DIR = 1 drives its GPIO output with OUT; an input pin reads the level given
    /// on GPIO input n (or its pull when nothing drives it). SENSE sets the pin's LATCH bit when the pin matches its sense
    /// level (DETECTMODE 1: latched detect); <see cref="Detect"/> is high while any sensed pin matches (DETECTMODE 0) or any
    /// LATCH bit is set (DETECTMODE 1). Writing 1 to a LATCH bit clears it. DRIVE and CTRLSEL (pin owner) are stored.
    /// </summary>
    public class NRF54L_GPIO : BaseGPIOPort, IDoubleWordPeripheral, IKnownSize
    {
        public NRF54L_GPIO(IMachine machine, int numberOfPins = 32) : base(machine, numberOfPins)
        {
            this.numberOfPins = numberOfPins;
            Detect = new GPIO();
            pinConfig = new uint[numberOfPins];
            externallyDriven = new bool[numberOfPins];
            registers = new DoubleWordRegisterCollection(this, DefineRegisters());
            Reset();
        }

        public long Size => 0x300;

        public GPIO Detect { get; }

        public uint ReadDoubleWord(long offset) => registers.Read(offset);

        public void WriteDoubleWord(long offset, uint value)
        {
            registers.Write(offset, value);
        }

        public override void Reset()
        {
            base.Reset();
            registers.Reset();
            outValue = 0;
            latch = 0;
            for(var i = 0; i < numberOfPins; i++)
            {
                pinConfig[i] = 0x2;
                externallyDriven[i] = false;
            }
            Update();
        }

        public override void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= numberOfPins)
            {
                this.Log(LogLevel.Warning, "No pin {0}", number);
                return;
            }
            base.OnGPIO(number, value);
            externallyDriven[number] = true;
            Update();
        }

        /// <summary>Levels of all pins as seen on the pads (outputs and driven inputs).</summary>
        public uint Pins
        {
            get
            {
                uint v = 0;
                for(var i = 0; i < numberOfPins; i++)
                {
                    if(Level(i))
                    {
                        v |= 1u << i;
                    }
                }
                return v;
            }
        }

        private Dictionary<long, DoubleWordRegister> DefineRegisters()
        {
            var map = new Dictionary<long, DoubleWordRegister>
            {
                {0x000, new DoubleWordRegister(this).WithValueField(0, 32, name: "OUT",
                    valueProviderCallback: _ => outValue, writeCallback: (_, v) => { outValue = (uint)v; Update(); })},
                {0x004, new DoubleWordRegister(this).WithValueField(0, 32, name: "OUTSET",
                    valueProviderCallback: _ => outValue, writeCallback: (_, v) => { outValue |= (uint)v; Update(); })},
                {0x008, new DoubleWordRegister(this).WithValueField(0, 32, name: "OUTCLR",
                    valueProviderCallback: _ => outValue, writeCallback: (_, v) => { outValue &= ~(uint)v; Update(); })},
                {0x00C, new DoubleWordRegister(this).WithValueField(0, 32, FieldMode.Read, name: "IN",
                    valueProviderCallback: _ => InValue())},
                {0x010, new DoubleWordRegister(this).WithValueField(0, 32, name: "DIR",
                    valueProviderCallback: _ => DirValue(), writeCallback: (_, v) => SetDir((uint)v, 0xFFFFFFFF))},
                {0x014, new DoubleWordRegister(this).WithValueField(0, 32, name: "DIRSET",
                    valueProviderCallback: _ => DirValue(), writeCallback: (_, v) => SetDir(0xFFFFFFFF, (uint)v))},
                {0x018, new DoubleWordRegister(this).WithValueField(0, 32, name: "DIRCLR",
                    valueProviderCallback: _ => DirValue(), writeCallback: (_, v) => SetDir(0, (uint)v))},
                {0x020, new DoubleWordRegister(this).WithValueField(0, 32, name: "LATCH",
                    valueProviderCallback: _ => latch, writeCallback: (_, v) => { latch &= ~(uint)v; Update(); })},
                {0x024, new DoubleWordRegister(this).WithFlag(0, out detectLatched, name: "DETECTMODE",
                    changeCallback: (_, __) => Update()).WithReservedBits(1, 31)},
            };
            for(var i = 0; i < numberOfPins; i++)
            {
                var pin = i;
                map.Add(0x080 + 4 * pin, new DoubleWordRegister(this, 0x2).WithValueField(0, 32, name: $"PIN_CNF[{pin}]",
                    valueProviderCallback: _ => pinConfig[pin], writeCallback: (_, v) => { pinConfig[pin] = (uint)v & 0x7003070F; Update(); }));
            }
            return map;
        }

        private uint DirValue()
        {
            uint v = 0;
            for(var i = 0; i < numberOfPins; i++)
            {
                if((pinConfig[i] & 1) != 0)
                {
                    v |= 1u << i;
                }
            }
            return v;
        }

        // DIR bits of `mask` become those of `value`
        private void SetDir(uint value, uint mask)
        {
            for(var i = 0; i < numberOfPins; i++)
            {
                if((mask & (1u << i)) != 0)
                {
                    pinConfig[i] = (pinConfig[i] & ~1u) | ((value >> i) & 1);
                }
            }
            Update();
        }

        private bool IsOutput(int pin) => (pinConfig[pin] & 1) != 0;

        private bool Level(int pin)
        {
            if(IsOutput(pin))
            {
                return (outValue & (1u << pin)) != 0;
            }
            if(externallyDriven[pin])
            {
                return State[pin];
            }
            return ((pinConfig[pin] >> 2) & 3) == 3;               // pull-up
        }

        private uint InValue()
        {
            uint v = 0;
            for(var i = 0; i < numberOfPins; i++)
            {
                if((pinConfig[i] & 2) == 0 && Level(i))
                {
                    v |= 1u << i;
                }
            }
            return v;
        }

        private void Update()
        {
            var detect = false;
            for(var i = 0; i < numberOfPins; i++)
            {
                if(IsOutput(i))
                {
                    Connections[i].Set((outValue & (1u << i)) != 0);
                }
                var sense = (pinConfig[i] >> 16) & 3;
                if(sense >= 2 && (pinConfig[i] & 2) == 0 && Level(i) == (sense == 2))
                {
                    latch |= 1u << i;
                    detect = true;
                }
            }
            Detect.Set(detectLatched.Value ? latch != 0 : detect);
        }

        private uint outValue;
        private uint latch;
        private IFlagRegisterField detectLatched;
        private readonly uint[] pinConfig;
        private readonly bool[] externallyDriven;
        private readonly int numberOfPins;
        private readonly DoubleWordRegisterCollection registers;
    }
}
