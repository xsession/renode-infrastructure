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
using Antmicro.Renode.Peripherals.GPIOPort;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// <summary>
    /// Switch matrix of the NXP LPC81x (UM10601 chapter 7). PINASSIGN0-8 give each movable function a pin
    /// (0xFF: none). The function index counts the byte fields in order: 0 U0_TXD ... 23 CTIN_0, 27-30 CTOUT_0-3,
    /// 31 I2C_SDA, 32 I2C_SCL, 33 ACMP_O, 34 CLKOUT, 35 GPIO_INT_BMAT.
    /// <list type="bullet">
    /// <item>Input n is the output signal of movable function n. The switch matrix drives it onto the assigned
    /// pin (<see cref="LPC8xx_GPIO.SetFunction"/>), so a timer's PWM output reaches an LED.</item>
    /// <item>Output n is the level of the pin input function n is assigned to (e.g. 23-26: CTIN_0-3 to the
    /// SCT inputs); it follows the pin.</item>
    /// <item>PINENABLE0 (the fixed functions) is kept.</item>
    /// </list>
    /// </summary>
    public class LPC8xx_SWM : BasicDoubleWordPeripheral, IKnownSize, IGPIOReceiver, INumberedGPIOOutput
    {
        public LPC8xx_SWM(IMachine machine, LPC8xx_GPIO gpio) : base(machine)
        {
            this.gpio = gpio;
            var outputs = new Dictionary<int, IGPIO>();
            for(var i = 0; i < NumberOfFunctions; i++)
            {
                outputs[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(outputs);
            gpio.PinChanged += (pin, level) =>
            {
                for(var f = 0; f < NumberOfFunctions; f++)
                {
                    if(assignedPins[f] == pin && !IsOutputFunction(f))
                    {
                        Connections[f].Set(level);
                    }
                }
            };
            for(var f = 0; f < NumberOfFunctions; f++)
            {
                assignedPins[f] = 0xFF;
            }
            DefineRegisters();
        }

        public override void Reset()
        {
            base.Reset();
            Array.Clear(functionLevels, 0, functionLevels.Length);
            for(var f = 0; f < NumberOfFunctions; f++)
            {
                assignedPins[f] = 0xFF;
            }
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= NumberOfFunctions)
            {
                return;
            }
            functionLevels[number] = value;
            // a model drives this function: from now on it owns its pin
            functionHasSource[number] = true;
            if(assignedPins[number] != 0xFF)
            {
                gpio.SetFunction(assignedPins[number], value);
            }
        }

        /// <summary>The pin movable function <paramref name="function"/> is assigned to (0xFF: none).</summary>
        public int AssignedPin(int function) => function >= 0 && function < NumberOfFunctions ? assignedPins[function] : 0xFF;

        public long Size => 0x1000;

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        private static bool IsOutputFunction(int function)
        {
            // functions that drive their pin: TXD, RTS, SCLK, SPI SCK/MOSI/MISO/SSEL, CTOUT, I2C, ACMP_O, CLKOUT, BMAT
            switch(function)
            {
            case 0: case 2: case 4: case 5: case 7: case 9: case 10: case 12: case 14:
            case 15: case 16: case 17: case 18: case 19: case 20: case 21: case 22:
            case 27: case 28: case 29: case 30: case 31: case 32: case 33: case 34: case 35:
                return true;
            }
            return false;
        }

        private void Assign(int function, int pin)
        {
            var previous = assignedPins[function];
            if(previous == pin)
            {
                return;
            }
            assignedPins[function] = pin;
            if(!IsOutputFunction(function))
            {
                // an input function now sees its new pin
                Connections[function].Set(pin != 0xFF && gpio.GetPinLevel(pin));
                return;
            }
            if(previous != 0xFF)
            {
                gpio.SetFunction(previous, null);
            }
            // functions with a signal source take the pin at once; the others (USART, SPI pins of models that do
            // not drive them) leave it to the GPIO
            if(pin != 0xFF && functionHasSource[function])
            {
                gpio.SetFunction(pin, functionLevels[function]);
            }
        }

        private void DefineRegisters()
        {
            for(var r = 0; r < 9; r++)
            {
                var register = r;
                var reg = RegistersCollection.DefineRegister(4 * register, 0xFFFFFFFF);
                for(var b = 0; b < 4; b++)
                {
                    var function = 4 * register + b;
                    if(function >= NumberOfFunctions)
                    {
                        reg.WithValueField(8 * b, 8, name: "unused");
                        continue;
                    }
                    reg.WithValueField(8 * b, 8, valueProviderCallback: _ => (ulong)assignedPins[function],
                        writeCallback: (_, val) => Assign(function, (int)val), name: "F" + function);
                }
            }
            RegistersCollection.DefineRegister(0x1C0, 0x1B3)
                .WithValueField(0, 9, name: "PINENABLE0")
                .WithReservedBits(9, 23);
        }

        private readonly int[] assignedPins = new int[NumberOfFunctions];
        private readonly bool[] functionLevels = new bool[NumberOfFunctions];
        private readonly bool[] functionHasSource = new bool[NumberOfFunctions];
        private readonly LPC8xx_GPIO gpio;

        private const int NumberOfFunctions = 36;
    }

    /// <summary>
    /// Pin interrupt and pattern match engine of the NXP LPC81x (UM10601 chapter 8): eight channels watching the
    /// pins SYSCON PINTSEL0-7 selects.
    /// <list type="bullet">
    /// <item>ISEL picks edge or level per channel. IENR/IENF (with their set/clear registers) enable rising and
    /// falling edges, or enable a level and select it active high.</item>
    /// <item>RISE and FALL latch edges (write one to clear). IST reads the pending state; writing one clears an
    /// edge, or flips the active level of a level channel.</item>
    /// <item>Outputs 0-7 are PIN_INT0-7.</item>
    /// <item>Pattern match mode (PMCTRL.SEL_PMATCH): bit slice n takes the input PMSRC.SRCn selects (a PINTSEL
    /// channel) and tests what PMCFG.CFGn says: always 1, sticky rise, sticky fall, sticky either edge, high, low,
    /// always 0, or a (non-sticky) edge event. Consecutive slices up to an endpoint (PROD_ENDPTS, slice 7 always)
    /// form a product term. A true term asserts the interrupt of its endpoint slice (a pulse for edge-event
    /// terms). PMCTRL.PMAT shows the terms, and <c>BooleanMatch</c> (GPIO_INT_BMAT) is any term true. Sticky
    /// edges are cleared by a write to PMSRC or PMCFG.</item>
    /// </list>
    /// </summary>
    public class LPC8xx_PINT : BasicDoubleWordPeripheral, IKnownSize, INumberedGPIOOutput
    {
        public LPC8xx_PINT(IMachine machine, LPC8xx_GPIO gpio, LPC8xx_SYSCON syscon) : base(machine)
        {
            this.gpio = gpio;
            this.syscon = syscon;
            var outputs = new Dictionary<int, IGPIO>();
            for(var i = 0; i < Channels; i++)
            {
                outputs[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(outputs);
            BooleanMatch = new GPIO();
            gpio.PinChanged += OnPinChanged;
            syscon.PinInterruptSelectChanged += _ => Update();
            DefineRegisters();
        }

        public override void Reset()
        {
            base.Reset();
            rise = 0;
            fall = 0;
            patternControl = 0;
            patternSource = 0;
            patternConfiguration = 0;
            patternMatch = 0;
            ClearSticky();
            Update();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        /// <summary>GPIO_INT_BMAT: any product term true (connect it to the switch matrix input 35).</summary>
        public GPIO BooleanMatch { get; }

        public long Size => 0x1000;

        private bool PatternMode => (patternControl & 1) != 0;

        private int SliceChannel(int slice) => (int)((patternSource >> (8 + 3 * slice)) & 7);

        private int SliceConfiguration(int slice) => (int)((patternConfiguration >> (8 + 3 * slice)) & 7);

        private bool IsEndpoint(int slice) => slice == 7 || (patternConfiguration & (1u << slice)) != 0;

        /// <summary>Evaluates the product terms; <paramref name="edgeChannel"/> had an edge just now (-1: none).</summary>
        private uint EvaluateTerms(int edgeChannel, bool rising, out uint eventTerms)
        {
            uint result = 0;
            eventTerms = 0;
            var term = true;
            var hasEvent = false;
            for(var slice = 0; slice < 8; slice++)
            {
                var channel = SliceChannel(slice);
                var level = gpio.GetPinLevel(syscon.PinInterruptPin(channel));
                bool value;
                switch(SliceConfiguration(slice))
                {
                case 0:
                    value = true;
                    break;
                case 1:
                    value = stickyRise[slice];
                    break;
                case 2:
                    value = stickyFall[slice];
                    break;
                case 3:
                    value = stickyRise[slice] || stickyFall[slice];
                    break;
                case 4:
                    value = level;
                    break;
                case 5:
                    value = !level;
                    break;
                case 6:
                    value = false;
                    break;
                default:
                    value = channel == edgeChannel;
                    hasEvent = true;
                    break;
                }
                term &= value;
                if(IsEndpoint(slice))
                {
                    if(term)
                    {
                        result |= 1u << slice;
                        if(hasEvent)
                        {
                            eventTerms |= 1u << slice;
                        }
                    }
                    term = true;
                    hasEvent = false;
                }
            }
            return result;
        }

        private void UpdatePattern(int edgeChannel, bool rising)
        {
            var terms = EvaluateTerms(edgeChannel, rising, out var eventTerms);
            for(var slice = 0; slice < 8; slice++)
            {
                var bit = 1u << slice;
                if((eventTerms & bit) != 0)
                {
                    Connections[slice].Blink();
                }
                else
                {
                    Connections[slice].Set((terms & bit) != 0);
                }
            }
            // edge-event terms are only true at the edge
            patternMatch = terms & ~eventTerms;
            BooleanMatch.Set(patternMatch != 0);
            if(eventTerms != 0)
            {
                BooleanMatch.Blink();
                BooleanMatch.Set(patternMatch != 0);
            }
        }

        private void OnPinChanged(int pin, bool level)
        {
            var edgeChannel = -1;
            for(var channel = 0; channel < Channels; channel++)
            {
                if(syscon.PinInterruptPin(channel) != pin)
                {
                    continue;
                }
                edgeChannel = channel;
                // edges are detected whether or not they are enabled
                if(level)
                {
                    rise |= 1u << channel;
                }
                else
                {
                    fall |= 1u << channel;
                }
                // the sticky edges of the bit slices that watch this channel
                for(var slice = 0; slice < 8; slice++)
                {
                    if(SliceChannel(slice) == channel)
                    {
                        if(level)
                        {
                            stickyRise[slice] = true;
                        }
                        else
                        {
                            stickyFall[slice] = true;
                        }
                    }
                }
            }
            if(PatternMode)
            {
                UpdatePattern(edgeChannel, level);
                return;
            }
            Update();
        }

        private bool Pending(int channel)
        {
            var bit = 1u << channel;
            if((mode.Value & bit) == 0)
            {
                return ((rise & bit) != 0 && (enableRise.Value & bit) != 0) || ((fall & bit) != 0 && (enableFall.Value & bit) != 0);
            }
            // level: enabled by IENR, active level selected by IENF (1 = high)
            var level = gpio.GetPinLevel(syscon.PinInterruptPin(channel));
            return (enableRise.Value & bit) != 0 && level == ((enableFall.Value & bit) != 0);
        }

        private void Update()
        {
            if(PatternMode)
            {
                UpdatePattern(-1, false);
                return;
            }
            for(var channel = 0; channel < Channels; channel++)
            {
                Connections[channel].Set(Pending(channel));
            }
        }

        private void DefineRegisters()
        {
            Registers.Mode.Define(this)
                .WithValueField(0, 8, out mode, name: "PMODE")
                .WithReservedBits(8, 24)
                .WithWriteCallback((_, __) => Update());
            Registers.EnableRise.Define(this)
                .WithValueField(0, 8, out enableRise, name: "ENRL")
                .WithReservedBits(8, 24)
                .WithWriteCallback((_, __) => Update());
            Registers.SetEnableRise.Define(this)
                .WithValueField(0, 8, FieldMode.Write, writeCallback: (_, val) => { enableRise.Value |= val; Update(); }, name: "SETENRL")
                .WithReservedBits(8, 24);
            Registers.ClearEnableRise.Define(this)
                .WithValueField(0, 8, FieldMode.Write, writeCallback: (_, val) => { enableRise.Value &= ~val; Update(); }, name: "CENRL")
                .WithReservedBits(8, 24);
            Registers.EnableFall.Define(this)
                .WithValueField(0, 8, out enableFall, name: "ENAF")
                .WithReservedBits(8, 24)
                .WithWriteCallback((_, __) => Update());
            Registers.SetEnableFall.Define(this)
                .WithValueField(0, 8, FieldMode.Write, writeCallback: (_, val) => { enableFall.Value |= val; Update(); }, name: "SETENAF")
                .WithReservedBits(8, 24);
            Registers.ClearEnableFall.Define(this)
                .WithValueField(0, 8, FieldMode.Write, writeCallback: (_, val) => { enableFall.Value &= ~val; Update(); }, name: "CENAF")
                .WithReservedBits(8, 24);
            Registers.Rise.Define(this)
                .WithValueField(0, 8, valueProviderCallback: _ => rise, writeCallback: (_, val) => { rise &= ~(uint)val; Update(); }, name: "RDET")
                .WithReservedBits(8, 24);
            Registers.Fall.Define(this)
                .WithValueField(0, 8, valueProviderCallback: _ => fall, writeCallback: (_, val) => { fall &= ~(uint)val; Update(); }, name: "FDET")
                .WithReservedBits(8, 24);
            Registers.Status.Define(this)
                .WithValueField(0, 8, valueProviderCallback: _ =>
                {
                    uint status = 0;
                    for(var channel = 0; channel < Channels; channel++)
                    {
                        status |= Pending(channel) ? 1u << channel : 0;
                    }
                    return status;
                }, writeCallback: (_, val) =>
                {
                    // edge channels: clear the detected edges; level channels: flip the active level
                    rise &= ~((uint)val & ~(uint)mode.Value);
                    fall &= ~((uint)val & ~(uint)mode.Value);
                    enableFall.Value ^= val & mode.Value;
                    Update();
                }, name: "PSTAT")
                .WithReservedBits(8, 24);
            Registers.PatternMatchControl.Define(this)
                .WithValueField(0, 24, valueProviderCallback: _ => patternControl & 0x3, writeCallback: (_, val) =>
                {
                    patternControl = (uint)val & 0x3;
                    Update();
                }, name: "PMCTRL")
                .WithValueField(24, 8, FieldMode.Read, valueProviderCallback: _ => patternMatch, name: "PMAT");
            Registers.PatternMatchSource.Define(this)
                .WithValueField(0, 32, valueProviderCallback: _ => patternSource, writeCallback: (_, val) =>
                {
                    patternSource = (uint)val;
                    ClearSticky();
                    Update();
                }, name: "PMSRC");
            Registers.PatternMatchConfiguration.Define(this)
                .WithValueField(0, 32, valueProviderCallback: _ => patternConfiguration, writeCallback: (_, val) =>
                {
                    patternConfiguration = (uint)val;
                    ClearSticky();
                    Update();
                }, name: "PMCFG");
        }

        private void ClearSticky()
        {
            Array.Clear(stickyRise, 0, 8);
            Array.Clear(stickyFall, 0, 8);
        }

        private uint patternControl;
        private uint patternSource;
        private uint patternConfiguration;
        private uint patternMatch;
        private readonly bool[] stickyRise = new bool[8];
        private readonly bool[] stickyFall = new bool[8];
        private uint rise;
        private uint fall;
        private IValueRegisterField mode;
        private IValueRegisterField enableRise;
        private IValueRegisterField enableFall;

        private readonly LPC8xx_GPIO gpio;
        private readonly LPC8xx_SYSCON syscon;

        private const int Channels = 8;

        private enum Registers
        {
            Mode = 0x00,
            EnableRise = 0x04,
            SetEnableRise = 0x08,
            ClearEnableRise = 0x0C,
            EnableFall = 0x10,
            SetEnableFall = 0x14,
            ClearEnableFall = 0x18,
            Rise = 0x1C,
            Fall = 0x20,
            Status = 0x24,
            PatternMatchControl = 0x28,
            PatternMatchSource = 0x2C,
            PatternMatchConfiguration = 0x30,
        }
    }
}
