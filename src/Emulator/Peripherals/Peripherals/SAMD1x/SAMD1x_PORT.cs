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
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// <summary>
    /// PORT of the SAM D09/D10/D11 (DS40001707 chapter 21), one 32-pin group (also mapped as the single-cycle IOBUS).
    /// <list type="bullet">
    /// <item>DIR, OUT with their CLR/SET/TGL aliases, IN, CTRL, PMUX, PINCFG, and WRCONFIG (PINCFG and PMUX of many
    /// pins in one write).</item>
    /// <item>A pin's level: the selected peripheral function when PINCFG.PMUXEN is set and a model drives it, else
    /// OUT when the pin is an output, else what is outside (<c>OnGPIO(pin, level)</c>), else the pull (PULLEN,
    /// direction from OUT), else low.</item>
    /// <item>GPIO inputs: 0-31 drive pins from outside; 32 (1 + f) + pin is the output of peripheral function f
    /// (A = 0 ... H = 7) for that pin. Outputs 0-31 are the pin levels (LEDs); <see cref="PinChanged"/> serves EIC,
    /// AC and the other pin inputs.</item>
    /// <item>Analog: <see cref="SetPinVoltage"/> sets the voltage the ADC and AC see on a pin.</item>
    /// </list>
    /// </summary>
    public class SAMD1x_PORT : SAMD1x_Peripheral, IGPIOReceiver, INumberedGPIOOutput, IPeripheralContainer<IPeripheral, NumberRegistrationPoint<int>>
    {
        public SAMD1x_PORT(IMachine machine) : base(machine, 0x80)
        {
            children = new SimpleContainerHelper<IPeripheral>(machine, this);
            var outputs = new Dictionary<int, IGPIO>();
            for(var i = 0; i < Pins; i++)
            {
                outputs[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(outputs);
            DefineSetClear(0x00, () => direction, value => direction = value);
            DefineSetClear(0x10, () => output, value => output = value);
            Define(0x20, 4, () => levels, (_, __) => { }, "IN");
            DefineStore(0x24, 4, 0xFFFFFFFF, 0, name: "CTRL");
            Define(0x28, 4, () => 0, (value, mask) => WriteConfiguration(value), "WRCONFIG");
            for(var i = 0; i < Pins / 2; i++)
            {
                var index = i;
                Define(0x30 + i, 1, () => (uint)(functions[2 * index] | (functions[2 * index + 1] << 4)), (value, mask) =>
                {
                    functions[2 * index] = (int)(value & 0xF);
                    functions[2 * index + 1] = (int)((value >> 4) & 0xF);
                    Update();
                }, "PMUX" + i);
            }
            for(var i = 0; i < Pins; i++)
            {
                var pin = i;
                Define(0x40 + i, 1, () => configuration[pin], (value, mask) =>
                {
                    configuration[pin] = value & 0x47;
                    Update();
                }, "PINCFG" + i);
            }
        }

        public override void Reset()
        {
            base.Reset();
            direction = 0;
            output = 0;
            Array.Clear(functions, 0, functions.Length);
            Array.Clear(configuration, 0, configuration.Length);
            Update();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number >= 0 && number < Pins)
            {
                external[number] = value;
            }
            else if(number >= Pins && number < Pins * 9)
            {
                functionLevels[number] = value;
                functionDriven[number] = true;
            }
            else
            {
                this.Log(LogLevel.Warning, "GPIO input {0} out of range", number);
                return;
            }
            Update();
        }

        /// <summary>Releases pin <paramref name="pin"/> from the outside (back to its pull).</summary>
        public void Release(int pin)
        {
            external[pin] = null;
            Update();
        }

        public bool GetPinLevel(int pin) => (levels & (1u << pin)) != 0;

        /// <summary>The peripheral function (0 = A ... 7 = H) selected on <paramref name="pin"/>, or -1.</summary>
        public int SelectedFunction(int pin) => (configuration[pin] & 1) != 0 ? functions[pin] : -1;

        public event Action<int, bool> PinChanged;

        /// <summary>The analog voltage on <paramref name="pin"/> (ADC, AC inputs); the DAC drives PA02 here.</summary>
        public void SetPinVoltage(int pin, double volts)
        {
            if(pin < 0 || pin >= Pins)
            {
                return;
            }
            voltages[pin] = volts;
            VoltageChanged?.Invoke(pin);
        }

        public double GetPinVoltage(int pin) => pin >= 0 && pin < Pins ? voltages[pin] : 0;

        public event Action<int> VoltageChanged;

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        // LEDs, buttons and other pin-level parts register at their pin number
        public void Register(IPeripheral peripheral, NumberRegistrationPoint<int> registrationPoint) => children.Register(peripheral, registrationPoint);

        public void Unregister(IPeripheral peripheral) => children.Unregister(peripheral);

        public IEnumerable<NumberRegistrationPoint<int>> GetRegistrationPoints(IPeripheral peripheral) => children.GetRegistrationPoints(peripheral);

        public IEnumerable<IRegistered<IPeripheral, NumberRegistrationPoint<int>>> Children => children.Children;

        private void DefineSetClear(long offset, Func<uint> get, Action<uint> set)
        {
            Define(offset, 4, get, (value, mask) => { set((get() & ~mask) | (value & mask)); Update(); });
            Define(offset + 4, 4, get, (value, mask) => { set(get() & ~(value & mask)); Update(); });
            Define(offset + 8, 4, get, (value, mask) => { set(get() | (value & mask)); Update(); });
            Define(offset + 12, 4, get, (value, mask) => { set(get() ^ (value & mask)); Update(); });
        }

        private void WriteConfiguration(uint value)
        {
            var pins = value & 0xFFFF;
            var upper = (value & (1u << 31)) != 0;
            for(var i = 0; i < 16; i++)
            {
                if((pins & (1u << i)) == 0)
                {
                    continue;
                }
                var pin = upper ? i + 16 : i;
                if((value & (1u << 30)) != 0)
                {
                    // PMUXEN 16, INEN 17, PULLEN 18, DRVSTR 22
                    configuration[pin] = ((value >> 16) & 0x7) | (((value >> 22) & 1) << 6);
                }
                if((value & (1u << 28)) != 0)
                {
                    functions[pin] = (int)((value >> 24) & 0xF);
                }
            }
            Update();
        }

        private bool ComputeLevel(int pin)
        {
            var bit = 1u << pin;
            if((configuration[pin] & 1) != 0 && functions[pin] < 8)
            {
                var index = Pins * (1 + functions[pin]) + pin;
                if(functionDriven[index])
                {
                    return functionLevels[index];
                }
            }
            if((direction & bit) != 0)
            {
                return (output & bit) != 0;
            }
            if(external[pin].HasValue)
            {
                return external[pin].Value;
            }
            if((configuration[pin] & 4) != 0)
            {
                return (output & bit) != 0;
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
            }
        }

        private uint direction;
        private uint output;
        private uint levels;
        private readonly SimpleContainerHelper<IPeripheral> children;
        private readonly double[] voltages = new double[Pins];
        private readonly int[] functions = new int[Pins];
        private readonly uint[] configuration = new uint[Pins];
        private readonly bool?[] external = new bool?[Pins];
        private readonly bool[] functionLevels = new bool[Pins * 9];
        private readonly bool[] functionDriven = new bool[Pins * 9];

        private const int Pins = 32;
    }
}
