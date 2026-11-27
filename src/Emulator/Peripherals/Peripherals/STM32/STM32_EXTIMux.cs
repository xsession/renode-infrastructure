//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.STM32
{
    /// <summary>
    /// The SYSCFG_EXTICR selection of STM32 parts: EXTI line n takes pin n of one GPIO port only (the port
    /// SYSCFG_EXTICRx names), instead of all ports' pin n ORed together. Connect every port's pins to the inputs
    /// numbered port × 16 + pin (<c>gpioPortC: [0-15] -> extiMux@[32-47]</c>) and outputs 0-15 to the EXTI. The
    /// selection is read from the EXTICR registers at <c>exticrAddress</c> (SYSCFG + 0x08 on F4/L0/L4) whenever a
    /// pin changes and when <see cref="Refresh"/> is called.
    /// </summary>
    public class STM32_EXTIMux : IGPIOReceiver, INumberedGPIOOutput
    {
        public STM32_EXTIMux(IMachine machine, ulong exticrAddress = 0x40010008, int numberOfPorts = 11)
        {
            sysbus = machine.SystemBus;
            this.exticrAddress = exticrAddress;
            levels = new bool[numberOfPorts * 16];
            var conns = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 16; i++)
            {
                conns[i] = new GPIO();
            }
            Connections = conns;
        }

        public void Reset()
        {
            for(var i = 0; i < levels.Length; i++)
            {
                levels[i] = false;
            }
            foreach(var c in Connections.Values)
            {
                c.Unset();
            }
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= levels.Length)
            {
                return;
            }
            levels[number] = value;
            var pin = number % 16;
            if(SelectedPort(pin) == number / 16)
            {
                Connections[pin].Set(value);
            }
        }

        /// <summary>Re-evaluate every line after the software changed EXTICR.</summary>
        public void Refresh()
        {
            for(var pin = 0; pin < 16; pin++)
            {
                var port = SelectedPort(pin);
                Connections[pin].Set(port * 16 + pin < levels.Length && levels[port * 16 + pin]);
            }
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        private int SelectedPort(int pin)
        {
            var exticr = sysbus.ReadDoubleWord(exticrAddress + (ulong)(4 * (pin / 4)));
            return (int)((exticr >> (4 * (pin % 4))) & 0xF);
        }

        private readonly IBusController sysbus;
        private readonly ulong exticrAddress;
        private readonly bool[] levels;
    }
}
