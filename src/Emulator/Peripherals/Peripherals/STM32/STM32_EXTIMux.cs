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
    /// numbered port × 16 + pin (<c>gpioPortC: [0-15] -> extiMux@[32-47]</c>) and outputs 0-15 to the EXTI.
    ///
    /// Two ways to get the selection:
    /// <list type="bullet">
    /// <item><c>ownsExticr: true</c> with the mux registered at SYSCFG + 0x08 (<c>@ sysbus &lt;0x40010008, +0x10&gt;</c>):
    /// the mux holds EXTICR1-4 and re-routes the lines when the software writes them, so a line takes the level of
    /// the newly selected pin at once (as on the chip) and the first falling edge of a pin that idles high (a
    /// button with a pull-up) is seen;</item>
    /// <item>otherwise EXTICR is read from <c>exticrAddress</c> (SYSCFG + 0x08 on F4/L0/L4) whenever a pin changes
    /// and when <see cref="Refresh"/> is called.</item>
    /// </list>
    /// </summary>
    public class STM32_EXTIMux : IGPIOReceiver, INumberedGPIOOutput, IDoubleWordPeripheral, IKnownSize
    {
        public STM32_EXTIMux(IMachine machine, ulong exticrAddress = 0x40010008, int numberOfPorts = 11, bool ownsExticr = false)
        {
            sysbus = machine.SystemBus;
            this.exticrAddress = exticrAddress;
            this.ownsExticr = ownsExticr;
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
            // the inputs keep the levels the GPIO ports last sent (a port does not send them again after a reset,
            // e.g. a released button's high level); EXTICR resets to port A
            for(var i = 0; i < exticr.Length; i++)
            {
                exticr[i] = 0;
            }
            for(var pin = 0; pin < 16; pin++)
            {
                Connections[pin].Set(levels[pin]);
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

        public uint ReadDoubleWord(long offset)
        {
            return offset >= 0 && offset < 0x10 ? exticr[offset / 4] : 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset < 0 || offset >= 0x10)
            {
                return;
            }
            exticr[offset / 4] = value & 0xFFFF;
            Refresh();
        }

        public long Size => 0x10;

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        private int SelectedPort(int pin)
        {
            var register = ownsExticr ? exticr[pin / 4] : sysbus.ReadDoubleWord(exticrAddress + (ulong)(4 * (pin / 4)));
            return (int)((register >> (4 * (pin % 4))) & 0xF);
        }

        private readonly IBusController sysbus;
        private readonly ulong exticrAddress;
        private readonly bool ownsExticr;
        private readonly bool[] levels;
        private readonly uint[] exticr = new uint[4];
    }
}
