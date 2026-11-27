//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Relay or MOSFET switch module (input 0: the MCU pin's push-pull output). Most opto-isolated relay
    /// boards switch on a low input (<c>activeLow: true</c>); MOSFET modules and bare relays on high.
    /// <see cref="Closed"/> is the contact state, <see cref="Output"/> a GPIO with it (for a lamp, pump, fan,
    /// solenoid model), <see cref="Switchings"/> counts the closings.
    /// </summary>
    public class Relay : IGPIOReceiver
    {
        public Relay(IMachine machine, bool activeLow = false)
        {
            ActiveLow = activeLow;
            Output = new GPIO();
            Reset();
        }

        public bool ActiveLow { get; }

        public GPIO Output { get; }

        public bool Closed { get; private set; }

        public int Switchings { get; private set; }

        public void Reset()
        {
            Closed = false;
            Switchings = 0;
            Output.Unset();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0)
            {
                return;
            }
            var closed = value != ActiveLow;
            if(closed && !Closed)
            {
                Switchings++;
            }
            Closed = closed;
            Output.Set(closed);
        }
    }
}
