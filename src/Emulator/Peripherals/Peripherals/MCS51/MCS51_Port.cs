//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.AVR;

namespace Antmicro.Renode.Peripherals.MCS51
{
    /// <summary>
    /// A quasi-bidirectional port: a 0 in the latch pulls the pin low, a 1 leaves it to a weak pull-up (none on port 0), so
    /// anything outside can pull it low. GPIO outputs and inputs as on <see cref="AVR_Port"/>: output n is the pin as an
    /// output, output 8+n goes low only while the chip pulls it low, input n sets a level from outside, input 8+n lets go.
    /// </summary>
    public class MCS51_Port : AVR_Port
    {
        public MCS51_Port(IMachine machine, MCS51_System system, int number, int width = 8) : base(machine, width)
        {
            this.number = number;
            // port 0 has no pull-ups: boards have resistors there
            FloatingLevel = true;
            system.AddPort(number, this);
            Latch = 0xFF;
        }

        public byte Latch
        {
            get => port;
            set
            {
                port = value;
                ddr = (byte)~value;
                Update();
            }
        }

        public byte Pins => (byte)(Levels() | ~((1 << width) - 1));

        public override void Reset()
        {
            base.Reset();
            Latch = 0xFF;
        }

        protected override bool? Drive(int i)
        {
            if((port & 1 << i) == 0)
            {
                return false;
            }
            return overrideEnabled[i] && !overrideLevel[i] ? false : number == 0 ? (bool?)null : true;
        }

        protected override byte Levels()
        {
            var v = 0;
            for(var i = 0; i < width; i++)
            {
                if(Drive(i) != false && (External(i) ?? true))
                {
                    v |= 1 << i;
                }
            }
            return (byte)v;
        }

        private readonly int number;
    }
}
