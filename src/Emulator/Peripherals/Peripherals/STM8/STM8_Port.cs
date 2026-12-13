//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.AVR;

namespace Antmicro.Renode.Peripherals.STM8
{
    /// <summary>
    /// A port: ODR, IDR, DDR, CR1 (pull-up or push-pull), CR2 (external interrupt). GPIO outputs and inputs as on
    /// <see cref="AVR_Port"/>: output n shows the pin, output 8+n goes low only while the chip pulls it low, input n sets a level
    /// from outside, input 8+n lets go.
    /// </summary>
    public class STM8_Port : AVR_Port
    {
        /// <param name="openDrain">Pins that can only pull low and have no pull-up (the I2C pins), as a mask.</param>
        public STM8_Port(IMachine machine, STM8_System system, string letter, int width = 8, byte openDrain = 0) : base(machine, width)
        {
            Letter = letter[0];
            this.openDrain = openDrain;
            system.AddPort(this);
            system.WasReset += OnReset;
            OnReset();
        }

        public override long Size => 5;

        public char Letter { get; }

        internal byte Pins => Levels();

        /// <summary>The pins whose interrupt is on.</summary>
        internal byte Enabled => (byte)(control2 & ~ddr);

        internal event Action EnabledChanged;

        public override byte ReadByte(long offset)
        {
            switch(offset)
            {
            case 0: return port;
            case 1: return Levels();
            case 2: return ddr;
            case 3: return control1;
            case 4: return control2;
            default: return 0;
            }
        }

        public override void WriteByte(long offset, byte value)
        {
            switch(offset)
            {
            case 0: port = value; break;
            case 2: ddr = value; break;
            case 3: control1 = value; break;
            case 4: control2 = value; break;
            }
            Update();
            EnabledChanged?.Invoke();
        }

        public override void Reset()
        {
            // what is connected outside keeps its level
        }

        protected override bool PullUp(int i) => (ddr & 1 << i) == 0 && (control1 & 1 << i) != 0 && (openDrain & 1 << i) == 0;

        protected override bool? Drive(int i)
        {
            bool level;
            if(overrideEnabled[i])
            {
                level = overrideLevel[i];
            }
            else if((ddr & 1 << i) == 0)
            {
                return null;
            }
            else
            {
                level = (port & 1 << i) != 0;
            }
            return level && ((control1 & 1 << i) == 0 || (openDrain & 1 << i) != 0) && (ddr & 1 << i) != 0 ? (bool?)null : level;
        }

        private void OnReset()
        {
            port = ddr = control2 = 0;
            control1 = (byte)(Letter == 'D' ? 2 : 0);           // SWIM
            for(var i = 0; i < 8; i++)
            {
                overrideEnabled[i] = false;
            }
            Update();
        }

        private readonly byte openDrain;
        private byte control1, control2;
    }
}
