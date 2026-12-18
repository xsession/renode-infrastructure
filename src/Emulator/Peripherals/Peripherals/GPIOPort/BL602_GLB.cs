//
// Copyright (c) 2010-2026 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.GPIOPort
{
    // Bouffalo Lab BL602 GLB block (0x40000000, 4 KB) with its GPIO part (glb_reg.h, bl602_glb.c of bl_iot_sdk):
    //   0x100-0x150 GPIO_CFGCTL0..20: two pins per word (pin 2k in b15:0, pin 2k+1 in b31:16): IE b0, SMT b1, DRV b3:2,
    //   PU b4, PD b5, FUNC_SEL b11:8 (11 = software GPIO).
    //   0x180 GPIO_CFGCTL30 input levels (read only), 0x188 GPIO_CFGCTL32 output values, 0x190 GPIO_CFGCTL34 output enables,
    //   0x1A0 GPIO_INT_MASK1 (1 = masked, reset all ones), 0x1A8 GPIO_INT_STAT1, 0x1B0 GPIO_INT_CLR1 (1 clears; the
    //   status stays cleared while the bit is 1), 0x1C0-0x1CC GPIO_INT_MODE_SET1..4 (3 bits per pin, 10 pins per word:
    //   0 falling edge, 1 rising edge, 2 low level, 3 high level).
    // A pin drives its line when FUNC_SEL is 11 and its output enable is set. Input reads need IE (b0), as in the chip;
    // released pins read the pull (PU 1 / PD 0, else the last level given with OnGPIO, else 0).
    // Every other GLB register (clock and reset control, 0x000-0x0FF and the rest) is plain storage; its reset values are not
    // known and are 0 here (also the GPIO_CFGCTL FUNC_SEL reset values, which the headers do not give).
    // The interrupt output is GPIO_INT0 (BL602 interrupt ID 16 + 44 = 60), which needs the CLIC (see the BL602 report).
    public class BL602_GLB : BaseGPIOPort, IDoubleWordPeripheral, IKnownSize
    {
        public BL602_GLB(IMachine machine) : base(machine, NumberOfPins)
        {
            IRQ = new GPIO();
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            storage = new uint[0x400];
            output = 0;
            outputEnable = 0;
            external = 0;
            hasExternal = 0;
            intMask = 0xFFFFFFFF;
            intStat = 0;
            intClr = 0;
            modes = new uint[4];
            levels = Levels();
            IRQ.Unset();
            Update();
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        public override void OnGPIO(int number, bool value)
        {
            if(!CheckPinNumber(number))
            {
                return;
            }
            var bit = 1u << number;
            hasExternal |= bit;
            external = value ? external | bit : external & ~bit;
            Update();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x180: return Levels() & InputEnabled();
            case 0x188: return output;
            case 0x190: return outputEnable;
            case 0x1A0: return intMask;
            case 0x1A8: return intStat;
            case 0x1B0: return intClr;
            case 0x1C0: case 0x1C4: case 0x1C8: case 0x1CC: return modes[(offset - 0x1C0) / 4];
            }
            if(offset < 0 || offset >= Size)
            {
                this.Log(LogLevel.Warning, "Read from unhandled offset 0x{0:X}", offset);
                return 0;
            }
            return storage[offset >> 2];
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x180: return;
            case 0x188: output = value & PinMask; break;
            case 0x190: outputEnable = value & PinMask; break;
            case 0x1A0: intMask = value; break;
            case 0x1A8: return;
            case 0x1B0: intClr = value; intStat &= ~value; break;
            case 0x1C0: case 0x1C4: case 0x1C8: case 0x1CC: modes[(offset - 0x1C0) / 4] = value & 0x3FFFFFFF; break;
            default:
                if(offset < 0 || offset >= Size)
                {
                    this.Log(LogLevel.Warning, "Write 0x{0:X} to unhandled offset 0x{1:X}", value, offset);
                    return;
                }
                storage[offset >> 2] = value;
                break;
            }
            Update();
        }

        private uint Config(int pin) => (storage[(0x100 >> 2) + pin / 2] >> (16 * (pin & 1))) & 0xFFFF;

        private uint Driven()
        {
            uint d = 0;
            for(var i = 0; i < NumberOfPins; i++)
            {
                if(((Config(i) >> 8) & 0xF) == 11 && (outputEnable & (1u << i)) != 0)
                {
                    d |= 1u << i;
                }
            }
            return d;
        }

        private uint InputEnabled()
        {
            uint e = 0;
            for(var i = 0; i < NumberOfPins; i++)
            {
                if((Config(i) & 1) != 0)
                {
                    e |= 1u << i;
                }
            }
            return e;
        }

        private uint Levels()
        {
            var driven = Driven();
            uint pulls = 0, pulled = 0;
            for(var i = 0; i < NumberOfPins; i++)
            {
                var c = Config(i);
                if((c & 0x10) != 0)
                {
                    pulls |= 1u << i;
                    pulled |= 1u << i;
                }
                else if((c & 0x20) != 0)
                {
                    pulled |= 1u << i;
                }
            }
            var released = (hasExternal & external) | (~hasExternal & pulled & pulls);
            return ((output & driven) | (released & ~driven)) & PinMask;
        }

        private uint Mode(int pin) => (modes[pin / 10] >> (3 * (pin % 10))) & 7;

        private void Update()
        {
            var now = Levels();
            var changed = now ^ levels;
            for(var i = 0; i < NumberOfPins; i++)
            {
                var bit = 1u << i;
                if((intClr & bit) != 0)
                {
                    continue;
                }
                var high = (now & bit) != 0;
                switch(Mode(i))
                {
                case 0: if((changed & bit) != 0 && !high) intStat |= bit; break;
                case 1: if((changed & bit) != 0 && high) intStat |= bit; break;
                case 2: if(!high) intStat |= bit; break;
                case 3: if(high) intStat |= bit; break;
                }
            }
            levels = now;
            var driven = Driven();
            for(var i = 0; i < NumberOfPins; i++)
            {
                if((driven & (1u << i)) != 0)
                {
                    Connections[i].Set((now & (1u << i)) != 0);
                }
            }
            IRQ.Set((intStat & ~intMask & PinMask) != 0);
        }

        private uint[] storage;
        private uint[] modes;
        private uint output, outputEnable, external, hasExternal, intMask, intStat, intClr, levels;

        private const int NumberOfPins = 23;
        private const uint PinMask = (1u << NumberOfPins) - 1;
    }
}
