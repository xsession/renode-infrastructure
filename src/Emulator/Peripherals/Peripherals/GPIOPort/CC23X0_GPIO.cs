//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Miscellaneous;

namespace Antmicro.Renode.Peripherals.GPIOPort
{
    // TI CC23x0 GPIO (0x40023000, DIO0-25), register map from the SimpleLink Low Power F3 device header
    // cc23x0r5/inc/hw_gpio.h: 0x044 IMASK, 0x04C RIS, 0x054 MIS, 0x05C ISET, 0x064 ICLR, 0x06C IMSET, 0x074 IMCLR (bit n =
    // DIOn); 0x100-0x118 DOUT3_0..DOUT27_24 (one byte per pin, bit 0 of byte k = DIO 4m+k), 0x200 DOUT31_0, 0x210 DOUTSET31_0,
    // 0x220 DOUTCLR31_0, 0x230 DOUTTGL31_0, 0x300-0x318 DOUTTGL byte views, 0x400-0x418 DOE byte views, 0x500 DOE31_0,
    // 0x510/0x520/0x530 DOESET/DOECLR/DOETGL31_0, 0x600-0x618 DIN byte views, 0x700 DIN31_0, 0x800 EVTCFG (stored).
    // A pin reads its DOUT bit when DOE is set; otherwise, when the IOC input buffer (IOCn.INPEN) is on, the level given
    // with OnGPIO (or 1 with IOC pull-up / 0 otherwise when nothing was given); with INPEN off it reads 0.
    // An edge of the read level sets RIS bit n as IOCn.EDGEDET selects (1 falling, 2 rising, 3 both); IRQ = (RIS & IMASK) != 0
    // (the combined GPIO interrupt, CPUIRQ5 / NVIC 5 on CC2340R5).
    // DESC/DESCEX read 0 (their values are not in the header). Not modelled: EVTCFG event output, DMA, inverted IOMODE.
    public class CC23X0_GPIO : BaseGPIOPort, IDoubleWordPeripheral, IKnownSize
    {
        public CC23X0_GPIO(IMachine machine, CC23X0_IOC ioc) : base(machine, Pins)
        {
            this.ioc = ioc;
            IRQ = new GPIO();
            ioc.Changed += _ => Update();
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            dout = doe = imask = ris = evtcfg = 0;
            external = new bool?[Pins];
            last = 0;
            Update();
        }

        public override void OnGPIO(int number, bool value)
        {
            if(!CheckPinNumber(number))
            {
                return;
            }
            external[number] = value;
            Update();
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset >= 0x100 && offset < 0x11C) return Bytes(dout, (int)(offset - 0x100));
            if(offset >= 0x400 && offset < 0x41C) return Bytes(doe, (int)(offset - 0x400));
            if(offset >= 0x600 && offset < 0x61C) return Bytes(Din(), (int)(offset - 0x600));
            switch(offset)
            {
            case 0x44: return imask;
            case 0x4C: return ris;
            case 0x54: return ris & imask;
            case 0x200: return dout;
            case 0x500: return doe;
            case 0x700: return Din();
            case 0x800: return evtcfg;
            default:
                if(offset >= 0x300 && offset < 0x31C) return 0;
                this.Log(LogLevel.Noisy, "Read from unhandled offset 0x{0:X}", offset);
                return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset >= 0x100 && offset < 0x11C) { dout = SetBytes(dout, (int)(offset - 0x100), value); Update(); return; }
            if(offset >= 0x300 && offset < 0x31C) { dout ^= SetBytes(0, (int)(offset - 0x300), value); Update(); return; }
            if(offset >= 0x400 && offset < 0x41C) { doe = SetBytes(doe, (int)(offset - 0x400), value); Update(); return; }
            switch(offset)
            {
            case 0x44: imask = value & Mask; break;
            case 0x5C: ris |= value & Mask; break;
            case 0x64: ris &= ~value; break;
            case 0x6C: imask |= value & Mask; break;
            case 0x74: imask &= ~value; break;
            case 0x200: dout = value & Mask; break;
            case 0x210: dout |= value & Mask; break;
            case 0x220: dout &= ~value; break;
            case 0x230: dout ^= value & Mask; break;
            case 0x500: doe = value & Mask; break;
            case 0x510: doe |= value & Mask; break;
            case 0x520: doe &= ~value; break;
            case 0x530: doe ^= value & Mask; break;
            case 0x800: evtcfg = value & 0x13F; break;
            default:
                this.Log(LogLevel.Noisy, "Write 0x{0:X} to unhandled offset 0x{1:X}", value, offset);
                return;
            }
            Update();
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        private static uint Bytes(uint word, int byteOffset)
        {
            var first = 4 * (byteOffset / 4);
            uint v = 0;
            for(var k = 0; k < 4; k++)
            {
                v |= ((word >> (first + k)) & 1) << (8 * k);
            }
            return v;
        }

        private static uint SetBytes(uint word, int byteOffset, uint value)
        {
            var first = 4 * (byteOffset / 4);
            for(var k = 0; k < 4 && first + k < 32; k++)
            {
                var bit = 1u << (first + k);
                word = ((value >> (8 * k)) & 1) != 0 ? word | bit : word & ~bit;
            }
            return word & Mask;
        }

        private uint Din()
        {
            uint v = 0;
            for(var i = 0; i < Pins; i++)
            {
                bool level;
                if((doe >> i & 1) != 0)
                {
                    level = (dout >> i & 1) != 0;
                }
                else if(ioc.InputEnabled(i))
                {
                    level = external[i] ?? ioc.Pull(i) == 2;
                }
                else
                {
                    level = false;
                }
                if(level)
                {
                    v |= 1u << i;
                }
            }
            return v;
        }

        private void Update()
        {
            var now = Din();
            for(var i = 0; i < Pins; i++)
            {
                var was = (last >> i & 1) != 0;
                var isNow = (now >> i & 1) != 0;
                if(was == isNow || !ioc.InputEnabled(i))
                {
                    continue;
                }
                var edge = ioc.EdgeDetect(i);
                if((isNow && (edge & 2) != 0) || (!isNow && (edge & 1) != 0))
                {
                    ris |= 1u << i;
                }
            }
            last = now;
            for(var i = 0; i < Pins; i++)
            {
                Connections[i].Set((doe >> i & 1) != 0 && (dout >> i & 1) != 0);
            }
            IRQ.Set((ris & imask) != 0);
        }

        private readonly CC23X0_IOC ioc;
        private uint dout, doe, imask, ris, evtcfg, last;
        private bool?[] external;

        private const int Pins = 26;
        private const uint Mask = (1u << Pins) - 1;
    }
}
