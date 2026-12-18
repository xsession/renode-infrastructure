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
    // WinnerMicro W600/W601 GPIOA (16 lines, 0x40010C00) and GPIOB (32 lines, 0x40011200) (W601 register manual ch. 9.4,
    // wm_regs.h, wm_gpio.c): 0x00 DATA, 0x04 DATA_EN (a DATA bit is readable and writable only while its DATA_EN bit is 1),
    // 0x08 DIR (1 = output), 0x0C PULL_EN (0 = pull on; the pull direction is fixed per pin by the IO table), 0x10 AF_SEL
    // (1 = alternate function, 0 = GPIO), 0x14 AF_S1, 0x18 AF_S0, 0x20 IS (1 = level), 0x24 IBE (1 = both edges), 0x28 IEV
    // (1 = rising/high), 0x2C IE, 0x30 RIS, 0x34 MIS, 0x38 IC (write 1 clears). Reset values from the manual: DATA 0x180B
    // (A) / 0x7304 (B), DATA_EN 0xFFFF / 0x7FFFFFFF, PULL_EN and AF_SEL all ones.
    // A line drives its pin when AF_SEL is 0 and DIR is 1. Input lines read the level given with OnGPIO; before any is given
    // they read the manual's DATA reset bit (taken as the pin's idle level, pulls included - the per-pin pull direction of
    // the IO table is not modelled). Level interrupts stay raised while the level holds (IC clears only edge events).
    // Not modelled: the alternate functions themselves (UART pins work whatever AF_SEL says), analog (opt6) mode.
    public class W600_GPIO : BaseGPIOPort, IDoubleWordPeripheral, IKnownSize
    {
        public W600_GPIO(IMachine machine, int numberOfPins = 32, uint dataReset = 0, uint dataEnableReset = 0xFFFFFFFF) : base(machine, numberOfPins)
        {
            pins = numberOfPins;
            mask = pins >= 32 ? 0xFFFFFFFFu : (1u << pins) - 1;
            this.dataReset = dataReset & mask;
            this.dataEnableReset = dataEnableReset & mask;
            IRQ = new GPIO();
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            output = dataReset;
            idle = dataReset;
            external = 0;
            hasExternal = 0;
            dataEnable = dataEnableReset;
            dir = 0;
            pullEn = mask;
            afSel = mask;
            afS1 = afS0 = 0;
            isLevel = ibe = iev = ie = ris = 0;
            level = PinLevels();
            IRQ.Unset();
            Update();
        }

        public long Size => 0x40;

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
            case 0x00: return PinLevels() & dataEnable;
            case 0x04: return dataEnable;
            case 0x08: return dir;
            case 0x0C: return pullEn;
            case 0x10: return afSel;
            case 0x14: return afS1;
            case 0x18: return afS0;
            case 0x20: return isLevel;
            case 0x24: return ibe;
            case 0x28: return iev;
            case 0x2C: return ie;
            case 0x30: return ris;
            case 0x34: return ris & ie;
            case 0x38: return 0;
            default:
                this.Log(LogLevel.Warning, "Read from unhandled offset 0x{0:X}", offset);
                return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            value &= mask;
            switch(offset)
            {
            case 0x00: output = (output & ~dataEnable) | (value & dataEnable); break;
            case 0x04: dataEnable = value; return;
            case 0x08: dir = value; break;
            case 0x0C: pullEn = value; break;
            case 0x10: afSel = value; break;
            case 0x14: afS1 = value; break;
            case 0x18: afS0 = value; break;
            case 0x20: isLevel = value; break;
            case 0x24: ibe = value; break;
            case 0x28: iev = value; break;
            case 0x2C: ie = value; break;
            case 0x30: case 0x34: return;
            case 0x38: ris &= ~(value & ~isLevel); break;
            default:
                this.Log(LogLevel.Warning, "Write 0x{0:X} to unhandled offset 0x{1:X}", value, offset);
                return;
            }
            Update();
        }

        private uint Driven => dir & ~afSel;

        private uint PinLevels()
        {
            var inputs = (hasExternal & external) | (~hasExternal & idle);
            return ((output & Driven) | (inputs & ~Driven)) & mask;
        }

        private void Update()
        {
            var now = PinLevels();
            var changed = now ^ level;
            var rising = changed & now;
            var falling = changed & ~now;
            var edge = ~isLevel;
            ris |= edge & ibe & changed;
            ris |= edge & ~ibe & iev & rising;
            ris |= edge & ~ibe & ~iev & falling;
            // level sensitive: follows the level
            var levelHit = isLevel & ((iev & now) | (~iev & ~now));
            ris = (ris & ~isLevel) | levelHit;
            ris &= mask;
            level = now;
            for(var i = 0; i < pins; i++)
            {
                if((Driven & (1u << i)) != 0)
                {
                    Connections[i].Set((now & (1u << i)) != 0);
                }
            }
            IRQ.Set((ris & ie) != 0);
        }

        private readonly int pins;
        private readonly uint mask, dataReset, dataEnableReset;
        private uint output, idle, external, hasExternal, dataEnable, dir, pullEn, afSel, afS1, afS0;
        private uint isLevel, ibe, iev, ie, ris, level;
    }
}
