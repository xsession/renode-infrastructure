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

namespace Antmicro.Renode.Peripherals.GPIOPort
{
    // Bouffalo Lab BL616/BL618 GLB (0x20000000) GPIO part, from bouffalo_sdk drivers/lhal/include/hardware/gpio_reg.h (the BL616
    // branch) and drivers/lhal/src/bflb_gpio.c / include/bflb_gpio.h:
    //   0x8C4 + 4 n GPIO_CFGn for GPIO0..34: IE b0, SMT b1, DRV b3:2, PU b4, PD b5, OE b6, FUNC_SEL b12:8 (11 = software GPIO,
    //   10 = analog), INT_MODE_SET b19:16 (0 falling, 1 rising, 2 low level, 3 high level, 4 both edges; 8-11 the asynchronous
    //   falling/rising/low/high), INT_CLR b20, INT_STAT b21 (read only), INT_MASK b22 (1 = masked), O b24, SET b25 and CLR b26
    //   (write 1), I b28 (read only), MODE b31:30 (bflb_gpio_init writes 1, the set/clear mode);
    //   0xAC4 GPIO_CFG128 / 0xAC8 GPIO_CFG129: input levels of GPIO0-31 / 32-34; 0xAE4 GPIO_CFG136 / 0xAE8: output values;
    //   0xAEC GPIO_CFG138 / 0xAF0: write 1 sets outputs; 0xAF4 GPIO_CFG140 / 0xAF8: write 1 clears outputs.
    // A pin drives its output value when OE is set and FUNC_SEL is 11; the input level is the output for such a pin, otherwise
    // the level given with OnGPIO, else 1 with PU and 0 otherwise. INT_STAT is set when INT_MODE matches (edges on a change
    // of the input level, levels while they hold) and INT_CLR is 0; INT_CLR set keeps it clear (the SDK writes 1, then 0).
    // IRQ = any INT_STAT of a pin with INT_MASK clear (the GPIO_INT0 interrupt, ID 60 on the CLIC).
    // Every other GLB register (clocks, resets, pin muxes of other blocks) is kept as storage (reset 0).
    // Not modelled: the alternate functions (UART pins etc. are not routed), drive strength, Schmitt triggers, the
    // asynchronous/synchronous difference.
    public class BL616_GLB : BaseGPIOPort, IDoubleWordPeripheral, IKnownSize
    {
        public BL616_GLB(IMachine machine) : base(machine, Pins)
        {
            IRQ = new GPIO();
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            Array.Clear(storage, 0, storage.Length);
            Array.Clear(cfg, 0, cfg.Length);
            output = 0;
            stat = 0;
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
            if(offset >= CfgBase && offset < CfgBase + 4 * Pins)
            {
                var n = (int)((offset - CfgBase) / 4);
                return (cfg[n] & ~(OutBit | StatBit | InBit | SetBit | ClrBit))
                    | (Bit(output, n) ? OutBit : 0) | (Bit(stat, n) ? StatBit : 0) | (Bit(Levels(), n) ? InBit : 0);
            }
            switch(offset)
            {
            case 0xAC4: return (uint)(Levels() & 0xFFFFFFFF);
            case 0xAC8: return (uint)(Levels() >> 32);
            case 0xAE4: return (uint)(output & 0xFFFFFFFF);
            case 0xAE8: return (uint)(output >> 32);
            case 0xAEC: case 0xAF0: case 0xAF4: case 0xAF8: return 0;
            }
            if(offset >= 0 && offset < Size && (offset & 3) == 0)
            {
                return storage[offset / 4];
            }
            this.Log(LogLevel.Warning, "Read from unhandled offset 0x{0:X}", offset);
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset >= CfgBase && offset < CfgBase + 4 * Pins)
            {
                var n = (int)((offset - CfgBase) / 4);
                cfg[n] = value & ~(StatBit | InBit | SetBit | ClrBit);
                SetOut(n, (value & OutBit) != 0);
                if((value & SetBit) != 0)
                {
                    SetOut(n, true);
                }
                if((value & ClrBit) != 0)
                {
                    SetOut(n, false);
                }
                if((value & IntClrBit) != 0)
                {
                    stat &= ~(1UL << n);
                }
                Update();
                return;
            }
            switch(offset)
            {
            case 0xAE4: output = (output & ~0xFFFFFFFFUL) | value; break;
            case 0xAE8: output = (output & 0xFFFFFFFFUL) | ((ulong)value << 32); break;
            case 0xAEC: output |= value; break;
            case 0xAF0: output |= (ulong)value << 32; break;
            case 0xAF4: output &= ~(ulong)value; break;
            case 0xAF8: output &= ~((ulong)value << 32); break;
            default:
                if(offset >= 0 && offset < Size && (offset & 3) == 0)
                {
                    storage[offset / 4] = value;
                    return;
                }
                this.Log(LogLevel.Warning, "Write 0x{0:X} to unhandled offset 0x{1:X}", value, offset);
                return;
            }
            output &= PinMask;
            Update();
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        private static bool Bit(ulong v, int n) => (v >> n & 1) != 0;

        private void SetOut(int n, bool v)
        {
            output = v ? output | (1UL << n) : output & ~(1UL << n);
        }

        private bool Drives(int n) => (cfg[n] & OeBit) != 0 && ((cfg[n] >> 8) & 0x1F) == 11;

        private ulong Levels()
        {
            ulong v = 0;
            for(var n = 0; n < Pins; n++)
            {
                var level = Drives(n) ? Bit(output, n) : (external[n] ?? (cfg[n] & PuBit) != 0);
                if(level)
                {
                    v |= 1UL << n;
                }
            }
            return v;
        }

        private void Update()
        {
            var now = Levels();
            for(var n = 0; n < Pins; n++)
            {
                if((cfg[n] & IntClrBit) != 0)
                {
                    stat &= ~(1UL << n);
                    continue;
                }
                var mode = (cfg[n] >> 16) & 0xF;
                if(mode >= 8)
                {
                    mode -= 8;
                }
                var was = Bit(last, n);
                var isNow = Bit(now, n);
                bool hit;
                switch(mode)
                {
                case 0: hit = was && !isNow; break;
                case 1: hit = !was && isNow; break;
                case 2: hit = !isNow; break;
                case 3: hit = isNow; break;
                case 4: hit = was != isNow; break;
                default: hit = false; break;
                }
                if(hit)
                {
                    stat |= 1UL << n;
                }
            }
            last = now;
            for(var n = 0; n < Pins; n++)
            {
                Connections[n].Set(Drives(n) && Bit(output, n));
            }
            var pending = false;
            for(var n = 0; n < Pins; n++)
            {
                if(Bit(stat, n) && (cfg[n] & IntMaskBit) == 0)
                {
                    pending = true;
                }
            }
            IRQ.Set(pending);
        }

        private readonly uint[] storage = new uint[0x400];
        private readonly uint[] cfg = new uint[Pins];
        private ulong output, stat, last;
        private bool?[] external;

        private const int Pins = 35;
        private const ulong PinMask = (1UL << Pins) - 1;
        private const long CfgBase = 0x8C4;
        private const uint PuBit = 1u << 4, OeBit = 1u << 6, IntClrBit = 1u << 20, StatBit = 1u << 21, IntMaskBit = 1u << 22,
            OutBit = 1u << 24, SetBit = 1u << 25, ClrBit = 1u << 26, InBit = 1u << 28;
    }
}
