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

namespace Antmicro.Renode.Peripherals.IRQControllers
{
    // Beken BK7231 / BK7231N ICU (0x00802000), from the BK7231N SDK beken378/driver/icu/icu.h, icu.c and
    // driver/include/icu_pub.h:
    //   0x40 (word 16) ICU_INTERRUPT_ENABLE: bits 15:0 IRQ sources (UART1 b0, UART2 b1, I2C1 b2, IrDA b3, I2S/PCM b4, I2C2 b5,
    //   SPI b6, GPIO b7, watchdog b8, PWM b9, audio b10, SARADC b11, SDIO b12, USB b13, FFT b14, GDMA b15), bits 31:16 FIQ
    //   sources (modem, MAC, SDIO DMA, security/USB plug, mailboxes, SPI DMA, DPLL unlock);
    //   0x44 (word 17) ICU_GLOBAL_INT_EN: IRQ b0, FIQ b1; 0x48 (word 18) ICU_INT_RAW_STATUS; 0x4C (word 19) ICU_INT_STATUS.
    // Inputs 0-31 are the source lines (level). RAW_STATUS = the lines, INT_STATUS = RAW & ENABLE; the SDK "clears" it by
    // writing the read value back (CMD_CLR_INTR_STATUS), which here has no effect: a source stays pending until the
    // peripheral drops its line. Output IRQ (connect to cpu@0) = GLOBAL.IRQ and any of bits 15:0 of INT_STATUS; FIQ (cpu@1) =
    // GLOBAL.FIQ and any of bits 31:16. Words 0-15 (clock source/divider/power-down and the other ICU configuration
    // registers) are storage with reset 0.
    public class BK7231_ICU : IDoubleWordPeripheral, IKnownSize, IGPIOReceiver
    {
        public BK7231_ICU()
        {
            IRQ = new GPIO();
            FIQ = new GPIO();
            Reset();
        }

        public void Reset()
        {
            Array.Clear(storage, 0, storage.Length);
            enable = 0;
            global = 0;
            lines = 0;
            Update();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number > 31)
            {
                this.Log(LogLevel.Warning, "Interrupt line {0} out of range", number);
                return;
            }
            lines = value ? lines | (1u << number) : lines & ~(1u << number);
            Update();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x40: return enable;
            case 0x44: return global;
            case 0x48: return lines;
            case 0x4C: return lines & enable;
            }
            if(offset >= 0 && offset < Size && (offset & 3) == 0)
            {
                return storage[offset / 4];
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x40: enable = value; break;
            case 0x44: global = value & 3; break;
            case 0x48: case 0x4C: break;
            default:
                if(offset >= 0 && offset < Size && (offset & 3) == 0)
                {
                    storage[offset / 4] = value;
                }
                break;
            }
            Update();
        }

        public long Size => 0x100;
        public GPIO IRQ { get; }
        public GPIO FIQ { get; }

        private void Update()
        {
            var status = lines & enable;
            IRQ.Set((global & 1) != 0 && (status & 0xFFFF) != 0);
            FIQ.Set((global & 2) != 0 && (status & 0xFFFF0000) != 0);
        }

        private readonly uint[] storage = new uint[0x40];
        private uint enable, global, lines;
    }
}
