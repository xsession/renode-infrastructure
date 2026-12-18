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
    // Renesas (Dialog) DA14531 port P0 (GPIO block at 0x50003000, P0_0..P0_11), 16-bit registers as in the SDK6 device header
    // da14531.h and the svd2rust PAC of the vendor SVD: 0x00 P0_DATA_REG (b11:0, reset 0), 0x02 P0_SET_DATA_REG (write 1 sets),
    // 0x04 P0_RESET_DATA_REG (write 1 clears), 0x06 + 2 n P0n_MODE_REG (n = 0..11, reset 0x0200: PID b4:0 function, 0 = GPIO;
    // PUPD b9:8 0 input, 1 input with pull-up, 2 input with pull-down, 3 output), 0x1E PAD_WEAK_CTRL_REG and the test registers
    // up to 0x40 (stored only).
    // A pin with PUPD 3 drives its data bit (when the function is GPIO; other functions are not routed and do not drive the
    // pin here); P0_DATA reads the latch for outputs and the pin level for inputs: the level given with OnGPIO, else 1 with
    // pull-up and 0 otherwise. PAD_LATCH_REG (CRG_AON) is not looked at: the pads are always latched open.
    // Not modelled: the GPIO interrupt selection (GPIO_IRQ0..4 inputs), ADC mode, weak pad drive.
    [AllowedTranslations(AllowedTranslation.ByteToWord | AllowedTranslation.DoubleWordToWord)]
    public class DA14531_GPIO : BaseGPIOPort, IWordPeripheral, IKnownSize
    {
        public DA14531_GPIO(IMachine machine) : base(machine, Pins)
        {
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            data = 0;
            for(var i = 0; i < Pins; i++)
            {
                mode[i] = 0x0200;
            }
            Array.Clear(other, 0, other.Length);
            external = new bool?[Pins];
            Update();
        }

        public override void OnGPIO(int number, bool value)
        {
            if(!CheckPinNumber(number))
            {
                return;
            }
            external[number] = value;
        }

        public ushort ReadWord(long offset)
        {
            switch(offset)
            {
            case 0x00: return Read();
            case 0x02: case 0x04: return 0;
            default:
                if(offset >= 0x06 && offset < 0x06 + 2 * Pins && (offset & 1) == 0)
                {
                    return mode[(offset - 0x06) / 2];
                }
                if(offset >= 0x1E && offset <= 0x40 && (offset & 1) == 0)
                {
                    return other[(offset - 0x1E) / 2];
                }
                this.Log(LogLevel.Warning, "Read from unhandled offset 0x{0:X}", offset);
                return 0;
            }
        }

        public void WriteWord(long offset, ushort value)
        {
            switch(offset)
            {
            case 0x00: data = (ushort)(value & Mask); break;
            case 0x02: data |= (ushort)(value & Mask); break;
            case 0x04: data &= (ushort)~value; break;
            default:
                if(offset >= 0x06 && offset < 0x06 + 2 * Pins && (offset & 1) == 0)
                {
                    mode[(offset - 0x06) / 2] = (ushort)(value & 0x031F);
                    break;
                }
                if(offset >= 0x1E && offset <= 0x40 && (offset & 1) == 0)
                {
                    other[(offset - 0x1E) / 2] = value;
                    break;
                }
                this.Log(LogLevel.Warning, "Write 0x{0:X} to unhandled offset 0x{1:X}", value, offset);
                return;
            }
            Update();
        }

        public long Size => 0x100;

        private bool IsGpioOutput(int pin) => (mode[pin] & 0x1F) == 0 && ((mode[pin] >> 8) & 3) == 3;

        private ushort Read()
        {
            ushort v = 0;
            for(var i = 0; i < Pins; i++)
            {
                bool level;
                if(((mode[i] >> 8) & 3) == 3)
                {
                    level = (data >> i & 1) != 0;
                }
                else
                {
                    level = external[i] ?? ((mode[i] >> 8) & 3) == 1;
                }
                if(level)
                {
                    v |= (ushort)(1 << i);
                }
            }
            return v;
        }

        private void Update()
        {
            for(var i = 0; i < Pins; i++)
            {
                Connections[i].Set(IsGpioOutput(i) && (data >> i & 1) != 0);
            }
        }

        private ushort data;
        private readonly ushort[] mode = new ushort[Pins];
        private readonly ushort[] other = new ushort[0x12];
        private bool?[] external;

        private const int Pins = 12;
        private const ushort Mask = (1 << Pins) - 1;
    }
}
