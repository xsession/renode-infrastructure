//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.RP2040
{
    /// <summary>
    /// SIO of the RP2350 (datasheet 3.1.11), the part one core uses: CPUID, the GPIO registers (each with a high word
    /// for pins 32-47), and the 32 spinlocks. The inter-core FIFO, doorbells, interpolators and TMDS encoder are not
    /// modelled. Pins go through the same IO_BANK0 model as on the RP2040, so only pins 0-29 reach the outside.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord | AllowedTranslation.WordToDoubleWord)]
    public class RP2350_SIO : IDoubleWordPeripheral, IKnownSize
    {
        public RP2350_SIO(IMachine machine, RP2040_IOBank gpio)
        {
            this.gpio = gpio;
            Reset();
        }

        public void Reset()
        {
            output[0] = output[1] = enable[0] = enable[1] = spinlocks = 0;
            Push();
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset >= 0x100 && offset < 0x180)
            {
                var bit = 1u << (int)((offset - 0x100) / 4);
                var free = (spinlocks & bit) == 0;
                spinlocks |= bit;
                return free ? bit : 0;
            }
            var high = (offset & 4) != 0 ? 1 : 0;
            switch(offset)
            {
            case 0x00: return 0;                        // CPUID: core 0
            case 0x04: return gpio.Inputs;
            case 0x08: return 0;
            case 0x10: case 0x14: case 0x18: case 0x1C: case 0x20: case 0x24: case 0x28: case 0x2C:
                return output[high];
            case 0x30: case 0x34: case 0x38: case 0x3C: case 0x40: case 0x44: case 0x48: case 0x4C:
                return enable[high];
            case 0x50: return 2;                        // FIFO_ST: empty, ready for data
            case 0x5C: return spinlocks;
            }
            this.Log(LogLevel.Warning, "read of a register that is not modelled, 0x{0:X}", offset);
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset >= 0x100 && offset < 0x180)
            {
                spinlocks &= ~(1u << (int)((offset - 0x100) / 4));
                return;
            }
            if(offset < 0x10 || offset >= 0x50)
            {
                this.Log(LogLevel.Warning, "write of a register that is not modelled, 0x{0:X}", offset);
                return;
            }
            var registers = offset < 0x30 ? output : enable;
            var high = (offset & 4) != 0 ? 1 : 0;
            switch((offset >> 3) & 3)
            {
            case 2: registers[high] = value; break;     // 0x10, 0x30: the value comes first, then set, clear, exclusive or
            case 3: registers[high] |= value; break;
            case 0: registers[high] &= ~value; break;
            default: registers[high] ^= value; break;
            }
            Push();
        }

        public long Size => 0x1000;

        private void Push()
        {
            gpio.SetFunctionOutputs(5, output[0], enable[0]);
        }

        private readonly RP2040_IOBank gpio;
        private readonly uint[] output = new uint[2];
        private readonly uint[] enable = new uint[2];
        private uint spinlocks;
    }
}
