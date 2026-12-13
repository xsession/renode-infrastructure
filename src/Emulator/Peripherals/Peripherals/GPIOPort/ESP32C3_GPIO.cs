//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.GPIOPort
{
    /// <summary>
    /// GPIO of the RISC-V ESP32 chips with one bank of pins (ESP32-C3, -C6, -H2): output, output enable, input, and the
    /// pin interrupts (edges, levels). The signal matrix keeps what is written; a pin follows the output register only
    /// while its matrix entry selects "simple GPIO output" (128), as it does after reset.
    /// </summary>
    public class ESP32C3_GPIO : BaseGPIOPort, IDoubleWordPeripheral, IKnownSize
    {
        public ESP32C3_GPIO(IMachine machine, int numberOfPins = 22) : base(machine, numberOfPins)
        {
            IRQ = new GPIO();
            pinConfiguration = new uint[numberOfPins];
            outputSelect = new uint[numberOfPins];
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            output = enable = input = status = 0;
            for(var i = 0; i < NumberOfConnections; i++)
            {
                pinConfiguration[i] = 0;
                outputSelect[i] = SimpleOutput;
            }
            System.Array.Clear(inputSelect, 0, inputSelect.Length);
            IRQ.Unset();
        }

        public override void OnGPIO(int number, bool value)
        {
            if(!CheckPinNumber(number))
            {
                return;
            }
            base.OnGPIO(number, value);
            var bit = 1u << number;
            var old = (input & bit) != 0;
            input = value ? input | bit : input & ~bit;
            var type = (pinConfiguration[number] >> 7) & 7;
            if(old != value && (type == 3 || type == (value ? 1u : 2u)))
            {
                status |= bit;
            }
            Update();
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset >= PinBase && offset < PinBase + 4 * NumberOfConnections)
            {
                return pinConfiguration[(offset - PinBase) / 4];
            }
            if(offset >= InputSelectBase && offset < InputSelectBase + 4 * inputSelect.Length)
            {
                return inputSelect[(offset - InputSelectBase) / 4];
            }
            if(offset >= OutputSelectBase && offset < OutputSelectBase + 4 * NumberOfConnections)
            {
                return outputSelect[(offset - OutputSelectBase) / 4];
            }
            switch(offset)
            {
            case 0x04: return output;
            case 0x20: return enable;
            case 0x38: return 0xC;                      // strapping: start from flash
            case 0x3C: return Levels;
            case 0x44: return status;
            case 0x5C: return Enabled(status);
            }
            this.LogUnhandledRead(offset);
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset >= PinBase && offset < PinBase + 4 * NumberOfConnections)
            {
                pinConfiguration[(offset - PinBase) / 4] = value;
            }
            else if(offset >= InputSelectBase && offset < InputSelectBase + 4 * inputSelect.Length)
            {
                inputSelect[(offset - InputSelectBase) / 4] = value;
            }
            else if(offset >= OutputSelectBase && offset < OutputSelectBase + 4 * NumberOfConnections)
            {
                outputSelect[(offset - OutputSelectBase) / 4] = value;
            }
            else
            {
                switch(offset)
                {
                case 0x04: output = value; break;
                case 0x08: output |= value; break;
                case 0x0C: output &= ~value; break;
                case 0x20: enable = value; break;
                case 0x24: enable |= value; break;
                case 0x28: enable &= ~value; break;
                case 0x44: status = value; break;
                case 0x48: status |= value; break;
                case 0x4C: status &= ~value; break;
                default: this.LogUnhandledWrite(offset, value); return;
                }
            }
            Update();
        }

        public GPIO IRQ { get; }

        public long Size => 0x1000;

        private void Update()
        {
            for(var i = 0; i < NumberOfConnections; i++)
            {
                var bit = 1u << i;
                if((enable & bit) != 0 && (outputSelect[i] & 0xFF) == SimpleOutput)
                {
                    Connections[i].Set((output & bit) != 0);
                }
                var type = (pinConfiguration[i] >> 7) & 7;
                if((type == 4 && (Levels & bit) == 0) || (type == 5 && (Levels & bit) != 0))
                {
                    status |= bit;
                }
            }
            IRQ.Set(Enabled(status) != 0);
        }

        private uint Enabled(uint pins)
        {
            var result = 0u;
            for(var i = 0; i < NumberOfConnections; i++)
            {
                if((pinConfiguration[i] & (1u << 13)) != 0)
                {
                    result |= pins & (1u << i);
                }
            }
            return result;
        }

        private uint Levels => (input & ~enable) | (output & enable);

        private uint output;
        private uint enable;
        private uint input;
        private uint status;

        private readonly uint[] pinConfiguration;
        private readonly uint[] outputSelect;
        private readonly uint[] inputSelect = new uint[256];

        private const long PinBase = 0x74;
        private const long InputSelectBase = 0x154;
        private const long OutputSelectBase = 0x554;
        private const uint SimpleOutput = 0x80;
    }
}
