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
using Antmicro.Renode.Utilities;

namespace Antmicro.Renode.Peripherals.GPIOPort
{
    /// <summary>
    /// GPIO port of the NXP LPC81x/LPC82x (UM10601 chapter 9). The registers:
    /// <list type="bullet">
    /// <item>byte pins B0-B17 and word pins W0-W17;</item>
    /// <item>port 0's DIR, MASK, PIN, MPIN, SET, CLR and NOT. Port 1 offsets read 0 and ignore writes.</item>
    /// </list>
    /// Inputs:
    /// <list type="bullet">
    /// <item>0 to n-1 are the external pin levels. Pins nobody drives read 1 (the IOCON pull-ups are on at
    /// reset).</item>
    /// <item>The switch matrix drives a pin with a movable function's output through <see cref="SetFunction"/>.
    /// That overrides the GPIO output.</item>
    /// </list>
    /// Outputs 0 to n-1 are the pin levels; <see cref="PinChanged"/> reports them to the pin interrupts.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.WordToDoubleWord)]
    public class LPC8xx_GPIO : BaseGPIOPort, IBytePeripheral, IDoubleWordPeripheral, IKnownSize
    {
        public LPC8xx_GPIO(IMachine machine, int numberOfPins = 18) : base(machine, numberOfPins)
        {
            pins = numberOfPins;
            external = new bool?[pins];
            function = new bool?[pins];
            levels = new bool[pins];
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            output = 0;
            direction = 0;
            mask = 0;
            Array.Clear(function, 0, pins);
            for(var i = 0; i < pins; i++)
            {
                levels[i] = ComputeLevel(i);
                Connections[i].Set(levels[i]);
            }
        }

        public override void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= pins)
            {
                this.Log(LogLevel.Warning, "Input {0} out of range", number);
                return;
            }
            external[number] = value;
            UpdatePin(number);
        }

        /// <summary>A movable function drives <paramref name="pin"/> (null: released back to the GPIO).</summary>
        public void SetFunction(int pin, bool? level)
        {
            if(pin < 0 || pin >= pins)
            {
                return;
            }
            function[pin] = level;
            UpdatePin(pin);
        }

        public bool GetPinLevel(int pin) => pin >= 0 && pin < pins && levels[pin];

        public event Action<int, bool> PinChanged;

        public byte ReadByte(long offset)
        {
            if(offset < pins)
            {
                return (byte)(levels[offset] ? 1 : 0);
            }
            return (byte)ReadDoubleWord(offset & ~3L);
        }

        public void WriteByte(long offset, byte value)
        {
            if(offset < pins)
            {
                SetOutput(BitHelper.SetBitsFrom(output, (value & 1) != 0 ? 1u : 0u, (int)offset, 1));
                return;
            }
            this.Log(LogLevel.Warning, "Byte write to 0x{0:X} ignored", offset);
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset >= 0x1000 && offset < 0x1000 + 4 * pins)
            {
                return levels[(offset - 0x1000) / 4] ? 0xFFFFFFFFu : 0u;
            }
            switch(offset)
            {
            case Direction:
                return direction;
            case Mask:
                return mask;
            case Pin:
                return PinValue;
            case MaskedPin:
                return PinValue & ~mask;
            case Set:
                return output;
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset >= 0x1000 && offset < 0x1000 + 4 * pins)
            {
                var pin = (int)(offset - 0x1000) / 4;
                SetOutput(BitHelper.SetBitsFrom(output, value != 0 ? 1u : 0u, pin, 1));
                return;
            }
            switch(offset)
            {
            case Direction:
                direction = value & PinMask;
                UpdateAll();
                break;
            case Mask:
                mask = value & PinMask;
                break;
            case Pin:
                SetOutput(value);
                break;
            case MaskedPin:
                // only the unmasked bits change
                SetOutput((output & mask) | (value & ~mask));
                break;
            case Set:
                SetOutput(output | value);
                break;
            case Clear:
                SetOutput(output & ~value);
                break;
            case Toggle:
                SetOutput(output ^ value);
                break;
            default:
                // port 1 registers of the larger parts: nothing here
                break;
            }
        }

        public long Size => 0x4000;

        private uint PinMask => pins >= 32 ? 0xFFFFFFFFu : (1u << pins) - 1;

        private uint PinValue
        {
            get
            {
                uint value = 0;
                for(var i = 0; i < pins; i++)
                {
                    if(levels[i])
                    {
                        value |= 1u << i;
                    }
                }
                return value;
            }
        }

        private bool ComputeLevel(int pin)
        {
            if(function[pin].HasValue)
            {
                return function[pin].Value;
            }
            if((direction & (1u << pin)) != 0)
            {
                return (output & (1u << pin)) != 0;
            }
            // inputs nobody drives are pulled up (IOCON reset state)
            return external[pin] ?? true;
        }

        private void UpdatePin(int pin)
        {
            var level = ComputeLevel(pin);
            var changed = level != levels[pin];
            levels[pin] = level;
            Connections[pin].Set(level);
            if(changed)
            {
                PinChanged?.Invoke(pin, level);
            }
        }

        private void UpdateAll()
        {
            for(var i = 0; i < pins; i++)
            {
                UpdatePin(i);
            }
        }

        private void SetOutput(uint value)
        {
            var changed = (output ^ value) & PinMask;
            output = value & PinMask;
            for(var i = 0; i < pins; i++)
            {
                if((changed & (1u << i)) != 0)
                {
                    UpdatePin(i);
                }
            }
        }

        private uint output;
        private uint direction;
        private uint mask;

        private readonly int pins;
        private readonly bool?[] external;
        private readonly bool?[] function;
        private readonly bool[] levels;

        private const long Direction = 0x2000;
        private const long Mask = 0x2080;
        private const long Pin = 0x2100;
        private const long MaskedPin = 0x2180;
        private const long Set = 0x2200;
        private const long Clear = 0x2280;
        private const long Toggle = 0x2300;
    }
}
