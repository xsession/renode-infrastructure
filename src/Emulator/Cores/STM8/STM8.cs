//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.CPU
{
    /// <summary>
    /// The STM8 core, with all of its memory on the system bus. Writes of a program to EEPROM, option bytes and flash go to
    /// 0x800000 + address, where <c>STM8.STM8_Flash</c> carries them out.
    /// </summary>
    public class STM8 : Interp8CPU
    {
        public STM8(string cpuType, IMachine machine, uint ramSize = 0x400)
            : base(cpuType, machine, ("PC", 24), ("A", 8), ("X", 16), ("Y", 16), ("SP", 16), ("CC", 8))
        {
            SetOption(0, ramSize);
            SetOption(1, ramSize - 1);
        }

        public override string Architecture => "stm8";
    }
}
