//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Globalization;

using Antmicro.Renode.Peripherals.Memory;

namespace Antmicro.Renode.Peripherals.PIC
{
    /// <summary>EEPROM, configuration or device identification memory that starts erased, with a few words as the factory programs them.</summary>
    public class PIC_Memory : ArrayMemory
    {
        /// <param name="erased">An erased word: 0xFFF, 0x3FFF or 0xFFFF.</param>
        /// <param name="factory">"index:value" in hexadecimal, for words such as the device ID and the oscillator calibration.</param>
        public PIC_Memory(ulong size, uint erased = 0xFFFF, string factory = "") : base(size)
        {
            for(var a = 0L; a < (long)size; a += 2)
            {
                WriteWord(a, (ushort)erased);
            }
            foreach(var item in factory.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries))
            {
                var p = item.Split(':');
                WriteWord(2 * long.Parse(p[0], NumberStyles.HexNumber), ushort.Parse(p[1], NumberStyles.HexNumber));
            }
        }
    }
}
