//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;

namespace Antmicro.Renode.Peripherals.CPU
{
    /// <summary>
    /// Microchip PIC with 12-bit ("baseline": PIC10F2xx, PIC12F5xx, PIC16F5x) or 14-bit instructions ("midrange", and
    /// "enhanced" for the PIC1xF1xxx). A program word takes two bytes from address 0; PC is a byte address.
    /// Data address a is at 0x200000 + a; RAM and the core registers are inside the core, everything else is asked
    /// from the <c>PIC.PIC_DataSpace</c> there, which also decides on interrupts.
    /// </summary>
    public class PIC16 : Interp8CPU
    {
        public override string Architecture => "pic16";

        public PIC16(string cpuType, IMachine machine, string core = "midrange", uint words = 8192)
            : base(cpuType, machine, ("W", 8), ("PC", 32), ("STATUS", 8), ("FSR0", 16), ("FSR1", 16), ("BSR", 8), ("PCLATH", 8), ("STKPTR", 8))
        {
            var variant = Array.IndexOf(new[] { "baseline", "midrange", "enhanced" }, core);
            if(variant < 0)
            {
                throw new ConstructionException($"Unknown core '{core}': use baseline, midrange or enhanced");
            }
            Core = core;
            SetOption(0x10001, words);
            SetOption(0x10000, (uint)variant);
        }

        public string Core { get; }
    }
}
