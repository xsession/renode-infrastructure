//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.CPU
{
    /// <summary>
    /// Microchip PIC18 (16-bit instructions, 12-bit data addresses), with the extended instruction set when the program's
    /// configuration enables it. Program memory is at 0 (byte addresses), data address a at 0xA00000 + a: RAM and the core
    /// registers are inside the core, everything else is asked from the <c>PIC.PIC_DataSpace</c> there, which also decides
    /// on interrupts.
    /// </summary>
    public class PIC18 : Interp8CPU
    {
        public override string Architecture => "pic18";

        public PIC18(string cpuType, IMachine machine, uint accessSplit = 0x80)
            : base(cpuType, machine, ("W", 8), ("PC", 32), ("STATUS", 8), ("BSR", 8), ("FSR0", 16), ("FSR1", 16), ("FSR2", 16),
                   ("PROD", 16), ("TBLPTR", 32), ("TABLAT", 8), ("STKPTR", 8))
        {
            SetOption(0x10000, accessSplit);
        }

        public bool Extended
        {
            set => SetOption(0x10001, value ? 1u : 0u);
        }
    }
}
