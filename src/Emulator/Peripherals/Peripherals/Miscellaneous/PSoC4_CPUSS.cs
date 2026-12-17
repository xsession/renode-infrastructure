//
// Copyright (c) 2010-2026 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    // PSoC 4 CPU subsystem registers that firmware depends on to start, from the PSoC 4100M/4200M Architecture TRM
    // (001-95223 Rev. *E): chapter 6 "Interrupts" (CPUSS_CONFIG.VECT_IN_RAM, bit 0: exceptions are fetched from the vector
    // table at 0x20000000 instead of 0x00000000; the Cortex-M0 has no VTOR, so this register is the only way to move it) and
    // chapter 27 "Nonvolatile Memory Programming" (CPUSS_SYSREQ at +0x4 with SYSCALL_REQ in bit 31 and the opcode in 15:0,
    // CPUSS_SYSARG at +0x8 where the SROM writes the status, 0xAxxxxxxx success / 0xF00000xx failure).
    // Modelled: VECT_IN_RAM moves the CPU's vector table (VectorTableOffset). An SROM system call is not executed (there is no
    // SROM code): it completes at once with status 0xF000000B ("invalid opcode") in SYSARG, and the request bit clears, so a
    // caller that checks the status sees a failure rather than a flash write that did not happen. The other registers of the
    // block (flash control, power, ...) store what is written.
    public sealed class PSoC4_CPUSS : IDoubleWordPeripheral, IKnownSize
    {
        public PSoC4_CPUSS(IMachine machine, CortexM cpu)
        {
            this.cpu = cpu;
            Reset();
        }

        public void Reset()
        {
            regs.Clear();
            vectInRam = false;
        }

        public long Size => 0x10000;

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case Config:
                return vectInRam ? 1u : 0u;
            default:
                return regs.TryGetValue(offset, out var v) ? v : 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case Config:
                vectInRam = (value & 1) != 0;
                cpu.VectorTableOffset = vectInRam ? SramBase : 0u;
                break;
            case SysReq:
                if((value & (1u << 31)) != 0)
                {
                    this.Log(LogLevel.Warning, "SROM system call 0x{0:X2} (SYSARG 0x{1:X8}) is not emulated; status 0xF000000B",
                        value & 0xFFFF, ReadDoubleWord(SysArg));
                    regs[SysArg] = 0xF000000B;
                    value &= ~(1u << 31);
                }
                regs[offset] = value;
                break;
            default:
                regs[offset] = value;
                break;
            }
        }

        private bool vectInRam;
        private readonly CortexM cpu;
        private readonly Dictionary<long, uint> regs = new Dictionary<long, uint>();

        private const uint SramBase = 0x20000000;
        private const long Config = 0x0, SysReq = 0x4, SysArg = 0x8;
    }
}
