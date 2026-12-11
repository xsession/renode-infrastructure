//
// Copyright (c) 2010-2026 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    // Intel Arria 10 HPS reset manager ("altr,rst-mgr", 0xFFD05000). Every register stores what is written
    // (Linux's reset controller driver sets and clears the module reset bits). Two registers act:
    //   0x0C CTRL: bit 0 (cold) or bit 1 (warm) software reset request resets the machine;
    //   0x20 MPUMODRST: bit 1 holds CPU1 in reset. Clearing it starts CPU1 at address 0, where Linux's
    //   socfpga_a10_boot_secondary() has copied its trampoline (it then jumps to the address it wrote to
    //   the system manager's cpu1-start register).
    // CPU1 is held in reset after a machine reset, as the boot ROM and U-Boot leave it.
    public sealed class SocFPGA_A10_ResetManager : IDoubleWordPeripheral, IKnownSize
    {
        public SocFPGA_A10_ResetManager(IMachine machine, BaseCPU cpu1 = null)
        {
            this.machine = machine;
            this.cpu1 = cpu1;
            Reset();
        }

        public void Reset()
        {
            System.Array.Clear(registers, 0, registers.Length);
            registers[MpuModuleReset / 4] = Cpu1Reset;
            if(cpu1 != null)
            {
                cpu1.IsHalted = true;
            }
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset < 0 || offset >= Size)
            {
                this.LogUnhandledRead(offset);
                return 0;
            }
            return registers[offset / 4];
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset < 0 || offset >= Size)
            {
                this.LogUnhandledWrite(offset, value);
                return;
            }
            var old = registers[offset / 4];
            registers[offset / 4] = value;
            switch(offset)
            {
            case Control:
                if((value & (ColdResetRequest | WarmResetRequest)) != 0)
                {
                    this.Log(LogLevel.Info, "Software {0} reset requested", (value & ColdResetRequest) != 0 ? "cold" : "warm");
                    registers[offset / 4] = 0;
                    machine.RequestReset();
                }
                break;
            case MpuModuleReset:
                if(cpu1 == null)
                {
                    break;
                }
                if((old & Cpu1Reset) != 0 && (value & Cpu1Reset) == 0)
                {
                    this.Log(LogLevel.Info, "Releasing CPU1 from reset at 0x0");
                    cpu1.Reset();
                    cpu1.PC = 0;
                    cpu1.IsHalted = false;
                    cpu1.Resume();
                }
                else if((value & Cpu1Reset) != 0)
                {
                    cpu1.IsHalted = true;
                }
                break;
            }
        }

        public long Size => 0x100;

        private readonly uint[] registers = new uint[0x100 / 4];
        private readonly IMachine machine;
        private readonly BaseCPU cpu1;

        private const long Control = 0x0C;
        private const long MpuModuleReset = 0x20;
        private const uint ColdResetRequest = 0x1;
        private const uint WarmResetRequest = 0x2;
        private const uint Cpu1Reset = 0x2;
    }
}
