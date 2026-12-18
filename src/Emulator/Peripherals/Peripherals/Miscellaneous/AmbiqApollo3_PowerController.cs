//
// Copyright (c) 2010-2026 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    // Ambiq Apollo3 PWRCTRL (PWRCTRL_Type of apollo3.h at 0x40021000; reset values of apollo3.svd). Power domains come up
    // at once: DEVPWRSTATUS follows DEVPWREN with the domain mapping of am_hal_pwrctrl.c (IOS, UART0/1, SCARD -> HCPA b2;
    // IOM0-2 -> HCPB b3; IOM3-5 -> HCPC b4; ADC b5, MSPI b6, PDM b7, BLEL b8; MCUL/MCUH b0/b1 always on), MEMPWRSTATUS
    // follows MEMPWREN (DTCM b2:0, SRAM b12:3, FLASH0/1 b13/14; CACHEB0/CACHEB2 b15/b16 from MEMPWREN b30/b31, the field
    // positions of apollo3.h). The other registers keep what
    // is written. Not modelled: the power-on events (DEVPWREVENTEN/MEMPWREVENTEN), ADCSTATUS changes, SUPPLYSTATUS/burst.
    public class AmbiqApollo3_PowerController : IDoubleWordPeripheral, IKnownSize
    {
        public AmbiqApollo3_PowerController(IMachine machine)
        {
            Reset();
        }

        public void Reset()
        {
            for(var i = 0; i < regs.Length; i++)
            {
                regs[i] = 0;
            }
            regs[MemPwdInSleep / 4] = 0x00006000;
            regs[MemPwrEn / 4] = 0xC0007FFF;
            regs[AdcStatus / 4] = 0x0000003F;
        }

        public long Size => 0x30;

        public uint ReadDoubleWord(long offset)
        {
            if(offset < 0 || offset >= Size)
            {
                return 0;
            }
            switch(offset)
            {
            case DevPwrStatus:
                return DeviceStatus(regs[DevPwrEn / 4]);
            case MemPwrStatus:
                {
                    var en = regs[MemPwrEn / 4];
                    var st = en & 0x7FFF;
                    if((en & (1u << 30)) != 0)
                    {
                        st |= 1u << 15; // CACHEB0
                    }
                    if((en & (1u << 31)) != 0)
                    {
                        st |= 1u << 16; // CACHEB2
                    }
                    return st;
                }
            default:
                return regs[offset / 4];
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset < 0 || offset >= Size || offset == DevPwrStatus || offset == MemPwrStatus)
            {
                this.Log(LogLevel.Warning, "Write 0x{0:X} to read-only or unknown offset 0x{1:X}", value, offset);
                return;
            }
            regs[offset / 4] = value;
        }

        private static uint DeviceStatus(uint en)
        {
            uint st = 0x3; // MCUL, MCUH
            if((en & ((1u << 0) | (1u << 7) | (1u << 8) | (1u << 10))) != 0)
            {
                st |= 1u << 2; // HCPA
            }
            if((en & (7u << 1)) != 0)
            {
                st |= 1u << 3; // HCPB
            }
            if((en & (7u << 4)) != 0)
            {
                st |= 1u << 4; // HCPC
            }
            if((en & (1u << 9)) != 0)
            {
                st |= 1u << 5; // ADC
            }
            if((en & (1u << 11)) != 0)
            {
                st |= 1u << 6; // MSPI
            }
            if((en & (1u << 12)) != 0)
            {
                st |= 1u << 7; // PDM
            }
            if((en & (1u << 13)) != 0)
            {
                st |= (1u << 8) | (1u << 9); // BLEL, BLEH
            }
            return st;
        }

        private readonly uint[] regs = new uint[12];

        private const long DevPwrEn = 0x08;
        private const long MemPwdInSleep = 0x0C;
        private const long MemPwrEn = 0x10;
        private const long MemPwrStatus = 0x14;
        private const long DevPwrStatus = 0x18;
        private const long AdcStatus = 0x20;
    }
}
