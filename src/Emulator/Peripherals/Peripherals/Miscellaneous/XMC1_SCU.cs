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
using Antmicro.Renode.Peripherals.IRQControllers;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    // Infineon XMC1100 System Control Unit, the parts start-up code and XMC Lib use (offsets from 0x40010000, XMC1100.h):
    // GENERAL: DBGROMID 0x00, IDCHIP 0x04, ID 0x08, SSW0 0x14, PASSWD 0x24 (0xC0 clears the bit protection PROTS, 0xC3 sets it),
    // CCUCON 0x30; INTERRUPT: SRRAW 0x38, SRMSK 0x3C, SRCLR 0x40, SRSET 0x44; CLK: CLKCR 0x300 (protected), PWRSVCR 0x304,
    // CGATSTAT0 0x308, CGATSET0 0x30C, CGATCLR0 0x310 (protected), OSCCSR 0x314; RESET: RSTSTAT 0x400, RSTSET 0x404,
    // RSTCLR 0x408, RSTCON 0x40C. MCLK = DCO1 64 MHz * 2 / (2 * (IDIV + FDIV/256)) (IDIV 0: 32 MHz), as SystemCoreClockUpdate;
    // the SysTick of the NVIC given as `nvic` follows MCLK. VDDC2LOW/VDDC2HIGH read 0 (supply stable). Other offsets store
    // what is written. Not modelled: the SCU interrupt sources, the oscillators, the RTC clock, the voltage detectors.
    public class XMC1_SCU : IDoubleWordPeripheral, IKnownSize
    {
        public XMC1_SCU(IMachine machine, IHasFrequency nvic = null, uint idChip = 0x00011032, uint gatedAtReset = 0x60D)
        {
            this.nvic = nvic;
            this.idChip = idChip;
            this.gatedAtReset = gatedAtReset;
            Reset();
        }

        public void Reset()
        {
            storage.Clear();
            protectedBits = true;
            clkcr = 0x3FF00400; // IDIV 4: MCLK 8 MHz after reset
            cgatstat0 = gatedAtReset;
            rststat = 0x1; // power-on reset
            UpdateFrequency();
        }

        public long Size => 0x600;

        public ulong MasterClock
        {
            get
            {
                var idiv = (clkcr >> 8) & 0xFF;
                var fdiv = clkcr & 0xFF;
                return idiv == 0 ? 32000000UL : (64000000UL << 6) / ((idiv << 8) + fdiv) << 1;
            }
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x004: return idChip;
            case 0x024: return protectedBits ? 0x7u : 0x0u;
            case 0x300: return clkcr & 0x3FFFFFFF;
            case 0x308: return cgatstat0;
            case 0x30C: case 0x310: return 0;
            case 0x400: return rststat;
            default:
                return storage.TryGetValue(offset, out var v) ? v : 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x024:
                if(value == 0xC0) { protectedBits = false; }
                else if(value == 0xC3) { protectedBits = true; }
                break;
            case 0x300:
                if(Protected(offset)) { return; }
                clkcr = value & 0x3FFFFFFF;
                UpdateFrequency();
                break;
            case 0x30C:
                if(Protected(offset)) { return; }
                cgatstat0 |= value;
                break;
            case 0x310:
                if(Protected(offset)) { return; }
                cgatstat0 &= ~value;
                break;
            case 0x408: rststat &= ~value; break;
            default:
                storage[offset] = value;
                break;
            }
        }

        private bool Protected(long offset)
        {
            if(protectedBits)
            {
                this.Log(LogLevel.Warning, "Write to protected register 0x{0:X} while PASSWD.PROTS is set: ignored", offset);
            }
            return protectedBits;
        }

        private void UpdateFrequency()
        {
            if(nvic != null)
            {
                nvic.Frequency = MasterClock;
            }
        }

        private readonly IHasFrequency nvic;
        private readonly uint idChip, gatedAtReset;
        private readonly Dictionary<long, uint> storage = new Dictionary<long, uint>();
        private bool protectedBits;
        private uint clkcr, cgatstat0, rststat;
    }
}
