//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.SAM3X
{
    /// <summary>
    /// SAM3X/SAM3A Power Management Controller (0x400E0600). System and peripheral clock enables (SCER/SCDR/SCSR,
    /// PCER0-1/PCDR0-1/PCSR0-1, PCR), CKGR_UCKR, CKGR_MOR (written with the 0x37 key), CKGR_MCFR (MAINFRDY and
    /// the main clock count for <see cref="MainOscillator"/>), CKGR_PLLAR, PMC_MCKR, PMC_USB, PCK0-2, the interrupt
    /// registers and write protection. The oscillators, PLLs and the master clock switch are ready at once:
    /// PMC_SR reports MOSCXTS, LOCKA, MCKRDY, LOCKU, OSCSELS, PCKRDYx, MOSCSELS and MOSCRCS as soon as they are
    /// asked for. <see cref="MasterClock"/> is computed from the registers (84 MHz with the Arduino Due setup).
    /// </summary>
    public class SAM3X_PMC : IDoubleWordPeripheral, IKnownSize
    {
        public SAM3X_PMC(IMachine machine, long mainOscillator = 12000000)
        {
            MainOscillator = mainOscillator;
            Reset();
        }

        public long Size => 0x200;

        public long MainOscillator { get; set; }

        public GPIO IRQ { get; } = new GPIO();

        public long MasterClock
        {
            get
            {
                double src;
                switch(mckr & 3)
                {
                case 0: src = 32768; break;
                case 1: src = (mor & (1 << 24)) != 0 ? MainOscillator : new[] { 4e6, 8e6, 12e6, 4e6, 4e6, 4e6, 4e6, 4e6 }[(mor >> 4) & 7]; break;
                case 2:
                {
                    var mul = (pllar >> 16) & 0x7FF;
                    var div = pllar & 0xFF;
                    src = div == 0 || mul == 0 ? 0 : MainOscillator * (mul + 1.0) / div;
                    break;
                }
                default: src = 480e6; break;
                }
                var pres = (mckr >> 4) & 7;
                src = pres == 7 ? src / 3 : src / (1 << (int)pres);
                if((mckr & (1 << 12)) != 0)
                {
                    src /= 2;   // PLLADIV2
                }
                return (long)src;
            }
        }

        public void Reset()
        {
            scsr = 0x01;
            pcsr0 = pcsr1 = 0;
            uckr = 0x10200800;
            mor = 0x00000001 | (1 << 3) | (1 << 0);     // MOSCRCEN, 4 MHz RC
            pllar = 0x3F00;
            mckr = 0x00000001;
            usb = 0;
            Array.Clear(pck, 0, pck.Length);
            imr = 0;
            fsmr = fspr = wpmr = 0;
            pcr = 0;
            Update();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x08: return scsr;
            case 0x18: return pcsr0;
            case 0x1C: return uckr;
            case 0x20: return mor;
            case 0x24: return (1u << 16) | (uint)(MainOscillator / 32768 * 16 / 1000 & 0xFFFF);   // MAINFRDY, MAINF
            case 0x28: return pllar;
            case 0x30: return mckr;
            case 0x38: return usb;
            case 0x40: case 0x44: case 0x48: return pck[(offset - 0x40) / 4];
            case 0x68: return Status();
            case 0x6C: return imr;
            case 0x70: return fsmr;
            case 0x74: return fspr;
            case 0xE4: return wpmr;
            case 0xE8: return 0;
            case 0x108: return pcsr1;
            case 0x10C: return pcr;
            default: return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00: scsr |= value; break;
            case 0x04: scsr &= ~value; break;
            case 0x10: pcsr0 |= value; break;
            case 0x14: pcsr0 &= ~value; break;
            case 0x1C: uckr = value; break;
            case 0x20:
                if((value >> 16) == 0x37)
                {
                    mor = value & 0x0100FF7F;
                }
                break;
            case 0x28: pllar = value; break;
            case 0x30: mckr = value & 0x31F3; break;
            case 0x38: usb = value; break;
            case 0x40: case 0x44: case 0x48: pck[(offset - 0x40) / 4] = value; break;
            case 0x60: imr |= value; break;
            case 0x64: imr &= ~value; break;
            case 0x70: fsmr = value; break;
            case 0x74: fspr = value; break;
            case 0x78: break;
            case 0xE4: wpmr = value; break;
            case 0x100: pcsr1 |= value; break;
            case 0x104: pcsr1 &= ~value; break;
            case 0x10C:
                pcr = value & 0x0003103F;
                if((value & (1 << 12)) != 0)
                {
                    var id = (int)(value & 0x3F);
                    if(id < 32)
                    {
                        pcsr0 |= 1u << id;
                    }
                    else
                    {
                        pcsr1 |= 1u << (id - 32);
                    }
                }
                break;
            default:
                this.Log(LogLevel.Debug, "write 0x{0:X8} to unhandled offset 0x{1:X3}", value, offset);
                break;
            }
            Update();
        }

        private uint Status()
        {
            // MOSCXTS, LOCKA, MCKRDY, LOCKU, OSCSELS, MOSCSELS, MOSCRCS: everything is stable at once
            uint sr = (1u << 0) | (1u << 1) | (1u << 3) | (1u << 6) | (1u << 7) | (1u << 16) | (1u << 17);
            for(var i = 0; i < 3; i++)
            {
                if((scsr & (1u << (8 + i))) != 0)
                {
                    sr |= 1u << (8 + i);
                }
            }
            return sr;
        }

        private void Update()
        {
            IRQ.Set((Status() & imr) != 0);
        }

        private readonly uint[] pck = new uint[3];
        private uint scsr, pcsr0, pcsr1, uckr, mor, pllar, mckr, usb, imr, fsmr, fspr, wpmr, pcr;
    }
}
