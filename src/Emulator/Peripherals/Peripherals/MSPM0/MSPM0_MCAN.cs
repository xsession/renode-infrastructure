//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.MSPM0
{
    /// <summary>
    /// TI wrapper of the CAN-FD controller (SLAU846 chapter 33), at CANFD0 + 0x7200 (0xE00 bytes):
    /// MCANSS_PID/CTRL/STAT (MEM_INIT_DONE always set, RESET clear), the subsystem interrupt
    /// registers (stored), the ECC aggregator (no errors), and the MSP block at +0x600: CPU_INT
    /// (IIDX, IMASK, RIS, MIS, ISET, ICLR at +0x620) with INTL0 (bit 0) and INTL1 (bit 1) pulsed by the
    /// M_CAN interrupt lines (GPIO inputs 0 and 1, connect Line0/Line1 of the CAN.MCAN core at
    /// CANFD0 + 0x7000). A rising line sets its RIS bit once; further interrupts of that line wait
    /// for MCANSS_EOI (+0x20, 1 = line 0, 2 = line 1), which pulses again if the line is still high, MCANSS_CLKEN/CLKDIV/CLKCTL/CLKSTS at +0x700. The message RAM is a plain memory
    /// at CANFD0 + 0 and the power/reset block (PWREN at CANFD0 + 0x6800) an MSPM0_Simple.
    /// </summary>
    public class MSPM0_MCANWrapper : IDoubleWordPeripheral, IKnownSize, IGPIOReceiver
    {
        public MSPM0_MCANWrapper(IMachine machine)
        {
            IRQ = new GPIO();
            Reset();
        }

        public GPIO IRQ { get; }
        public long Size => 0xE00;

        public void Reset()
        {
            ctrl = 0;
            ris = imask = 0;
            level = inService = 0;
            clken = clkdiv = clkctl = 0;
            ssIe = 0;
            Update();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number > 1)
            {
                return;
            }
            var bit = 1u << number;
            if(value)
            {
                if((level & bit) == 0 && (inService & bit) == 0)
                {
                    ris |= bit;
                    inService |= bit;
                }
                level |= bit;
            }
            else
            {
                level &= ~bit;
            }
            Update();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x000: return 0x66A00000;     // PID
            case 0x004: return ctrl;
            case 0x008: return 0x2;            // MEM_INIT_DONE
            case 0x018: return ssIe;
            case 0x01C: return ssIe;
            case 0x620:
            {
                var mis = ris & imask;
                if(mis == 0)
                {
                    return 0;
                }
                var b = (mis & 1) != 0 ? 0 : 1;
                ris &= ~(1u << b);
                Update();
                return (uint)b + 1;
            }
            case 0x628: return imask;
            case 0x630: return ris;
            case 0x638: return ris & imask;
            case 0x700: return clken;
            case 0x704: return clkdiv;
            case 0x708: return clkctl;
            case 0x70C: return 0;
            default: return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x004: ctrl = value; break;
            case 0x020:
                if(value == 1 || value == 2)
                {
                    var bit = 1u << (int)(value - 1);
                    inService &= ~bit;
                    if((level & bit) != 0)
                    {
                        ris |= bit;
                        inService |= bit;
                    }
                }
                break;
            case 0x018: ssIe = value; break;
            case 0x628: imask = value & 0x3F; break;
            case 0x640: ris |= value & 0x3F; break;
            case 0x648: ris &= ~value; break;
            case 0x700: clken = value & 1; break;
            case 0x704: clkdiv = value & 3; break;
            case 0x708: clkctl = value; break;
            }
            Update();
        }

        private void Update()
        {
            IRQ.Set((ris & imask) != 0);
        }

        private uint ctrl, ris, imask, level, inService, clken, clkdiv, clkctl, ssIe;
    }
}
