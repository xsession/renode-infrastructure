//
// Copyright (c) 2010-2026 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.GPIOPort
{
    // Ambiq Apollo3 / Apollo3 Blue GPIO block (GPIO_Type of apollo3.h, reset values of apollo3.svd), 50 pads.
    //   0x00-0x30 PADREGA-M: one byte per pad: PULL b0, INPEN b1, STRNG b2, FNCSEL b5:3, RSEL b7:6
    //   0x40-0x58 CFGA-G:    one nibble per pad: INCFG b0, OUTCFG b2:1, INTD b3
    //   0x60 PADKEY: PADREG, CFG and ALTPADCFG only take writes while it holds 0x73 (115, GPIO_PADKEY_PADKEY_Key)
    //   0x80/0x84 RDA/RDB, 0x88/0x8C WTA/WTB, 0x90/0x94 WTSA/B, 0x98/0x9C WTCA/B, 0xA0/0xA4 ENA/B, 0xA8/0xAC ENSA/B,
    //   0xB4/0xB8 ENCA/B, 0xE0-0x110 ALTPADCFGA-M, 0x200-0x21C INT0/INT1 EN/STAT/CLR/SET; one interrupt line (GPIO_IRQn 13).
    // A pad drives its pin when FNCSEL selects GPIO (3): OUTCFG 1 push-pull (WT), 2 open drain (drives 0 only),
    // 3 tri-state (drives WT while EN is set); OUTCFG 0 does not drive. Otherwise the pad shows the level given with OnGPIO,
    // or 1 with the pull-up enabled and nothing driving it. RD reads the pad level when INPEN is set and INCFG is 0
    // (INCFG 1 reads zero, the "RDZERO" setting). Interrupts on the pad level as am_hal_gpio.c tabulates it:
    // INCFG 0 / INTD 0 rising, INCFG 0 / INTD 1 falling, INCFG 1 / INTD 1 both edges, INCFG 1 / INTD 0 none.
    // Not modelled: the nCE function polarity use of INTD (it still selects an edge here), fast GPIO through APBDMA
    // BBVALUE/BBSETCLEAR (EN in push-pull), pad drive strength, and every non-GPIO pad function (UART/IOM pins are not
    // routed through this model; peripherals work whatever FNCSEL says). STMRCAP, IOMnIRQ, CTENCFG etc. are stored only.
    public class AmbiqApollo3_GPIO : BaseGPIOPort, IDoubleWordPeripheral, IKnownSize
    {
        public AmbiqApollo3_GPIO(IMachine machine) : base(machine, NumberOfPads)
        {
            IRQ = new GPIO();
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            for(var i = 0; i < NumberOfPads; i++)
            {
                // PADREG reset 0x18 = FNCSEL 3 (GPIO); pads 20/21 (PADREGF low half) reset 0x02: SWD with input enabled
                padreg[i] = (i == 20 || i == 21) ? (byte)0x02 : (byte)0x18;
                cfg[i] = 0;
                altpad[i] = 0;
                external[i] = false;
                hasExternal[i] = false;
                level[i] = false;
            }
            // CFGC reset 0x00110000: pads 20 and 21 INCFG = 1
            cfg[20] = 1;
            cfg[21] = 1;
            padkey = 0;
            wt = 0;
            en = 0;
            intEnable = 0;
            intStatus = 0;
            stmrcap = 0x3F3F3F3F;
            for(var i = 0; i < iomirq.Length; i++)
            {
                iomirq[i] = 0x3F;
            }
            scdet = 0x3F;
            ctencfg = 0xFFFFFFFF;
            gpioobs = 0;
            IRQ.Unset();
            Update(false);
        }

        public long Size => 0x220;

        public GPIO IRQ { get; }

        public override void OnGPIO(int number, bool value)
        {
            if(!CheckPinNumber(number))
            {
                return;
            }
            external[number] = value;
            hasExternal[number] = true;
            Update(true);
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset >= 0x00 && offset <= 0x30)
            {
                return ReadBytes(padreg, (int)offset);
            }
            if(offset >= 0x40 && offset <= 0x58)
            {
                return ReadNibbles((int)(offset - 0x40) * 2);
            }
            if(offset >= 0xE0 && offset <= 0x110)
            {
                return ReadBytes(altpad, (int)(offset - 0xE0));
            }
            switch(offset)
            {
            case 0x60: return padkey;
            case 0x80: return (uint)ReadPads();
            case 0x84: return (uint)(ReadPads() >> 32);
            case 0x88: case 0x90: case 0x98: return (uint)wt;
            case 0x8C: case 0x94: case 0x9C: return (uint)(wt >> 32);
            case 0xA0: case 0xA8: case 0xB4: return (uint)en;
            case 0xA4: case 0xAC: case 0xB8: return (uint)(en >> 32);
            case 0xBC: return stmrcap;
            case 0xC0: case 0xC4: case 0xC8: case 0xCC: case 0xD0: case 0xD4: case 0xD8: return iomirq[(offset - 0xC0) / 4];
            case 0xDC: return gpioobs;
            case 0x114: return scdet;
            case 0x118: return ctencfg;
            case 0x200: return (uint)intEnable;
            case 0x204: return (uint)intStatus;
            case 0x210: return (uint)(intEnable >> 32);
            case 0x214: return (uint)(intStatus >> 32);
            case 0x208: case 0x20C: case 0x218: case 0x21C: return 0;
            default:
                this.Log(LogLevel.Warning, "Read from unhandled offset 0x{0:X}", offset);
                return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            var unlocked = padkey == PadKey;
            if(offset >= 0x00 && offset <= 0x30)
            {
                if(CheckKey(unlocked, offset))
                {
                    WriteBytes(padreg, (int)offset, value);
                    Update(true);
                }
                return;
            }
            if(offset >= 0x40 && offset <= 0x58)
            {
                if(CheckKey(unlocked, offset))
                {
                    WriteNibbles((int)(offset - 0x40) * 2, value);
                    Update(true);
                }
                return;
            }
            if(offset >= 0xE0 && offset <= 0x110)
            {
                if(CheckKey(unlocked, offset))
                {
                    WriteBytes(altpad, (int)(offset - 0xE0), value);
                }
                return;
            }
            var lo = (ulong)value;
            var hi = (ulong)(value & HighMask) << 32;
            switch(offset)
            {
            case 0x60: padkey = value; return;
            case 0x88: wt = (wt & ~0xFFFFFFFFUL) | lo; break;
            case 0x8C: wt = (wt & 0xFFFFFFFFUL) | hi; break;
            case 0x90: wt |= lo; break;
            case 0x94: wt |= hi; break;
            case 0x98: wt &= ~lo; break;
            case 0x9C: wt &= ~hi; break;
            case 0xA0: en = (en & ~0xFFFFFFFFUL) | lo; break;
            case 0xA4: en = (en & 0xFFFFFFFFUL) | hi; break;
            case 0xA8: en |= lo; break;
            case 0xAC: en |= hi; break;
            case 0xB4: en &= ~lo; break;
            case 0xB8: en &= ~hi; break;
            case 0xBC: stmrcap = value & 0x7F7F7F7F; return;
            case 0xC0: case 0xC4: case 0xC8: case 0xCC: case 0xD0: case 0xD4: case 0xD8: iomirq[(offset - 0xC0) / 4] = value; return;
            case 0xDC: gpioobs = value; return;
            case 0x114: scdet = value; return;
            case 0x118: ctencfg = value; return;
            case 0x200: intEnable = (intEnable & ~0xFFFFFFFFUL) | lo; UpdateIRQ(); return;
            case 0x208: intStatus &= ~lo; UpdateIRQ(); return;
            case 0x20C: intStatus |= lo; UpdateIRQ(); return;
            case 0x210: intEnable = (intEnable & 0xFFFFFFFFUL) | hi; UpdateIRQ(); return;
            case 0x218: intStatus &= ~hi; UpdateIRQ(); return;
            case 0x21C: intStatus |= hi; UpdateIRQ(); return;
            case 0x204: case 0x214: return; // status is read-only; CLR/SET change it
            default:
                this.Log(LogLevel.Warning, "Write 0x{0:X} to unhandled offset 0x{1:X}", value, offset);
                return;
            }
            Update(true);
        }

        private bool CheckKey(bool unlocked, long offset)
        {
            if(!unlocked)
            {
                this.Log(LogLevel.Warning, "Write to 0x{0:X} ignored: PADKEY is not 0x73", offset);
            }
            return unlocked;
        }

        private uint ReadBytes(byte[] array, int firstPad)
        {
            uint v = 0;
            for(var i = 0; i < 4 && firstPad + i < NumberOfPads; i++)
            {
                v |= (uint)array[firstPad + i] << (8 * i);
            }
            return v;
        }

        private void WriteBytes(byte[] array, int firstPad, uint value)
        {
            for(var i = 0; i < 4 && firstPad + i < NumberOfPads; i++)
            {
                array[firstPad + i] = (byte)(value >> (8 * i));
            }
        }

        private uint ReadNibbles(int firstPad)
        {
            uint v = 0;
            for(var i = 0; i < 8 && firstPad + i < NumberOfPads; i++)
            {
                v |= (uint)cfg[firstPad + i] << (4 * i);
            }
            return v;
        }

        private void WriteNibbles(int firstPad, uint value)
        {
            for(var i = 0; i < 8 && firstPad + i < NumberOfPads; i++)
            {
                cfg[firstPad + i] = (byte)((value >> (4 * i)) & 0xF);
            }
        }

        private ulong ReadPads()
        {
            ulong v = 0;
            for(var i = 0; i < NumberOfPads; i++)
            {
                var inpen = (padreg[i] & 0x2) != 0;
                var incfg = (cfg[i] & 0x1) != 0;
                if(inpen && !incfg && level[i])
                {
                    v |= 1UL << i;
                }
            }
            return v;
        }

        private bool PadLevel(int i)
        {
            var isGpio = ((padreg[i] >> 3) & 7) == 3;
            var outcfg = (cfg[i] >> 1) & 3;
            var outBit = ((wt >> i) & 1) != 0;
            var released = hasExternal[i] ? external[i] : (padreg[i] & 0x1) != 0;
            if(!isGpio)
            {
                return released;
            }
            switch(outcfg)
            {
            case 1: return outBit;
            case 2: return outBit ? released : false;
            case 3: return ((en >> i) & 1) != 0 ? outBit : released;
            default: return released;
            }
        }

        private void Update(bool raiseInterrupts)
        {
            for(var i = 0; i < NumberOfPads; i++)
            {
                var newLevel = PadLevel(i);
                if(newLevel != level[i])
                {
                    var incfg = (cfg[i] & 0x1) != 0;
                    var intd = (cfg[i] & 0x8) != 0;
                    var rising = newLevel;
                    var hit = (!incfg && !intd && rising) || (!incfg && intd && !rising) || (incfg && intd);
                    level[i] = newLevel;
                    if(raiseInterrupts && hit)
                    {
                        intStatus |= 1UL << i;
                    }
                }
                Connections[i].Set(level[i]);
            }
            UpdateIRQ();
        }

        private void UpdateIRQ()
        {
            IRQ.Set((intStatus & intEnable) != 0);
        }

        private const int NumberOfPads = 50;
        private const uint PadKey = 0x73;
        private const uint HighMask = 0x3FFFF;

        private readonly byte[] padreg = new byte[NumberOfPads];
        private readonly byte[] cfg = new byte[NumberOfPads];
        private readonly byte[] altpad = new byte[NumberOfPads];
        private readonly bool[] external = new bool[NumberOfPads];
        private readonly bool[] hasExternal = new bool[NumberOfPads];
        private readonly bool[] level = new bool[NumberOfPads];
        private readonly uint[] iomirq = new uint[7];
        private uint padkey, stmrcap, scdet, ctencfg, gpioobs;
        private ulong wt, en, intEnable, intStatus;
    }
}
