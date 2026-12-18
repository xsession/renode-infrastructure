//
// Copyright (c) 2026 embeddyn contributors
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
    // HDSC/XHSC HC32F460 PORT (one block at 0x40053800 for ports A-E and H; offsets from hc32f460.h M4_PORT_TypeDef and the
    // DDL's hc32f460_gpio.c). Per port p (A..E = 0..4 at 0x10 * p, H = 5 at 0x50): +0x0 PIDR (pin levels), +0x4 PODR,
    // +0x6 POER, +0x8 POSR (write 1 sets PODR), +0xA PORR (write 1 clears), +0xC POTR (write 1 toggles); 0x3F6 PSPCR
    // (reset 0x1F, the value PORT_DeInit restores), 0x3FA PCCR, 0x3FC PINAER, 0x3FE PWPR (0xA501 enables, 0xA500 disables
    // writes of PSPCR/PCCR/PINAER/PCR/PFSR); PCRxy at 0x400 + 0x40 * p + 4 * y (POUT b0, POUTE b1, NOD b2, DRV b5:4, PUU b6,
    // PIN b8 read-only, INVE b9, INTE b12, LTE b14, DDIS b15), PFSRxy at +2 (FSEL b5:0, BFE b8).
    // PODR/POER and PCR.POUT/POUTE are one state (the DDL sets POUTE through PCR in PORT_Init and through POER in PORT_OE).
    // GPIO numbers: 16 * p + y (H = 80..82: PH0-PH2). A pin drives its line while its output is enabled; inputs read the level
    // given with OnGPIO, the pull-up level (PUU) or 0. INVE inverts the input. A pin with INTE set drives EIRQ line y
    // (GPIO output 96 + y, to be connected to the INTC's inputs 0-15) with its pin level.
    // Not modelled: alternate functions (peripherals work whatever FSEL says), open drain levels, drive strength, LTE.
    public class HC32F460_PORT : BaseGPIOPort, IWordPeripheral, IDoubleWordPeripheral, IBytePeripheral, IKnownSize
    {
        public HC32F460_PORT(IMachine machine) : base(machine, Ports * 16 + 16)
        {
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            Array.Clear(output, 0, Ports);
            Array.Clear(outputEnable, 0, Ports);
            Array.Clear(external, 0, Ports);
            Array.Clear(hasExternal, 0, Ports);
            Array.Clear(pcr, 0, pcr.Length);
            Array.Clear(pfsr, 0, pfsr.Length);
            pspcr = 0x1F;
            pccr = 0;
            pinaer = 0;
            writeEnable = false;
            Update();
        }

        public long Size => 0x800;

        public override void OnGPIO(int number, bool value)
        {
            if(!CheckPinNumber(number) || number >= Ports * 16)
            {
                return;
            }
            int p = number / 16, y = number % 16;
            hasExternal[p] |= (ushort)(1 << y);
            external[p] = (ushort)(value ? external[p] | (1 << y) : external[p] & ~(1 << y));
            Update();
        }

        public ushort ReadWord(long offset)
        {
            if(offset < 0x60)
            {
                int p = (int)(offset / 0x10);
                switch(offset % 0x10)
                {
                case 0x0: return Levels(p);
                case 0x4: return output[p];
                case 0x6: return outputEnable[p];
                case 0x2: case 0x8: case 0xA: case 0xC: case 0xE: return 0;
                }
            }
            switch(offset)
            {
            case 0x3F6: return pspcr;
            case 0x3FA: return pccr;
            case 0x3FC: return pinaer;
            case 0x3FE: return (ushort)(writeEnable ? 1 : 0);
            }
            if(offset >= 0x400 && offset < 0x400 + Ports * 0x40)
            {
                var index = (int)((offset - 0x400) / 4);
                int p = index / 16, y = index % 16;
                if((offset & 2) != 0)
                {
                    return pfsr[index];
                }
                var bit = 1 << y;
                var value = (ushort)(pcr[index] & ~0x103);
                value |= (ushort)((output[p] & bit) != 0 ? 1 : 0);
                value |= (ushort)((outputEnable[p] & bit) != 0 ? 2 : 0);
                value |= (ushort)((Levels(p) & bit) != 0 ? 0x100 : 0);
                return value;
            }
            this.Log(LogLevel.Warning, "Read from unhandled offset 0x{0:X}", offset);
            return 0;
        }

        public void WriteWord(long offset, ushort value)
        {
            if(offset < 0x60)
            {
                int p = (int)(offset / 0x10);
                switch(offset % 0x10)
                {
                case 0x4: output[p] = value; break;
                case 0x6: outputEnable[p] = value; break;
                case 0x8: output[p] |= value; break;
                case 0xA: output[p] &= (ushort)~value; break;
                case 0xC: output[p] ^= value; break;
                default: return;
                }
                Update();
                return;
            }
            if(offset == 0x3FE)
            {
                if((value >> 8) == 0xA5)
                {
                    writeEnable = (value & 1) != 0;
                }
                return;
            }
            if(!writeEnable)
            {
                this.Log(LogLevel.Warning, "Write 0x{0:X} to 0x{1:X} while PWPR.WE is 0: ignored", value, offset);
                return;
            }
            switch(offset)
            {
            case 0x3F6: pspcr = (ushort)(value & 0x1F); return;
            case 0x3FA: pccr = value; return;
            case 0x3FC: pinaer = value; return;
            }
            if(offset >= 0x400 && offset < 0x400 + Ports * 0x40)
            {
                var index = (int)((offset - 0x400) / 4);
                int p = index / 16, y = index % 16;
                if((offset & 2) != 0)
                {
                    pfsr[index] = (ushort)(value & 0x13F);
                    return;
                }
                pcr[index] = (ushort)(value & 0xD277);
                var bit = (ushort)(1 << y);
                output[p] = (ushort)((value & 1) != 0 ? output[p] | bit : output[p] & ~bit);
                outputEnable[p] = (ushort)((value & 2) != 0 ? outputEnable[p] | bit : outputEnable[p] & ~bit);
                Update();
                return;
            }
            this.Log(LogLevel.Warning, "Write 0x{0:X} to unhandled offset 0x{1:X}", value, offset);
        }

        public uint ReadDoubleWord(long offset) => (uint)ReadWord(offset) | ((uint)ReadWord(offset + 2) << 16);

        public void WriteDoubleWord(long offset, uint value)
        {
            WriteWord(offset, (ushort)value);
            WriteWord(offset + 2, (ushort)(value >> 16));
        }

        public byte ReadByte(long offset) => (byte)(ReadWord(offset & ~1L) >> (int)(8 * (offset & 1)));

        public void WriteByte(long offset, byte value)
        {
            var old = ReadWord(offset & ~1L);
            if((offset & 0x7FF) < 0x60 && (offset % 0x10) >= 8)
            {
                old = 0;       // set/reset/toggle registers read 0
            }
            var shift = (int)(8 * (offset & 1));
            WriteWord(offset & ~1L, (ushort)((old & ~(0xFF << shift)) | (value << shift)));
        }

        private ushort Levels(int p)
        {
            ushort inputs = 0;
            for(var y = 0; y < 16; y++)
            {
                var bit = 1 << y;
                bool level;
                if((hasExternal[p] & bit) != 0)
                {
                    level = (external[p] & bit) != 0;
                }
                else
                {
                    level = (pcr[p * 16 + y] & 0x40) != 0;     // PUU
                }
                if((pcr[p * 16 + y] & 0x200) != 0)              // INVE
                {
                    level = !level;
                }
                if(level)
                {
                    inputs |= (ushort)bit;
                }
            }
            return (ushort)((output[p] & outputEnable[p]) | (inputs & ~outputEnable[p]));
        }

        private void Update()
        {
            var eirq = new bool[16];
            for(var p = 0; p < Ports; p++)
            {
                var levels = Levels(p);
                for(var y = 0; y < 16; y++)
                {
                    var bit = 1 << y;
                    if((outputEnable[p] & bit) != 0)
                    {
                        Connections[p * 16 + y].Set((output[p] & bit) != 0);
                    }
                    if((pcr[p * 16 + y] & 0x1000) != 0 && (levels & bit) != 0)
                    {
                        eirq[y] = true;
                    }
                }
            }
            for(var y = 0; y < 16; y++)
            {
                Connections[Ports * 16 + y].Set(eirq[y]);
            }
        }

        private const int Ports = 6;
        private readonly ushort[] output = new ushort[Ports];
        private readonly ushort[] outputEnable = new ushort[Ports];
        private readonly ushort[] external = new ushort[Ports];
        private readonly ushort[] hasExternal = new ushort[Ports];
        private readonly ushort[] pcr = new ushort[Ports * 16];
        private readonly ushort[] pfsr = new ushort[Ports * 16];
        private ushort pspcr, pccr, pinaer;
        private bool writeEnable;
    }
}
