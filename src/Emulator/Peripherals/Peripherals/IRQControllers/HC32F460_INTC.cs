//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System.Collections.Generic;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.IRQControllers
{
    // HDSC/XHSC HC32F460 interrupt controller INTC at 0x40051000 (offsets from hc32f460.h M4_INTC_TypeDef, behaviour from the
    // DDL's hc32f460_interrupts.c / hc32f460_exint_nmi_swi.c): 0x00 NMICR, 0x04 NMIENR, 0x08 NMIFR, 0x0C NMICFR,
    // 0x10-0x4C EIRQCR0-15 (EIRQTRG b1:0: 0 falling, 1 rising, 2 both, 3 low level; EFEN b7), 0x50 WUPEN, 0x54 EIFR, 0x58 EICFR
    // (write 1 clears), 0x5C + 4 n SEL0-127 (INTSEL b8:0 = the event source routed to NVIC IRQ n), 0x25C + 4 k VSSEL128-143
    // (bit b enables source 32 k + b on the shared NVIC IRQ 128 + k), 0x29C SWIER, 0x2A0 EVTER, 0x2A4 IER.
    // GPIO inputs: 0-15 are the raw EIRQ lines from the PORT block (edge/level detection here sets EIFR bit n, which is event
    // source n, INT_PORT_EIRQn); 16-511 are the peripherals' interrupt request levels, numbered as the en_int_src_t
    // sources (INT_USART1_RI = 279 ...). Outputs 0-143 go to the NVIC. An IRQ follows the level of its selected source.
    // Not modelled: NMI sources, SWIER/EVTER/IER (storage; whether IER gates the EIRQ sources was not found in the sources
    // read, so EIRQs are not gated), wake-up.
    public class HC32F460_INTC : IDoubleWordPeripheral, IKnownSize, IGPIOReceiver, INumberedGPIOOutput
    {
        public HC32F460_INTC(IMachine machine)
        {
            var connections = new Dictionary<int, IGPIO>();
            for(var i = 0; i < NumberOfOutputs; i++)
            {
                connections[i] = new GPIO();
            }
            Connections = connections;
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public long Size => 0x400;

        public void Reset()
        {
            for(var i = 0; i < Sources; i++)
            {
                source[i] = false;
            }
            for(var i = 0; i < 128; i++)
            {
                select[i] = 0x1FF;      // reset value of SEL: not a source (DDL's enIrqResign writes 0x1FF)
            }
            for(var i = 0; i < 16; i++)
            {
                vssel[i] = 0;
                eirqcr[i] = 0;
                eirqLevel[i] = false;
            }
            eifr = 0;
            nmicr = nmienr = nmifr = wupen = swier = evter = ier = 0;
            Update();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= Sources)
            {
                return;
            }
            if(number < 16)
            {
                var old = eirqLevel[number];
                eirqLevel[number] = value;
                switch(eirqcr[number] & 3)
                {
                case 0: if(old && !value) { eifr |= 1u << number; } break;
                case 1: if(!old && value) { eifr |= 1u << number; } break;
                case 2: if(old != value) { eifr |= 1u << number; } break;
                case 3: if(!value) { eifr |= 1u << number; } break;
                }
            }
            else
            {
                source[number] = value;
            }
            Update();
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset >= 0x10 && offset < 0x50)
            {
                return eirqcr[(offset - 0x10) / 4];
            }
            if(offset >= 0x5C && offset < 0x25C)
            {
                return select[(offset - 0x5C) / 4];
            }
            if(offset >= 0x25C && offset < 0x29C)
            {
                return vssel[(offset - 0x25C) / 4];
            }
            switch(offset)
            {
            case 0x00: return nmicr;
            case 0x04: return nmienr;
            case 0x08: return nmifr;
            case 0x50: return wupen;
            case 0x54: return eifr;
            case 0x29C: return swier;
            case 0x2A0: return evter;
            case 0x2A4: return ier;
            case 0x0C: case 0x58: return 0;
            }
            this.Log(LogLevel.Warning, "Read from unhandled offset 0x{0:X}", offset);
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset >= 0x10 && offset < 0x50)
            {
                eirqcr[(offset - 0x10) / 4] = value & 0xB3;
            }
            else if(offset >= 0x5C && offset < 0x25C)
            {
                select[(offset - 0x5C) / 4] = value & 0x1FF;
            }
            else if(offset >= 0x25C && offset < 0x29C)
            {
                vssel[(offset - 0x25C) / 4] = value;
            }
            else
            {
                switch(offset)
                {
                case 0x00: nmicr = value; break;
                case 0x04: nmienr = value; break;
                case 0x0C: nmifr &= ~value; break;
                case 0x50: wupen = value; break;
                case 0x58:
                    eifr &= ~(value & 0xFFFF);
                    for(var i = 0; i < 16; i++)
                    {
                        if((eirqcr[i] & 3) == 3 && !eirqLevel[i])
                        {
                            eifr |= 1u << i;            // a low level is still there
                        }
                    }
                    break;
                case 0x29C: swier = value; break;
                case 0x2A0: evter = value; break;
                case 0x2A4: ier = value; break;
                default:
                    this.Log(LogLevel.Warning, "Write 0x{0:X} to unhandled offset 0x{1:X}", value, offset);
                    return;
                }
            }
            Update();
        }

        private bool Active(uint number) => number < 16 ? (eifr & (1u << (int)number)) != 0 : number < Sources && source[number];

        private void Update()
        {
            for(var i = 0; i < 128; i++)
            {
                Connections[i].Set(Active(select[i]));
            }
            for(var k = 0; k < 16; k++)
            {
                var any = false;
                for(var b = 0; b < 32 && !any; b++)
                {
                    any = (vssel[k] & (1u << b)) != 0 && Active((uint)(32 * k + b));
                }
                Connections[128 + k].Set(any);
            }
        }

        private const int Sources = 512;
        private const int NumberOfOutputs = 144;
        private readonly bool[] source = new bool[Sources];
        private readonly bool[] eirqLevel = new bool[16];
        private readonly uint[] select = new uint[128];
        private readonly uint[] vssel = new uint[16];
        private readonly uint[] eirqcr = new uint[16];
        private uint eifr, nmicr, nmienr, nmifr, wupen, swier, evter, ier;
    }
}
