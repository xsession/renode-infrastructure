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

namespace Antmicro.Renode.Peripherals.GPIOPort
{
    // Infineon XMC1000 port (PORT0..PORT2 of XMC1100.h PORTx_Type): OUT 0x00, OMR 0x04, IOCR0/4/8/12 0x10-0x1C, IN 0x24,
    // PHCR0/1 0x40/0x44, PDISC 0x60, PPS 0x70, HWSEL 0x74. IOCR byte n of a register holds PCn in bits 7:3; PC bit 4 (0x80 in
    // the byte) set = output (push-pull 0x10, open drain 0x18, alternate outputs 0x11-0x17/0x19-0x1F). An output pin drives
    // OUT (alternate outputs drive OUT too: the peripherals' pin outputs are not routed). An open-drain output that is 1
    // reads the external level. Inputs read the level given with OnGPIO; inputs with pull-up (PC 0x02) read 1 when nothing
    // drives them. PDISC reads the digital-pad mask given at construction (analog-only pins of PORT2 read 1).
    // Not modelled: input inversion (PC 0x04-0x07), hysteresis, power save, hardware select (stored only).
    public class XMC1_Port : BaseGPIOPort, IDoubleWordPeripheral, IKnownSize
    {
        public XMC1_Port(IMachine machine, int numberOfPins = 16, uint analogOnlyMask = 0) : base(machine, numberOfPins)
        {
            pins = numberOfPins;
            this.analogOnlyMask = analogOnlyMask;
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            output = 0;
            iocr = new uint[4];
            phcr0 = phcr1 = pps = hwsel = 0;
            inputs = new bool[pins];
            Update();
        }

        public long Size => 0x100;

        public override void OnGPIO(int number, bool value)
        {
            if(!CheckPinNumber(number))
            {
                return;
            }
            inputs[number] = value;
            hasInput[number] = true;
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x00: return output;
            case 0x10: case 0x14: case 0x18: case 0x1C: return iocr[(offset - 0x10) / 4];
            case 0x24: return ReadIn();
            case 0x40: return phcr0;
            case 0x44: return phcr1;
            case 0x60: return analogOnlyMask;
            case 0x70: return pps;
            case 0x74: return hwsel;
            default:
                this.Log(LogLevel.Noisy, "Read from unhandled offset 0x{0:X}", offset);
                return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            var mask = pins >= 32 ? 0xFFFFFFFFu : (1u << pins) - 1;
            switch(offset)
            {
            case 0x00: output = value & mask; break;
            case 0x04:
                {
                    // OMR: PSn (bit n) sets, PRn (bit 16+n) resets, both toggle
                    var set = value & 0xFFFF;
                    var reset = value >> 16;
                    var toggle = set & reset;
                    output = ((output | (set & ~toggle)) & ~(reset & ~toggle)) ^ toggle;
                    output &= mask;
                }
                break;
            case 0x10: case 0x14: case 0x18: case 0x1C: iocr[(offset - 0x10) / 4] = value & 0xF8F8F8F8u; break;
            case 0x40: phcr0 = value; break;
            case 0x44: phcr1 = value; break;
            case 0x70: pps = value; break;
            case 0x74: hwsel = value; break;
            default:
                this.Log(LogLevel.Noisy, "Write 0x{0:X} to unhandled offset 0x{1:X}", value, offset);
                return;
            }
            Update();
        }

        private uint Pc(int pin)
        {
            return (iocr[pin / 4] >> (8 * (pin % 4) + 3)) & 0x1F;
        }

        private bool IsOutput(int pin) => (Pc(pin) & 0x10) != 0;

        private bool IsOpenDrain(int pin) => (Pc(pin) & 0x18) == 0x18;

        private uint ReadIn()
        {
            uint v = 0;
            for(var i = 0; i < pins; i++)
            {
                bool level;
                var outBit = (output >> i & 1) != 0;
                if(IsOutput(i) && !(IsOpenDrain(i) && outBit))
                {
                    level = outBit;
                }
                else if(hasInput[i])
                {
                    level = inputs[i];
                }
                else
                {
                    var pc = Pc(i);
                    level = pc == 0x02 || (IsOpenDrain(i) && outBit); // pull-up, or a released open-drain line taken as pulled up
                }
                if(level)
                {
                    v |= 1u << i;
                }
            }
            return v;
        }

        private void Update()
        {
            for(var i = 0; i < pins; i++)
            {
                if(IsOutput(i))
                {
                    var high = (output >> i & 1) != 0;
                    Connections[i].Set(high);
                }
            }
        }

        private readonly int pins;
        private readonly uint analogOnlyMask;
        private uint output, phcr0, phcr1, pps, hwsel;
        private uint[] iocr = new uint[4];
        private bool[] inputs = new bool[32];
        private readonly bool[] hasInput = new bool[32];
    }
}
