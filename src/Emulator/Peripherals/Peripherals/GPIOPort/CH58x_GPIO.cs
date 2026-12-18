//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.GPIOPort
{
    // WCH CH58x (CH582/CH583) GPIO port PA (0x400010A0, 16 pins) or PB (0x400010C0, 24 pins), from CH583SFR.h: 0x00 DIR
    // (1 = output), 0x04 PIN (input levels, read only), 0x08 OUT, 0x0C CLR (write 1 clears OUT), 0x10 PU (pull-up enable),
    // 0x14 PD_DRV (pull-down for an input, 20 mA drive for an output). Byte, half-word and word access as the header's R8/R32
    // names use them. An output pin reads its OUT bit; an input reads the level given with OnGPIO, else its pull-up (1),
    // pull-down (0) or 0. The pin interrupts (R16_Px_INT_EN/MODE/IF at 0x40001090-0x4000109E, in the SYS block) are not
    // modelled; neither are the pin remapping (R16_PIN_ALTERNATE) and analog functions.
    public class CH58x_GPIO : BaseGPIOPort, IBytePeripheral, IWordPeripheral, IDoubleWordPeripheral, IKnownSize
    {
        public CH58x_GPIO(IMachine machine, int numberOfPins = 16) : base(machine, numberOfPins)
        {
            mask = numberOfPins >= 32 ? 0xFFFFFFFFu : (1u << numberOfPins) - 1;
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            dir = output = pullUp = pullDownDrive = 0;
            external = hasExternal = 0;
        }

        public long Size => 0x20;

        public override void OnGPIO(int number, bool value)
        {
            if(!CheckPinNumber(number))
            {
                return;
            }
            hasExternal |= 1u << number;
            external = value ? external | (1u << number) : external & ~(1u << number);
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x00: return dir;
            case 0x04: return Levels();
            case 0x08: return output;
            case 0x0C: return 0;
            case 0x10: return pullUp;
            case 0x14: return pullDownDrive;
            default:
                this.Log(LogLevel.Warning, "Read from unhandled offset 0x{0:X}", offset);
                return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            WriteMasked(offset, value, 0xFFFFFFFF);
        }

        public ushort ReadWord(long offset) => (ushort)(ReadDoubleWord(offset & ~3L) >> (int)(8 * (offset & 3)));
        public void WriteWord(long offset, ushort value) => WriteMasked(offset & ~3L, (uint)value << (int)(8 * (offset & 3)), 0xFFFFu << (int)(8 * (offset & 3)));
        public byte ReadByte(long offset) => (byte)(ReadDoubleWord(offset & ~3L) >> (int)(8 * (offset & 3)));
        public void WriteByte(long offset, byte value) => WriteMasked(offset & ~3L, (uint)value << (int)(8 * (offset & 3)), 0xFFu << (int)(8 * (offset & 3)));

        private void WriteMasked(long offset, uint value, uint byteMask)
        {
            value &= mask & byteMask;
            switch(offset)
            {
            case 0x00: dir = (dir & ~byteMask) | value; break;
            case 0x04: return;
            case 0x08: output = (output & ~byteMask) | value; break;
            case 0x0C: output &= ~value; break;
            case 0x10: pullUp = (pullUp & ~byteMask) | value; break;
            case 0x14: pullDownDrive = (pullDownDrive & ~byteMask) | value; break;
            default:
                this.Log(LogLevel.Warning, "Write 0x{0:X} to unhandled offset 0x{1:X}", value, offset);
                return;
            }
            for(var i = 0; i < NumberOfConnections; i++)
            {
                if((dir & (1u << i)) != 0)
                {
                    Connections[i].Set((output & (1u << i)) != 0);
                }
            }
        }

        private uint Levels()
        {
            var inputs = (hasExternal & external) | (~hasExternal & pullUp);
            return ((output & dir) | (inputs & ~dir)) & mask;
        }

        private readonly uint mask;
        private uint dir, output, pullUp, pullDownDrive, external, hasExternal;
    }
}
