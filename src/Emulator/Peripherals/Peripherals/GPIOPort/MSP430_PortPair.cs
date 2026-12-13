//
// Copyright (c) 2010-2026 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Utilities;

namespace Antmicro.Renode.Peripherals.GPIOPort
{
    // Digital I/O of the MSP430F5xx/F6xx and MSP430FRxx: two 8-bit ports whose registers are interleaved, so that they can be
    // used as one 16-bit port (PA = P1 and P2, PB = P3 and P4 ...). Pins 0-7 are the odd port (P1.0-P1.7), 8-15 the even one.
    public class MSP430_PortPair : BaseGPIOPort, IBytePeripheral, IWordPeripheral, IKnownSize
    {
        public MSP430_PortPair(IMachine machine) : base(machine, 16)
        {
            OddIRQ = new GPIO();
            EvenIRQ = new GPIO();
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            for(var i = 0; i < registers.Length; i++)
            {
                registers[i] = 0;
            }
            UpdateInterrupts();
        }

        public override void OnGPIO(int number, bool value)
        {
            if(!CheckPinNumber(number))
            {
                return;
            }
            var before = State[number];
            base.OnGPIO(number, value);
            var falling = BitHelper.IsBitSet(registers[EdgeSelect / 2], (byte)number);
            if(before != value && value != falling)
            {
                registers[Flags / 2] |= (ushort)(1 << number);
                UpdateInterrupts();
            }
        }

        public ushort ReadWord(long offset)
        {
            switch(offset)
            {
            case Input:
                return InputValue;
            case OddVector:
                return TakeVector(0);
            case EvenVector:
                return TakeVector(8);
            default:
                return registers[offset / 2];
            }
        }

        public void WriteWord(long offset, ushort value)
        {
            switch(offset)
            {
            case Input:
                this.Log(LogLevel.Warning, "Write to the input register");
                return;
            case OddVector:
            case EvenVector:
                registers[Flags / 2] &= (ushort)(offset == OddVector ? 0xFF00 : 0x00FF);      // any access clears the highest; a write all
                UpdateInterrupts();
                return;
            case SelectComplement:
                registers[Select0 / 2] ^= value;
                registers[Select1 / 2] ^= value;
                return;
            }
            registers[offset / 2] = value;
            switch(offset)
            {
            case Output:
            case Direction:
                for(var i = 0; i < NumberOfConnections; i++)
                {
                    Connections[i].Set((registers[Direction / 2] & registers[Output / 2] & (1 << i)) != 0);
                }
                break;
            case Flags:
            case InterruptEnable:
                UpdateInterrupts();
                break;
            }
        }

        public byte ReadByte(long offset)
        {
            if((offset & ~1) == OddVector || (offset & ~1) == EvenVector)
            {
                return (byte)((offset & 1) == 0 ? ReadWord(offset) : 0);
            }
            return (byte)(ReadWord(offset & ~1) >> (int)(offset & 1) * 8);
        }

        public void WriteByte(long offset, byte value)
        {
            var shift = (int)(offset & 1) * 8;
            var other = (offset & ~1) == SelectComplement || (offset & ~1) == Input ? 0 : registers[offset / 2] & (0xFF00 >> shift);
            WriteWord(offset & ~1, (ushort)(other | value << shift));
        }

        public long Size => 0x20;

        public GPIO OddIRQ { get; }

        public GPIO EvenIRQ { get; }

        // A pin left open reads as its pull resistor: up when REN and OUT are set.
        private ushort InputValue
        {
            get
            {
                var value = 0;
                for(var i = 0; i < NumberOfConnections; i++)
                {
                    var output = (registers[Direction / 2] & (1 << i)) != 0;
                    if(output ? (registers[Output / 2] & (1 << i)) != 0 : State[i])
                    {
                        value |= 1 << i;
                    }
                }
                return (ushort)value;
            }
        }

        private ushort TakeVector(int shift)
        {
            var pending = registers[Flags / 2] & registers[InterruptEnable / 2];
            for(var i = 0; i < 8; i++)
            {
                if((pending & (1 << (shift + i))) != 0)
                {
                    registers[Flags / 2] &= (ushort)~(1 << (shift + i));
                    UpdateInterrupts();
                    return (ushort)(2 * i + 2);
                }
            }
            return 0;
        }

        private void UpdateInterrupts()
        {
            var pending = registers[Flags / 2] & registers[InterruptEnable / 2];
            OddIRQ.Set((pending & 0xFF) != 0);
            EvenIRQ.Set((pending & 0xFF00) != 0);
        }

        private readonly ushort[] registers = new ushort[0x10];

        private const int Input = 0x00;
        private const int Output = 0x02;
        private const int Direction = 0x04;        // 0x06 resistor enable, 0x08 drive strength (F5xx)
        private const int Select0 = 0x0A;
        private const int Select1 = 0x0C;
        private const int OddVector = 0x0E;
        private const int SelectComplement = 0x16;
        private const int EdgeSelect = 0x18;
        private const int InterruptEnable = 0x1A;
        private const int Flags = 0x1C;
        private const int EvenVector = 0x1E;
    }
}
