//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.SPI
{
    /// <summary>
    /// SAMD21 SERCOM in SPI master mode (DS40001882 chapter 26): CTRLA (SWRST, ENABLE, MODE, DOPO/DIPO, CPHA/CPOL,
    /// DORD), CTRLB (CHSIZE, RXEN), BAUD, INTENSET/CLR, INTFLAG (DRE always set, TXC, RXC), STATUS, SYNCBUSY (never
    /// busy) and DATA. Writing DATA exchanges a character with the attached SPI peripheral at once; the answer is in
    /// DATA (RXC) when the receiver is enabled. Chip select is a GPIO of the sketch: the device watches that pin itself
    /// and <see cref="ISPIPeripheral.FinishTransmission"/> is called when the SERCOM is disabled.
    /// </summary>
    public class SAMD21_SPI : NullRegistrationPointPeripheralContainer<ISPIPeripheral>, IDoubleWordPeripheral, IWordPeripheral, IBytePeripheral, IKnownSize
    {
        public SAMD21_SPI(IMachine machine) : base(machine)
        {
            IRQ = new GPIO();
            Reset();
        }

        public long Size => 0x40;

        public GPIO IRQ { get; }

        public override void Reset()
        {
            ctrla = ctrlb = 0;
            baud = 0;
            inten = 0;
            flags = 0x01;       // DRE
            rx = 0;
            IRQ.Unset();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x00: return ctrla;
            case 0x04: return ctrlb;
            case 0x0C: return baud;
            case 0x14:
            case 0x16: return inten;
            case 0x18: return flags;
            case 0x1A: return 0;
            case 0x1C: return 0;    // SYNCBUSY
            case 0x28:
                flags &= ~0x04u;    // reading DATA clears RXC
                Update();
                return rx;
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00:
                if((value & 1) != 0)
                {
                    Reset();
                    return;
                }
                if((ctrla & 2) != 0 && (value & 2) == 0)
                {
                    RegisteredPeripheral?.FinishTransmission();
                }
                ctrla = value;
                return;
            case 0x04:
                ctrlb = value;
                return;
            case 0x0C:
                baud = value & 0xFF;
                return;
            case 0x14:
                inten &= ~value;
                Update();
                return;
            case 0x16:
                inten |= value;
                Update();
                return;
            case 0x18:
                flags &= ~(value & 0x8A);   // TXC, SSL, ERROR are write-1-to-clear
                flags |= 0x01;
                Update();
                return;
            case 0x28:
                Transfer((byte)value);
                return;
            }
        }

        public ushort ReadWord(long offset) => (ushort)ReadDoubleWord(offset);

        public void WriteWord(long offset, ushort value) => WriteDoubleWord(offset, value);

        public byte ReadByte(long offset) => (byte)(ReadDoubleWord(offset & ~1) >> (int)(8 * (offset & 1)));

        public void WriteByte(long offset, byte value)
        {
            if((offset & 1) == 0)
            {
                WriteDoubleWord(offset, value);
            }
            else if(offset == 0x15 || offset == 0x17)
            {
                WriteDoubleWord(offset - 1, (uint)value << 8);
            }
        }

        private void Transfer(byte data)
        {
            var peripheral = RegisteredPeripheral;
            var answer = peripheral != null ? peripheral.Transmit(data) : (byte)0xFF;
            if((ctrlb & (1u << 17)) != 0)       // RXEN
            {
                rx = answer;
                flags |= 0x04;                  // RXC
            }
            flags |= 0x03;                      // DRE, TXC
            Update();
        }

        private void Update()
        {
            IRQ.Set((flags & inten & 0x8F) != 0);
        }

        private uint ctrla, ctrlb, baud, inten, flags, rx;
    }
}
