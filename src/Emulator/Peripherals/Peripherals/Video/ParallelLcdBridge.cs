//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Video
{
    /// <summary>
    /// An 8080-style parallel LCD on a memory bus (an STM32 FMC/FSMC NOR/SRAM bank), in front of a display controller
    /// model that takes bytes (an <see cref="ISPIPeripheral"/> with D/C on GPIO 0, such as ST7789 or ILI9341). The
    /// register select line is an address bit: an access below <c>dataOffset</c> writes a command, one at or above it
    /// writes data. With a 16-bit bus each halfword is one transfer; commands and parameters use its low byte,
    /// pixels after RAMWR (0x2C) / RAMWRC (0x3C) go out as two bytes, low first, the way the controller models store
    /// RGB565 for Renode's display. A 32-bit access is two halfwords,
    /// low first. Reads return <c>id</c> after the read-ID commands (0x04, 0xDA-0xDC, 0xD3), otherwise 0.
    /// <code>
    /// lcdBus: Video.ParallelLcdBridge @ sysbus 0x60000000
    ///     dataOffset: 0x80000
    /// lcd: Video.ST7789 @ lcdBus
    ///     height: 240
    /// </code>
    /// </summary>
    public class ParallelLcdBridge : NullRegistrationPointPeripheralContainer<ISPIPeripheral>, IWordPeripheral,
        IDoubleWordPeripheral, IBytePeripheral, IKnownSize
    {
        public ParallelLcdBridge(IMachine machine, long dataOffset = 0x80000, long size = 0x100000, uint id = 0x85)
            : base(machine)
        {
            this.dataOffset = dataOffset;
            this.size = size;
            this.id = id;
        }

        public override void Reset()
        {
            command = 0;
        }

        public long Size => size;

        public ushort ReadWord(long offset)
        {
            switch(command)
            {
            case 0x04: case 0xD3: case 0xDA: case 0xDB: case 0xDC:
                return (ushort)id;
            }
            return 0;
        }

        public void WriteWord(long offset, ushort value)
        {
            var lcd = RegisteredPeripheral;
            if(lcd == null)
            {
                return;
            }
            var data = offset >= dataOffset;
            (lcd as IGPIOReceiver)?.OnGPIO(0, data);
            if(!data)
            {
                command = (byte)value;
                lcd.Transmit((byte)value);
            }
            else if(command == 0x2C || command == 0x3C)
            {
                lcd.Transmit((byte)value);             // the models keep RGB565 as Renode shows it: low byte first
                lcd.Transmit((byte)(value >> 8));
            }
            else
            {
                lcd.Transmit((byte)value);
            }
        }

        public uint ReadDoubleWord(long offset) => (uint)(ReadWord(offset) | ReadWord(offset + 2) << 16);

        public void WriteDoubleWord(long offset, uint value)
        {
            WriteWord(offset, (ushort)value);
            WriteWord(offset + 2, (ushort)(value >> 16));
        }

        public byte ReadByte(long offset) => (byte)ReadWord(offset);

        public void WriteByte(long offset, byte value) => WriteWord(offset, value);

        private readonly long dataOffset;
        private readonly long size;
        private readonly uint id;
        private byte command;
    }
}
