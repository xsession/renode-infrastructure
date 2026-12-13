//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.SPI
{
    /// <summary>
    /// Serial EEPROM with the common 25xx instruction set (25LC/AT25/M95/CAT25): WREN 06, WRDI 04, RDSR 05, WRSR 01, READ 03, WRITE 02,
    /// with 1, 2 or 3 address bytes by <c>size</c>. GPIO input 0 is the chip select (active low); without it every transmission is one
    /// selection. A page write wraps inside the page and takes effect when the chip is deselected; WIP stays set for
    /// <see cref="WriteTime"/> and everything but RDSR is ignored meanwhile. BP1:0 protect the upper quarter, half or all.
    /// </summary>
    public class SPI_EEPROM : ISPIPeripheral, IGPIOReceiver
    {
        public SPI_EEPROM(IMachine machine, int size = 32768, int pageSize = 0)
        {
            if(size < 128 || size > 1 << 24 || (size & (size - 1)) != 0)
            {
                throw new ConstructionException("size must be a power of two from 128 to 16777216 bytes");
            }
            this.machine = machine;
            PageSize = pageSize > 0 ? pageSize : size <= 512 ? 16 : size <= 8192 ? 32 : size <= 32768 ? 64 : size <= 65536 ? 128 : 256;
            if((PageSize & (PageSize - 1)) != 0)
            {
                throw new ConstructionException("pageSize must be a power of two");
            }
            addressBytes = size <= 512 ? 1 : size <= 65536 ? 2 : 3;
            Data = new byte[size];
            page = new byte[PageSize];
            touched = new bool[PageSize];
            for(var i = 0; i < size; i++)
            {
                Data[i] = 0xFF;
            }
            Reset();
        }

        /// <summary>The memory; it keeps its contents through a reset.</summary>
        public byte[] Data { get; }
        public int PageSize { get; }
        /// <summary>Length of a write cycle in microseconds.</summary>
        public uint WriteTime { get; set; } = 5000;

        public void Reset()
        {
            status = 0;
            busy = false;
            Start();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0 || value == deselected)
            {
                return;
            }
            wired = true;
            deselected = value;
            if(value)
            {
                End();
            }
            else
            {
                Start();
            }
        }

        public byte Transmit(byte data)
        {
            if(wired && deselected)
            {
                return 0xFF;
            }
            var n = count++;
            if(n == 0)
            {
                instruction = data;
                if(busy && data != 5)
                {
                    instruction = -1;
                }
                // the small chips take address bit 8 from bit 3 of the instruction
                if(addressBytes == 1 && Data.Length == 512 && ((data & 0xF7) == 3 || (data & 0xF7) == 2))
                {
                    address = (data >> 3) & 1;
                    instruction = busy ? -1 : data & 0xF7;
                }
                return 0xFF;
            }
            switch(instruction)
            {
            case 5: return (byte)(status | (busy ? 1 : 0));
            case 1:
                if(n == 1)
                {
                    newStatus = data;
                }
                return 0xFF;
            case 2:
            case 3:
                if(n <= addressBytes)
                {
                    address = (address << 8 | data) & (Data.Length - 1);
                    return 0xFF;
                }
                if(instruction == 3)
                {
                    var v = Data[address];
                    address = (address + 1) & (Data.Length - 1);
                    return v;
                }
                var offset = address & (PageSize - 1);
                page[offset] = data;
                touched[offset] = true;
                address = (address & ~(PageSize - 1)) | ((offset + 1) & (PageSize - 1));
                return 0xFF;
            default: return 0xFF;
            }
        }

        public void FinishTransmission()
        {
            if(!wired)
            {
                End();
                Start();
            }
        }

        private void Start()
        {
            count = 0;
            address = 0;
            instruction = -1;
            Array.Clear(touched, 0, touched.Length);
        }

        private void End()
        {
            var enabled = (status & 2) != 0;
            this.Log(LogLevel.Noisy, "end of instruction {0}, {1} bytes, status 0x{2:X2}, address 0x{3:X}", instruction, count, status, address);
            switch(count == 0 ? -1 : instruction)
            {
            case 6: status |= 2; break;
            case 4: status &= 0xFD; break;
            case 1:
                if(enabled && count == 2)
                {
                    status = (byte)(newStatus & 0x8C);
                    Busy();
                }
                break;
            case 2:
                if(!enabled || count <= addressBytes + 1)
                {
                    break;
                }
                var from = address & ~(PageSize - 1);
                var level = status >> 2 & 3;
                if(level != 0 && from >= Data.Length - (Data.Length >> (3 - level)))
                {
                    this.Log(LogLevel.Warning, "write to a protected page at 0x{0:X}", from);
                    status &= 0xFD;
                    break;
                }
                for(var i = 0; i < PageSize; i++)
                {
                    if(touched[i])
                    {
                        Data[from + i] = page[i];
                    }
                }
                Busy();
                break;
            }
        }

        private void Busy()
        {
            busy = true;
            machine.ScheduleAction(TimeInterval.FromMicroseconds(WriteTime), _ =>
            {
                busy = false;
                status &= 0xFD;
            });
        }

        private int count, address, instruction;
        private byte status, newStatus;
        private bool busy, wired, deselected = true;
        private readonly int addressBytes;
        private readonly byte[] page;
        private readonly bool[] touched;
        private readonly IMachine machine;
    }
}
