//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.SPI
{
    /// <summary>
    /// Winbond W25N01GV 1 Gbit serial SLC NAND (1024 blocks x 64 pages x 2048 + 64 bytes) in buffer read mode.
    /// Commands: reset (FFh), JEDEC ID (9Fh: EF AA 21), read/write status registers 1-3 (0Fh/05h, 1Fh/01h with
    /// A0h/B0h/C0h), write enable/disable (06h/04h), block erase (D8h), load program data and random load (02h/84h,
    /// quad 32h/34h carried on one line), program execute (10h), page data read (13h), read and fast read
    /// (03h/0Bh, dual/quad variants 3Bh/6Bh/BBh/EBh carried on one line), BBM look-up table read (A5h, empty).
    /// Protection: any of BP3-0/TB set protects the whole array (the power-up default 7Ch locks everything until
    /// software clears SR1). Pages are allocated when first programmed; erased bytes read FFh. ECC is not
    /// modelled (ECC status always 0).
    /// </summary>
    public class W25N01GV : ISPIPeripheral
    {
        public W25N01GV()
        {
            Reset();
        }

        public void Reset()
        {
            protection = 0x7C;
            configuration = 0x18; // ECC-E, BUF
            writeEnabled = false;
            eraseFailed = false;
            programFailed = false;
            FillErased(buffer);
            FinishTransmission();
        }

        public void ErasePages()
        {
            pages.Clear();
        }

        public byte Transmit(byte data)
        {
            if(position == 0)
            {
                command = data;
                position = 1;
                Begin();
                return 0xFF;
            }
            var index = position++;
            switch(command)
            {
            case 0x9F: // JEDEC ID: one dummy byte, then EF AA 21
                return index == 1 ? (byte)0xFF : index <= 4 ? JedecId[index - 2] : (byte)0xFF;
            case 0x0F:
            case 0x05: // read status: register address, then its value repeated
                if(index == 1)
                {
                    statusAddress = data;
                    return 0xFF;
                }
                return ReadStatus(statusAddress);
            case 0x1F:
            case 0x01: // write status: register address, value
                if(index == 1)
                {
                    statusAddress = data;
                }
                else if(index == 2)
                {
                    WriteStatus(statusAddress, data);
                }
                return 0xFF;
            case 0xD8:
            case 0x10:
            case 0x13: // 8 dummy bits, 16-bit page address
                if(index == 2 || index == 3)
                {
                    pageAddress = (pageAddress << 8) | data;
                }
                if(index == 3)
                {
                    Execute();
                }
                return 0xFF;
            case 0x02:
            case 0x32:
            case 0x84:
            case 0x34: // 16-bit column address, then data into the buffer
                if(index <= 2)
                {
                    column = ((column << 8) | data) & 0xFFF;
                    return 0xFF;
                }
                if(column < PageSize)
                {
                    buffer[column++] = data;
                }
                return 0xFF;
            case 0x03:
            case 0x0B:
            case 0x3B:
            case 0x6B:
            case 0xBB:
            case 0xEB: // 16-bit column address, one dummy byte, then data from the buffer
                if(index <= 2)
                {
                    column = ((column << 8) | data) & 0xFFF;
                    return 0xFF;
                }
                if(index == 3)
                {
                    return 0xFF;
                }
                return column < PageSize ? buffer[column++] : (byte)0xFF;
            case 0xA5: // BBM look-up table: 20 empty entries
                return index == 1 ? (byte)0xFF : (byte)0x00;
            case 0x9A: // last ECC failure page address
                return 0x00;
            default:
                return 0xFF;
            }
        }

        public void FinishTransmission()
        {
            position = 0;
            column = 0;
            pageAddress = 0;
        }

        private void Begin()
        {
            switch(command)
            {
            case 0xFF:
                Reset();
                break;
            case 0x06:
                writeEnabled = true;
                break;
            case 0x04:
                writeEnabled = false;
                break;
            case 0x02:
            case 0x32:
                // load program data resets the whole buffer to FFh first
                FillErased(buffer);
                break;
            case 0x84:
            case 0x34:
            case 0x0F:
            case 0x05:
            case 0x1F:
            case 0x01:
            case 0x9F:
            case 0xD8:
            case 0x10:
            case 0x13:
            case 0x03:
            case 0x0B:
            case 0x3B:
            case 0x6B:
            case 0xBB:
            case 0xEB:
            case 0xA5:
            case 0x9A:
                break;
            default:
                this.Log(LogLevel.Warning, "Unsupported command 0x{0:X2}", command);
                break;
            }
        }

        private void Execute()
        {
            var page = pageAddress & (PageCount - 1);
            switch(command)
            {
            case 0x13: // page data read into the buffer
                if(pages.TryGetValue(page, out var stored))
                {
                    Array.Copy(stored, buffer, PageSize);
                }
                else
                {
                    FillErased(buffer);
                }
                break;
            case 0x10: // program execute: programming can only clear bits
                programFailed = !writeEnabled || Protected;
                if(!programFailed)
                {
                    if(!pages.TryGetValue(page, out var target))
                    {
                        target = new byte[PageSize];
                        FillErased(target);
                        pages[page] = target;
                    }
                    for(var i = 0; i < PageSize; i++)
                    {
                        target[i] &= buffer[i];
                    }
                }
                else
                {
                    this.Log(LogLevel.Warning, "Program of page {0} refused ({1})", page, writeEnabled ? "protected" : "WEL clear");
                }
                writeEnabled = false;
                break;
            case 0xD8: // block erase: the 64 pages of the block holding the page
                eraseFailed = !writeEnabled || Protected;
                if(!eraseFailed)
                {
                    var first = page & ~(PagesPerBlock - 1);
                    for(var i = 0; i < PagesPerBlock; i++)
                    {
                        pages.Remove(first + i);
                    }
                }
                else
                {
                    this.Log(LogLevel.Warning, "Erase of block {0} refused ({1})", page / PagesPerBlock, writeEnabled ? "protected" : "WEL clear");
                }
                writeEnabled = false;
                break;
            }
        }

        private byte ReadStatus(byte register)
        {
            switch(register & 0xF0)
            {
            case 0xA0:
                return protection;
            case 0xB0:
                return configuration;
            case 0xC0:
                // BUSY never shows: operations complete at once
                return (byte)((writeEnabled ? 0x02 : 0) | (eraseFailed ? 0x04 : 0) | (programFailed ? 0x08 : 0));
            default:
                return 0x00;
            }
        }

        private void WriteStatus(byte register, byte value)
        {
            switch(register & 0xF0)
            {
            case 0xA0:
                protection = value;
                break;
            case 0xB0:
                configuration = value;
                break;
            default:
                this.Log(LogLevel.Debug, "Write 0x{0:X2} to status register 0x{1:X2} ignored", value, register);
                break;
            }
        }

        private bool Protected => (protection & 0x7C) != 0;

        private static void FillErased(byte[] data)
        {
            for(var i = 0; i < data.Length; i++)
            {
                data[i] = 0xFF;
            }
        }

        private readonly Dictionary<int, byte[]> pages = new Dictionary<int, byte[]>();
        private readonly byte[] buffer = new byte[PageSize];
        private byte command;
        private int position;
        private int column;
        private int pageAddress;
        private byte statusAddress;
        private byte protection;
        private byte configuration;
        private bool writeEnabled;
        private bool eraseFailed;
        private bool programFailed;

        private static readonly byte[] JedecId = { 0xEF, 0xAA, 0x21 };
        private const int PageSize = 2048 + 64;
        private const int PagesPerBlock = 64;
        private const int PageCount = 1024 * PagesPerBlock;
    }
}
