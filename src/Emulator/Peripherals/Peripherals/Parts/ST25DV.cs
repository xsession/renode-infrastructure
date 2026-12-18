//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// ST ST25DV04K/16K/64K (and -KC) dynamic NFC tag, its I2C side (data sheet DS10925; ST's stm32-st25dv driver, st25dv_reg.h;
    /// SparkFun ST25DV64KC library). Addresses are two bytes, high byte first; reads and writes go on to the next address.
    /// This is the user-memory device at I2C 0x53: user memory from 0000 (512, 2048 or 8192 bytes), dynamic registers 2000 GPO_DYN,
    /// 2002 EH_CTRL_DYN, 2003 RF_MNGT_DYN, 2004 I2C_SSO_DYN (bit 0: security session open), 2005 IT_STS_DYN (cleared by a
    /// read), 2006 MB_CTRL_DYN (MBEN 0, HOSTPUTMSG 1, RFPUTMSG 2, HOSTMISSMSG 4, RFMISSMSG 5), 2007 MBLEN_DYN (length - 1),
    /// mailbox 2008-2107. The system area is <see cref="ST25DV_System"/> at 0x57.
    /// <list type="bullet">
    /// <item>A message written to the mailbox (MBEN set) sets HOSTPUTMSG and MBLEN; <see cref="RfPutMessage"/> stands for a
    /// reader's message (RFPUTMSG), which a read of its last byte releases.</item>
    /// <item>The I2C password is presented by writing 8 bytes, 0x09, the same 8 bytes at 0900 of the system address; then
    /// I2C_SSO_DYN reads 1 and the system area can be written.</item>
    /// </list>
    /// Not from the sources opened, so chosen here and flagged: the I2C password starts as eight zero bytes, the system
    /// registers other than MEM_SIZE, BLK_SIZE, IC_REF and UID start at 0, IC_REV reads 0. Not modelled: the 5 ms write time per
    /// 16-byte row and the NACKs during it (writes are immediate), the area and RF protections, energy harvesting, GPO, the
    /// RF side beyond <see cref="RfPutMessage"/>.
    /// </summary>
    public class ST25DV : II2CPeripheral
    {
        public ST25DV(IMachine machine, string variant = "ST25DV64KC", ulong uid = 0x123456)
        {
            Variant = variant.ToUpperInvariant();
            var kilobits = Variant.Contains("64K") ? 64 : Variant.Contains("16K") ? 16 : Variant.Contains("04K") ? 4 : 0;
            if(kilobits == 0)
            {
                throw new Exceptions.ConstructionException($"No such variant: {variant} (ST25DV04K, ST25DV16K, ST25DV64K, -KC)");
            }
            memory = new byte[kilobits * 128];
            IcReference = (byte)(kilobits == 4 ? 0x50 : 0x51);
            Uid = new byte[8];
            for(var i = 0; i < 6; i++)
            {
                Uid[i] = (byte)(uid >> 8 * i);
            }
            Uid[6] = 0x02;                                                      // ST
            Uid[7] = 0xE0;
            Reset();
        }

        public void Reset()
        {
            Array.Clear(memory, 0, memory.Length);
            Array.Clear(Mailbox, 0, Mailbox.Length);
            Array.Clear(SystemRegisters, 0, SystemRegisters.Length);
            Array.Clear(Password, 0, Password.Length);
            SessionOpen = false;
            mailboxControl = 0;
            mailboxLength = 0;
            interruptStatus = 0;
            address = -1;
            pending = 0;
        }

        public string Variant { get; }

        public int MemorySize => memory.Length;

        public bool SessionOpen { get; internal set; }

        /// <summary>A message from the RF side into the mailbox, as hex bytes.</summary>
        public void RfPutMessage(string hex)
        {
            if((mailboxControl & 0x01) == 0)
            {
                this.Log(LogLevel.Warning, "Mailbox is off");
                return;
            }
            var length = Math.Min(256, hex.Length / 2);
            for(var i = 0; i < length; i++)
            {
                Mailbox[i] = Convert.ToByte(hex.Substring(2 * i, 2), 16);
            }
            mailboxLength = length - 1;
            mailboxControl = mailboxControl & 0x01 | 0x04;
            interruptStatus |= 0x20;
        }

        /// <summary>A user memory byte (for checks).</summary>
        public byte Peek(int at) => memory[at];

        public void Write(byte[] data)
        {
            foreach(var value in data)
            {
                if(pending == 0)
                {
                    address = value << 8;
                    pending = 1;
                    continue;
                }
                if(pending == 1)
                {
                    address |= value;
                    pending = 2;
                    continue;
                }
                Store(address, value);
                address = address + 1 & 0xFFFF;
            }
        }

        public byte[] Read(int count = 1)
        {
            var answer = new byte[count];
            for(var i = 0; i < count; i++)
            {
                answer[i] = Load(Math.Max(0, address));
                address = Math.Max(0, address) + 1 & 0xFFFF;
            }
            return answer;
        }

        public void FinishTransmission()
        {
            if(hostWritten > 0)
            {
                mailboxLength = hostWritten - 1;
                mailboxControl = mailboxControl & 0x01 | 0x02;
                hostWritten = 0;
            }
            pending = 0;
        }

        internal readonly byte[] SystemRegisters = new byte[0x24];
        internal readonly byte[] Password = new byte[8];
        internal readonly byte[] Uid;
        internal readonly byte IcReference;

        private void Store(int at, byte value)
        {
            if(at < memory.Length)
            {
                memory[at] = value;
                return;
            }
            if(at >= 0x2008 && at < 0x2108)
            {
                if((mailboxControl & 0x07) != 0x01)
                {
                    this.Log(LogLevel.Warning, "Mailbox write while it is off or holds a message");
                    return;
                }
                Mailbox[at - 0x2008] = value;
                hostWritten = Math.Max(hostWritten, at - 0x2008 + 1);
                return;
            }
            switch(at)
            {
            case 0x2000:
                gpoDynamic = value;
                break;
            case 0x2002:
                ehDynamic = value;
                break;
            case 0x2003:
                rfDynamic = value;
                break;
            case 0x2006:
                if((SystemRegisters[0x0D] & 0x01) != 0 || (value & 1) == 0)
                {
                    mailboxControl = (value & 1) != 0 ? 0x01 : 0;               // switching it clears the mailbox
                    mailboxLength = 0;
                }
                break;
            default:
                this.Log(LogLevel.Warning, "Write of 0x{0:X2} to 0x{1:X4} ignored", value, at);
                break;
            }
        }

        private byte Load(int at)
        {
            if(at < memory.Length)
            {
                return memory[at];
            }
            if(at >= 0x2008 && at < 0x2108)
            {
                var index = at - 0x2008;
                if(index == mailboxLength && (mailboxControl & 0x04) != 0)
                {
                    mailboxControl &= 0x01;                                    // the host read the reader's message
                }
                return Mailbox[index];
            }
            switch(at)
            {
            case 0x2000: return gpoDynamic;
            case 0x2002: return ehDynamic;
            case 0x2003: return rfDynamic;
            case 0x2004: return (byte)(SessionOpen ? 1 : 0);
            case 0x2005:
                var status = interruptStatus;
                interruptStatus = 0;
                return (byte)status;
            case 0x2006: return (byte)mailboxControl;
            case 0x2007: return (byte)mailboxLength;
            default: return 0;
            }
        }

        private readonly byte[] memory;
        private readonly byte[] Mailbox = new byte[256];
        private int address, pending, mailboxControl, mailboxLength, interruptStatus, hostWritten;
        private byte gpoDynamic, ehDynamic, rfDynamic;
    }

    /// <summary>
    /// The system area of an <see cref="ST25DV"/> at I2C 0x57: 0000-0013 configuration (GPO, IT_TIME, EH_MODE, RF_MNGT, areas,
    /// I2CSS, locks, MB_MODE 0D, MB_WDG 0E, DSFID, AFI), 0014-0015 MEM_SIZE in 4-byte blocks less one, low byte first (007F,
    /// 01FF, 07FF), 0016 BLK_SIZE (03), 0017 IC_REF (50 for the 04K, 51 for the 16K and 64K), 0018-001F UID (low byte first;
    /// byte 6 is 02 for ST, byte 7 is E0), 0020 IC_REV, 0900 the password. Configuration writes need the security session.
    /// </summary>
    public class ST25DV_System : II2CPeripheral
    {
        public ST25DV_System(IMachine machine, ST25DV tag)
        {
            this.tag = tag;
            Reset();
        }

        public void Reset()
        {
            address = -1;
            pending = 0;
            presented.Clear();
        }

        public void Write(byte[] data)
        {
            foreach(var value in data)
            {
                if(pending == 0)
                {
                    address = value << 8;
                    pending = 1;
                    continue;
                }
                if(pending == 1)
                {
                    address |= value;
                    pending = 2;
                    continue;
                }
                if(address == 0x0900)
                {
                    presented.Add(value);
                    continue;
                }
                if(address < 0x0014 && tag.SessionOpen)
                {
                    tag.SystemRegisters[address] = value;
                }
                else
                {
                    this.Log(LogLevel.Warning, "System write of 0x{0:X2} to 0x{1:X4} ignored (session closed or read-only)", value, address);
                }
                address = address + 1 & 0xFFFF;
            }
        }

        public byte[] Read(int count = 1)
        {
            var answer = new byte[count];
            for(var i = 0; i < count; i++)
            {
                answer[i] = Load(Math.Max(0, address));
                address = Math.Max(0, address) + 1 & 0xFFFF;
            }
            return answer;
        }

        public void FinishTransmission()
        {
            if(presented.Count == 17 && presented[8] == 0x09)
            {
                var right = true;
                for(var i = 0; i < 8; i++)
                {
                    right &= presented[i] == tag.Password[i] && presented[9 + i] == tag.Password[i];
                }
                tag.SessionOpen = right;
                if(!right)
                {
                    this.Log(LogLevel.Warning, "Wrong I2C password");
                }
            }
            else if(presented.Count == 17 && presented[8] == 0x07 && tag.SessionOpen)
            {
                for(var i = 0; i < 8; i++)
                {
                    tag.Password[i] = presented[i];                                  // 07: a new password
                }
            }
            presented.Clear();
            pending = 0;
        }

        private byte Load(int at)
        {
            var blocks = tag.MemorySize / 4 - 1;
            switch(at)
            {
            case 0x0014: return (byte)blocks;
            case 0x0015: return (byte)(blocks >> 8);
            case 0x0016: return 0x03;
            case 0x0017: return tag.IcReference;
            case 0x0020: return 0;
            }
            if(at >= 0x0018 && at < 0x0020)
            {
                return tag.Uid[at - 0x0018];
            }
            return at < 0x0014 ? tag.SystemRegisters[at] : (byte)0;
        }

        private readonly ST25DV tag;
        private readonly System.Collections.Generic.List<byte> presented = new System.Collections.Generic.List<byte>();
        private int address, pending;
    }
}
