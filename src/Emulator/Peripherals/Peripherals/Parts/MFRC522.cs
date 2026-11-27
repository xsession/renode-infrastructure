//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// NXP MFRC522 13.56 MHz RFID reader (RC522 module) on SPI, with one MIFARE Classic 1K card in its field.
    /// SPI: an address byte (bit 7 = read, register in bits 6:1), then data bytes (writes) or further address
    /// bytes whose transfers return the register (reads); the chip select rising ends it. Registers of the
    /// command, FIFO, interrupt, error, bit-framing, CRC and timer groups; VersionReg = 0x92 (v2.0).
    /// Commands: Idle, Mem, CalcCRC (CRC_A, preset 0x6363 from ModeReg), Transceive (FIFO and BitFramingReg
    /// to the card, its answer back into the FIFO with RxLastBits; no answer sets TimerIRq), MFAuthent (sets
    /// Status2Reg.MFCrypto1On; the encryption itself is transparent), SoftReset.
    /// The card (<see cref="CardPresent"/>, <see cref="Uid"/>) answers REQA/WUPA (ATQA 0004), cascade-level-1
    /// anticollision and SELECT (SAK 08), HLTA, MIFARE READ (16 bytes) and WRITE (two-step, 4-bit ACK 0xA) on
    /// its 64 blocks (block 0 = UID, BCC, SAK, ATQA; transport keys FF..FF, access bits FF 07 80 69).
    /// </summary>
    public class MFRC522 : ISPIPeripheral
    {
        public MFRC522(IMachine machine, string uid = "DEADBEEF")
        {
            Uid = uid;
            Reset();
        }

        public bool CardPresent { get; set; } = true;

        public string Uid
        {
            get => BitConverter.ToString(uid).Replace("-", "");
            set
            {
                uid = Enumerable.Range(0, 4).Select(i => Convert.ToByte(value.Substring(2 * i, 2), 16)).ToArray();
                FormatCard();
            }
        }

        public string Block(int n) => BitConverter.ToString(card, 16 * (n & 63), 16).Replace("-", "");

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[0x01] = 0x20;  // CommandReg: RcvOff
            regs[0x0C] = 0x10;
            regs[0x11] = 0x3F;
            regs[0x14] = 0x80;
            regs[0x37] = 0x92;
            fifo.Clear();
            piccState = Picc.Idle;
            spiFirst = true;
            pendingWrite = -1;
        }

        public byte Transmit(byte data)
        {
            if(spiFirst)
            {
                spiFirst = false;
                spiRead = (data & 0x80) != 0;
                spiRegister = (data >> 1) & 0x3F;
                return 0;
            }
            if(spiRead)
            {
                var v = ReadRegister(spiRegister);
                spiRegister = (data >> 1) & 0x3F;
                return v;
            }
            WriteRegister(spiRegister, data);
            return 0;
        }

        public void FinishTransmission()
        {
            spiFirst = true;
        }

        private byte ReadRegister(int reg)
        {
            switch(reg)
            {
            case 0x09: return fifo.Count > 0 ? fifo.Dequeue() : (byte)0;
            case 0x0A: return (byte)Math.Min(64, fifo.Count);
            default: return regs[reg];
            }
        }

        private void WriteRegister(int reg, byte value)
        {
            switch(reg)
            {
            case 0x01:
                regs[0x01] = (byte)(value & 0x3F);
                Command(value & 0x0F);
                break;
            case 0x04:
                // ComIrqReg: bit 7 Set1 selects whether the marked bits are set or cleared
                if((value & 0x80) != 0)
                {
                    regs[0x04] |= (byte)(value & 0x7F);
                }
                else
                {
                    regs[0x04] &= (byte)~value;
                }
                break;
            case 0x05:
                if((value & 0x80) != 0)
                {
                    regs[0x05] |= (byte)(value & 0x7F);
                }
                else
                {
                    regs[0x05] &= (byte)~value;
                }
                break;
            case 0x09:
                if(fifo.Count < 64)
                {
                    fifo.Enqueue(value);
                }
                break;
            case 0x0A:
                if((value & 0x80) != 0)
                {
                    fifo.Clear();
                }
                break;
            case 0x0D:
                regs[0x0D] = (byte)(value & 0x7F);
                if((value & 0x80) != 0 && (regs[0x01] & 0x0F) == 0x0C)
                {
                    Transceive();
                }
                break;
            case 0x08:
                regs[0x08] = (byte)((regs[0x08] & 0x07) | (value & 0xF8));
                break;
            default:
                if(reg != 0x37)
                {
                    regs[reg] = value;
                }
                break;
            }
        }

        private void Command(int cmd)
        {
            switch(cmd)
            {
            case 0x0F:
                Reset();
                break;
            case 0x03:
            {
                var crc = CrcA(fifo.ToArray(), CrcPreset());
                regs[0x22] = (byte)crc;
                regs[0x21] = (byte)(crc >> 8);
                regs[0x05] |= 0x04;     // CRCIRq
                break;
            }
            case 0x0E:
            {
                var data = fifo.ToArray();
                fifo.Clear();
                var ok = CardPresent && piccState == Picc.Active && data.Length >= 12 && (data[0] == 0x60 || data[0] == 0x61);
                if(ok)
                {
                    regs[0x08] |= 0x08;     // MFCrypto1On
                    regs[0x04] |= 0x10;     // IdleIRq
                }
                else
                {
                    regs[0x04] |= 0x01;     // timeout
                }
                regs[0x01] = 0x00;
                break;
            }
            case 0x00:
            case 0x0C:
            default:
                break;
            }
        }

        private ushort CrcPreset()
        {
            switch(regs[0x11] & 3)
            {
            case 0: return 0x0000;
            case 1: return 0x6363;
            case 2: return 0xA671;
            default: return 0xFFFF;
            }
        }

        private static ushort CrcA(byte[] data, ushort preset = 0x6363)
        {
            var crc = (uint)preset;
            foreach(var b0 in data)
            {
                var b = (byte)(b0 ^ (byte)crc);
                b ^= (byte)(b << 4);
                crc = (crc >> 8) ^ ((uint)b << 8) ^ ((uint)b << 3) ^ ((uint)b >> 4);
                crc &= 0xFFFF;
            }
            return (ushort)crc;
        }

        private void Transceive()
        {
            var tx = fifo.ToArray();
            fifo.Clear();
            var txLastBits = regs[0x0D] & 7;
            regs[0x06] = 0;
            byte[] response;
            var lastBits = 0;
            if(!CardPresent)
            {
                response = null;
            }
            else
            {
                response = PiccFrame(tx, txLastBits, out lastBits);
            }
            regs[0x0D] &= 0x7F;
            if(response == null)
            {
                regs[0x04] |= 0x01 | 0x10;  // TimerIRq (and idle)
                return;
            }
            foreach(var b in response)
            {
                fifo.Enqueue(b);
            }
            regs[0x0C] = (byte)((regs[0x0C] & 0xF8) | lastBits);
            regs[0x04] |= 0x20 | 0x10 | 0x40;  // RxIRq, IdleIRq, TxIRq
        }

        private enum Picc { Idle, Ready, Active, Halt }

        // a frame from the reader to the card; returns the card's answer or null for silence
        private byte[] PiccFrame(byte[] tx, int txLastBits, out int lastBits)
        {
            lastBits = 0;
            if(tx.Length == 1 && txLastBits == 7)
            {
                if(tx[0] == 0x26 && piccState == Picc.Idle || tx[0] == 0x52 && piccState != Picc.Ready)
                {
                    piccState = Picc.Ready;
                    regs[0x08] &= 0xF7;
                    return new byte[] { 0x04, 0x00 };
                }
                return null;
            }
            if(tx.Length == 0)
            {
                return null;
            }
            if(tx[0] == 0x93 && tx.Length >= 2 && tx[1] == 0x20 && piccState == Picc.Ready)
            {
                return uid.Concat(new[] { Bcc() }).ToArray();
            }
            if(tx[0] == 0x93 && tx.Length == 9 && tx[1] == 0x70 && piccState == Picc.Ready)
            {
                if(!tx.Skip(2).Take(4).SequenceEqual(uid))
                {
                    return null;
                }
                piccState = Picc.Active;
                return WithCrc(new byte[] { 0x08 });
            }
            if(tx[0] == 0x50 && tx.Length == 4)
            {
                piccState = Picc.Halt;
                regs[0x08] &= 0xF7;
                return null;
            }
            if(piccState != Picc.Active)
            {
                return null;
            }
            if(pendingWrite >= 0 && tx.Length == 18)
            {
                Array.Copy(tx, 0, card, 16 * pendingWrite, 16);
                pendingWrite = -1;
                lastBits = 4;
                return new byte[] { 0x0A };
            }
            if(tx[0] == 0x30 && tx.Length == 4)
            {
                var block = tx[1] & 63;
                var data = new byte[16];
                Array.Copy(card, 16 * block, data, 0, 16);
                if(block % 4 == 3)
                {
                    Array.Clear(data, 0, 6);    // key A is never readable
                }
                return WithCrc(data);
            }
            if(tx[0] == 0xA0 && tx.Length == 4)
            {
                pendingWrite = tx[1] & 63;
                if(pendingWrite == 0)
                {
                    pendingWrite = -1;
                    lastBits = 4;
                    return new byte[] { 0x04 };     // NAK: manufacturer block
                }
                lastBits = 4;
                return new byte[] { 0x0A };
            }
            this.Log(LogLevel.Debug, "card ignores {0}", BitConverter.ToString(tx));
            return null;
        }

        private byte Bcc() => (byte)(uid[0] ^ uid[1] ^ uid[2] ^ uid[3]);

        private static byte[] WithCrc(byte[] data)
        {
            var crc = CrcA(data);
            return data.Concat(new[] { (byte)crc, (byte)(crc >> 8) }).ToArray();
        }

        private void FormatCard()
        {
            Array.Clear(card, 0, card.Length);
            Array.Copy(uid, card, 4);
            card[4] = Bcc();
            card[5] = 0x08;
            card[6] = 0x04;
            card[7] = 0x00;
            for(var i = 8; i < 16; i++)
            {
                card[i] = (byte)(0x62 + i);
            }
            for(var s = 0; s < 16; s++)
            {
                var t = 16 * (4 * s + 3);
                for(var i = 0; i < 6; i++)
                {
                    card[t + i] = 0xFF;
                    card[t + 10 + i] = 0xFF;
                }
                card[t + 6] = 0xFF;
                card[t + 7] = 0x07;
                card[t + 8] = 0x80;
                card[t + 9] = 0x69;
            }
        }

        private readonly byte[] regs = new byte[64];
        private readonly Queue<byte> fifo = new Queue<byte>();
        private readonly byte[] card = new byte[1024];
        private byte[] uid = new byte[4];
        private Picc piccState;
        private bool spiFirst, spiRead;
        private int spiRegister, pendingWrite;
    }
}
