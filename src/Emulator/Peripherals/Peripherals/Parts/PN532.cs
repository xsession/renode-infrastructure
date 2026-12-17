//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// NXP PN532 NFC controller (PN532 modules and the Adafruit breakout) as an ISO/IEC 14443 type A reader, on I2C (address
    /// 0x24, 0x48 in 8 bits) or SPI (mode 0, <c>@ spi N</c>), with one card in its field.
    /// <list type="bullet">
    /// <item>Frames: preamble, 00 FF, LEN, LCS, TFI (D4 host to PN532, D5 back), data, DCS, postamble. A command is answered
    /// with the ACK frame 00 00 FF 00 FF 00 and then the response frame; an ACK from the host aborts, a NACK makes it send the
    /// last response again; an unknown command gets the syntax error frame 00 00 FF 01 FF 7F 81 00. A frame with a wrong
    /// checksum is ignored.</item>
    /// <item>I2C: every read starts with the status byte, RDY in bit 0, then the frame from its start. A read of the status
    /// byte alone leaves the frame waiting; a read that goes on into the frame takes it (the rest of a frame read in part is
    /// lost).</item>
    /// <item>SPI: the first byte says what follows: xxxxxx10 status read (RDY), xxxxxx01 data write (a frame), xxxxxx11 data
    /// read (the frame). Bytes are exchanged as values: the LSB-first order on the wire is not modelled.</item>
    /// <item><see cref="IRQ"/> is P70_IRQ: low while a frame (ACK or response) waits to be read. GPIO input 0 is RSTPDN: low
    /// holds the chip in reset.</item>
    /// <item>Commands: GetFirmwareVersion (IC 0x32, version 1.6, support 0x07), SAMConfiguration, RFConfiguration (item 5
    /// sets MxRtyPassiveActivation, default 0xFF = for ever), InListPassiveTarget at 106 kbps type A, InDataExchange,
    /// InDeselect, InRelease, PowerDown.</item>
    /// <item>The card: a 4-byte <see cref="Uid"/> makes a MIFARE Classic 1K (SENS_RES 04 00, SEL_RES 08; block 0 holds UID,
    /// BCC, SAK, ATQA; every sector trailer keys FF..FF and access bits FF 07 80 69): AUTH A/B (0x60/0x61, the key of the
    /// trailer, else status 0x14), READ 0x30 and WRITE 0xA0 of 16 bytes in an authenticated sector (else 0x01, no answer;
    /// block 0 is not written). A 7-byte UID makes a MIFARE Ultralight (SENS_RES 44 00, SEL_RES 00; 16 pages, page 0 UID0-2
    /// and BCC0 = 0x88 ^ UID0 ^ UID1 ^ UID2, page 1 UID3-6, page 2 BCC1, page 4 FF, the rest 0): READ 0x30 gives 4 pages
    /// rolling over after page 15, WRITE 0xA2 and COMPATIBILITY WRITE 0xA0 write one page from page 2 on; the lock bytes of page 2 and the OTP page 3
    /// only by OR.
    /// </item>
    /// </list>
    /// Not stated in the user manual, and chosen here: the times (ACK 1 ms after the command, a response 2 ms after the ACK
    /// was read, 5 ms for each activation try and for a card command), the data bytes after a NOT READY status (0), and the
    /// status for a command to a card that does not answer (0x01). Not modelled: type B, FeliCa, Jewel, target and card
    /// emulation modes, HSU, the lock bits of the Ultralight, the access bits of the Classic (all blocks behave as in
    /// transport configuration), the Crypto1 cipher on the air.
    /// </summary>
    public class PN532 : II2CPeripheral, ISPIPeripheral, IGPIOReceiver
    {
        public PN532(IMachine machine, string uid = "04112233")
        {
            this.machine = machine;
            IRQ = new GPIO();
            Uid = uid;
            Reset();
        }

        /// <summary>P70_IRQ, active low.</summary>
        public GPIO IRQ { get; }

        /// <summary>A card is in the field.</summary>
        public bool CardPresent
        {
            get => cardPresent;
            set
            {
                cardPresent = value;
                if(!value)
                {
                    activeTarget = false;
                    authenticatedSector = -1;
                }
                else if(listing)
                {
                    Respond(TryTime, ListTarget());                             // an endless InListPassiveTarget finds it
                }
            }
        }

        /// <summary>The card's UID in hex, 8 digits (MIFARE Classic 1K) or 14 (MIFARE Ultralight); formats the card.</summary>
        public string Uid
        {
            get => BitConverter.ToString(uid).Replace("-", "");
            set
            {
                var hex = new string(value.Where(Uri.IsHexDigit).ToArray());
                if(hex.Length != 8 && hex.Length != 14)
                {
                    throw new ArgumentException("A UID has 4 or 7 bytes");
                }
                uid = Enumerable.Range(0, hex.Length / 2).Select(i => Convert.ToByte(hex.Substring(2 * i, 2), 16)).ToArray();
                FormatCard();
            }
        }

        /// <summary>Commands the chip has had, for checks.</summary>
        public int Commands { get; private set; }

        /// <summary>Block (Classic) or page (Ultralight) <paramref name="n"/> in hex.</summary>
        public string Block(int n)
        {
            var size = Classic ? 16 : 4;
            return BitConverter.ToString(card, size * n % card.Length, size).Replace("-", "");
        }

        public void SetBlock(int n, string hex)
        {
            var size = Classic ? 16 : 4;
            hex = new string(hex.Where(Uri.IsHexDigit).ToArray());
            for(var i = 0; i < size && 2 * i + 1 < hex.Length; i++)
            {
                card[size * n % card.Length + i] = Convert.ToByte(hex.Substring(2 * i, 2), 16);
            }
        }

        public void Reset()
        {
            generation++;
            output = null;
            lastResponse = null;
            waiting = null;
            listing = false;
            activeTarget = false;
            authenticatedSector = -1;
            maxRetries = 0xFF;
            written.Clear();
            readCount = 0;
            spiOp = SpiOp.None;
            spiFirst = true;
            IRQ.Set(true);
        }

        // I2C

        public void Write(byte[] data)
        {
            if(inReset)
            {
                return;
            }
            written.AddRange(data);
        }

        public byte[] Read(int count = 1)
        {
            var result = new byte[count];
            for(var i = 0; i < count; i++)
            {
                result[i] = readCount == 0 ? Status : FrameByte(readCount - 1);
                readCount++;
            }
            return result;
        }

        // SPI

        public byte Transmit(byte data)
        {
            if(inReset)
            {
                return 0;
            }
            if(spiFirst)
            {
                spiFirst = false;
                switch(data & 3)
                {
                case 1: spiOp = SpiOp.DataWrite; break;
                case 2: spiOp = SpiOp.StatusRead; break;
                case 3: spiOp = SpiOp.DataRead; break;
                default: spiOp = SpiOp.None; break;
                }
                return 0;
            }
            switch(spiOp)
            {
            case SpiOp.DataWrite:
                written.Add(data);
                return 0;
            case SpiOp.StatusRead:
                return Status;
            case SpiOp.DataRead:
                return FrameByte(readCount++);
            default:
                return 0;
            }
        }

        public void FinishTransmission()
        {
            var tookFrame = spiOp == SpiOp.DataRead ? readCount > 0 : readCount > 1;
            if(tookFrame && output != null)
            {
                Taken();
            }
            readCount = 0;
            spiFirst = true;
            spiOp = SpiOp.None;
            if(written.Count > 0)
            {
                var frame = written.ToArray();
                written.Clear();
                Received(frame);
            }
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                if(!value)
                {
                    Reset();
                }
                inReset = !value;
            }
        }

        private byte Status => (byte)(output != null ? 1 : 0);

        private byte FrameByte(int index) => output != null && index < output.Length ? output[index] : (byte)0;

        private void Taken()
        {
            var wasAck = output == Ack;
            output = null;
            IRQ.Set(true);
            if(wasAck && waiting != null)
            {
                var (delay, frame) = waiting.Value;
                waiting = null;
                if(frame != null)
                {
                    Later(delay, () => Ready(frame));
                }
            }
        }

        private void Ready(byte[] frame)
        {
            output = frame;
            if(frame != Ack)
            {
                lastResponse = frame;
            }
            IRQ.Set(false);
        }

        private void Later(double seconds, Action action)
        {
            var mine = generation;
            PartTime.After(machine, seconds, () =>
            {
                if(mine == generation)
                {
                    action();
                }
            });
        }

        private void Received(byte[] bytes)
        {
            // the start of packet code 00 FF; what comes before it is preamble
            var start = -1;
            for(var i = 0; i + 1 < bytes.Length; i++)
            {
                if(bytes[i] == 0x00 && bytes[i + 1] == 0xFF)
                {
                    start = i + 2;
                    break;
                }
            }
            if(start < 0 || start + 1 >= bytes.Length)
            {
                this.Log(LogLevel.Warning, "No frame in {0}", BitConverter.ToString(bytes));
                return;
            }
            var len = bytes[start];
            var lcs = bytes[start + 1];
            if(len == 0x00 && lcs == 0xFF)
            {
                Abort();                                                        // ACK from the host
                return;
            }
            if(len == 0xFF && lcs == 0x00)
            {
                if(lastResponse != null)                                        // NACK: the last response again
                {
                    generation++;
                    Later(AckTime, () => Ready(lastResponse));
                }
                return;
            }
            if((byte)(len + lcs) != 0 || start + 2 + len + 1 > bytes.Length)
            {
                this.Log(LogLevel.Warning, "Wrong length checksum or short frame: {0}", BitConverter.ToString(bytes));
                return;
            }
            var data = bytes.Skip(start + 2).Take(len).ToArray();
            var dcs = bytes[start + 2 + len];
            if((byte)(data.Aggregate(0, (s, b) => s + b) + dcs) != 0 || data.Length < 2 || data[0] != 0xD4)
            {
                this.Log(LogLevel.Warning, "Wrong data checksum or not a host frame: {0}", BitConverter.ToString(bytes));
                return;
            }
            Commands++;
            generation++;                                                       // a new command ends the one before
            output = null;
            listing = false;
            IRQ.Set(true);
            var answer = Execute(data[1], data.Skip(2).ToArray(), out var delay);
            waiting = (delay, answer);
            Later(AckTime, () => Ready(Ack));
        }

        private void Abort()
        {
            generation++;
            waiting = null;
            listing = false;
            output = null;
            IRQ.Set(true);
        }

        private void Respond(double delay, byte[] frame)
        {
            listing = false;
            if(output == Ack || waiting != null)
            {
                waiting = (delay, frame);                                       // after the ACK has been read
            }
            else
            {
                Later(delay, () => Ready(frame));
            }
        }

        private byte[] Execute(byte command, byte[] p, out double delay)
        {
            delay = ProcessTime;
            switch(command)
            {
            case 0x02:                                                          // GetFirmwareVersion
                return Frame(0x03, 0x32, 0x01, 0x06, 0x07);
            case 0x14:                                                          // SAMConfiguration
                return Frame(0x15);
            case 0x16:                                                          // PowerDown
                activeTarget = false;
                return Frame(0x17, 0x00);
            case 0x32:                                                          // RFConfiguration
                if(p.Length >= 4 && p[0] == 0x05)
                {
                    maxRetries = p[3];
                }
                return Frame(0x33);
            case 0x4A:                                                          // InListPassiveTarget
                if(p.Length < 2 || p[0] < 1 || p[0] > 2)
                {
                    return SyntaxError;
                }
                activeTarget = false;
                authenticatedSector = -1;
                if(p[1] != 0x00)
                {
                    delay = TryTime;                                            // only type A at 106 kbps has a card
                    return Frame(0x4B, 0x00);
                }
                if(cardPresent)
                {
                    delay = TryTime;
                    return ListTarget();
                }
                if(maxRetries == 0xFF)
                {
                    listing = true;                                             // tries until a card comes
                    return null;
                }
                delay = TryTime * (maxRetries + 1);
                return Frame(0x4B, 0x00);
            case 0x40:                                                          // InDataExchange
                if(p.Length < 2)
                {
                    return SyntaxError;
                }
                delay = TryTime;
                if(p[0] != 1 || !activeTarget)
                {
                    return Frame(0x41, 0x27);
                }
                if(!cardPresent)
                {
                    activeTarget = false;
                    return Frame(0x41, 0x01);
                }
                return Exchange(p.Skip(1).ToArray());
            case 0x44:                                                          // InDeselect
            case 0x52:                                                          // InRelease
                activeTarget = false;
                authenticatedSector = -1;
                return Frame((byte)(command + 1), 0x00);
            default:
                return SyntaxError;
            }
        }

        private byte[] ListTarget()
        {
            activeTarget = true;
            var data = new List<byte> { 0x4B, 0x01, 0x01 };
            data.AddRange(Classic ? new byte[] { 0x04, 0x00, 0x08 } : new byte[] { 0x44, 0x00, 0x00 });
            data.Add((byte)uid.Length);
            data.AddRange(uid);
            return Frame(data.ToArray());
        }

        private byte[] Exchange(byte[] c)
        {
            if(Classic)
            {
                switch(c[0])
                {
                case 0x60:
                case 0x61:
                    if(c.Length < 12 || c[1] > 63)
                    {
                        return Frame(0x41, 0x10);
                    }
                    var trailer = 16 * (c[1] / 4 * 4 + 3) + (c[0] == 0x60 ? 0 : 10);
                    var keyRight = Enumerable.Range(0, 6).All(i => card[trailer + i] == c[2 + i]);
                    var uidRight = Enumerable.Range(0, 4).All(i => uid[i] == c[8 + i]);
                    authenticatedSector = keyRight && uidRight ? c[1] / 4 : -1;
                    if(authenticatedSector < 0)
                    {
                        activeTarget = false;                                   // the card halts after a failed AUTH
                        return Frame(0x41, 0x14);
                    }
                    return Frame(0x41, 0x00);
                case 0x30:
                    if(c.Length < 2 || c[1] > 63 || c[1] / 4 != authenticatedSector)
                    {
                        return Frame(0x41, 0x01);
                    }
                    return Frame(new byte[] { 0x41, 0x00 }.Concat(card.Skip(16 * c[1]).Take(16)).ToArray());
                case 0xA0:
                    if(c.Length < 18 || c[1] > 63 || c[1] / 4 != authenticatedSector)
                    {
                        return Frame(0x41, 0x01);
                    }
                    if(c[1] != 0)
                    {
                        Array.Copy(c, 2, card, 16 * c[1], 16);
                    }
                    return Frame(0x41, 0x00);
                default:
                    return Frame(0x41, 0x01);
                }
            }
            switch(c[0])
            {
            case 0x30:
                if(c.Length < 2 || c[1] > 15)
                {
                    return Frame(0x41, 0x01);
                }
                var pages = new List<byte> { 0x41, 0x00 };
                for(var i = 0; i < 16; i++)
                {
                    pages.Add(card[(4 * c[1] + i) % 64]);
                }
                return Frame(pages.ToArray());
            case 0xA2:
            case 0xA0:
                if(c.Length < (c[0] == 0xA2 ? 6 : 18) || c[1] < 2 || c[1] > 15)
                {
                    return Frame(0x41, 0x01);
                }
                for(var i = c[1] == 2 ? 2 : 0; i < 4; i++)                     // page 2: only the lock bytes
                {
                    card[4 * c[1] + i] = c[1] <= 3 ? (byte)(card[4 * c[1] + i] | c[2 + i]) : c[2 + i];
                }
                return Frame(0x41, 0x00);
            default:
                return Frame(0x41, 0x01);
            }
        }

        private static byte[] Frame(params byte[] data)
        {
            var len = (byte)(data.Length + 1);
            var frame = new List<byte> { 0x00, 0x00, 0xFF, len, (byte)(0x100 - len), 0xD5 };
            frame.AddRange(data);
            frame.Add((byte)(0x100 - (0xD5 + data.Aggregate(0, (s, b) => s + b)) & 0xFF));
            frame.Add(0x00);
            return frame.ToArray();
        }

        private void FormatCard()
        {
            if(Classic)
            {
                card = new byte[1024];
                Array.Copy(uid, card, 4);
                card[4] = (byte)(uid[0] ^ uid[1] ^ uid[2] ^ uid[3]);
                card[5] = 0x08;                                                 // SAK
                card[6] = 0x04;                                                 // ATQA
                card[7] = 0x00;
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
            else
            {
                card = new byte[64];
                card[0] = uid[0];
                card[1] = uid[1];
                card[2] = uid[2];
                card[3] = (byte)(0x88 ^ uid[0] ^ uid[1] ^ uid[2]);
                Array.Copy(uid, 3, card, 4, 4);
                card[8] = (byte)(uid[3] ^ uid[4] ^ uid[5] ^ uid[6]);
                for(var i = 16; i < 20; i++)
                {
                    card[i] = 0xFF;                                             // page 4
                }
            }
            activeTarget = false;
            authenticatedSector = -1;
        }

        private bool Classic => uid.Length == 4;

        private readonly IMachine machine;
        private readonly List<byte> written = new List<byte>();
        private byte[] uid = new byte[4];
        private byte[] card = new byte[1024];
        private byte[] output;
        private byte[] lastResponse;
        private (double, byte[])? waiting;
        private bool cardPresent = true;
        private bool listing;
        private bool activeTarget;
        private bool inReset;
        private bool spiFirst;
        private int authenticatedSector;
        private int maxRetries;
        private int readCount;
        private int generation;
        private SpiOp spiOp;

        private static readonly byte[] Ack = { 0x00, 0x00, 0xFF, 0x00, 0xFF, 0x00 };
        private static readonly byte[] SyntaxError = { 0x00, 0x00, 0xFF, 0x01, 0xFF, 0x7F, 0x81, 0x00 };

        private const double AckTime = 0.001;
        private const double ProcessTime = 0.002;
        private const double TryTime = 0.005;

        private enum SpiOp
        {
            None,
            StatusRead,
            DataWrite,
            DataRead,
        }
    }
}
