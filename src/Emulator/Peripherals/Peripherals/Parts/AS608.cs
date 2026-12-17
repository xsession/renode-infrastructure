//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Synochip AS608 optical fingerprint module (and the protocol-compatible ZFM-20 / R307 / FPM10A boards), a UART
    /// device, 57600 8N1 by default (9600 x N, N = 1..12). Attach it to an MCU UART by passing it as <c>uart</c>
    /// (a hardware UART or a <see cref="PinUART"/> on SoftwareSerial pins).
    /// Packets (ZFM-20 user manual, ch. 5): EF 01, 4-byte address (default FFFFFFFF), PID (01 command, 02 data,
    /// 07 acknowledge, 08 end of data), 2-byte length (content + 2), content, 2-byte checksum = sum of PID, length
    /// and content bytes. Packets for another address are ignored; a wrong checksum is answered with code 01.
    /// Instructions (manual ch. 6, Adafruit_Fingerprint for 13/1B/35/50/51): 01 GenImg, 02 Img2Tz, 03 Match,
    /// 04 Search, 05 RegModel, 06 Store, 07 LoadChar, 08 UpChar, 09 DownChar, 0A UpImage, 0C DeletChar, 0D Empty,
    /// 0E SetSysPara (4 baud, 5 security level, 6 packet size), 0F ReadSysPara, 12 SetPwd, 13 VfyPwd,
    /// 14 GetRandomCode, 15 SetAdder, 17 handshake, 18/19 Write/ReadNotepad, 1B HighSpeedSearch, 1D TempleteNum,
    /// 35 Aura LED control, 50/51 LED on/off.
    /// The finger on the window is <see cref="Finger"/>: 0 = none, any other number = that finger (each number is
    /// one distinct finger). GenImg answers 02 without a finger; Img2Tz turns the image into a character file of
    /// that finger, RegModel combines the two buffers (0A when they are different fingers), Store / LoadChar /
    /// Search work on the template library of <see cref="Capacity"/> pages, kept across resets like the module's flash.
    /// A matching template scores <see cref="MatchScore"/>; no match scores 0 (manual: "both the PageID and matching
    /// score are 0").
    /// Not in the manual, so chosen here: the library holds 162 templates (the size Adafruit gives for its module;
    /// the ZFM-20 manual lists 120/375/880 by flash size), security level 3, packet size code 2 (128 bytes),
    /// answers after <see cref="ReplyLatency"/> s (GenImg after <see cref="ImageLatency"/> s: the manual only says
    /// "less than 1 s"), the module ignores bytes for the first 0.5 s after power-up (the manual's initialisation
    /// time), the 512-byte template is an emulator format (bytes 0-1: 0x03, 0x01; bytes 2-5: the finger number;
    /// the rest a pattern of it), an uploaded image is 256 x 288 4-bit pixels of a pattern of the finger, unknown
    /// instructions are answered with code 01, a set password is not enforced (VfyPwd only checks it), a new baud rate
    /// takes effect after the next reset (the manual: "at the next startup") and the security level does not change
    /// the score.
    /// </summary>
    public class AS608 : IUART
    {
        public AS608(IMachine machine, IUART uart = null, int capacity = 162)
        {
            this.machine = machine;
            this.uart = uart;
            Capacity = capacity;
            library = new int[Math.Max(1, capacity)];
            if(uart != null)
            {
                uart.CharReceived += WriteChar;
            }
            baudCode = 6;
            Reset();
        }

        public uint BaudRate => (uint)(9600 * activeBaudCode);
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.None;

        [field: Transient]
        public event Action<byte> CharReceived;

        /// <summary>The finger on the sensor window: 0 = none, otherwise a finger number.</summary>
        public int Finger { get; set; }

        public int Capacity { get; }

        public int MatchScore { get; set; } = 150;

        public double ReplyLatency { get; set; } = 0.005;

        public double ImageLatency { get; set; } = 0.1;

        /// <summary>Power-up time in which the module ignores bytes (manual: about 0.5 s). Setting it counts from the
        /// last power-up; 0 = the module was already running when the MCU started (an MCU reset by the serial
        /// monitor while the module stays powered).</summary>
        public double StartupTime
        {
            get => startupTime;
            set
            {
                startupTime = value;
                readyAt = poweredAt + value;
            }
        }

        public uint Address { get; private set; } = 0xFFFFFFFF;

        public uint Password { get; private set; }

        public int SecurityLevel { get; private set; } = 3;

        /// <summary>Packet size code: 0..3 = 32, 64, 128, 256 bytes.</summary>
        public int PacketSizeCode { get; private set; } = 2;

        public bool LedOn { get; private set; }

        public int AuraControl { get; private set; }

        public int AuraColor { get; private set; }

        public int Commands { get; private set; }

        public int LastCommand { get; private set; } = -1;

        public int Templates => library.Count(x => x != 0);

        /// <summary>The finger stored on a library page (0 = empty).</summary>
        public int TemplateAt(int page)
        {
            return page >= 0 && page < library.Length ? library[page] : 0;
        }

        /// <summary>Puts a template of <paramref name="finger"/> on library page <paramref name="page"/> (0 deletes it).</summary>
        public void Enroll(int page, int finger)
        {
            if(page >= 0 && page < library.Length)
            {
                library[page] = finger;
            }
        }

        public void ClearLibrary()
        {
            Array.Clear(library, 0, library.Length);
        }

        public void Reset()
        {
            // RAM: buffers and status; the library, address, password and system parameters are in flash
            rx.Clear();
            imageFinger = 0;
            charBuffer[0] = charBuffer[1] = 0;
            passOk = false;
            passwordVerified = false;
            downloadBuffer = -1;
            download.Clear();
            LedOn = false;
            Commands = 0;
            LastCommand = -1;
            activeBaudCode = baudCode;
            generation++;
            startupWarned = false;
            poweredAt = PartTime.Now(machine);
            readyAt = poweredAt + StartupTime;
        }

        public void WriteChar(byte value)
        {
            var now = PartTime.Now(machine);
            if(now < readyAt)
            {
                if(!startupWarned)
                {
                    startupWarned = true;
                    this.Log(LogLevel.Warning, "AS608: bytes at {0:F3} s are ignored: the module is still starting ({1:F3} s after power-up)", now, StartupTime);
                }
                return;
            }
            if(rx.Count == 0 && value != 0xEF)
            {
                return;
            }
            if(rx.Count == 1 && value != 0x01)
            {
                rx.Clear();
                if(value == 0xEF)
                {
                    rx.Add(value);
                }
                return;
            }
            rx.Add(value);
            if(rx.Count < 9)
            {
                return;
            }
            var length = (rx[7] << 8) | rx[8];
            if(length < 2 || length > 258)
            {
                rx.Clear();
                return;
            }
            if(rx.Count < 9 + length)
            {
                return;
            }
            var p = rx.ToArray();
            rx.Clear();
            var address = (uint)((p[2] << 24) | (p[3] << 16) | (p[4] << 8) | p[5]);
            if(address != Address)
            {
                return;
            }
            var pid = p[6];
            var sum = 0;
            for(var i = 6; i < 9 + length - 2; i++)
            {
                sum += p[i];
            }
            var check = (p[9 + length - 2] << 8) | p[9 + length - 1];
            var content = p.Skip(9).Take(length - 2).ToArray();
            if((sum & 0xFFFF) != check)
            {
                this.Log(LogLevel.Warning, "AS608: bad checksum in a packet of type {0:X2}", pid);
                if(pid == 0x01)
                {
                    Reply(ReplyLatency, 0x01);
                }
                return;
            }
            if(pid == 0x01)
            {
                if(content.Length > 0)
                {
                    Command(content);
                }
            }
            else if(pid == 0x02 || pid == 0x08)
            {
                DataPacket(pid, content);
            }
        }

        private void Command(byte[] c)
        {
            Commands++;
            LastCommand = c[0];
            int Word(int i) => i + 1 < c.Length ? (c[i] << 8) | c[i + 1] : 0;
            int Buffer(int i) => i < c.Length && c[i] == 1 ? 0 : 1;   // BufferID 1 = CharBuffer1, anything else CharBuffer2
            switch(c[0])
            {
            case 0x01: // GenImg
                if(Finger == 0)
                {
                    imageFinger = 0;
                    Reply(ImageLatency, 0x02);
                }
                else
                {
                    imageFinger = Finger;
                    Reply(ImageLatency, 0x00);
                }
                break;
            case 0x02: // Img2Tz
                if(imageFinger == 0)
                {
                    Reply(ReplyLatency, 0x15);
                }
                else
                {
                    charBuffer[Buffer(1)] = imageFinger;
                    Reply(ReplyLatency, 0x00);
                }
                break;
            case 0x03: // Match
            {
                var ok = charBuffer[0] != 0 && charBuffer[0] == charBuffer[1];
                passOk = ok;
                var score = ok ? MatchScore : 0;
                Reply(ReplyLatency, (byte)(ok ? 0x00 : 0x08), (byte)(score >> 8), (byte)score);
                break;
            }
            case 0x04: // Search
            case 0x1B: // HighSpeedSearch
            {
                var finger = charBuffer[Buffer(1)];
                var start = Word(2);
                var count = Word(4);
                var found = -1;
                for(var page = start; finger != 0 && page < Math.Min(library.Length, start + count); page++)
                {
                    if(library[page] == finger)
                    {
                        found = page;
                        break;
                    }
                }
                passOk = found >= 0;
                if(found >= 0)
                {
                    Reply(ReplyLatency, 0x00, (byte)(found >> 8), (byte)found, (byte)(MatchScore >> 8), (byte)MatchScore);
                }
                else
                {
                    Reply(ReplyLatency, 0x09, 0, 0, 0, 0);
                }
                break;
            }
            case 0x05: // RegModel
                if(charBuffer[0] != 0 && charBuffer[0] == charBuffer[1])
                {
                    Reply(ReplyLatency, 0x00);
                }
                else
                {
                    Reply(ReplyLatency, 0x0A);
                }
                break;
            case 0x06: // Store
            {
                var page = Word(2);
                if(page >= library.Length)
                {
                    Reply(ReplyLatency, 0x0B);
                }
                else
                {
                    library[page] = charBuffer[Buffer(1)];
                    Reply(ReplyLatency, 0x00);
                }
                break;
            }
            case 0x07: // LoadChar
            {
                var page = Word(2);
                if(page >= library.Length)
                {
                    Reply(ReplyLatency, 0x0B);
                }
                else if(library[page] == 0)
                {
                    Reply(ReplyLatency, 0x0C);
                }
                else
                {
                    charBuffer[Buffer(1)] = library[page];
                    Reply(ReplyLatency, 0x00);
                }
                break;
            }
            case 0x08: // UpChar
            {
                var finger = charBuffer[Buffer(1)];
                if(finger == 0)
                {
                    Reply(ReplyLatency, 0x0D);
                }
                else
                {
                    Reply(ReplyLatency, 0x00);
                    SendData(ReplyLatency, TemplateBytes(finger));
                }
                break;
            }
            case 0x09: // DownChar
                downloadBuffer = Buffer(1);
                download.Clear();
                Reply(ReplyLatency, 0x00);
                break;
            case 0x0A: // UpImage
                if(imageFinger == 0)
                {
                    Reply(ReplyLatency, 0x0F);
                }
                else
                {
                    Reply(ReplyLatency, 0x00);
                    SendData(ReplyLatency, ImageBytes(imageFinger));
                }
                break;
            case 0x0C: // DeletChar
            {
                var page = Word(1);
                var n = Word(3);
                if(page + n > library.Length || n == 0)
                {
                    Reply(ReplyLatency, 0x10);
                }
                else
                {
                    Array.Clear(library, page, n);
                    Reply(ReplyLatency, 0x00);
                }
                break;
            }
            case 0x0D: // Empty
                ClearLibrary();
                Reply(ReplyLatency, 0x00);
                break;
            case 0x0E: // SetSysPara / write register
            {
                var number = c.Length > 1 ? c[1] : 0;
                var value = c.Length > 2 ? c[2] : 0;
                if(number == 4 && value >= 1 && value <= 12)
                {
                    baudCode = value;
                }
                else if(number == 5 && value >= 1 && value <= 5)
                {
                    SecurityLevel = value;
                }
                else if(number == 6 && value <= 3)
                {
                    PacketSizeCode = value;
                }
                else
                {
                    Reply(ReplyLatency, 0x1A);
                    break;
                }
                Reply(ReplyLatency, 0x00);
                break;
            }
            case 0x0F: // ReadSysPara
            {
                var status = (passOk ? 2 : 0) | (passwordVerified ? 4 : 0) | (imageFinger != 0 ? 8 : 0);
                var a = Address;
                Reply(ReplyLatency, 0x00,
                      (byte)(status >> 8), (byte)status,
                      0x00, 0x09,
                      (byte)(library.Length >> 8), (byte)library.Length,
                      0x00, (byte)SecurityLevel,
                      (byte)(a >> 24), (byte)(a >> 16), (byte)(a >> 8), (byte)a,
                      0x00, (byte)PacketSizeCode,
                      0x00, (byte)baudCode);
                break;
            }
            case 0x12: // SetPwd
                Password = (uint)((Word(1) << 16) | Word(3));
                Reply(ReplyLatency, 0x00);
                break;
            case 0x13: // VfyPwd
            {
                var given = (uint)((Word(1) << 16) | Word(3));
                passwordVerified = given == Password;
                Reply(ReplyLatency, (byte)(passwordVerified ? 0x00 : 0x13));
                break;
            }
            case 0x14: // GetRandomCode
            {
                var r = (uint)random.Next();
                Reply(ReplyLatency, 0x00, (byte)(r >> 24), (byte)(r >> 16), (byte)(r >> 8), (byte)r);
                break;
            }
            case 0x15: // SetAdder: the answer already carries the new address
                Address = (uint)((Word(1) << 16) | Word(3));
                Reply(ReplyLatency, 0x00);
                break;
            case 0x17: // handshake
                Reply(ReplyLatency, 0x00);
                break;
            case 0x18: // WriteNotepad
            {
                var page = c.Length > 1 ? c[1] : 99;
                if(page > 15)
                {
                    Reply(ReplyLatency, 0x1C);
                    break;
                }
                for(var i = 0; i < 32; i++)
                {
                    notepad[page * 32 + i] = 2 + i < c.Length ? c[2 + i] : (byte)0;
                }
                Reply(ReplyLatency, 0x00);
                break;
            }
            case 0x19: // ReadNotepad
            {
                var page = c.Length > 1 ? c[1] : 99;
                if(page > 15)
                {
                    Reply(ReplyLatency, 0x1C);
                    break;
                }
                var r = new byte[33];
                Array.Copy(notepad, page * 32, r, 1, 32);
                Reply(ReplyLatency, r);
                break;
            }
            case 0x1D: // TempleteNum
            {
                var n = Templates;
                Reply(ReplyLatency, 0x00, (byte)(n >> 8), (byte)n);
                break;
            }
            case 0x35: // Aura LED control: control, speed, colour index, count
                AuraControl = c.Length > 1 ? c[1] : 0;
                AuraColor = c.Length > 3 ? c[3] : 0;
                LedOn = AuraControl != 0x04 && AuraControl != 0x06;
                Reply(ReplyLatency, 0x00);
                break;
            case 0x50:
                LedOn = true;
                Reply(ReplyLatency, 0x00);
                break;
            case 0x51:
                LedOn = false;
                Reply(ReplyLatency, 0x00);
                break;
            default:
                this.Log(LogLevel.Warning, "AS608: unknown instruction {0:X2}", c[0]);
                Reply(ReplyLatency, 0x01);
                break;
            }
        }

        private void DataPacket(byte pid, byte[] content)
        {
            if(downloadBuffer < 0)
            {
                return;
            }
            download.AddRange(content);
            if(pid != 0x08)
            {
                return;
            }
            var bytes = download.ToArray();
            charBuffer[downloadBuffer] = FingerOfTemplate(bytes);
            downloadBuffer = -1;
            download.Clear();
        }

        private static byte[] TemplateBytes(int finger)
        {
            var t = new byte[512];
            t[0] = 0x03;
            t[1] = 0x01;
            t[2] = (byte)(finger >> 24);
            t[3] = (byte)(finger >> 16);
            t[4] = (byte)(finger >> 8);
            t[5] = (byte)finger;
            for(var i = 6; i < t.Length; i++)
            {
                t[i] = (byte)(finger * 37 + i * 11);
            }
            return t;
        }

        // a downloaded template: our own format gives back its finger, anything else is a finger of its own
        private static int FingerOfTemplate(byte[] t)
        {
            if(t.Length >= 6 && t[0] == 0x03 && t[1] == 0x01)
            {
                var finger = (t[2] << 24) | (t[3] << 16) | (t[4] << 8) | t[5];
                if(finger != 0 && TemplateBytes(finger).SequenceEqual(t.Take(512)))
                {
                    return finger;
                }
            }
            var h = 17;
            foreach(var b in t)
            {
                h = h * 31 + b;
            }
            return h == 0 ? -1 : -Math.Abs(h % 1000000) - 1;
        }

        private static byte[] ImageBytes(int finger)
        {
            // 256 x 288 pixels, two 4-bit pixels a byte
            var img = new byte[256 * 288 / 2];
            for(var y = 0; y < 288; y++)
            {
                for(var x = 0; x < 128; x++)
                {
                    var a = ((x * 2 + y * finger) / 6) & 0xF;
                    var b = ((x * 2 + 1 + y * finger) / 6) & 0xF;
                    img[y * 128 + x] = (byte)((a << 4) | b);
                }
            }
            return img;
        }

        private void Reply(double delay, params byte[] content)
        {
            Send(delay, Packet(0x07, content));
        }

        private void SendData(double delay, byte[] data)
        {
            var size = 32 << PacketSizeCode;
            for(var i = 0; i < data.Length; i += size)
            {
                var n = Math.Min(size, data.Length - i);
                var chunk = new byte[n];
                Array.Copy(data, i, chunk, 0, n);
                Send(delay, Packet((byte)(i + n >= data.Length ? 0x08 : 0x02), chunk));
            }
        }

        private byte[] Packet(byte pid, byte[] content)
        {
            var p = new byte[11 + content.Length];
            p[0] = 0xEF;
            p[1] = 0x01;
            p[2] = (byte)(Address >> 24);
            p[3] = (byte)(Address >> 16);
            p[4] = (byte)(Address >> 8);
            p[5] = (byte)Address;
            p[6] = pid;
            var length = content.Length + 2;
            p[7] = (byte)(length >> 8);
            p[8] = (byte)length;
            Array.Copy(content, 0, p, 9, content.Length);
            var sum = 0;
            for(var i = 6; i < 9 + content.Length; i++)
            {
                sum += p[i];
            }
            p[9 + content.Length] = (byte)(sum >> 8);
            p[10 + content.Length] = (byte)sum;
            return p;
        }

        // packets go out in order: each waits for the previous one (at the line's byte time)
        private void Send(double delay, byte[] bytes)
        {
            var now = PartTime.Now(machine);
            var byteTime = 10.0 / Math.Max(1, BaudRate);
            var start = Math.Max(now + delay, sendFree);
            sendFree = start + bytes.Length * byteTime;
            var g = generation;
            PartTime.After(machine, start - now, () =>
            {
                if(g != generation)
                {
                    return;
                }
                // a receiver at another baud rate sees garbage: nothing is delivered
                if(uart != null && uart.BaudRate != 0 && Math.Abs((double)uart.BaudRate - BaudRate) > BaudRate * 0.05)
                {
                    return;
                }
                foreach(var b in bytes)
                {
                    CharReceived?.Invoke(b);
                    uart?.WriteChar(b);
                }
            });
        }

        private readonly IMachine machine;
        private readonly IUART uart;
        private readonly List<byte> rx = new List<byte>();
        private readonly List<byte> download = new List<byte>();
        private readonly int[] library;
        private readonly int[] charBuffer = new int[2];
        private readonly byte[] notepad = new byte[512];
        private readonly Random random = new Random(608);
        private int imageFinger;
        private int downloadBuffer;
        private bool passOk, passwordVerified;
        private int baudCode, activeBaudCode;
        private int generation;
        private double readyAt;
        private double poweredAt;
        private bool startupWarned;
        private double startupTime = 0.5;
        private double sendFree;
    }
}
