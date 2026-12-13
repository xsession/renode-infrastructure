//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.IO;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Memory;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// A serial NOR flash by its part name (<see cref="SerialNorChips"/>: every SPI flash openFPGALoader knows). It
    /// behaves as the chip does where firmware or a programmer can tell:
    /// <list type="bullet">
    /// <item>READ ID (9F) gives the part's own bytes, e.g. 20 BA 19 10 44 00 for the MT25QL256ABA.</item>
    /// <item>Programming only clears bits, works within one 256-byte page (a longer transfer wraps to its start) and
    /// begins when the chip select goes high. Erase (4, 32, 64 KB, chip) sets bits; a size the part lacks is ignored.</item>
    /// <item>Program and erase take the data sheet's typical time, seen as the write-in-progress bit; meanwhile only
    /// the status registers answer. <c>instant: true</c> leaves the time out.</item>
    /// <item>Write enable latch, 3 and 4 byte addresses (B7, E9, bank registers, the 4-byte commands), software reset
    /// (66, 99), deep power-down, SFDP (5A) where the part has 4 KB sectors.</item>
    /// <item>The registers of each maker's parts (<see cref="SerialNorFamily"/>) and their block protection: the BP bits
    /// guard 2^(BP-1) blocks at the top, or at the bottom with the TB bit. The complement and sector bits of some Winbond
    /// and GigaDevice parts are kept but have no effect. SST26 and AT25DF parts start locked, as the real ones.</item>
    /// </list>
    /// The bytes are the same on one, two or four data lines: fast reads take one dummy byte, as the SPI and QSPI
    /// controllers of Renode send them. <c>image</c> is a file the flash holds at the start. Input 0 is the chip select
    /// (high: not selected).
    /// </summary>
    public class SerialNorFlash : ISPIPeripheral, IGPIOReceiver, ISPIPreview
    {
        public SerialNorFlash(IMachine machine, string part = "MT25QL256ABA", string image = null, bool instant = false)
        {
            this.machine = machine;
            this.instant = instant;
            chip = Find(part);
            Part = part;
            memory = new MappedMemory(machine, chip.Size) { ResetByte = 0xFF };
            memory.ZeroAll();
            if(!string.IsNullOrEmpty(image))
            {
                LoadImage(image);
            }
            Reset();
        }

        public string Part { get; }
        public long Size => chip.Size;
        public MappedMemory UnderlyingMemory => memory;
        public bool Busy => !instant && PartTime.Now(machine) < busyUntil;
        /// <summary>How many page programs and erases the chip has done.</summary>
        public int Programs { get; private set; }
        public int Erases { get; private set; }

        /// <summary>Put a file into the flash, as a programmer does: an FPGA image, a program, a file system.</summary>
        public void LoadImage(string path, long offset = 0)
        {
            var data = File.ReadAllBytes(path);
            if(offset < 0 || offset + data.Length > chip.Size)
            {
                throw new RecoverableException($"{data.Length} bytes at 0x{offset:X} do not fit into the {chip.Size / 1024} KB of the {Part}");
            }
            memory.WriteBytes(offset, data);
        }

        public byte ReadByteAt(long offset) => memory.ReadByte(offset);

        public void Reset()
        {
            // the contents and the non-volatile bits of the status register stay
            writeEnabled = fourByte = asleep = resetArmed = failed = false;
            bank = 0;
            streaming = false;
            locked = chip.Family == SerialNorFamily.Sst26 || chip.Family == SerialNorFamily.Adesto;
            if(chip.Family == SerialNorFamily.Sst25)
            {
                status = 0x1C;                                         // starts protected
            }
            volatileConfiguration = 0xFB;
            enhancedConfiguration = 0xFF;
            busyUntil = 0;
            Deselect();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0 && value)
            {
                FinishTransmission();
            }
        }

        public byte Transmit(byte data)
        {
            lock(sync)
            {
                var answer = Preview();
                Accept(data);
                return answer;
            }
        }

        /// <summary>The byte the chip puts out during the next transfer: it depends only on what came before.</summary>
        public byte Preview()
        {
            if(command < 0 || ignored || addressLeft > 0 || dummiesLeft > 0)
            {
                return 0;
            }
            var position = count;
            switch(command)
            {
            case 0x9F: case 0xAF:
                return position < chip.Id.Length ? chip.Id[position] : (byte)0;
            case 0x90:
                return (position & 1) == 0 ? chip.Id[0] : DeviceId;
            case 0xAB:
                return position < 3 ? (byte)0 : DeviceId;
            case 0x05:
                return Status;
            case 0x07:
                return status2;
            case 0x35:
                return Is(SerialNorFamily.Winbond) ? status2 : configuration;
            case 0x15:
                return Is(SerialNorFamily.Macronix) ? configuration : (byte)((fourByte ? 1 : 0) | status3 & 0xFE);
            case 0x48:
                return configuration;
            case 0x16:
                return (byte)(fourByte ? bank | 0x80 : bank);
            case 0x3C when Is(SerialNorFamily.Adesto):
                return locked ? (byte)0xFF : (byte)0;
            case 0x72:
                return locked ? (byte)0xFF : (byte)0;
            case 0x70:
                return FlagStatus;
            case 0x85:
                return volatileConfiguration;
            case 0x65:
                return enhancedConfiguration;
            case 0xB5:
                return (byte)(nonVolatileConfiguration >> ((position & 1) * 8));
            case 0xC8:
                return bank;
            case 0x5A:
                return address + position < Discovery.Length ? Discovery[address + position] : (byte)0xFF;
            }
            return IsRead(command) ? memory.ReadByte((address + position) & (chip.Size - 1)) : (byte)0;
        }

        private void Accept(byte data)
        {
            if(command < 0)
            {
                Begin(data);
            }
            else if(ignored)
            {
                return;
            }
            else if(addressLeft > 0)
            {
                address = address << 8 | data;
                if(--addressLeft == 0)
                {
                    address |= addressBytes == 3 ? (long)bank << 24 : 0;
                    address &= chip.Size - 1;
                }
            }
            else if(dummiesLeft > 0)
            {
                dummiesLeft--;
            }
            else
            {
                count++;
                if(Array.IndexOf(reading, (byte)command) < 0 && !IsRead(command))
                {
                    written.Add(data);
                }
            }
        }

        public void FinishTransmission()
        {
            lock(sync)
            {
                if(command >= 0 && !ignored && addressLeft == 0)
                {
                    Finish();
                }
                Deselect();
            }
        }

        private void Begin(byte code)
        {
            command = code;
            var only = Busy && code != 0x05 && code != 0x70;
            ignored = only || (asleep && code != 0xAB);
            if(ignored)
            {
                this.Log(LogLevel.Warning, "Command 0x{0:X2} ignored: the flash is {1}", code, asleep ? "asleep" : "busy");
                return;
            }
            if(code == 0xAD && streaming)                              // SST25: the next two bytes of a stream
            {
                address = next;
                return;
            }
            var long4 = code == 0x13 || code == 0x0C || code == 0x3C && !Is(SerialNorFamily.Adesto) || code == 0xBC || code == 0x6C || code == 0xEC
                || code == 0x12 || code == 0x34 || code == 0x3E || code == 0x21 || code == 0x5C || code == 0xDC;
            var plain = !long4 && (IsRead(code) || IsProgram(code) || code == 0x20 || code == 0x52 || code == 0xD8
                || code == 0xAD || (Is(SerialNorFamily.Adesto) && (code == 0x36 || code == 0x39 || code == 0x3C)));
            addressBytes = long4 ? 4 : plain ? (fourByte ? 4 : 3) : code == 0x5A || code == 0x90 ? 3 : 0;
            addressLeft = addressBytes;
            dummiesLeft = code == 0x5A || (IsRead(code) && code != 0x03 && code != 0x13 && !(code == 0x3C && plain)) ? 1 : 0;
            if((!plain && !long4 && Array.IndexOf(known, code) < 0) || !Has(code))
            {
                this.Log(LogLevel.Warning, "The {0} has no command 0x{1:X2}", Part, code);
                ignored = true;
            }
            if(code != 0x99)
            {
                resetArmed = code == 0x66;
            }
        }

        /// <summary>What the chip does when its select goes high.</summary>
        private void Finish()
        {
            if(IsProgram(command) || command == 0xAD)
            {
                Program();
                return;
            }
            switch(command)
            {
            case 0x06: writeEnabled = true; break;
            case 0x04: writeEnabled = streaming = false; break;
            case 0x20: case 0x21: Erase(4, 0.05); break;
            case 0x52: case 0x5C: Erase(32, 0.1); break;
            case 0xD8: case 0xDC: Erase(64, 0.15); break;
            case 0xC7: case 0x60: case 0xC4:
                if(Allowed(0, chip.Size))
                {
                    memory.ZeroAll();
                    Erases++;
                    Work(0.15 * chip.Size / 65536);
                }
                break;
            case 0x01:
                WriteStatus();
                break;
            case 0x31:
                if(StatusWritable && written.Count > 0)
                {
                    status2 = written[0];
                    Work(0.0013);
                }
                break;
            case 0x11:
                if(StatusWritable && written.Count > 0)
                {
                    status3 = written[0];
                    Work(0.0013);
                }
                break;
            case 0x42:                                                 // ISSI: function register; SST26: block protection
                if(writeEnabled && written.Count > 0)
                {
                    if(Is(SerialNorFamily.Sst26))
                    {
                        locked = written.Exists(b => b != 0);
                    }
                    else
                    {
                        configuration |= (byte)(written[0] & 0xF2);    // its bits can be set only once
                    }
                    Work(0.0013);
                }
                break;
            case 0x50:
                if(Is(SerialNorFamily.Micron))
                {
                    failed = false;
                }
                else
                {
                    statusEnabled = true;
                    return;
                }
                break;
            case 0x98: case 0x39:
                if(writeEnabled)
                {
                    locked = writeEnabled = false;
                }
                break;
            case 0x36:
                if(writeEnabled)
                {
                    locked = true;
                    writeEnabled = false;
                }
                break;
            case 0x17:
                if(written.Count > 0)
                {
                    bank = (byte)(written[0] & 0x7F);
                    fourByte = (written[0] & 0x80) != 0;
                }
                break;
            case 0x81: Store(ref volatileConfiguration); break;
            case 0x61: Store(ref enhancedConfiguration); break;
            case 0xC5: Store(ref bank); break;
            case 0xB1:
                if(writeEnabled && written.Count > 1)
                {
                    nonVolatileConfiguration = written[0] | written[1] << 8;
                    Work(0.2);
                }
                break;
            case 0xB7: fourByte = true; break;
            case 0xE9: fourByte = false; break;
            case 0xB9: asleep = true; break;
            case 0xAB: asleep = false; break;
            case 0x99:
                if(resetArmed)
                {
                    Reset();
                }
                break;
            }
            statusEnabled = false;
        }

        private void Program()
        {
            var one = Is(SerialNorFamily.Sst25);
            if(written.Count == 0 || !Allowed(address, 1))
            {
                return;
            }
            var page = address & ~0xFFL;
            var first = one ? 0 : Math.Max(0, written.Count - 256);
            var last = one ? Math.Min(written.Count, command == 0xAD ? 2 : 1) : written.Count;
            for(var i = first; i < last; i++)
            {
                var at = command == 0xAD ? address + i & (chip.Size - 1) : page | (address + i & 0xFF);
                memory.WriteByte(at, (byte)(memory.ReadByte(at) & written[i]));
            }
            Programs++;
            Work(one ? 0.00001 : 0.00012 + 0.0000002 * Math.Min(256, written.Count));
            if(command == 0xAD)
            {
                streaming = writeEnabled = true;                       // the stream goes on until write disable
                next = address + 2 & (chip.Size - 1);
            }
        }

        private void WriteStatus()
        {
            if(!StatusWritable || written.Count == 0)
            {
                return;
            }
            var value = written[0];
            if(Is(SerialNorFamily.Adesto))
            {
                // no block bits: 0000 in bits 5 to 2 opens every sector, 1111 locks them all
                locked = (value & 0x3C) == 0 ? false : (value & 0x3C) == 0x3C || locked;
            }
            else
            {
                status = (byte)(value & 0xFC);
            }
            if(written.Count > 1)
            {
                if(Is(SerialNorFamily.Winbond))
                {
                    status2 = written[1];
                }
                else
                {
                    var once = Is(SerialNorFamily.Macronix) ? 0x08 : 0x28;                // top or bottom: written once
                    configuration = (byte)(written[1] | configuration & once);
                }
            }
            Work(0.0013);
        }

        private void Erase(int kilobytes, double seconds)
        {
            var size = kilobytes * 1024;
            var start = address & ~(size - 1L);
            if(!Allowed(start, size))
            {
                return;
            }
            var blank = new byte[size];
            for(var i = 0; i < size; i++)
            {
                blank[i] = 0xFF;
            }
            memory.WriteBytes(start, blank);
            Erases++;
            Work(seconds);
        }

        private bool Allowed(long start, long length)
        {
            if(!writeEnabled)
            {
                this.Log(LogLevel.Warning, "Command 0x{0:X2} ignored: no write enable before it", command);
                return false;
            }
            var area = Protected;
            if(locked || (area.Item2 > 0 && start < area.Item1 + area.Item2 && area.Item1 < start + length))
            {
                this.Log(LogLevel.Warning, "Command 0x{0:X2} refused: 0x{1:X} is protected", command, start);
                failed = true;
                writeEnabled = streaming = false;
                return false;
            }
            return true;
        }

        /// <summary>Start and length of the area the block protection bits guard.</summary>
        public Tuple<long, long> Protected
        {
            get
            {
                var code = 0;
                for(int bit = 0, weight = 1; bit < 8; bit++)
                {
                    if((chip.Protect >> bit & 1) != 0)
                    {
                        code |= (status >> bit & 1) != 0 ? weight : 0;
                        weight <<= 1;
                    }
                }
                if(code == 0)
                {
                    return Tuple.Create(0L, 0L);
                }
                var unit = Is(SerialNorFamily.Winbond) || Is(SerialNorFamily.Spansion) ? Math.Max(65536, chip.Size / 64) : 65536;
                var length = Math.Min(chip.Size, unit << Math.Min(code - 1, 20));
                return Tuple.Create(Bottom ? 0 : chip.Size - length, length);
            }
        }

        private bool Bottom
        {
            get
            {
                switch(chip.Family)
                {
                case SerialNorFamily.Micron: return (status & 0x20) != 0;
                case SerialNorFamily.Winbond: return (status & (chip.Protect == 0x1C ? 0x20 : 0x40)) != 0;
                case SerialNorFamily.Macronix: return (configuration & 0x08) != 0;
                case SerialNorFamily.Issi: return (configuration & 0x02) != 0;
                case SerialNorFamily.Spansion: return chip.Protect == 0x3C ? (status & 0x40) != 0 : (configuration & 0x20) != 0;
                default: return false;
                }
            }
        }

        private bool StatusWritable => writeEnabled || statusEnabled;

        /// <summary>Whether the part has the command; the ones every part has are not asked about.</summary>
        private bool Has(byte code)
        {
            var family = chip.Family;
            switch(code)
            {
            case 0x20: case 0x21: return chip.Erase4;
            case 0xD8: case 0xDC: return chip.Erase64;
            case 0x52: case 0x5C: return chip.Erase4 || chip.Family == SerialNorFamily.Issi;
            case 0x5A: return chip.Erase4 && family != SerialNorFamily.Sst25;
            case 0xAD: return family == SerialNorFamily.Sst25;
            case 0x98: case 0x72: return family == SerialNorFamily.Sst26;
            case 0x42: return family == SerialNorFamily.Sst26 || family == SerialNorFamily.Issi;
            case 0x48: return family == SerialNorFamily.Issi;
            case 0x36: case 0x39: return family == SerialNorFamily.Adesto;
            case 0x3C: return family == SerialNorFamily.Adesto || chip.Size > 1 << 24;
            case 0x70: case 0x85: case 0x81: case 0x65: case 0x61: case 0xB5: case 0xB1: return family == SerialNorFamily.Micron;
            case 0x15: return family == SerialNorFamily.Winbond || family == SerialNorFamily.Macronix;
            case 0x31: case 0x11: return family == SerialNorFamily.Winbond;
            case 0x35: return family == SerialNorFamily.Winbond || family == SerialNorFamily.Spansion || family == SerialNorFamily.Sst26;
            case 0x07: return family == SerialNorFamily.Spansion;
            case 0x16: case 0x17: return family == SerialNorFamily.Spansion || family == SerialNorFamily.Issi;
            default: return true;
            }
        }

        private bool Is(SerialNorFamily family) => chip.Family == family;

        private void Store(ref byte register)
        {
            if(writeEnabled && written.Count > 0)
            {
                register = written[0];
                writeEnabled = false;
            }
        }

        private void Work(double seconds)
        {
            busyUntil = instant ? 0 : PartTime.Now(machine) + seconds;
            writeEnabled = false;
        }

        private void Deselect()
        {
            command = -1;
            ignored = false;
            address = 0;
            addressLeft = dummiesLeft = count = addressBytes = 0;
            written.Clear();
        }

        private byte Status
        {
            get
            {
                var value = status & 0xFC | (Busy ? 3 : writeEnabled ? 2 : 0);
                switch(chip.Family)
                {
                case SerialNorFamily.Sst25: return (byte)(value & 0xBF | (streaming ? 0x40 : 0));
                case SerialNorFamily.Sst26: return (byte)(value & 0x7F | (Busy ? 0x80 : 0));
                case SerialNorFamily.Adesto: return (byte)(value & 0x83 | (locked ? 0x0C : 0));    // WP tied low
                default: return (byte)value;
                }
            }
        }

        private byte FlagStatus => (byte)((Busy ? 0 : 0x80) | (failed ? 0x12 : 0) | (fourByte ? 1 : 0));

        private byte DeviceId => (byte)(chip.Id[2] - 1);

        private byte[] Discovery => discovery ?? (discovery = MakeDiscovery());

        /// <summary>JESD216: a header, one parameter header and the first nine words of the basic table.</summary>
        private byte[] MakeDiscovery()
        {
            var bytes = new List<byte> { (byte)'S', (byte)'F', (byte)'D', (byte)'P', 0x00, 0x01, 0x00, 0xFF,
                                         0x00, 0x00, 0x01, 0x09, 0x10, 0x00, 0x00, 0xFF };
            var words = new uint[]
            {
                0xFFF020E5 | (chip.Size > 16 * 1024 * 1024 ? 0x00020000u : 0),     // 4 KB erase with 20, fast reads, 3 or 4 bytes
                (uint)(chip.Size * 8 - 1),
                0x6B08EB08u, 0xBB083B08u,
                0xFFFFFFEEu, 0xFF00FFFFu, 0xFF00FFFFu,
                0x520F200Cu, 0xFF00D810u,
            };
            foreach(var word in words)
            {
                bytes.AddRange(new[] { (byte)word, (byte)(word >> 8), (byte)(word >> 16), (byte)(word >> 24) });
            }
            return bytes.ToArray();
        }

        private static bool IsRead(int code)
        {
            return code == 0x03 || code == 0x0B || code == 0x3B || code == 0xBB || code == 0x6B || code == 0xEB || code == 0xE7
                || code == 0x13 || code == 0x0C || code == 0x3C || code == 0xBC || code == 0x6C || code == 0xEC;
        }

        private static bool IsProgram(int code)
        {
            return code == 0x02 || code == 0xA2 || code == 0xD2 || code == 0x32 || code == 0x38 || code == 0x12 || code == 0x34 || code == 0x3E;
        }

        private static SerialNorChip Find(string part)
        {
            var name = Plain(part);
            if(markings.TryGetValue(name, out var marked))
            {
                name = marked;
            }
            SerialNorChip best = null;
            foreach(var entry in SerialNorChips.All)
            {
                var own = Plain(entry.Name);
                if(name.StartsWith(own, StringComparison.Ordinal) && (best == null || own.Length > Plain(best.Name).Length))
                {
                    best = entry;
                }
            }
            return best ?? throw new ConstructionException($"No serial flash {part}; known: {string.Join(", ", Array.ConvertAll(SerialNorChips.All, c => c.Name))}");
        }

        private static string Plain(string part) => part.ToUpperInvariant().Replace("-", "").Replace(" ", "");

        private readonly IMachine machine;
        private readonly SerialNorChip chip;
        private readonly object sync = new object();
        private readonly bool instant;
        private readonly MappedMemory memory;
        private readonly List<byte> written = new List<byte>();
        private byte[] discovery;
        private int command = -1;
        private int addressBytes, addressLeft, dummiesLeft, count;
        private long address;
        private bool ignored, writeEnabled, statusEnabled, fourByte, asleep, resetArmed, failed, locked, streaming;
        private long next;
        private byte status, status2, status3, configuration, bank, volatileConfiguration, enhancedConfiguration;
        private int nonVolatileConfiguration = 0xFFFF;
        private double busyUntil;

        private static readonly byte[] known =
        {
            0x9F, 0xAF, 0x90, 0xAB, 0x05, 0x07, 0x35, 0x15, 0x48, 0x16, 0x72, 0x70, 0x85, 0x65, 0xB5, 0xC8, 0x5A, 0x06, 0x04, 0xC7, 0x60,
            0xC4, 0x01, 0x31, 0x11, 0x42, 0x17, 0x98, 0x81, 0x61, 0xC5, 0xB1, 0x50, 0xB7, 0xE9, 0xB9, 0x66, 0x99, 0xFF,
        };

        /// <summary>The commands that only read registers: bytes sent during them mean nothing.</summary>
        private static readonly byte[] reading =
        {
            0x9F, 0xAF, 0x90, 0xAB, 0x05, 0x07, 0x35, 0x15, 0x48, 0x16, 0x72, 0x70, 0x85, 0x65, 0xB5, 0xC8, 0x5A,
        };

        /// <summary>Codes printed on small packages in place of the part number.</summary>
        private static readonly Dictionary<string, string> markings = new Dictionary<string, string>
        {
            { "RW161", "MT25QL256ABA1EW90SIT" },
        };
    }

    /// <summary>Whose register commands a serial flash follows.</summary>
    public enum SerialNorFamily
    {
        /// <summary>Flag status (70), configuration registers (85, 65, B5); Everspin's MRAM too.</summary>
        Micron,
        /// <summary>Status registers 2 (35, 31) and 3 (15, 11): Winbond, GigaDevice, Puya, XTX, Zetta, Renesas.</summary>
        Winbond,
        /// <summary>Configuration register (15), written as the second byte of 01.</summary>
        Macronix,
        /// <summary>Configuration register (35), written as the second byte of 01; bank register (16, 17).</summary>
        Spansion,
        /// <summary>Function register (48, 42); bank register (16, 17).</summary>
        Issi,
        /// <summary>M25P: only the status register, 64 KB sectors.</summary>
        St,
        /// <summary>One byte per program command, or a stream of pairs (AD); starts with its blocks protected.</summary>
        Sst25,
        /// <summary>Block protection register (72, 42), unlocked as a whole by 98; starts locked.</summary>
        Sst26,
        /// <summary>AT25DF: sector locks (36, 39, 3C) instead of block bits; starts locked.</summary>
        Adesto,
    }

    public class SerialNorChip
    {
        public SerialNorChip(string name, string id, int blocks, SerialNorFamily family, bool erase64, bool erase4, byte protect)
        {
            Name = name;
            Id = new byte[id.Length / 2];
            for(var i = 0; i < Id.Length; i++)
            {
                Id[i] = Convert.ToByte(id.Substring(2 * i, 2), 16);
            }
            Size = blocks * 65536L;
            Family = family;
            Erase64 = erase64;
            Erase4 = erase4;
            Protect = protect;
        }

        public string Name { get; }
        public byte[] Id { get; }
        public long Size { get; }
        public SerialNorFamily Family { get; }
        public bool Erase64 { get; }
        public bool Erase4 { get; }
        /// <summary>The block protection bits of the status register.</summary>
        public byte Protect { get; }
    }

    /// <summary>An SPI device that can say what it puts out next, for a master that moves single bits.</summary>
    public interface ISPIPreview
    {
        byte Preview();
    }
}
