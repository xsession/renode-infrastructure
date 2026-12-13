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

namespace Antmicro.Renode.Peripherals.Parts.Jtag
{
    /// <summary>
    /// Lattice FPGAs. ISC_ENABLE opens the configuration interface, ISC_ERASE clears the chip, the bitstream goes in as
    /// one burst (<see cref="LatticeBitstream"/> checks the part number and the checksums in it) and ISC_DISABLE starts
    /// the design. REFRESH does what the PROGRAMN pin does: the chip configures itself again, MachXO from its internal
    /// flash or the SPI flash as its feature bits say, the others from the SPI flash. The SPI flash is reached through
    /// the chip itself, without a bridge design, while the chip is empty.
    /// <list type="bullet">
    /// <item>ECP5; CrossLink-NX, Certus-NX, CertusPro-NX (a status register of 64 bits).</item>
    /// <item>MachXO2, MachXO3L, MachXO3LF, MachXO3D: configuration and user flash in pages of 16 bytes, erased to 0,
    /// programming only sets bits; feature row and feature bits; the done bit without which the chip does not start from
    /// its flash. MachXO3D has two configurations and four user sectors, and its keys.</item>
    /// <item>ECP3: the older commands. The layout of its frames is not known here, so only the part number is checked and
    /// the end of the data is found by the command that starts the design.</item>
    /// <item>XP2: only the IDCODE; openFPGALoader has no more for it, and its flash commands are not known here.</item>
    /// </list>
    /// Not known and therefore chosen: erase and program times (round numbers near the data sheets'), the sizes of
    /// UFM2 and UFM3 of MachXO3D, that a Nexus chip keeps its interface open when REFRESH comes while it is open (the order of
    /// commands programmers use needs it), and that only MachXO2 starts from its flash at ISC_DISABLE. Not modelled:
    /// boundary scan, reading the SRAM back, passwords and one-time fuses, decryption, the signature check of
    /// MachXO3D (its keys are only stored), how often an MachXO3L can be programmed.
    /// </summary>
    public class LatticeFpga : JtagFamily
    {
        public static readonly string[] Families = { "lattice" };

        public LatticeFpga(JtagDevice device, uint idcode) : base(device, idcode)
        {
            var name = device.Part.Family.ToLowerInvariant();
            kind = name == "ecp3" ? Kind.Ecp3 : name == "xp2" ? Kind.Xp2 : name == "ecp5" ? Kind.Ecp5 : name == "machxo2" ? Kind.MachXo2
                : name == "machxo3d" ? Kind.MachXo3D : name.StartsWith("machxo3") ? Kind.MachXo3 : Kind.Nexus;
            var die = (int)(idcode >> 12 & 0xF);
            switch(kind)
            {
            case Kind.Ecp5:
                stream = new LatticeBitstream(idcode, die == 1 ? 74 : die == 2 ? 106 : die == 3 ? 142 : 0, false);
                break;
            case Kind.Nexus:
                stream = new LatticeBitstream(idcode, die == 0 ? 44 : die == 1 ? 85 : die == 4 ? 112 : 0, false);
                break;
            case Kind.MachXo3D:
                stream = new LatticeBitstream(idcode, 297, false);
                featureRow = new byte[16];
                featureBits = new byte[4];
                sectors = new[] { 12542, 12542, 3582, 3582, 668, 668 }.Select(pages => new byte[16 * pages]).ToArray();
                break;
            case Kind.MachXo2: case Kind.MachXo3:
                var size = dies[Math.Min(die & 7, dies.Length - 1)];
                stream = new LatticeBitstream(idcode, size[0], false);
                featureRow = new byte[8];
                featureBits = new byte[2];
                sectors = new[] { new byte[16 * size[1]], new byte[16 * size[2]] };
                break;
            default:
                stream = new LatticeBitstream(idcode, 0, true);
                break;
            }
            pins = new FlashPins(device);
        }

        public override void PowerOn()
        {
            enabled = flashMode = transparent = failed = false;
            busyUntil = 0;
            Boot();
        }

        public override byte[] Cells => sectors?.SelectMany(s => s).ToArray();

        public override string Describe()
        {
            var text = $"{(Device.Configured ? "configured" : "empty")}, status 0x{(kind == Kind.Ecp3 ? OldStatus : Status):X8}";
            if(sectors != null)
            {
                var names = kind == Kind.MachXo3D ? new[] { "CFG0", "CFG1", "UFM0", "UFM1", "UFM2", "UFM3" } : new[] { "CFG", "UFM" };
                text += ", pages in use:" + string.Concat(sectors.Select((s, i) => $" {names[i]} {Used(s)}/{s.Length / 16}"))
                    + $", done bit {(sectorDone[0] || sectorDone[1] ? "set" : "not set")}, feature bits 0x{Number(featureBits):X}";
            }
            return text;
        }

        protected override void Instruction(ulong code)
        {
            var command = kind == Kind.Ecp3 || kind == Kind.Xp2 ? Translate((int)code) : (int)code;
            if(Busy && command != Enable && command != BusyFlag && command != ReadStatus && command != IdCodeCommand && command != 0xFF)
            {
                Device.Log(LogLevel.Warning, "Command 0x{0:X2} ignored: the chip is busy", code);
                return;
            }
            switch(command)
            {
            case IdCodeCommand:
                Select(new ShiftRegister(32, IdCode));
                break;
            case 0xC0:                                                                 // user code
                Select(new ShiftRegister(32, () => userCode));
                break;
            case 0xC2:
                Select(new ShiftRegister(32, () => userCode, value => userCode = enabled ? (uint)value : userCode));
                break;
            case 0xE2:                                                                 // compare the part number
                Select(new ShiftRegister(32, 0, value => wrongId = (uint)value != IdCode));
                break;
            case ReadStatus:
                Select(kind == Kind.Nexus ? new ShiftRegister(64, () => LongStatus) : new ShiftRegister(32, () => kind == Kind.Ecp3 ? OldStatus : Status));
                break;
            case 0x3D when kind == Kind.MachXo3D:
                Select(new ShiftRegister(32, () => SecondStatus));
                break;
            case BusyFlag:
                Select(new ShiftRegister(8, () => Busy ? 1UL : 0));
                break;
            case Enable: case 0x74:
                if(kind == Kind.Ecp3)
                {
                    Open(false, false);
                }
                else
                {
                    Select(new ShiftRegister(8, 0, value => Open((value & 8) != 0, command == 0x74)));
                }
                break;
            case 0x26:
                Close();
                break;
            case 0x0E:
                if(kind == Kind.Ecp3)
                {
                    EraseMemory(0);
                }
                else
                {
                    Select(new ShiftRegister(kind == Kind.MachXo3D ? 16 : 8, 0, value => EraseMemory((int)value)));
                }
                break;
            case 0x79:
                Refresh();
                break;
            case 0x7D:                                                                 // device control: resets what is reset here anyway
                Select(new ShiftRegister(8, 0));
                break;
            case 0x7A:
                stream.Restart();
                refused = false;
                Select(new StreamRegister(Burst, end: Judge));
                break;
            case 0x3A:
                if(kind == Kind.Ecp3)                                                  // the flash's bits come one clock later
                {
                    if(!Device.Configured)
                    {
                        Select(new BitRegister(Device.Spi.Bit, Device.Spi.Select, Device.Spi.Release));
                    }
                }
                else
                {
                    Select(new ShiftRegister(16, 0, value =>
                    {
                        if(value == 0x68FE && !Device.Configured)
                        {
                            Select(pins.Register);
                        }
                    }));
                }
                break;
            default:
                if(sectors != null)
                {
                    FlashInstruction(command);
                }
                break;
            }
        }

        /// <summary>The commands of the internal flash.</summary>
        private void FlashInstruction(int command)
        {
            switch(command)
            {
            case 0x46: case 0x47:                                                      // address: the start of a sector
                sector = command == 0x46 ? 0 : kind == Kind.MachXo3D ? 2 : 1;
                page = 0;
                Select(new ShiftRegister(kind == Kind.MachXo3D ? 16 : 8, 0, SelectSector));
                break;
            case 0xB4:                                                                 // address: sector and page
                if(kind == Kind.MachXo3D)
                {
                    Select(new ShiftRegister(24, 0, value =>
                    {
                        page = (int)(value & 0x3FFF);
                        sector = Array.IndexOf(new[] { 0, 4, 1, 5, 8, 9 }, (int)(value >> 14 & 0xF));
                    }));
                }
                else
                {
                    Select(new ShiftRegister(32, 0, value =>
                    {
                        page = (int)(value & 0x3FFF);
                        sector = (value >> 30 & 1) != 0 ? 1 : 0;
                    }));
                }
                break;
            case 0x70:                                                                 // program a page, then the next one
                Select(new ShiftRegister(128, (Func<byte[]>)null, ProgramPage));
                break;
            case 0x73:
                Select(new ShiftRegister(128, ReadPage, _ => page++));
                break;
            case 0x5E:
                if(FlashOpen)
                {
                    sectorDone[sector == 1 && kind == Kind.MachXo3D ? 1 : 0] = true;
                    Work(0.0002);
                }
                break;
            case 0xE4: Program(featureRow); break;
            case 0xE7: Read(featureRow); break;
            case 0xF8: Program(featureBits); break;
            case 0xFB: Read(featureBits); break;
            case 0x59: case 0x5A: case 0x5B: case 0x5C: case 0x61: case 0x62: case 0x63: case 0x64:
                if(kind == Kind.MachXo3D)
                {
                    var part = publicKey[command < 0x61 ? command - 0x59 >> 1 : 2 + (command - 0x61 >> 1)];
                    if((command & 1) != 0)
                    {
                        Program(part);
                    }
                    else
                    {
                        Read(part);
                    }
                }
                break;
            case 0xC4 when kind == Kind.MachXo3D:
                Program(authentication);
                break;
            }
        }

        private void SelectSector(ulong value)
        {
            var bits = (int)value;
            page = 0;
            if(kind == Kind.MachXo3D)
            {
                sector = Enumerable.Range(0, 6).Where(i => (bits >> i & 1) != 0).DefaultIfEmpty(0).First();
            }
            else if((bits & 8) != 0)
            {
                sector = 1;
            }
        }

        private void ProgramPage(byte[] value)
        {
            if(!FlashOpen || Busy || sector < 0 || 16 * page + 16 > sectors[sector].Length)
            {
                Device.Log(LogLevel.Warning, "Page {0} of sector {1} not programmed: {2}", page, sector,
                    !FlashOpen ? "the flash is not enabled" : Busy ? "the chip is busy" : "there is no such page");
                failed = true;
                return;
            }
            for(var i = 0; i < 16; i++)
            {
                sectors[sector][16 * page + i] |= LatticeBitstream.Mirror(value[i]);
            }
            page++;
            Work(0.0002);
        }

        private byte[] ReadPage()
        {
            var value = new byte[16];
            for(var i = 0; i < 16 && FlashOpen && sector >= 0 && 16 * page + i < sectors[sector].Length; i++)
            {
                value[i] = LatticeBitstream.Mirror(sectors[sector][16 * page + i]);
            }
            return value;
        }

        private void Program(byte[] row)
        {
            Select(new ShiftRegister(8 * row.Length, (Func<byte[]>)null, value =>
            {
                if(!FlashOpen || Busy)
                {
                    failed = true;
                    return;
                }
                for(var i = 0; i < row.Length; i++)
                {
                    row[i] |= value[i];
                }
                Work(0.0002);
            }));
        }

        private void Read(byte[] row)
        {
            Select(new ShiftRegister(8 * row.Length, () => row));
        }

        private void Open(bool flash, bool background)
        {
            busyUntil = 0;                                                             // a start from the flash is broken off
            enabled = true;
            flashMode = flash && sectors != null;
            transparent = background;
            arrived = false;
        }

        private void Close()
        {
            if(!enabled)
            {
                return;
            }
            var empty = flashMode && !transparent && !Device.Configured;
            enabled = flashMode = transparent = false;
            if(arrived)
            {
                arrived = false;
                if(stream.Complete)
                {
                    userCode = stream.UserCode;
                    Device.Configure(stream.Data);
                }
                else if(!refused)
                {
                    Device.Refuse("the data end before the command that starts the design");
                }
            }
            else if(empty && kind == Kind.MachXo2)
            {
                Boot();
            }
        }

        private void EraseMemory(int areas)
        {
            if(!enabled)
            {
                Device.Log(LogLevel.Warning, "Erase ignored: the configuration interface is closed");
                failed = true;
                return;
            }
            failed = wrongId = false;
            if(!flashMode)
            {
                EraseSram();
                return;
            }
            var pages = 0;
            for(var i = 0; i < sectors.Length; i++)
            {
                if((areas >> (kind == Kind.MachXo3D ? i : i + 2) & 1) != 0)
                {
                    Array.Clear(sectors[i], 0, sectors[i].Length);
                    pages += sectors[i].Length / 16;
                    if(i < (kind == Kind.MachXo3D ? 2 : 1))
                    {
                        sectorDone[i] = false;
                    }
                }
            }
            if((areas & (kind == Kind.MachXo3D ? 0x400 : 2)) != 0)
            {
                Array.Clear(featureRow, 0, featureRow.Length);
                Array.Clear(featureBits, 0, featureBits.Length);
            }
            if(kind == Kind.MachXo3D && (areas & 0x100) != 0)
            {
                Array.ForEach(publicKey, part => Array.Clear(part, 0, part.Length));
                authentication[0] = 0;
            }
            if(kind != Kind.MachXo3D && (areas & 1) != 0)
            {
                if(transparent)
                {
                    failed = true;                                                     // the design is running
                }
                else
                {
                    EraseSram();
                }
            }
            Work(0.05 + 0.0001 * pages);
        }

        private void EraseSram()
        {
            Device.Clear();
            stream.Restart();
            arrived = refused = false;
            userCode = 0;
            Work(0.001);
        }

        private void Burst(byte value)
        {
            if(!enabled || flashMode)
            {
                return;
            }
            arrived = true;
            stream.Feed(value);
        }

        private void Judge()
        {
            if(arrived && !refused && stream.Problem != "")
            {
                refused = true;
                Device.Refuse(stream.Problem);
            }
        }

        private void Refresh()
        {
            if(kind == Kind.Nexus && enabled)
            {
                EraseSram();
                return;
            }
            enabled = flashMode = transparent = false;
            Boot();
        }

        /// <summary>The chip configures itself.</summary>
        private void Boot()
        {
            EraseSram();
            Device.Problem = "";
            failed = wrongId = primaryFailed = false;
            if(kind == Kind.Xp2)
            {
                return;
            }
            long loaded = 0;
            foreach(var source in Sources)
            {
                stream.Restart();
                loaded += source < 2 ? LoadSector(source) : LoadFlash(source == 2 ? 0 : SecondAddress);
                if(stream.Complete)
                {
                    userCode = stream.UserCode;
                    Device.Configure(stream.Data);
                    break;
                }
                primaryFailed = true;
                if(stream.Problem != "")
                {
                    Device.Refuse(stream.Problem);
                }
            }
            Work(0.001 + loaded * (sectors != null ? 0.0000002 : 8 / 2.5e6));           // the first clock of the SPI flash is 2.5 MHz
        }

        private long LoadSector(int number)
        {
            if(!sectorDone[number])
            {
                return 0;
            }
            foreach(var value in sectors[number])
            {
                stream.Feed(value);
                if(stream.Over)
                {
                    break;
                }
            }
            if(!stream.Over)
            {
                stream.Miss();
            }
            return stream.Length;
        }

        private long LoadFlash(long address)
        {
            const int piece = 1 << 14;
            long read = 0;
            for(var jumps = 0; Device.HasFlash && jumps < 16; jumps++)
            {
                var start = address;
                var blank = true;
                while(!stream.Over && address - start < 1 << 24)
                {
                    foreach(var value in Device.Spi.Read(address, piece))
                    {
                        blank &= value == 0xFF;
                        stream.Feed(value);
                        read++;
                        if(stream.Over)
                        {
                            break;
                        }
                    }
                    address += piece;
                    if(!stream.Synchronized && address - start >= 1 << 16)
                    {
                        break;                                                         // nothing here
                    }
                }
                if(stream.Jump < 0)
                {
                    if(!stream.Over && !blank)
                    {
                        stream.Miss();
                    }
                    break;
                }
                address = stream.Jump;
                stream.Restart();
            }
            return read;
        }

        /// <summary>Where the chip looks for its configuration: 0 and 1 the internal flash, 2 the SPI flash from its start, 3 from the second address.</summary>
        private int[] Sources
        {
            get
            {
                var bits = (int)Number(featureBits);
                var external = (bits >> 11 & 1) != 0;
                switch(kind)
                {
                case Kind.MachXo2: case Kind.MachXo3:
                    switch(bits >> 12 & 3)
                    {
                    case 0: return external ? new[] { 0, 3 } : new[] { 0 };
                    case 1: return external ? new[] { 2 } : new int[0];
                    default: return new int[0];
                    }
                case Kind.MachXo3D:
                    var order = bits >> 12 & 7;
                    if(external)
                    {
                        return new[] { new[] { 0, 2 }, new[] { 2 }, new[] { 2, 0 }, new[] { 2, 3 },
                                       new[] { 1, 2 }, new[] { 2 }, new[] { 2, 1 }, new[] { 2, 3 } }[order];
                    }
                    // 5 and 7 go by the version number in the bitstream, which is not looked at here
                    return new[] { new[] { 0, 1 }, new[] { 1, 0 }, new int[0], new[] { 0 },
                                   new[] { 1 }, new[] { 0, 1 }, new int[0], new[] { 0, 1 } }[order];
                default:
                    return new[] { 2 };
                }
            }
        }

        private long SecondAddress => kind == Kind.MachXo3D ? (long)(featureRow[6] | featureRow[7] << 8) << 16 : 0x10000;

        private void Work(double seconds)
        {
            busyUntil = Math.Max(busyUntil, Now + seconds);
        }

        private double Now => PartTime.Now(Device.GetMachine());

        private bool Busy => busyUntil > 0 && Now < busyUntil;

        private bool FlashOpen => enabled && flashMode;

        private bool Done => enabled && flashMode ? sectorDone[sector == 1 && kind == Kind.MachXo3D ? 1 : 0]
            : Device.Configured || (enabled && arrived && stream.Complete);

        private uint Status
        {
            get
            {
                var busy = Busy;
                var value = (transparent ? 1u : 0) | (enabled ? 0xE10u : 0) | (!busy && Done ? 0x100u : 0) | (busy ? 0x1000u : 0) | (failed ? 0x2000u : 0);
                if(kind == Kind.MachXo3D)
                {
                    return value | (primaryFailed ? 1u << 21 : 0) | (uint)stream.Error << 22 | (WrongPart ? 1u << 27 : 0);
                }
                return value | (stream.Synchronized ? 1u << 21 : 0) | (primaryFailed ? 1u << 22 : 0) | (uint)stream.Error << 23 | (WrongPart ? 1u << 27 : 0);
            }
        }

        private ulong LongStatus
        {
            get
            {
                var busy = Busy;
                return (transparent ? 1UL : 0) | (enabled ? 0xE10UL : 0) | (!busy && Done ? 0x100UL : 0) | (busy ? 0x1000UL : 0) | (failed ? 0x2000UL : 0)
                    | (stream.Synchronized ? 1UL << 22 : 0) | (primaryFailed ? 1UL << 23 : 0) | (ulong)stream.Error << 24 | (WrongPart ? 1UL << 29 : 0)
                    | (ulong)stream.Before << 34 | 1UL << 44;
            }
        }

        /// <summary>The status register of the ECP3.</summary>
        private uint OldStatus => (stream.Error == 3 ? 1u : 0) | (WrongPart ? 2u : 0) | (stream.Error == 2 ? 4u : 0) | (stream.Synchronized ? 0x100u : 0)
            | (Device.Configured ? 1u << 17 : 1u << 15) | (enabled ? 1u << 22 : 0);

        private uint SecondStatus => new uint[] { 1, 2, 8, 10, 11, 12 }[Math.Max(0, sector)] | (authentication[0] & 3u) << 8
            | (sectorDone[0] ? 1u << 12 : 0) | (sectorDone[1] ? 1u << 13 : 0) | ((uint)Number(featureBits) >> 12 & 3) << 17 | ((uint)Number(featureBits) >> 11 & 1) << 20;

        private bool WrongPart => wrongId || stream.Error == 1;

        private static int Translate(int code)
        {
            return old.TryGetValue(code, out var command) ? command : 0xFF;
        }

        private static int Used(byte[] data)
        {
            return Enumerable.Range(0, data.Length / 16).Count(p => Enumerable.Range(16 * p, 16).Any(i => data[i] != 0));
        }

        private static ulong Number(byte[] bytes)
        {
            return bytes.Take(8).Select((b, i) => (ulong)b << 8 * i).Aggregate(0UL, (x, y) => x | y);
        }

        private readonly Kind kind;
        private readonly LatticeBitstream stream;
        private readonly FlashPins pins;
        private readonly byte[][] sectors;                             // as the file has them: the first bit is the highest of a byte
        private readonly bool[] sectorDone = new bool[2];
        private readonly byte[] featureRow = new byte[0], featureBits = new byte[0];
        private readonly byte[][] publicKey = { new byte[16], new byte[16], new byte[16], new byte[16] };
        private readonly byte[] authentication = new byte[1];
        private bool enabled, flashMode, transparent, failed, arrived, refused, wrongId, primaryFailed;
        private int sector, page;
        private uint userCode;
        private double busyUntil;

        private const int IdCodeCommand = 0xE0, ReadStatus = 0x3C, BusyFlag = 0xF0, Enable = 0xC6;

        /// <summary>By the number of the die in the IDCODE: bytes of a frame, pages of configuration flash, pages of user flash.</summary>
        private static readonly int[][] dies =
        {
            new[] { 63, 575, 0 }, new[] { 111, 1151, 191 }, new[] { 135, 2175, 511 }, new[] { 159, 3198, 639 },
            new[] { 195, 5758, 767 }, new[] { 249, 9212, 2046 }, new[] { 297, 12539, 3582 },
        };

        /// <summary>The commands of the ECP3 and the later ones that do the same.</summary>
        private static readonly Dictionary<int, int> old = new Dictionary<int, int>
        {
            { 0x16, IdCodeCommand }, { 0x17, 0xC0 }, { 0x1A, 0xC2 }, { 0x53, ReadStatus }, { 0x15, Enable }, { 0x1E, 0x26 },
            { 0x03, 0x0E }, { 0x21, 0x46 }, { 0x23, 0x79 }, { 0x02, 0x7A }, { 0x3A, 0x3A },
        };

        private enum Kind
        {
            Ecp5, Nexus, MachXo2, MachXo3, MachXo3D, Ecp3, Xp2,
        }
    }

    /// <summary>
    /// A Lattice bitstream, byte by byte: the preamble, then commands with their operands. Checks the part number and
    /// every checksum of the data frames (also of compressed ones, whose length follows from the code), the user code and the
    /// block memories. A command that is not known here ends the checks; the end is then found by its pattern.
    /// </summary>
    public class LatticeBitstream
    {
        /// <param name="frameBytes">the length of a data frame; 0 if it is not known</param>
        /// <param name="mirrored">the commands have their lowest bit first, as in the files of the ECP3</param>
        public LatticeBitstream(uint idcode, int frameBytes, bool mirrored)
        {
            this.idcode = idcode;
            this.frameBytes = frameBytes;
            this.mirrored = mirrored;
            Restart();
        }

        public bool Synchronized { get; private set; }
        /// <summary>The command that starts the design came and nothing was wrong.</summary>
        public bool Complete { get; private set; }
        public string Problem { get; private set; } = "";
        /// <summary>The code in the status register: 1 wrong part, 2 command, 3 checksum, 4 no preamble.</summary>
        public int Error { get; private set; }
        /// <summary>The code of the bitstream before this one.</summary>
        public int Before { get; private set; }
        public uint UserCode { get; private set; }
        /// <summary>The address in the SPI flash where the chip is to go on; -1 if none.</summary>
        public long Jump { get; private set; }
        public bool Over => Complete || Problem != "" || Jump >= 0;
        public int Length => data.Count;
        /// <summary>From the preamble on.</summary>
        public byte[] Data => data.ToArray();

        public void Restart()
        {
            if(Synchronized || Error != 0)
            {
                Before = Error;
            }
            data.Clear();
            Synchronized = Complete = false;
            Problem = "";
            Error = 0;
            UserCode = 0;
            Jump = -1;
            crc = 0;
            steps = Steps().GetEnumerator();
            steps.MoveNext();
        }

        public void Feed(byte value)
        {
            data.Add(value);
            input = value;
            if(Problem == "" && !Complete)
            {
                steps.MoveNext();
            }
        }

        /// <summary>The data are over.</summary>
        public void Miss()
        {
            Fail(Synchronized ? 5 : 4, Synchronized ? "the data end before the command that starts the design" : "there is no bitstream in the flash");
        }

        public static byte Mirror(byte value)
        {
            return (byte)((value * 0x0202020202UL & 0x010884422010UL) % 1023);
        }

        /// <summary>The way through the bitstream; each step takes the next byte in <c>input</c>.</summary>
        private IEnumerable<bool> Steps()
        {
            uint word = 0;
            while(true)
            {
                yield return true;
                word = word << 8 | input;
                if(word == 0xFFFFBDB3)
                {
                    break;
                }
                if(word == 0xFFFFBFB3 || word == 0xFFFFBEB3)
                {
                    Fail(4, "the bitstream is encrypted and the chip has no key");
                }
                if(data.Count > 4096)
                {
                    data.RemoveRange(0, 4092);
                }
            }
            data.Clear();
            data.AddRange(new byte[] { 0xFF, 0xFF, 0xBD, 0xB3 });
            Synchronized = true;
            while(true)
            {
                yield return true;
                var command = mirrored ? Mirror(input) : input;
                if(command == 0xFF)
                {
                    continue;                                                          // not part of the checksum
                }
                Sum(input);
                if(!operands.TryGetValue(command, out var length))
                {
                    break;
                }
                var first = 0;
                var count = 0;
                for(var i = 0; i < 3; i++)
                {
                    yield return true;
                    Sum(input);
                    first = i == 0 ? input : first;
                    count = (count << 8 | input) & 0xFFFF;
                }
                ulong operand = 0;
                for(var i = 0; i < length; i++)
                {
                    yield return true;
                    Sum(input);
                    operand = operand << 8 | (mirrored ? Mirror(input) : input);
                }
                var check = (first & 0x80) != 0;
                switch(command)
                {
                case 0x3B:
                    crc = 0;
                    break;
                case 0xE2:
                    var id = (uint)operand;
                    if(mirrored)                                                       // the whole number has its lowest bit first
                    {
                        id = id >> 24 | id >> 8 & 0xFF00 | id << 8 & 0xFF0000 | id << 24;
                    }
                    if(id != idcode)
                    {
                        Fail(1, $"the file is for another part (IDCODE 0x{id:X8}, this one has 0x{idcode:X8})");
                    }
                    break;
                case 0xC2:
                    UserCode = (uint)operand;
                    break;
                case 0x7E:
                    Jump = (long)(operand & 0xFFFFFF);
                    break;
                case 0x5E:
                    Complete = true;
                    break;
                case 0xB2: case 0x72:                                                  // block memory: 72 bits, Nexus 40 bits at a time
                    for(var i = (command == 0xB2 ? 9 : 5) * count; i > 0; i--)
                    {
                        yield return true;
                        Sum(input);
                    }
                    break;
                case 0x82: case 0xB8:
                    if(frameBytes == 0)
                    {
                        goto unknown;
                    }
                    check &= (first & 0x40) != 0;
                    for(var frame = 0; frame < count; frame++)
                    {
                        if(command == 0x82)
                        {
                            for(var i = 0; i < frameBytes; i++)
                            {
                                yield return true;
                                Sum(input);
                            }
                        }
                        else
                        {
                            // 0: a zero; 10 and four bits: one bit set or a byte of the dictionary; 11 and the byte itself
                            int code = 0, bits = 0;
                            for(var left = (frameBytes + 7) / 8 * 8; left > 0;)
                            {
                                yield return true;
                                Sum(input);
                                for(var i = 7; i >= 0 && left > 0; i--)
                                {
                                    code = code << 1 | input >> i & 1;
                                    bits++;
                                    if(bits == 1 && code == 0 || bits == 6 && code >> 4 == 2 || bits == 10)
                                    {
                                        code = bits = 0;
                                        left--;
                                    }
                                }
                            }
                        }
                        if((first & 0xC0) == 0x80)                                     // a checksum after each frame
                        {
                            var sum = crc;
                            yield return true;
                            var high = input;
                            yield return true;
                            Check(sum, high << 8 | input);
                        }
                        for(var i = first & 15; i > 0; i--)
                        {
                            yield return true;
                            Sum(input);
                        }
                    }
                    break;
                }
                if(check)
                {
                    var sum = crc;
                    yield return true;
                    var high = input;
                    yield return true;
                    Check(sum, high << 8 | input);
                }
            }
        unknown:
            ulong last = 0;
            while(true)
            {
                yield return true;
                last = last << 8 | (mirrored ? Mirror(input) : input);
                if((last & 0xFFFFFFFFFFFF) == 0x5E000000FFFF)
                {
                    Complete = true;
                }
            }
        }

        private void Check(int own, int given)
        {
            crc = 0;
            if(own != given)
            {
                Fail(3, "the checksum is wrong");
            }
        }

        private void Fail(int code, string problem)
        {
            if(Problem == "")
            {
                Error = code;
                Problem = problem;
                Complete = false;
            }
        }

        private void Sum(byte value)
        {
            crc = (crc << 8 ^ table[crc >> 8 ^ value]) & 0xFFFF;
        }

        private static int[] MakeTable()
        {
            var entries = new int[256];
            for(var i = 0; i < 256; i++)
            {
                var value = i << 8;
                for(var bit = 0; bit < 8; bit++)
                {
                    value = (value & 0x8000) != 0 ? value << 1 ^ 0x8005 : value << 1;
                }
                entries[i] = value & 0xFFFF;
            }
            return entries;
        }

        private readonly uint idcode;
        private readonly int frameBytes;
        private readonly bool mirrored;
        private readonly List<byte> data = new List<byte>();
        private IEnumerator<bool> steps;
        private byte input;
        private int crc;

        private static readonly int[] table = MakeTable();

        /// <summary>The commands and how many bytes follow the three of their own.</summary>
        private static readonly Dictionary<int, int> operands = new Dictionary<int, int>
        {
            { 0x3B, 0 }, { 0xE2, 4 }, { 0x22, 4 }, { 0x46, 0 }, { 0xB4, 4 }, { 0x02, 8 }, { 0x82, 0 }, { 0xB8, 0 }, { 0xC2, 4 }, { 0xCE, 0 },
            { 0xA2, 4 }, { 0xF6, 4 }, { 0xB2, 0 }, { 0x72, 0 }, { 0x56, 0 }, { 0x79, 0 }, { 0x7E, 4 }, { 0x5E, 0 },
        };
    }

    /// <summary>
    /// The pins of the SPI flash for a chip that passes levels: what the flash puts out can be read before the clock, as
    /// SPI mode 0 wants it.
    /// </summary>
    public class FlashPins
    {
        public FlashPins(JtagDevice device)
        {
            this.device = device;
        }

        /// <summary>The bits of a scan go straight to the flash and its answer comes back with the same clock.</summary>
        public DataRegister Register => new Direct(this);

        /// <summary>The level at the flash's output now.</summary>
        public bool Level
        {
            get
            {
                if(!selected || !device.HasFlash)
                {
                    return true;                                                       // the line is pulled up
                }
                if(count == 0)
                {
                    incoming = (device.Children.First().Peripheral as ISPIPreview)?.Preview() ?? 0xFF;
                }
                return (incoming & 0x80 >> count) != 0;
            }
        }

        public void Select()
        {
            device.Spi.Select();
            selected = true;
            count = 0;
        }

        public void Clock(bool output)
        {
            var _ = Level;
            device.Spi.Bit(output);
            count = count + 1 & 7;
        }

        public void Release()
        {
            device.Spi.Release();
            selected = false;
        }

        private readonly JtagDevice device;
        private bool selected;
        private int count;
        private byte incoming;

        private class Direct : DataRegister
        {
            public Direct(FlashPins pins)
            {
                this.pins = pins;
            }

            public override bool Out => pins.Level;

            public override void Capture() => pins.Select();

            public override void Shift(bool bit) => pins.Clock(bit);

            public override void Update() => pins.Release();

            private readonly FlashPins pins;
        }
    }
}
