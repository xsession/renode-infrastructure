//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Parts.Jtag
{
    /// <summary>
    /// Altera (Intel) chips from the MAX II and Cyclone II to the Agilex. PROGRAM takes the raw binary file,
    /// CHECK_STATUS shows CONF_DONE in the boundary scan register, STARTUP starts the design, PULSE_NCONFIG clears the
    /// chip and lets it configure itself from its flash. A bridge design serves the flash on USER1 (the command) and
    /// USER0 (the data), as Altera's virtual JTAG does. The SoC parts have the debug port of their processors between
    /// the port of the logic and TDO.
    /// <list type="bullet">
    /// <item>Checked as the chip does: the start and the header checksum of Cyclone III, IV, 10 LP, V and Stratix V files,
    /// and every frame's checksum where the size of the frames is known (EP4CE6/10, 15, 22, 55, 115 and their Cyclone
    /// III and 10 LP twins, not compressed). A file with the size of another known chip is refused. For Cyclone II and
    /// IV GX, MAX 10, Arria 10 and the rest, any data are taken: their format is not public.</item>
    /// <item>Where CONF_DONE is in the boundary scan register is known for most parts; for the others every bit of it
    /// shows CONF_DONE. The pins are not in it.</item>
    /// <item>MAX 10 and MAX II have their flash inside, <see cref="AlteraFlash"/>; the Agilex has a processor that loads
    /// it, <see cref="AgilexLoader"/>.</item>
    /// </list>
    /// </summary>
    public class AlteraFpga : JtagFamily
    {
        public static readonly string[] Families = { "altera" };

        public AlteraFpga(JtagDevice device, uint idcode) : base(device, idcode)
        {
            family = device.Part.Family.ToLowerInvariant();
            die = Die.All.FirstOrDefault(d => d.IdCode == (idcode & 0x0FFFFFFF));
            format = family.StartsWith("cyclone iii") ? 1 : family.StartsWith("cyclone v") || family.StartsWith("stratix v") ? 5 : 0;
            if(family == "max 10" || family == "max ii")
            {
                flash = new AlteraFlash(device, idcode & 0x0FFFFFFF);
            }
            if(family.StartsWith("agilex"))
            {
                loader = new AgilexLoader(device, idcode);
            }
            if(family.EndsWith(" soc"))
            {
                processor = new JtagTap(4, 0x4BA00477u);
            }
        }

        public override IEnumerable<JtagTap> Taps => processor != null ? new[] { this, processor } : new JtagTap[] { this };

        public override byte[] Cells => flash?.Cells;

        public override void PowerOn()
        {
            Device.Clear();
            flash?.Boot();
            Boot();
        }

        public override string Describe() => $"{(Device.Configured ? "configured" : "empty")}, CONF_DONE {(done || Device.Configured ? 1 : 0)}"
            + (flash == null ? "" : ", " + flash.Describe());

        protected override ulong IrStatus => 0x155;

        public override void Reset()
        {
            base.Reset();
            started = false;
            loader?.Leave();
        }

        protected override void Instruction(ulong code)
        {
            started = false;
            if(loader != null && loader.Instruction(code, Select))
            {
                return;
            }
            if(flash != null && flash.Instruction(code, Select))
            {
                return;
            }
            switch(code)
            {
            case 0x001:                                                                // PULSE_NCONFIG
                Device.Clear();
                done = false;
                flash?.Boot();
                Boot();
                break;
            case 0x002 when family != "max ii":                                        // PROGRAM
                Device.Clear();
                Device.Problem = "";
                done = false;
                data.Clear();
                bits = value = ones = 0;
                Select(new BitRegister(Take, end: Check));
                break;
            case 0x003:                                                                // STARTUP
                Check();
                started = done;
                break;
            case 0x004:                                                                // CHECK_STATUS
                Check();
                Select(BoundaryScan());
                break;
            case 0x006:
                Select(new ShiftRegister(32, IdCode));
                break;
            case 0x007:
                Select(new ShiftRegister(32, 0xFFFFFFFF));
                break;
            case 0x00C when Device.Bridge != "":                                       // USER0: the data of the virtual JTAG
                var bridge = new AlteraBridge(Device.Spi, virtualInstruction);
                Select(new BitRegister(bridge.Exchange, bridge.Start, Device.Spi.Release));
                break;
            case 0x00E when Device.Bridge != "":                                       // USER1: its instruction
                Select(new ShiftRegister(14, 0, value => virtualInstruction = value));
                break;
            }
        }

        /// <summary>The design starts with the clocks that follow STARTUP.</summary>
        public override void Idle()
        {
            if(started)
            {
                started = done = false;
                Device.Configure(data.ToArray());
                data.Clear();
            }
        }

        /// <summary>
        /// The chip finds the start by itself: bits that pass the other chips of the chain may come first, so the bytes begin
        /// with the first 0 (the lowest bit of 6A) after a long row of ones.
        /// </summary>
        private bool Take(bool bit)
        {
            if(!bit && ones >= 32 && data.Count < 1024)
            {
                data.Clear();
                data.AddRange(Enumerable.Repeat((byte)0xFF, ones / 8));
                bits = value = 0;
                ones = int.MinValue;                                                   // found, no second time
            }
            ones = bit && ones >= 0 ? ones + 1 : Math.Min(ones, 0);
            value |= bit ? 1 << bits : 0;
            if(++bits == 8)
            {
                data.Add((byte)value);
                bits = value = 0;
            }
            return bit;
        }

        private void Check()
        {
            if(done || data.Count == 0)
            {
                return;
            }
            var bytes = data.ToArray();
            var problem = Problem(bytes);
            if(problem == "")
            {
                done = true;
                return;
            }
            data.Clear();
            Device.Refuse(problem);
        }

        private DataRegister BoundaryScan()
        {
            var ready = done || Device.Configured;
            if(!scans.TryGetValue(IdCode & 0x0FFFFFFF, out var scan))
            {
                return new BitRegister(_ => ready, () => { });
            }
            var bits = new byte[(scan[0] + 7) / 8];
            if(scan[1] >= 0 && ready)
            {
                bits[scan[1] / 8] = (byte)(1 << scan[1] % 8);
            }
            return new ShiftRegister(scan[0], () => bits);
        }

        private void Boot()
        {
            if(flash != null || loader != null || !Device.HasFlash)
            {
                return;
            }
            // the chip takes the highest bit of a flash byte first, a raw binary file has the first bit lowest
            const int piece = 1 << 16;
            var bytes = new List<byte>();
            var used = 0;
            for(long at = 0; at < 128L << 20 && at - used < 1 << 20; at += piece)
            {
                foreach(var value in Device.Spi.Read(at, piece))
                {
                    bytes.Add(Reverse(value));
                    used = value != 0xFF ? bytes.Count : used;
                }
            }
            if(used == 0)
            {
                return;                                                                // an empty flash
            }
            var image = bytes.Take(die != null && used > die.End ? die.End : used).ToArray();
            var problem = Problem(image);
            if(problem != "")
            {
                Device.Refuse(problem + ", in the flash");
                return;
            }
            Device.Configure(image);
        }

        /// <summary>What a chip finds wrong with the data, as far as their format is known.</summary>
        private string Problem(byte[] bytes)
        {
            if(format == 0)
            {
                return "";
            }
            var at = 0;
            while(at < bytes.Length && bytes[at] == 0xFF)
            {
                at++;
            }
            var preamble = format == 1 ? 1 : 4;
            var header = format == 1 ? 42 : 164;
            if(at + preamble + header > bytes.Length || bytes.Skip(at).Take(preamble).Any(b => b != 0x6A))
            {
                return "the data have no start of a configuration";
            }
            if(Sum(bytes, at + preamble, header) != 0)
            {
                return "the checksum of the header is wrong";
            }
            var end = bytes.Length;
            while(bytes[end - 1] == 0xFF)
            {
                end--;
            }
            if(die == null || die.End != end)
            {
                // dies of the 28 nm families that are not in the list may have the same size as one that is
                var other = die == null && format == 5 ? null : Die.All.FirstOrDefault(d => d.End == end);
                return other == null ? "" : $"the file is for another part (it has the size for the {other.Name})";
            }
            if(die.Frame == 0)
            {
                return "";
            }
            for(var frame = die.End - die.Frames * die.Frame; frame < end; frame += die.Frame)
            {
                if(Sum(bytes, frame + 1, die.Frame - 1) != 0)
                {
                    return $"the checksum of the frame at 0x{frame:X} is wrong";
                }
            }
            return "";
        }

        /// <summary>CRC-16; over data with their checksum behind them it gives 0.</summary>
        private static int Sum(byte[] bytes, int from, int length)
        {
            var sum = 0xFFFF;
            for(var i = from; i < from + length; i++)
            {
                sum ^= bytes[i];
                for(var bit = 0; bit < 8; bit++)
                {
                    sum = (sum & 1) != 0 ? sum >> 1 ^ 0xA001 : sum >> 1;
                }
            }
            return sum;
        }

        public static byte Reverse(byte value)
        {
            var turned = 0;
            for(var i = 0; i < 8; i++)
            {
                turned = turned << 1 | value >> i & 1;
            }
            return (byte)turned;
        }

        private readonly string family;
        private readonly int format;                                                   // 1: Cyclone III to 10 LP, 5: 28 nm
        private readonly Die die;
        private readonly AlteraFlash flash;
        private int bits, value, ones;
        private readonly AgilexLoader loader;
        private readonly JtagTap processor;
        private readonly List<byte> data = new List<byte>();
        private bool done, started;
        private ulong virtualInstruction;

        /// <summary>Length of the boundary scan register and the place of CONF_DONE in it (-1: not known).</summary>
        private static readonly Dictionary<uint, int[]> scans = new Dictionary<uint, int[]>
        {
            { 0x020F10DD, new[] { 603, 226 } }, { 0x020F20DD, new[] { 1080, 409 } }, { 0x020F30DD, new[] { 732, 286 } },
            { 0x020F40DD, new[] { 1632, 604 } }, { 0x020F50DD, new[] { 1164, 442 } }, { 0x020F60DD, new[] { 1314, 502 } },
            { 0x020F70DD, new[] { 1620, 613 } }, { 0x028040DD, new[] { 1495, 1438 } },
            { 0x02B150DD, new[] { 864, 163 } }, { 0x02B050DD, new[] { 864, 163 } }, { 0x02D020DD, new[] { 1485, 19 } },
            { 0x02B030DD, new[] { 1488, 19 } }, { 0x02B130DD, new[] { 1488, 19 } }, { 0x02B220DD, new[] { 1104, 19 } },
            { 0x02B020DD, new[] { 1104, 19 } }, { 0x02B120DD, new[] { 1104, 19 } }, { 0x02B010DD, new[] { 720, 19 } },
        };

        /// <summary>The files of one chip, not compressed: where the last frame ends, how long and how many the frames are.</summary>
        private class Die
        {
            public uint IdCode;
            public string Name;
            public int End, Frame, Frames;

            public static readonly Die[] All =
            {
                new Die { IdCode = 0x020F10DD, Name = "EP4CE6 or EP4CE10", End = 367952, Frame = 210, Frames = 1727 },
                new Die { IdCode = 0x020F20DD, Name = "EP4CE15", End = 510797, Frame = 255, Frames = 1966 },
                new Die { IdCode = 0x020F30DD, Name = "EP4CE22", End = 718510, Frame = 298, Frames = 2386 },
                new Die { IdCode = 0x020F50DD, Name = "EP4CE55", End = 1861136, Frame = 464, Frames = 3990 },
                new Die { IdCode = 0x020F70DD, Name = "EP4CE115", End = 3571403, Frame = 639, Frames = 5568 },
                new Die { IdCode = 0x02B150DD, Name = "5CEA2", End = 0x282A50 },
                new Die { IdCode = 0x02B050DD, Name = "5CEA4", End = 0x282A50 },
                new Die { IdCode = 0x02B220DD, Name = "5CEA5", End = 0x40C390 },
                new Die { IdCode = 0x02B140DD, Name = "5CEA9", End = 0xC434D0 },
                new Die { IdCode = 0x029070DD, Name = "5SGSD5", End = 0x197C868 },
            };
        }
    }

    /// <summary>
    /// The bridge design of openFPGALoader for Altera chips: the byte in the virtual instruction goes to the flash first,
    /// the highest bit in bit 0, then the bits at TDI, eight clocks late; the answer of the flash comes one clock later.
    /// Bit 12 of the virtual instruction addresses the bridge; anything else is for the hub, which gives no answer here.
    /// </summary>
    public class AlteraBridge
    {
        public AlteraBridge(SpiPins spi, ulong instruction)
        {
            this.spi = spi;
            command = (int)(instruction & 0xFF);
            addressed = (instruction & 0x3F00) == 0x1000;
        }

        public void Start()
        {
            line = command;
            if(addressed)
            {
                spi.Select();
            }
        }

        public bool Exchange(bool bit)
        {
            var output = (line & 1) != 0;
            line = line >> 1 | (bit ? 0x80 : 0);
            return addressed && spi.Bit(output);
        }

        private readonly SpiPins spi;
        private readonly int command;
        private readonly bool addressed;
        private int line;
    }

    /// <summary>
    /// The flash inside the MAX 10 (words of 32 bits) and the MAX II (16 bits) with the instructions of IEEE 1532:
    /// nothing works before ISC_ENABLE, programming only clears bits, the address moves on with every word, and
    /// ISC_DISABLE lets the chip load itself again.
    /// MAX 10: the settings (DSM), then the user flash UFM1 and UFM0, then the images CFM2, CFM1 and CFM0; the chip starts
    /// when the two marks are in the settings and CFM0 is not blank. <c>Configuration</c> is then the whole of CFM2 to
    /// CFM0: which images a design uses is in settings that are not public. The sizes for the 10M08, 16 and 25 are those
    /// of openFPGALoader; the others follow the data sheet's sizes, where the marks are is not known for them and CFM0
    /// alone counts. The device's identification words cannot be read.
    /// MAX II: the configuration at 0, the two sectors of user flash at 0x1000 and 0x1100, an address of 13 bits; this is
    /// the EPM240 and is taken for the EPM2210 too, whose flash is bigger. The words of the silicon identification are
    /// not there.
    /// </summary>
    public class AlteraFlash
    {
        public AlteraFlash(JtagDevice device, uint idcode)
        {
            this.device = device;
            small = device.Part.Family.ToLowerInvariant() == "max ii";
            if(small)
            {
                words = new uint[0x1200];
                sectors = new[] { 0, 0x1000, 0x1100, 0x1200 };
            }
            else
            {
                int[] sizes;
                switch(idcode)                                                         // DSM, UFM1, UFM0, CFM2, CFM1, CFM0
                {
                case 0x031810DD: sizes = new[] { 512, 1536, 1536, 0, 0, 17408 }; break;
                case 0x031820DD: sizes = new[] { 512, 4096, 4096, 20992, 14848, 35840 }; marks = new[] { 0x09, 0x0B }; break;
                case 0x031840DD: sizes = new[] { 1024, 4096, 4096, 53248, 40960, 94208 }; marks = new[] { 0x15, 0x15 }; break;
                case 0x031830DD: case 0x031030DD: sizes = new[] { 1024, 4096, 4096, 38912, 28672, 67584 }; marks = new[] { 0x11, 0x15 }; break;
                default: sizes = new[] { 2048, 8192, 8192, 98304, 73728, 172032 }; break;
                }
                sectors = new int[sizes.Length + 1];
                for(var i = 0; i < sizes.Length; i++)
                {
                    sectors[i + 1] = sectors[i] + sizes[i];
                }
                words = new uint[sectors[sizes.Length]];
            }
            width = small ? 2 : 4;
            blank = small ? 0xFFFF : 0xFFFFFFFF;
            Erase(0, words.Length);
        }

        public byte[] Cells => Bytes(0, words.Length);

        public string Describe() => $"flash {(Blank(0, words.Length) ? "blank" : "written")}{(enabled ? ", in programming mode" : "")}";

        public bool Instruction(ulong code, Action<DataRegister> select)
        {
            if(code == 0x2CC)
            {
                enabled = true;
                return true;
            }
            if(code == 0x201)
            {
                if(enabled)
                {
                    enabled = false;
                    device.Clear();
                    Boot();
                }
                return true;
            }
            var bits = small ? 13 : 23;
            switch(enabled ? code : 0)
            {
            case 0x203:
                select(new ShiftRegister(bits, 0, value =>
                {
                    address = 0;
                    for(var i = 0; i < bits; i++)
                    {
                        address = address << 1 | (int)(value >> i & 1);                // the highest bit comes first
                    }
                }));
                return true;
            case 0x205:
                select(new ShiftRegister(8 * width, () => address < words.Length ? words[address++] : blank));
                return true;
            case 0x2F4: case 0x3F4:                                                    // the second one is for the settings
                var limit = code == 0x3F4 ? small ? 0 : sectors[1] : words.Length;
                select(new ShiftRegister(8 * width, blank, value =>
                {
                    if(address < limit)
                    {
                        words[address++] &= (uint)value;
                    }
                }));
                return true;
            case 0x2F2:
                var sector = !small ? address >> 20 : address < 0x1000 ? 0 : (address >> 8 & 0xF) + 1;
                if(sector + 1 < sectors.Length && (small || sector > 0))
                {
                    Erase(sectors[sector], sectors[sector + 1]);
                }
                return true;
            case 0x3F2 when !small:                                                    // DSM_CLEAR: all of it
                Erase(0, words.Length);
                return true;
            case 0x307 when !small:                                                    // DSM_VERIFY: the settings can be read
                select(new ShiftRegister(1, 1));
                return true;
            }
            return false;
        }

        /// <summary>The chip loads itself from its flash.</summary>
        public void Boot()
        {
            if(enabled)
            {
                return;
            }
            if(small)
            {
                if(!Blank(0, 0x1000))
                {
                    device.Configure(Bytes(0, 0x1000));
                }
                return;
            }
            if(Blank(sectors[5], sectors[6]))
            {
                return;
            }
            if(marks != null && marks.Any(m => words[m] != Mark))
            {
                device.Refuse("the flash is written but not marked as complete");
                return;
            }
            device.Configure(Bytes(sectors[3], sectors[6]));
        }

        private void Erase(int from, int to)
        {
            for(var i = from; i < to; i++)
            {
                words[i] = blank;
            }
        }

        private bool Blank(int from, int to)
        {
            for(var i = from; i < to; i++)
            {
                if(words[i] != blank)
                {
                    return false;
                }
            }
            return true;
        }

        private byte[] Bytes(int from, int to)
        {
            var bytes = new byte[(to - from) * width];
            for(var i = 0; i < bytes.Length; i++)
            {
                bytes[i] = (byte)(words[from + i / width] >> 8 * (i % width));
            }
            return bytes;
        }

        private readonly JtagDevice device;
        private readonly bool small;
        private readonly int width;
        private readonly uint blank;
        private readonly uint[] words;
        private readonly int[] sectors, marks;
        private int address;
        private bool enabled;

        private const uint Mark = 0x6C48A50F;
    }

    /// <summary>
    /// The secure device manager of the Agilex, the processor that loads the chip. Words of 34 bits go to it (instruction
    /// 0x201) and come back (0x202): 32 bits with a flag for the first and the last word of a message; for an answer bit 0
    /// is "a word is there" and bit 1 "the last one". Of its commands it knows NOOP, SYNC, CONFIG_STATUS, GET_IDCODE and
    /// the one that opens the configuration over JTAG. The data come in packets (instruction 0x002); instruction 0x208
    /// tells how many bytes arrived. The format of the data is not public, so any data are taken, and the design starts
    /// when the tool asks for the status after the last packet or leaves.
    /// </summary>
    public class AgilexLoader
    {
        public AgilexLoader(JtagDevice device, uint idcode)
        {
            this.device = device;
            this.idcode = idcode;
        }

        public bool Instruction(ulong code, Action<DataRegister> select)
        {
            switch(code)
            {
            case 0x002:
                if(!open)
                {
                    failed = true;
                }
                prefix = 0;
                count = 0;
                select(new StreamRegister(Packet, highFirst: false, end: () => data.RemoveRange(data.Count & ~3, data.Count & 3)));
                return true;
            case 0x201:
                select(new ShiftRegister(34, 0, Word));
                return true;
            case 0x202:
                select(new ShiftRegister(34, () => answers.Count > 0 ? answers.Dequeue() : 0));
                return true;
            case 0x208:
                select(new ShiftRegister(34, () => (ulong)(uint)data.Count | (failed ? 2u : 0u), value =>
                {
                    if((value & 4) != 0)
                    {
                        data.Clear();
                        failed = false;
                    }
                }));
                return true;
            case 0x3FF:
                Leave();
                return false;
            }
            return false;
        }

        public void Leave()
        {
            if(open && data.Count > 0 && !failed)
            {
                open = false;
                device.Configure(data.ToArray());
                data.Clear();
            }
        }

        private void Packet(byte value)
        {
            if(count < 8)
            {
                prefix |= (ulong)value << 8 * count++;
                if(count == 8 && prefix != 0xA17E2A00_FFFFFFFFUL)
                {
                    failed = true;
                }
            }
            else if(!failed)
            {
                data.Add(value);
            }
        }

        private void Word(ulong value)
        {
            var flags = value >> 32;
            if(flags == 0)
            {
                return;                                                                // an idle word
            }
            message.Add((uint)value);
            if((flags & 2) != 0)
            {
                Command();
                message.Clear();
            }
        }

        private void Command()
        {
            var id = message[0] & 0xFF000000;
            switch(message[0] & 0x7FF)
            {
            case 0:
                Answer(id);
                break;
            case 1:                                                                    // SYNC: the word comes back
                Answer(id, message.Skip(1).ToArray());
                break;
            case 4:                                                                    // CONFIG_STATUS
                Leave();
                Answer(id, open ? 0x10000000u : 0, 0, device.Configured ? 0xC0000000u : 0x40000000u, device.Configured ? 3u : 0, 0, 0);
                break;
            case 5:                                                                    // configuration over JTAG
                device.Clear();
                device.Problem = "";
                data.Clear();
                open = true;
                failed = false;
                Answer(id);
                break;
            case 0x10:
                Answer(id, idcode);
                break;
            default:
                device.Log(LogLevel.Warning, "{0}: the device manager has no command {1} here", device.Name, message[0] & 0x7FF);
                Answer(id | 1);                                                        // not a valid command
                break;
            }
        }

        private void Answer(uint header, params uint[] arguments)
        {
            var all = new[] { header | (uint)arguments.Length << 12 }.Concat(arguments).ToArray();
            for(var i = 0; i < all.Length; i++)
            {
                answers.Enqueue((ulong)all[i] << 2 | 1UL | (i == all.Length - 1 ? 2UL : 0));
            }
        }

        private readonly JtagDevice device;
        private readonly uint idcode;
        private readonly List<uint> message = new List<uint>();
        private readonly Queue<ulong> answers = new Queue<ulong>();
        private readonly List<byte> data = new List<byte>();
        private ulong prefix;
        private int count;
        private bool open, failed;
    }
}
