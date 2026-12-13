//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace Antmicro.Renode.Peripherals.Parts.Jtag
{
    /// <summary>
    /// Xilinx FPGAs from the Virtex-4 and Spartan-3 to UltraScale+: JPROGRAM clears the chip, CFG_IN takes the
    /// configuration packets (<see cref="XilinxPackets"/> checks the part number in them and the checksum), JSTART starts
    /// the design, CFG_OUT reads the configuration registers. When nothing follows JPROGRAM the chip configures itself from its
    /// flash. A bridge design serves the flash on USER1 and its version on USER4. The voltage and temperature monitor
    /// (XADC) gives room temperature and nominal supplies. Zynq has the debug port of its processors beside it; Zynq
    /// UltraScale+ shows only its processing system until the tool opens the other ports.
    /// </summary>
    public class XilinxFpga : JtagFamily
    {
        public static readonly string[] Families = { "xilinx" };

        public XilinxFpga(JtagDevice device, uint idcode) : base(device, idcode)
        {
            var family = device.Part.Family.ToLowerInvariant();
            spartan6 = family == "spartan6";
            opcodes = Opcodes(family, device.Part);
            packets = new XilinxPackets(spartan6 ? 16 : 32, spartan6 || family.StartsWith("spartan3") ? 0x0E : 0x0C, idcode,
                checksum: !spartan6 && !family.StartsWith("spartan3") && family != "virtex4",
                trailer: spartan6 ? 2u : family.StartsWith("spartan3") ? 1u : 0);
            raw = family == "spartanusp";                                              // PDI: no packets of this kind
            if(family.StartsWith("zynq"))
            {
                processor = new JtagTap(4, family == "zynq" ? 0x4BA00477u : 0x5BA00477u);
            }
            if(family.StartsWith("zynqmp"))
            {
                var number = device.Part.Names[0];
                var system = JtagParts.All.First(p => p.Family == "zynqmp_cfgn" && p.Names[0] == number);
                locked = true;
                control = new PowerOnPort(this, 12, 0xFFFFFFFE);
                systemPort = new JtagTap(4, system.IdCode);
            }
        }

        public override IEnumerable<JtagTap> Taps => locked ? new[] { control, systemPort }
            : processor != null ? new[] { this, processor } : new JtagTap[] { this };

        public override void PowerOn()
        {
            locked = control != null;
            Device.Clear();
            if(Device.HasFlash || BpiFlash.Of(Device) != null)
            {
                Boot();
            }
        }

        public override string Describe() => $"{(Device.Configured ? "configured" : "empty")}, status 0x{Status:X8}";

        protected override ulong IrStatus => 1UL | (Device.Configured ? 0x24UL : 0) | (enabled ? 8UL : 0) | 0x10UL;

        protected override void Instruction(ulong code)
        {
            opcodes.TryGetValue(code, out var name);
            if(name != "BYPASS" && name != "JSTART" && name != "ISC_DISABLE")
            {
                clocks = 0;
            }
            switch(name)
            {
            case "IDCODE":
                Select(new ShiftRegister(32, IdCode));
                break;
            case "USERCODE":
                Select(new ShiftRegister(32, 0xFFFFFFFF));
                break;
            case "JPROGRAM":
                Device.Clear();
                Device.Problem = "";
                packets.Restart();
                cleared = true;
                break;
            case "CFG_IN":
                Select(new BitRegister(bit =>
                {
                    packets.Bit(bit);
                    return true;
                }, () => { cleared &= Device.Configured; packets.Align(); }));
                break;
            case "CFG_OUT":
                Select(new ShiftRegister(32, () => Reverse(ReadRegister(packets.Wanted))));
                break;
            case "JSTART":
                Start();
                break;
            case "ISC_ENABLE":
                enabled = true;
                break;
            case "ISC_DISABLE":
                enabled = false;
                break;
            case "STATUS":                                                             // Spartan UltraScale+
                Start();
                Select(new ShiftRegister(48, () => Device.Configured ? 1UL << 34 : 0));
                break;
            case "USER1": case "USER2": case "USER3":
                if(Device.Bridge.StartsWith("bpiOverJtag") && name == "USER1")
                {
                    var parallel = BpiFlash.Of(Device);
                    Select(parallel == null ? null : new BpiBridge(parallel));
                }
                else if(Device.Bridge != "" && name == "USER1")
                {
                    bridge = bridge ?? new XilinxBridge(Device);
                    Select(bridge.Register);
                }
                break;
            case "USER4":
                if(Device.Bridge != "")
                {
                    Select(new XilinxBridge(Device).VersionRegister);
                }
                break;
            case "FUSE_DNA":
                Select(new ShiftRegister(64, () => ReverseAll(0x0054_3210_89AB_CDEFUL)));
                break;
            case "XADC_DRP":
                Select(new ShiftRegister(32, () => monitorAnswer, Monitor));
                break;
            }
        }

        /// <summary>The chip looks for a design in its flash when it was cleared and no tool sends one.</summary>
        public override void Idle()
        {
            if(cleared && ++clocks > 121000)          // 20 ms at 6 MHz
            {
                cleared = false;
                if(Device.HasFlash || BpiFlash.Of(Device) != null)
                {
                    Boot();
                }
            }
        }

        private void Start()
        {
            if(Device.Configured)
            {
                return;
            }
            var data = packets.Data;
            if(raw ? data.Length > 0 : packets.Complete)
            {
                Device.Configure(data);
            }
            else if(data.Length > 0)
            {
                Device.Refuse(packets.Problem == "" ? "the data end before the start-up command" : packets.Problem);
            }
        }

        private void Boot()
        {
            const int piece = 1 << 16;
            packets.Restart();
            for(long at = 0; at < 128L << 20 && packets.Problem == "" && !packets.Finished; at += piece)
            {
                foreach(var value in BpiFlash.Of(Device)?.ReadConfiguration(at, piece) ?? Device.Spi.Read(at, piece))
                {
                    packets.Feed(value);
                }
                if(at >= 1 << 20 && !packets.Synchronized)
                {
                    break;                                                             // an empty flash
                }
            }
            if(packets.Synchronized || packets.Finished)
            {
                Start();
            }
            if(!Device.Configured)
            {
                packets.Restart();
            }
        }

        private uint Status => (Device.Configured ? 0x401079FCu : 0x40101800u)
            | (packets.ChecksumError ? 1u : 0) | (packets.WrongPart ? 1u << 15 : 0);

        private uint ReadRegister(int register)
        {
            switch(register)
            {
            case 0x07: return Status;
            case 0x0C: return IdCode;
            case 0x16: return 1;                                                       // BOOTSTS: valid, no error
            default: return packets.Register(register);
            }
        }

        private void Monitor(ulong command)
        {
            var address = (int)(command >> 16 & 0x3FF);
            switch(command >> 26 & 0xF)
            {
            case 1:
                monitorAnswer = monitor.TryGetValue(address, out var set) ? set : MonitorValue(address);
                break;
            case 2:
                monitor[address] = (uint)(command & 0xFFFF);
                break;
            }
        }

        private static uint MonitorValue(int address)
        {
            switch(address)
            {
            case 0x00: case 0x20: case 0x24: return (uint)((25 + 273.15) * 65536 / 503.975);
            case 0x01: case 0x21: case 0x25: case 0x06: case 0x23: case 0x27: case 0x0D: return 65536 / 3;                    // 1.0 V
            case 0x02: case 0x22: case 0x26: case 0x0E: return (uint)(1.8 * 65536 / 3);
            default: return 0;
            }
        }

        private static Dictionary<ulong, string> Opcodes(string family, JtagPart part)
        {
            var codes = new Dictionary<ulong, string>();
            var mask = part.IrLength >= 64 ? ulong.MaxValue : (1UL << part.IrLength) - 1;
            void Add(params object[] pairs)
            {
                for(var i = 0; i < pairs.Length; i += 2)
                {
                    codes[Convert.ToUInt64(pairs[i]) & mask] = (string)pairs[i + 1];
                }
            }
            if(family == "virtexusp" && part.IrLength > 6)
            {
                if(part.Names[0] == "xcvu19p")
                {
                    Add(0x0A4924, "USER1", 0x0E4924, "USER2", 0x164924, "CFG_IN", 0x124924, "CFG_OUT", 0x224924, "USERCODE", 0x249249, "IDCODE",
                        0x410410, "ISC_ENABLE", 0x2CB2CB, "JPROGRAM", 0x30C30C, "JSTART", 0x34D34D, "JSHUTDOWN", 0x451451, "ISC_PROGRAM",
                        0x596596, "ISC_DISABLE", 0xFFFFFF, "BYPASS");
                }
                else
                {
                    Add(0x02924, "USER1", 0x03924, "USER2", 0x05924, "CFG_IN", 0x04924, "CFG_OUT", 0x08924, "USERCODE", 0x09249, "IDCODE",
                        0x10410, "ISC_ENABLE", 0x0B2CB, "JPROGRAM", 0x0C30C, "JSTART", 0x0D34D, "JSHUTDOWN", 0x11451, "ISC_PROGRAM",
                        0x16596, "ISC_DISABLE", 0x3FFFF, "BYPASS");
                }
                return codes;
            }
            // The bits of the other cores stay one. (openFPGALoader 1.1 sends only eight of the Virtex-6's ten bits.)
            var ones = part.IrLength > 6 && part.IrLength < 16 ? mask & ~0x3FUL : 0;
            foreach(var entry in new Dictionary<ulong, string>
            {
                { 0x02, "USER1" }, { 0x03, "USER2" }, { 0x04, "CFG_OUT" }, { 0x05, "CFG_IN" }, { 0x08, "USERCODE" }, { 0x09, "IDCODE" },
                { 0x0B, "JPROGRAM" }, { 0x0C, "JSTART" }, { 0x0D, "JSHUTDOWN" }, { 0x10, "ISC_ENABLE" }, { 0x11, "ISC_PROGRAM" },
                { 0x16, "ISC_DISABLE" }, { 0x17, "ISC_DISABLE" }, { 0x3F, "BYPASS" },
                { family == "spartan6" ? 0x1AUL : 0x22UL, "USER3" }, { family == "spartan6" ? 0x1BUL : 0x23UL, "USER4" },
            })
            {
                codes[entry.Key | ones] = entry.Value;
            }
            if(family == "spartanusp")
            {
                codes[0x1F] = "STATUS";
            }
            if(!family.StartsWith("spartan") && family != "virtex4" || family == "spartan7")
            {
                codes[0x32] = "FUSE_DNA";
                codes[0x37] = "XADC_DRP";
            }
            return codes;
        }

        private static uint Reverse(uint value) => (uint)(ReverseAll(value) >> 32);

        private static ulong ReverseAll(ulong value)
        {
            ulong turned = 0;
            for(var i = 0; i < 64; i++)
            {
                turned = turned << 1 | value >> i & 1;
            }
            return turned;
        }

        private readonly XilinxPackets packets;
        private readonly Dictionary<ulong, string> opcodes;
        private readonly Dictionary<int, uint> monitor = new Dictionary<int, uint>();
        private readonly bool spartan6, raw;
        private readonly JtagTap processor, control, systemPort;
        private XilinxBridge bridge;
        private bool enabled, cleared, locked;
        private int clocks;
        private uint monitorAnswer;

        /// <summary>Zynq UltraScale+ after power-on: 3 in JTAG_CTRL opens the ports of the logic and the processors.</summary>
        private class PowerOnPort : JtagTap
        {
            public PowerOnPort(XilinxFpga owner, int length, uint idcode) : base(length, idcode)
            {
                this.owner = owner;
            }

            protected override void Instruction(ulong code)
            {
                if(code == 0x824)
                {
                    Select(new ShiftRegister(32, 0, value => owner.locked = (value & 3) != 3));
                }
            }

            private readonly XilinxFpga owner;
        }
    }

    /// <summary>
    /// The design openFPGALoader loads to reach the flash: the bits of USER1 go to the flash, its answer comes back one
    /// clock later. Version 2 waits for a start bit, takes the length (or runs to the end of the scan) and then does the
    /// same, so other chips in the chain do not shift the data.
    /// </summary>
    public class XilinxBridge
    {
        public XilinxBridge(JtagDevice device)
        {
            this.device = device;
        }

        public DataRegister Register => device.BridgeVersion >= 2
            ? new BitRegister(Framed, () => { header = -1; left = 0; }, device.Spi.Release)
            : new BitRegister(device.Spi.Bit, device.Spi.Select, device.Spi.Release);

        public DataRegister VersionRegister
        {
            get
            {
                if(device.BridgeVersion >= 2)                           // from the first 1 on; lowest bit first
                {
                    var answer = Encoding.ASCII.GetBytes("02.00");
                    var n = -7;
                    return new BitRegister(input =>
                    {
                        if(n == -7 && !input)
                        {
                            return false;
                        }
                        var one = n >= 8 * answer.Length || n >= 0 && (answer[n / 8] >> n % 8 & 1) != 0;
                        n++;
                        return one;
                    }, () => n = -7);
                }
                var text = Encoding.ASCII.GetBytes("01.00");
                var at = -8;
                return new BitRegister(_ =>
                {
                    var bit = at >= 0 && at < 8 * text.Length && (text[at / 8] & 0x80 >> at % 8) != 0;
                    at++;
                    return bit;
                }, () => at = -8);
            }
        }

        private bool Framed(bool bit)
        {
            if(header < 0)
            {
                if(bit)
                {
                    header = 0;
                    value = 0;
                }
                return false;
            }
            if(header < 7 || (header < 15 && (value & 3) == 0))        // mode (2 bits), length (5 bits), 8 more in mode 0
            {
                value |= bit ? 1 << header : 0;
                header++;
                if(header == ((value & 3) == 0 ? 15 : 7))
                {
                    var mode = value & 3;
                    left = mode == 2 ? long.MaxValue : 8L * (value >> 2);
                    device.Spi.Select();
                }
                return false;
            }
            if(left == 0)
            {
                return false;
            }
            var answer = device.Spi.Bit(bit);
            if(--left == 0)
            {
                device.Spi.Release();
            }
            return answer;
        }

        private readonly JtagDevice device;
        private int header, value;
        private long left;
    }

    /// <summary>
    /// The configuration packets of Xilinx FPGAs: the synchronization word, then register writes and reads. Keeps what a
    /// chip would: whether the part number is its own, whether the checksum is right, whether the start-up command came.
    /// </summary>
    public class XilinxPackets
    {
        public XilinxPackets(int width, int idRegister, uint idcode, bool checksum, uint trailer)
        {
            this.width = width;
            this.idRegister = idRegister;
            this.idcode = idcode;
            this.checksum = checksum;
            this.trailer = trailer;
            command = width == 16 ? 5 : 4;
            Restart();
        }

        public bool Synchronized { get; private set; }
        /// <summary>The start-up command came and nothing was wrong.</summary>
        public bool Complete => started && Problem == "";
        /// <summary>The data are over: the command to leave the synchronized state came after the start-up command.</summary>
        public bool Finished { get; private set; }
        public bool WrongPart { get; private set; }
        public bool ChecksumError { get; private set; }
        public string Problem { get; private set; }
        /// <summary>The register the last read packet asks for.</summary>
        public int Wanted { get; private set; } = -1;
        public byte[] Data => data.ToArray();

        public uint Register(int number) => registers.TryGetValue(number, out var value) ? value : 0;

        public void Restart()
        {
            data.Clear();
            registers.Clear();
            Synchronized = started = Finished = WrongPart = ChecksumError = false;
            Problem = "";
            word = crc = 0;
            bits = 0;
            left = 0;
            extra = 0;
        }

        public void Feed(byte value)
        {
            for(var bit = 7; bit >= 0; bit--)
            {
                Bit((value >> bit & 1) != 0);
            }
        }

        /// <summary>A new scan begins: bits for other chips in the chain may come first.</summary>
        public void Align()
        {
            if(left == 0 && extra == 0)
            {
                bits = 0;
            }
        }

        /// <summary>One bit. The chip finds the synchronization word at any position and counts its words from there.</summary>
        public void Bit(bool value)
        {
            word = word << 1 | (value ? 1u : 0);
            if(++bits % 8 == 0)
            {
                data.Add((byte)word);
            }
            if(word == 0xAA995566 && left == 0 && extra == 0)
            {
                var off = bits % 8;
                if(off != 0)                                           // put the bytes kept so far on the same footing
                {
                    data.Add((byte)(word << 8 - off));
                    for(var i = 0; i + 1 < data.Count; i++)
                    {
                        data[i] = (byte)(data[i] << off | data[i + 1] >> 8 - off);
                    }
                    data.RemoveAt(data.Count - 1);
                }
                Synchronized = true;
                bits = 0;
                return;
            }
            if(Synchronized && bits >= width)
            {
                bits = 0;
                Word(width == 16 ? word & 0xFFFF : word);
            }
        }

        private void Word(uint value)
        {
            if(extra > 0)                                              // Spartan-6: the length of a long packet
            {
                left = left << 16 | value;
                if(--extra == 0)
                {
                    left += trailer;
                }
                return;
            }
            if(left > 0)
            {
                left--;
                if(writing)
                {
                    Write(value);
                }
                return;
            }
            var type = width == 16 ? value >> 13 : value >> 29;
            if(type != 1 && type != 2)
            {
                return;
            }
            var operation = width == 16 ? value >> 11 & 3 : value >> 27 & 3;
            if(type == 1 || width == 16)
            {
                register = (int)(width == 16 ? value >> 5 & 0x3F : value >> 13 & 0x1F);
            }
            part = 0;
            left = type == 1 ? value & (width == 16 ? 0x1Fu : 0x7FFu) : width == 16 ? 0 : value & 0x7FFFFFF;
            extra = type == 2 && width == 16 ? 2 : 0;
            left += type == 2 && width == 32 ? trailer : 0;
            writing = operation == 2;
            if(operation == 1)
            {
                Wanted = register;
                left = 0;
            }
        }

        private void Write(uint value)
        {
            var full = width == 16 && (register == idRegister || register == 0) ? pair = pair << 16 | value : value;
            registers[register] = full;
            if(register == 0)
            {
                if(checksum && value != crc)
                {
                    ChecksumError = true;
                    Problem = Problem == "" ? "the checksum is wrong" : Problem;
                }
                crc = 0;
                return;
            }
            Sum(value);
            if(register == idRegister && (width == 32 || part++ == 1))
            {
                if(((full ^ idcode) & 0x0FFFFFFF) != 0)
                {
                    WrongPart = true;
                    Problem = Problem == "" ? $"the file is for another part (IDCODE 0x{full:X8}, this one has 0x{idcode:X8})" : Problem;
                }
            }
            else if(register == command)
            {
                switch(value & 0x1F)
                {
                case 5:
                    started = true;
                    break;
                case 7:
                    crc = 0;
                    break;
                case 13:
                    Synchronized = false;
                    word = 0;
                    Finished = started;
                    break;
                }
            }
        }

        private void Sum(uint value)
        {
            if(!checksum)
            {
                return;
            }
            var bits = (ulong)(uint)register << 32 | value;
            for(var i = 0; i < 37; i++)
            {
                crc = ((bits >> i ^ crc) & 1) != 0 ? crc >> 1 ^ 0x82F63B78 : crc >> 1;
            }
        }

        private readonly int width, idRegister, command;
        private readonly uint idcode;
        private readonly bool checksum;
        private readonly uint trailer;                                 // checksum words after the frames, without a header
        private readonly List<byte> data = new List<byte>();
        private readonly Dictionary<int, uint> registers = new Dictionary<int, uint>();
        private uint word, crc, left, pair;
        private int bits, register, part, extra;
        private bool writing, started;
    }
}
