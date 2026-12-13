//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Text.RegularExpressions;

namespace Antmicro.Renode.Peripherals.Parts.Jtag
{
    /// <summary>
    /// Efinix Trion and Titanium FPGAs: PROGRAM clears the chip and takes the file, ENTERUSER starts the design. A bridge
    /// design serves the flash on USER1. With a flash the chip configures itself from address 0 when it gets power;
    /// there is no JTAG instruction for that, boards pull CRESET_N.
    /// Every Efinix file starts with 256 bytes of text, which the tools send along, and then the word 16 8A 22 36. The
    /// text names the part; a file for another die is refused, as is one without that word. The real chip finds this
    /// in the data that follow, whose format and checksums are not public: an error in them is not found here.
    /// A real Trion takes a file over JTAG only when it was reset with its SPI select low before; this one always does.
    /// </summary>
    public class EfinixFpga : JtagFamily
    {
        public static readonly string[] Families = { "efinix" };

        public EfinixFpga(JtagDevice device, uint idcode) : base(device, idcode)
        {
        }

        public override void PowerOn()
        {
            Device.Clear();
            if(Device.HasFlash)
            {
                Boot();
            }
        }

        protected override void Instruction(ulong code)
        {
            switch(code)
            {
            case 0x3:
                Select(new ShiftRegister(32, IdCode));
                break;
            case 0x4:                                                                  // PROGRAM
                Device.Clear();
                Device.Problem = "";
                data.Clear();
                Select(new StreamRegister(data.Add));
                break;
            case 0x7:                                                                  // ENTERUSER
                if(data.Count > 0)
                {
                    Load(data.ToArray(), "");
                    data.Clear();
                }
                break;
            case 0x8 when Device.Bridge != "":                                         // USER1
                Select(new BitRegister(Device.Spi.Bit, Device.Spi.Select, Device.Spi.Release));
                break;
            }
        }

        private void Boot()
        {
            const int piece = 1 << 16;
            var bytes = new List<byte>();
            var used = 0;
            for(long at = 0; at < 64L << 20 && at - used < 1 << 20; at += piece)
            {
                bytes.AddRange(Device.Spi.Read(at, piece));
                var last = bytes.FindLastIndex(b => b != 0xFF);
                used = last + 1;
                if(at == 0 && !Synchronized(bytes))
                {
                    if(used > 0)
                    {
                        Device.Refuse("no design at the start of the flash");
                    }
                    return;
                }
            }
            if(sizes.TryGetValue(IdCode & 0x0FFFFFFF, out var size))
            {
                used = Math.Min(used, size);
            }
            var image = bytes.Take(used).ToArray();
            if(Entry(image, "Mode").Contains("passive"))
            {
                Device.Refuse("the design in the flash is for passive mode: something else has to send it");
                return;
            }
            Load(image, " in the flash");
        }

        private void Load(byte[] bytes, string place)
        {
            if(!Synchronized(bytes))
            {
                Device.Refuse("the data have no start of a configuration");
                return;
            }
            var name = Entry(bytes, "Device");
            var die = DieOf(name);
            if(die != 0 && die != (IdCode & 0x0FFFFFFF))
            {
                Device.Refuse($"the file{place} is for another part, the {name}");
                return;
            }
            Device.Configure(bytes);
        }

        private static bool Synchronized(IList<byte> bytes)
        {
            return bytes.Count > Header + 4 && bytes[Header] == 0x16 && bytes[Header + 1] == 0x8A && bytes[Header + 2] == 0x22 && bytes[Header + 3] == 0x36;
        }

        private static string Entry(byte[] bytes, string key)
        {
            var found = Regex.Match(Encoding.ASCII.GetString(bytes, 0, Math.Min(Header, bytes.Length)), $@"^{key}: *(\S+)", RegexOptions.Multiline);
            return found.Success ? found.Groups[1].Value : "";
        }

        /// <summary>The IDCODE of a part as the files name it, e.g. T20F324; 0 when it is not in the list of parts.</summary>
        private static uint DieOf(string name)
        {
            var found = Regex.Match(name.ToUpperInvariant(), "^(TI?)([0-9]+)(ES)?([A-Z]*)([0-9]*)");
            if(!found.Success)
            {
                return 0;
            }
            var number = found.Groups[1].Value + found.Groups[2].Value;
            int.TryParse(found.Groups[5].Value, out var pins);
            if(number == "T8" && found.Groups[4].Value.StartsWith("Q"))
            {
                number = "T13";                                                        // the T8 in the QFP144 is this die
            }
            if(number == "T20" && pins >= 324)
            {
                number = "T35";
            }
            var part = JtagParts.All.FirstOrDefault(p => p.Maker == "efinix" && p.Names.Any(n => n.ToUpperInvariant() == number));
            return part?.IdCode ?? 0;
        }

        private readonly List<byte> data = new List<byte>();

        /// <summary>The length of the files, which is the same for every design.</summary>
        private static readonly Dictionary<uint, int> sizes = new Dictionary<uint, int>
        {
            { 0x00000001, 173380 }, { 0x00210A79, 609770 }, { 0x00220A79, 3550357 },
        };

        private const int Header = 256;
    }
}
