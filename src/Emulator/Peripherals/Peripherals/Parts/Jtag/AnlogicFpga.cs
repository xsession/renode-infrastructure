//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Parts.Jtag
{
    /// <summary>
    /// Anlogic Eagle and ELF2 FPGAs: REFRESH clears the chip and lets it configure itself from its flash, CFG_IN takes
    /// the blocks of the file, JTAG_START starts the design. The chip itself passes SPI to the flash, no bridge is
    /// needed: after SPI_PROGRAM a scan of the byte 0x60 makes the next scan one SPI transfer, whose answer comes one
    /// clock late. For the ELF2, which has its flash inside the package, put the flash at the device all the same.
    /// The file's format is not public. A file that carries the IDCODE of another Anlogic part behind its
    /// synchronization word (CC 55 AA 33) is refused; its checksums are not looked at. Other bytes than 0x60 before an SPI
    /// transfer are not known and do nothing.
    /// </summary>
    public class AnlogicFpga : JtagFamily
    {
        public static readonly string[] Families = { "anlogic" };

        public AnlogicFpga(JtagDevice device, uint idcode) : base(device, idcode)
        {
        }

        public override void PowerOn()
        {
            Device.Clear();
            Boot();
        }

        protected override void Instruction(ulong code)
        {
            switch(code)
            {
            case 0x01:                                                                 // REFRESH
                Device.Clear();
                data.Clear();
                refreshing = true;
                serial = false;
                clocks = 0;
                break;
            case 0x06:
                Select(new ShiftRegister(32, IdCode));
                break;
            case 0x30:                                                                 // JTAG_PROGRAM
                Device.Clear();
                Device.Problem = "";
                data.Clear();
                refreshing = serial = false;
                break;
            case 0x39:                                                                 // SPI_PROGRAM
                Device.Clear();
                refreshing = opened = false;
                serial = true;
                Select(new BitRegister(Serial, () => { bits = value = 0; Device.Spi.Select(); }, SerialEnd));
                break;
            case 0x3B:                                                                 // CFG_IN
                Select(new StreamRegister(data.Add));
                break;
            case 0x3D:                                                                 // JTAG_START
                if(data.Count > 0)
                {
                    Load(data.ToArray());
                    data.Clear();
                }
                break;
            }
        }

        /// <summary>The chip looks into its flash after REFRESH when no tool takes over.</summary>
        public override void Idle()
        {
            if(refreshing && ++clocks > 1000)
            {
                refreshing = false;
                Boot();
            }
        }

        private bool Serial(bool bit)
        {
            if(opened)
            {
                return Device.Spi.Bit(bit);
            }
            if(bits < 8)
            {
                value |= bit ? 1 << bits : 0;
            }
            bits++;
            return false;
        }

        private void SerialEnd()
        {
            if(opened)
            {
                Device.Spi.Release();
                opened = false;
                return;
            }
            opened = bits == 8 && value == 0x60;
            if(!opened && bits > 0)
            {
                Device.Log(LogLevel.Warning, "{0}: unknown command 0x{1:X} ({2} bits) before an SPI transfer", Device.Name, value, bits);
            }
        }

        private void Boot()
        {
            if(!Device.HasFlash)
            {
                return;
            }
            const int piece = 1 << 16;
            var bytes = new List<byte>();
            var used = 0;
            for(long at = 0; at < 16L << 20 && at - used < 1 << 20; at += piece)
            {
                bytes.AddRange(Device.Spi.Read(at, piece));
                used = bytes.FindLastIndex(b => b != 0xFF) + 1;
            }
            if(used == 0)
            {
                return;
            }
            if(At(bytes, 0, 4096, 0xCC, 0x55, 0xAA, 0x33) < 0)
            {
                Device.Refuse("no design at the start of the flash");
                return;
            }
            Load(bytes.Take(used).ToArray());
        }

        private void Load(byte[] bytes)
        {
            var start = At(bytes, 0, 4096, 0xCC, 0x55, 0xAA, 0x33);
            if(start >= 0)
            {
                foreach(var part in JtagParts.All.Where(p => p.Maker == "anlogic" && p.IdCode != (IdCode & 0x0FFFFFFF)))
                {
                    var id = part.IdCode;
                    if(At(bytes, start + 4, 64, (byte)(id >> 24), (byte)(id >> 16), (byte)(id >> 8), (byte)id) >= 0)
                    {
                        Device.Refuse($"the file is for another part, the {part.Names[0]}");
                        return;
                    }
                }
            }
            Device.Configure(bytes);
        }

        private static int At(IList<byte> bytes, int from, int length, params byte[] wanted)
        {
            for(var i = from; i < from + length && i + wanted.Length <= bytes.Count; i++)
            {
                if(wanted.Select((b, n) => bytes[i + n] == b).All(same => same))
                {
                    return i;
                }
            }
            return -1;
        }

        private readonly List<byte> data = new List<byte>();
        private bool refreshing, serial, opened;
        private int clocks, bits, value;
    }
}
