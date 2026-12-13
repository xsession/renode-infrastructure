//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System.Collections.Generic;

namespace Antmicro.Renode.Peripherals.Parts.Jtag
{
    /// <summary>
    /// The GateMate of Cologne Chip. CONFIGURE takes the configuration commands, which <see cref="GateMateCommands"/>
    /// follows: a wrong checksum ends the configuration (CFG_FAILED on the chip), the status command starts the design.
    /// SPI_BYPASS joins the chip's SPI pins with JTAG, one scan is one transfer and the answer comes one clock late.
    /// At power-on the chip configures itself from its flash when that has a design, as with the mode pins at SPI
    /// active; JTAG works in every mode here. Only the reset pin clears a real chip; here a new design over JTAG does
    /// it too. The commands do not name the part, so a file for the bigger GateMate is not found out.
    /// </summary>
    public class CologneChipFpga : JtagFamily
    {
        public static readonly string[] Families = { "colognechip" };

        public CologneChipFpga(JtagDevice device, uint idcode) : base(device, idcode)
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
            case 0x05:                                                                 // SPI_BYPASS
                Select(new BitRegister(Device.Spi.Bit, Device.Spi.Select, Device.Spi.Release));
                break;
            case 0x06:                                                                 // CONFIGURE
                commands = new GateMateCommands();
                Device.Clear();
                Device.Problem = "";
                Select(new StreamRegister(value => Feed(value, ""), highFirst: false));
                break;
            }
        }

        private void Boot()
        {
            const int piece = 4096;
            commands = new GateMateCommands();
            for(long at = 0; at < 16L << 20 && commands != null; at += piece)
            {
                foreach(var value in Device.Spi.Read(at, piece))
                {
                    if(commands == null || (at == 0 && commands.Data.Count == 0 && value == 0xFF))
                    {
                        return;                                                        // an empty flash, or all is done
                    }
                    Feed(value, ", in the flash");
                }
                if(commands != null && commands.Idle > piece)
                {
                    break;                                                             // the data stop without a start
                }
            }
            commands = null;
        }

        private void Feed(byte value, string place)
        {
            if(commands == null)
            {
                return;
            }
            commands.Feed(value);
            if(commands.Problem != "")
            {
                Device.Refuse(commands.Problem + place);
                commands = null;
            }
            else if(commands.Complete)
            {
                Device.Configure(commands.Data.ToArray());
                commands = null;
            }
        }

        private GateMateCommands commands;
    }

    /// <summary>
    /// The configuration commands of the GateMate: a byte for the command, one for the length of its data, a checksum
    /// (CRC-16/X-25, the low byte first), then the data and a checksum over all of the command so far. Between the
    /// commands are the bytes 00, 33 and FF, which give the chip clocks. Command DB starts the design; the nine
    /// bytes behind it, the last of a file, still belong to it.
    /// </summary>
    public class GateMateCommands
    {
        public List<byte> Data { get; } = new List<byte>();
        public string Problem { get; private set; } = "";
        public bool Complete { get; private set; }
        /// <summary>How many filling bytes came since the last command.</summary>
        public int Idle { get; private set; }

        public void Feed(byte value)
        {
            Data.Add(value);
            if(left > 0)
            {
                Complete = --left == 0;
                return;
            }
            if(at == 0 && (value == 0x00 || value == 0x33 || value == 0xFF))
            {
                Idle++;
                return;
            }
            if(at == 0)
            {
                if(value < 0xC0)
                {
                    Problem = $"0x{value:X2} is not a configuration command";
                    return;
                }
                command = value;
                sum = 0xFFFF;
                Idle = 0;
            }
            if(at == 1)
            {
                length = value;
            }
            var second = length > 0 ? 4 + length : int.MaxValue;
            if(at == 2 || at == second)
            {
                expected = ~sum & 0xFFFF;
            }
            if((at == 2 || at == second) && value != (expected & 0xFF) || (at == 3 || at == second + 1) && value != expected >> 8)
            {
                Problem = $"the checksum of command 0x{command:X2} is wrong";
                return;
            }
            Sum(value);
            at++;
            if(at == (length > 0 ? length + 6 : 4) && at > 2)
            {
                at = 0;
                left = command == 0xDB ? 9 : 0;
            }
        }

        private void Sum(byte value)
        {
            sum ^= value;
            for(var bit = 0; bit < 8; bit++)
            {
                sum = (sum & 1) != 0 ? sum >> 1 ^ 0x8408 : sum >> 1;
            }
        }

        private int command, length, at, sum, expected, left;
    }
}
