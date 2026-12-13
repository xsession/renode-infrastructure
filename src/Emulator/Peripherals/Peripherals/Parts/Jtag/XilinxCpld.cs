//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Linq;

using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Parts.Jtag
{
    /// <summary>
    /// The Xilinx CPLDs XC9500XL and CoolRunner-II (XC2C): erase, program and read of their cells. Nothing works before
    /// the instruction that enables programming, and cells that are not erased keep what they have: programming only
    /// changes cells from the erased state. Program and erase are done at once. The fuses do not say which part they are
    /// for, so a file for another part is not found out; the tool's file format fails there instead.
    /// <list type="bullet">
    /// <item>XC9500XL: 108 sectors of 15 rows; a row is 2 bytes in the XC9536XL, 4, 8 and 16 in the bigger ones. The rows
    /// of a sector go into a buffer, the last one starts the programming. An erased cell is 0 here, as the default in
    /// the fuse files; the data sheet does not say it. The protection bits and the usercode are only cells.</item>
    /// <item>XC2C: rows with a Gray-coded address, an erased cell is 1. With the on-the-fly instruction the old design runs
    /// on until ISC_INIT loads the new one; with the other one the chip stops at once. The instructions that write
    /// and read the configuration memory beside the flash (E6, E7) are not there.</item>
    /// </list>
    /// <c>Cells</c> are the rows in the order of their address, each filled up to whole bytes. The chip counts as
    /// configured when its cells are not blank; which of them is the done bit is not public.
    /// </summary>
    public class XilinxCpld : JtagFamily
    {
        public static readonly string[] Families = { "xilinx/xc9500xl", "xilinx/xc2c" };

        public XilinxCpld(JtagDevice device, uint idcode) : base(device, idcode)
        {
            coolRunner = device.Part.Family.ToLowerInvariant() == "xc2c";
            if(coolRunner)
            {
                Dimensions(idcode >> 16 & 0x3F);
                blank = 0xFF;
            }
            else
            {
                var type = idcode >> 12 & 0xFF;                                        // 02, 04, 08 and 16 as they are read in hex
                columns = type == 0x02 ? 16 : type == 0x04 ? 32 : type == 0x08 ? 64 : 128;
                rows = Sectors * RowsOfSector;
                buffer = new byte[RowsOfSector][];
            }
            cells = new byte[rows][];
            Erase(0, rows);
        }

        public override byte[] Cells => cells.SelectMany(row => row).ToArray();

        public override void PowerOn()
        {
            enabled = false;
            Device.Clear();
            Start();
        }

        public override string Describe() => $"{(Device.Configured ? "configured" : "empty")}, {Device.Part.Names[0]}"
            + $" {(Blank ? "blank" : "programmed")}{(enabled ? ", in programming mode" : "")}";

        protected override void Instruction(ulong code)
        {
            erasing = false;
            if(code == 0xFD)
            {
                Select(new ShiftRegister(32, 0xFFFFFFFF));
            }
            else if(coolRunner)
            {
                CoolRunner(code);
            }
            else
            {
                Xc9500(code);
            }
        }

        public override void Idle()
        {
            if(erasing)
            {
                erasing = false;
                Erase(0, rows);
            }
        }

        private void Xc9500(ulong code)
        {
            switch(code)
            {
            case 0xFE:
                Select(new ShiftRegister(32, IdCode));
                return;
            case 0xE8: case 0xE9:                                                      // ISPEN; with the pins held
                enabled = true;
                result = 0;
                Device.Clear();
                Select(new ShiftRegister(6, 0));
                return;
            case 0xF0:
                if(enabled)
                {
                    enabled = false;
                    Start();
                }
                return;
            }
            if(!enabled)
            {
                return;
            }
            switch(code)
            {
            case 0xEC: case 0xED:                                                      // one sector, all of it
                Select(new ShiftRegister(18, () => result, value =>
                {
                    if((value & 3) == 3)
                    {
                        var sector = (int)(value >> 7 & 0x7F);
                        Erase(code == 0xED ? 0 : sector * RowsOfSector, code == 0xED ? rows : Math.Min(rows, (sector + 1) * RowsOfSector));
                        result = Done;
                    }
                }));
                break;
            case 0xE5:                                                                 // blank check
                Select(new ShiftRegister(18, () => result, value =>
                {
                    if((value & 3) == 3)
                    {
                        result = Blank ? Done : 0UL;
                    }
                }));
                break;
            case 0xEA:
                Select(new ShiftRegister(2 + columns + 16, () => new[] { (byte)result }, value => Program(value)));
                break;
            case 0xEE:
                Select(new ShiftRegister(2 + columns + 16, Read, value =>
                {
                    if((value[0] & 3) == 3)
                    {
                        wanted = (int)Field(value, 2 + columns, 16);
                    }
                }));
                break;
            }
        }

        /// <summary>The two lowest bits: 01 puts the row into the buffer, 11 programs the sector as well, 00 only asks.</summary>
        private void Program(byte[] value)
        {
            var address = (int)Field(value, 2 + columns, 16);
            var row = RowOf(address);
            if((value[0] & 1) == 0)
            {
                return;
            }
            result = 0;
            if(row < 0)
            {
                Device.Log(LogLevel.Warning, "{0} has no row 0x{1:X}", Device.Name, address);
                return;
            }
            buffer[row % RowsOfSector] = Bytes(value, 2, columns);
            if((value[0] & 2) != 0)
            {
                for(var i = 0; i < RowsOfSector; i++)
                {
                    Write(row / RowsOfSector * RowsOfSector + i, buffer[i]);
                    buffer[i] = null;
                }
                result = Done;
            }
        }

        private byte[] Read()
        {
            var answer = new byte[(2 + columns + 16 + 7) / 8];
            var row = RowOf(wanted);
            answer[0] = Done;
            for(var i = 0; row >= 0 && i < columns; i++)
            {
                if((cells[row][i / 8] >> i % 8 & 1) != 0)
                {
                    answer[(i + 2) / 8] |= (byte)(1 << (i + 2) % 8);
                }
            }
            return answer;
        }

        /// <summary>A sector has 32 addresses, of which 0 to 4, 8 to 12 and 16 to 20 are rows.</summary>
        private static int RowOf(int address)
        {
            int sector = address / 32, group = address % 32 / 8, row = address % 8;
            return sector < Sectors && group < 3 && row < 5 ? sector * RowsOfSector + group * 5 + row : -1;
        }

        private void CoolRunner(ulong code)
        {
            switch(code)
            {
            case 0x01:
                Select(new ShiftRegister(32, IdCode));
                return;
            case 0xE4: case 0xE8:                                                      // on the fly; with the design stopped
                enabled = true;
                if(code == 0xE8)
                {
                    Device.Clear();
                }
                return;
            case 0xC0:
                if(enabled)
                {
                    enabled = false;
                    if(!Device.Configured)
                    {
                        Start();
                    }
                }
                return;
            }
            if(!enabled)
            {
                return;
            }
            switch(code)
            {
            case 0xED:
                erasing = true;
                break;
            case 0xEA:
                Select(new ShiftRegister(columns + addressBits, () => null, value =>
                {
                    var row = Ungray(Field(value, columns, addressBits));
                    if(row < rows)
                    {
                        Write(row, Bytes(value, 0, columns));
                    }
                }));
                break;
            case 0xEE: case 0xD1:
                Select(new ShiftRegister(columns + addressBits, () => wanted < rows ? cells[wanted] : null,
                    value => wanted = Ungray(Field(value, columns, addressBits))));
                break;
            case 0xF0:                                                                 // the cells go into the running chip
                Select(new ShiftRegister(8, 0, _ =>
                {
                    Device.Clear();
                    Start();
                }));
                break;
            }
        }

        /// <summary>The address arrives with its highest bit in front and Gray-coded.</summary>
        private int Ungray(ulong code)
        {
            var row = 0;
            for(var i = 0; i < addressBits; i++)
            {
                row = row << 1 | (row & 1 ^ (int)(code >> i & 1));
            }
            return row;
        }

        private void Dimensions(uint code)
        {
            switch(code)
            {
            case 0x01: case 0x11: case 0x21: columns = 260; rows = 48; addressBits = 6; break;
            case 0x18: columns = 752; rows = 80; addressBits = 7; break;
            case 0x14: columns = 1364; rows = 96; addressBits = 7; break;
            case 0x15: columns = 1868; rows = 120; addressBits = 7; break;
            case 0x17: columns = 1980; rows = 160; addressBits = 8; break;
            default: columns = 274; rows = 96; addressBits = 7; break;
            }
            rows += 2;                                                                 // the done and security bits, the usercode
        }

        private void Start()
        {
            if(!Blank)
            {
                Device.Configure(Cells);
            }
        }

        private void Write(int row, byte[] data)
        {
            for(var i = 0; data != null && i < data.Length; i++)
            {
                cells[row][i] = (byte)(blank == 0 ? cells[row][i] | data[i] : cells[row][i] & data[i]);
            }
        }

        private void Erase(int from, int to)
        {
            for(var row = from; row < to; row++)
            {
                cells[row] = Enumerable.Repeat(blank, (columns + 7) / 8).ToArray();
                if(blank != 0 && columns % 8 != 0)
                {
                    cells[row][columns / 8] = (byte)((1 << columns % 8) - 1);
                }
            }
        }

        private bool Blank => cells.All(row => Enumerable.Range(0, columns).All(i => (row[i / 8] >> i % 8 & 1) == (blank & 1)));

        private static ulong Field(byte[] value, int from, int length)
        {
            ulong field = 0;
            for(var i = 0; i < length; i++)
            {
                field |= (ulong)(value[(from + i) / 8] >> (from + i) % 8 & 1) << i;
            }
            return field;
        }

        private static byte[] Bytes(byte[] value, int from, int length)
        {
            return Enumerable.Range(0, (length + 7) / 8).Select(i => (byte)Field(value, from + 8 * i, Math.Min(8, length - 8 * i))).ToArray();
        }

        private readonly bool coolRunner;
        private readonly byte blank;
        private readonly byte[][] cells, buffer;
        private int columns, rows, addressBits, wanted;
        private bool enabled, erasing;
        private ulong result;

        private const int Sectors = 108, RowsOfSector = 15;
        private const byte Done = 1;
    }
}
