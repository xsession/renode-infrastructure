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
    /// The Xilinx Platform Flash PROMs that hold the design of an FPGA: XCF01S, 02S and 04S with pages of 256 or 512 bytes,
    /// XCF08P, 16P and 32P with rows of 32 bytes in arrays of 1 MB. Erase, program and read by the instructions of their
    /// BSDL files: nothing works before ISC_ENABLE, programming only clears bits, the arrays of a P part must be unlocked
    /// before they are erased. The registers of the P parts (which arrays are used, the clock, the done marks) are
    /// programmed and read too. Program and erase are done at once, the status register shows "ready, no error".
    /// <c>Cells</c> are the bytes as the .bit file has them: the highest bit of a byte goes to the FPGA first.
    /// At power-on and after the CONFIG instruction the PROM counts as configured when it has data (a P part also needs
    /// the done mark of its first array); <c>Configuration</c> is then what it sends to the FPGA. Write protection,
    /// compression and several revisions in one PROM are not there.
    /// </summary>
    public class XilinxProm : JtagFamily
    {
        public static readonly string[] Families = { "xilinx/xcf" };

        public XilinxProm(JtagDevice device, uint idcode) : base(device, idcode)
        {
            var type = idcode >> 12 & 0xFF;                                            // 44, 45, 46 and 57, 58, 59
            parallel = type >= 0x57;
            page = parallel ? 32 : type == 0x44 ? 256 : 512;
            cells = new byte[parallel ? Array << (int)(type - 0x57) : 0x20000 << (int)(type - 0x44)];
            latch = Enumerable.Repeat((byte)0xFF, page).ToArray();
            Erase(0, cells.Length);
            ClearRegisters();
        }

        public override byte[] Cells => cells;

        public override void PowerOn()
        {
            enabled = false;
            Send();
        }

        public override string Describe() => $"{(Used == 0 ? "blank" : $"{Used} of {cells.Length} bytes used")}{(enabled ? ", in programming mode" : "")}";

        protected override ulong IrStatus => parallel ? 0x11UL | (enabled ? 8UL : 0) : 1UL | (enabled ? 0x10UL : 0);

        protected override void Instruction(ulong code)
        {
            switch(code)
            {
            case 0xFE:
                Select(new ShiftRegister(32, IdCode));
                return;
            case 0xFD:
                Select(new ShiftRegister(32, 0xFFFFFFFF));
                return;
            case 0xE8:                                                                 // ISC_ENABLE
                enabled = true;
                unlocked = 0;
                Select(new ShiftRegister(parallel ? 8 : 6, 0));
                return;
            case 0xF0:                                                                 // ISC_DISABLE
                enabled = false;
                return;
            case 0xEE:                                                                 // CONFIG: PROG_B of the FPGA goes low
                Send();
                return;
            case 0xE3:                                                                 // status: ready, no error
                Select(new ShiftRegister(8, parallel ? 0x36UL : 0x04UL));
                return;
            }
            if(!enabled)
            {
                return;
            }
            switch(code)
            {
            case 0xEB:                                                                 // ISC_ADDRESS_SHIFT
                Select(new ShiftRegister(parallel ? 24 : 16, 0, value => address = (int)value));
                break;
            case 0xED:                                                                 // ISC_DATA_SHIFT
                Select(new ShiftRegister(8 * page, () => Turn(latch), value =>
                {
                    latch = Turn(value);
                    target = null;
                }));
                break;
            case 0xEA:                                                                 // ISC_PROGRAM
                Program();
                break;
            case 0xEF when !parallel: case 0xE2 when !parallel:                        // ISC_READ
                Select(new ShiftRegister(8 * page, () => Turn(Page())));
                break;
            case 0xF8 when parallel:                                                   // ISC_READ: into the data register
                latch = Page();
                address += page;
                break;
            case 0xEC:                                                                 // ISC_ERASE
                if(!parallel)
                {
                    Erase(0, cells.Length);
                    break;
                }
                Select(new ShiftRegister(24, 0, value => EraseArrays((int)value)));
                break;
            case 0xAA55 when parallel:                                                 // XSC_UNLOCK
                Select(new ShiftRegister(24, 0, value => unlocked = (int)value));
                break;
            default:
                if(parallel && registers.ContainsKey(code))
                {
                    Select(new ShiftRegister(8 * registers[code].Length, () => registers[code], value =>
                    {
                        target = code;
                        pending = value;
                    }));
                }
                break;
            }
        }

        private void Program()
        {
            if(target != null)
            {
                var register = registers[target.Value];
                for(var i = 0; i < register.Length; i++)
                {
                    register[i] &= pending[i];
                }
                target = null;
                return;
            }
            var start = Start;
            if(start + page > cells.Length)
            {
                Device.Log(LogLevel.Warning, "{0} has no address 0x{1:X}", Device.Name, address);
                return;
            }
            for(var i = 0; i < page; i++)
            {
                cells[start + i] &= latch[i];
            }
            if(parallel)
            {
                address += page;                                                       // the next row needs no address
            }
        }

        private byte[] Page() => Start + page > cells.Length ? Enumerable.Repeat((byte)0xFF, page).ToArray() : cells.Skip(Start).Take(page).ToArray();

        /// <summary>The address counts bytes in a P part; in an S part a page has 32 addresses, whatever its size.</summary>
        private int Start => parallel ? address & ~(page - 1) : address / 32 * page;

        private void EraseArrays(int value)
        {
            var arrays = value & unlocked & 0xF;
            for(var i = 0; i * Array < cells.Length; i++)
            {
                if((arrays >> i & 1) != 0)
                {
                    Erase(i * Array, (i + 1) * Array);
                }
            }
            if(arrays == 0)
            {
                Device.Log(LogLevel.Warning, "{0}: erase without unlock before it", Device.Name);
            }
            if((value & unlocked & 0x30) != 0)
            {
                ClearRegisters();                                                      // openFPGALoader always sets these two bits
            }
            unlocked = 0;
        }

        private void Send()
        {
            Device.Clear();
            if(Used == 0)
            {
                return;
            }
            if(parallel && (registers[0x09][0] & 1) != 0)
            {
                Device.Refuse("the PROM has data but not the mark that its first array is done");
                return;
            }
            Device.Configure(cells.Take(Used).ToArray());
        }

        private int Used
        {
            get
            {
                var end = cells.Length;
                while(end > 0 && cells[end - 1] == 0xFF)
                {
                    end--;
                }
                return end;
            }
        }

        private void Erase(int from, int to)
        {
            for(var i = from; i < to; i++)
            {
                cells[i] = 0xFF;
            }
        }

        private void ClearRegisters()
        {
            foreach(var entry in new Dictionary<ulong, int> { { 0xF2, 4 }, { 0x0C, 2 }, { 0x0E, 2 }, { 0x09, 1 } })   // BTC, CCB, SUCR, DONE
            {
                registers[entry.Key] = Enumerable.Repeat((byte)0xFF, entry.Value).ToArray();
            }
        }

        private static byte[] Turn(byte[] bytes) => bytes.Select(AlteraFpga.Reverse).ToArray();

        private readonly bool parallel;
        private readonly int page;
        private readonly byte[] cells;
        private readonly Dictionary<ulong, byte[]> registers = new Dictionary<ulong, byte[]>();
        private byte[] latch, pending;
        private ulong? target;
        private int address, unlocked;
        private bool enabled;

        private const int Array = 0x100000;
    }
}
