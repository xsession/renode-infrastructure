//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Runtime.CompilerServices;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Parts.Jtag
{
    /// <summary>
    /// A parallel NOR flash with 16 data lines and Intel's commands, the MT28GU512AAA (64 MB): blocks of 256 KB, all
    /// locked at power-on, eight partitions that are each in a mode of their own (data, status, identification), programming
    /// regions of 1 KB. <c>fpga</c> is the chip whose configuration flash it is: tools reach it through the bridge design
    /// (<see cref="BpiBridge"/>), the chip configures itself from it. It can be on a bus as well.
    /// <list type="bullet">
    /// <item>Programming only clears bits. A region is programmed once between two erases, as the part demands for a
    /// region that uses its upper halves (object mode); only a region whose words with address bit 3 set all stay FFFF
    /// may be programmed again (control mode).</item>
    /// <item>Erase (0.9 s a block) and program (1 ms a region) take time, seen as the ready bit; <c>instant: true</c>
    /// leaves it out. These times, and which of the error bits come together, are estimates.</item>
    /// <item>The CFI table, suspend, the one-time programmable words and burst reads are not there.</item>
    /// </list>
    /// </summary>
    public class BpiFlash : IWordPeripheral, IKnownSize
    {
        public BpiFlash(IMachine machine, JtagDevice fpga = null, string image = null, bool instant = false)
        {
            this.machine = machine;
            this.instant = instant;
            for(var i = 0; i < memory.Length; i++)
            {
                memory[i] = 0xFF;
            }
            if(fpga != null)
            {
                flashes.Remove(fpga);
                flashes.Add(fpga, this);
            }
            if(!string.IsNullOrEmpty(image))
            {
                LoadImage(image);
            }
            Reset();
        }

        /// <summary>The parallel flash of a chip; null when it has none.</summary>
        public static BpiFlash Of(JtagDevice device) => flashes.TryGetValue(device, out var flash) ? flash : null;

        public long Size => memory.Length;
        public bool Busy => !instant && PartTime.Now(machine) < busyUntil;
        public int Programs { get; private set; }
        public int Erases { get; private set; }

        /// <summary>Put a configuration file into the flash, with the bits where the FPGA wants them.</summary>
        public void LoadImage(string path, long offset = 0)
        {
            var data = File.ReadAllBytes(path);
            if(offset < 0 || (offset & 1) != 0 || offset + data.Length > Size)
            {
                throw new RecoverableException($"{data.Length} bytes at 0x{offset:X} do not fit into the {Size / 1024} KB of the flash");
            }
            for(var i = 0; i < data.Length; i++)
            {
                memory[offset + i ^ 1] = AlteraFpga.Reverse(data[i]);
            }
        }

        /// <summary>Read as an FPGA does that configures itself: D0 is the first bit of a byte, the upper byte is first.</summary>
        public byte[] ReadConfiguration(long address, int length)
        {
            return Enumerable.Range(0, length).Select(i => address + i < Size ? AlteraFpga.Reverse(memory[address + i ^ 1]) : (byte)0xFF).ToArray();
        }

        public void Reset()
        {
            for(var i = 0; i < unlocked.Length; i++)
            {
                unlocked[i] = false;
            }
            for(var i = 0; i < modes.Length; i++)
            {
                modes[i] = ReadArray;
            }
            setup = 0;
            errors = 0;
            busyUntil = 0;
        }

        public ushort ReadWord(long offset)
        {
            offset &= Size - 2;
            switch(modes[offset / Partition])
            {
            case ReadStatus:
                return (ushort)((Busy ? 0 : 0x80) | errors);
            case ReadId:
                var word = offset % Block / 2;
                return (ushort)(word == 0 ? 0x0089 : word == 1 ? 0x88B0 : word == 2 ? unlocked[offset / Block] ? 0 : 1 : 0xFFFF);
            default:
                return Word(offset);
            }
        }

        public void WriteWord(long offset, ushort value)
        {
            offset &= Size - 2;
            var block = (int)(offset / Block);
            switch(setup)
            {
            case BufferedProgram:
                setup = BufferedData;
                expected = value + 1;
                buffer.Clear();
                if(expected > Region / 2)
                {
                    setup = 0;
                    errors |= 0x30;
                }
                return;
            case BufferedData:
                if(buffer.Count < expected)
                {
                    buffer.Add(Tuple.Create(offset, value));
                    return;
                }
                setup = 0;
                if(value == Confirm)
                {
                    Program(buffer);
                }
                else
                {
                    errors |= 0x30;                                                    // the sequence is broken
                }
                return;
            case SingleProgram:
                setup = 0;
                Program(new List<Tuple<long, ushort>> { Tuple.Create(offset, value) });
                return;
            case BlockErase:
                setup = 0;
                if(value == Confirm)
                {
                    Erase(block);
                }
                else
                {
                    errors |= 0x30;
                }
                return;
            case LockSetup:
                setup = 0;
                if(value == Confirm || value == 0x01 || value == 0x2F)
                {
                    unlocked[block] = value == Confirm;
                }
                else
                {
                    errors |= 0x30;
                }
                return;
            }
            if(Busy && value != ReadStatus && value != ReadArray)
            {
                this.Log(LogLevel.Warning, "Command 0x{0:X2} ignored: the flash is busy", value);
                return;
            }
            var partition = offset / Partition;
            switch(value)
            {
            case ReadArray: case ReadId: case ReadStatus:
                modes[partition] = value;
                break;
            case ClearStatus:
                errors = 0;
                break;
            case BufferedProgram: case SingleProgram: case BlockErase: case LockSetup:
                setup = value;
                modes[partition] = ReadStatus;
                break;
            default:
                this.Log(LogLevel.Warning, "No command 0x{0:X2}", value);
                break;
            }
        }

        private void Program(List<Tuple<long, ushort>> words)
        {
            var region = words[0].Item1 / Region;
            if(words.Any(w => w.Item1 / Region != region))
            {
                errors |= 0x30;
                return;
            }
            var halves = words.Any(w => (w.Item1 >> 1 & 8) != 0 && w.Item2 != 0xFFFF);
            if(!unlocked[words[0].Item1 / Block])
            {
                errors |= 0x12;
                return;
            }
            if(closed[region] || (halves && Enumerable.Range(0, Region).Any(i => memory[region * Region + i] != 0xFF)))
            {
                this.Log(LogLevel.Warning, "The region at 0x{0:X} is programmed already and needs an erase", region * Region);
                errors |= 0x10;
                return;
            }
            closed[region] = halves;
            foreach(var word in words)
            {
                memory[word.Item1] &= (byte)word.Item2;
                memory[word.Item1 + 1] &= (byte)(word.Item2 >> 8);
            }
            Programs++;
            Work(0.001);
        }

        private void Erase(int block)
        {
            if(!unlocked[block])
            {
                errors |= 0x22;
                return;
            }
            for(var i = 0; i < Block; i++)
            {
                memory[block * Block + i] = 0xFF;
            }
            for(var i = 0; i < Block / Region; i++)
            {
                closed[block * (Block / Region) + i] = false;
            }
            Erases++;
            Work(0.9);
        }

        private void Work(double seconds)
        {
            busyUntil = instant ? 0 : PartTime.Now(machine) + seconds;
        }

        private ushort Word(long offset) => (ushort)(memory[offset] | memory[offset + 1] << 8);

        private readonly IMachine machine;
        private readonly bool instant;
        private readonly byte[] memory = new byte[Total];
        private readonly bool[] unlocked = new bool[Total / Block];
        private readonly bool[] closed = new bool[Total / Region];
        private readonly int[] modes = new int[Total / Partition];
        private readonly List<Tuple<long, ushort>> buffer = new List<Tuple<long, ushort>>();
        private double busyUntil;
        private int setup, expected, errors;

        private static readonly ConditionalWeakTable<JtagDevice, BpiFlash> flashes = new ConditionalWeakTable<JtagDevice, BpiFlash>();

        private const int Total = 64 << 20, Partition = 8 << 20, Block = 256 << 10, Region = 1024;
        private const int ReadArray = 0xFF, ReadId = 0x90, ReadStatus = 0x70, ClearStatus = 0x50, SingleProgram = 0x41, BufferedProgram = 0xE9,
            BufferedData = -1, BlockErase = 0x20, LockSetup = 0x60, Confirm = 0xD0;
    }

    /// <summary>
    /// The design openFPGALoader loads to reach a parallel flash (bpiOverJtag), on USER1. One scan is one access, every
    /// field with its lowest bit first: a start bit, the command (4 bits: 1 write, 2 read, 4 write a run of words), the
    /// address (25 bits, in words), for a write the data (16 bits), then 20 clocks in which the access happens. A read
    /// gives its 16 bits after them, one clock late. A run has the number of words in the place of the data, then each word
    /// with 20 clocks and one more behind it.
    /// </summary>
    public class BpiBridge : DataRegister
    {
        public BpiBridge(BpiFlash flash)
        {
            this.flash = flash;
        }

        public override bool Out => output;

        public override void Capture()
        {
            at = -1;
            output = false;
        }

        public override void Shift(bool bit)
        {
            output = false;
            if(at < 0)
            {
                at = bit ? 0 : -1;
                value = 0;
                return;
            }
            at++;
            if(at <= 45)
            {
                value |= bit ? 1UL << at - 1 : 0;
            }
            var command = (int)(value & 0xF);
            var address = (long)(value >> 4 & 0x1FFFFFF);
            if(at < 29)
            {
                return;
            }
            switch(command)
            {
            case 1:
                if(at == 65)
                {
                    flash.WriteWord(address * 2, (ushort)(value >> 29));
                    at = -1;
                }
                break;
            case 2:
                if(at == 49)
                {
                    answer = flash.ReadWord(address * 2);
                }
                else if(at >= 50)
                {
                    output = (answer >> at - 50 & 1) != 0;
                    at = at == 65 ? -1 : at;
                }
                break;
            case 4:
                Run(bit, address);
                break;
            default:
                at = at >= 49 ? -1 : at;                                               // nothing to do
                break;
            }
        }

        private void Run(bool bit, long address)
        {
            if(at <= 45)
            {
                word = 0;
                return;
            }
            var within = (at - 46) % 37;
            word |= bit && within < 16 ? 1 << within : 0;
            if(within == 35)
            {
                var number = (at - 46) / 37;
                flash.WriteWord((address + number) * 2, (ushort)word);
                word = 0;
                if(number + 1 == (int)(value >> 29 & 0xFFFF))
                {
                    at = -1;
                }
            }
        }

        private readonly BpiFlash flash;
        private bool output;
        private ulong value;
        private int at, answer, word;
    }
}
