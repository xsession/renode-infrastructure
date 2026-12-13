//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Parts.Jtag
{
    /// <summary>
    /// Gowin FPGAs. CONFIG_ENABLE opens the system edit mode; in it the chip is erased, loaded (<see cref="GowinBitstream"/>
    /// checks the part number and the checksum of every frame) and its flash programmed; CONFIG_DISABLE starts the
    /// design. RELOAD lets the chip configure itself.
    /// <list type="bullet">
    /// <item>GW1N, GW1NZ, GW1NS, GW1NSR: internal flash in rows of 64 words, erased as a whole to ones, programming only
    /// clears bits; it starts the chip when its first word is the mark "GW1N", else the SPI flash does. That is reached pin by
    /// pin through the boundary register of command 3D.</item>
    /// <item>GW2A: the SPI flash is on the data register of command 16, its answer one clock later.</item>
    /// <item>GW5A, GW5AT, GW5AST: command 16 turns the JTAG pins themselves into SPI (TMS is the chip select, the answer
    /// comes three clocks later) until 15 pulses of TMS and 8 clocks with TMS high (<see cref="IJtagPins"/>).
    /// The frames of these parts are not checked: the checksum of the maker's files is not known here.</item>
    /// </list>
    /// The internal flash has no busy bit, so its times are not modelled: a tool that does not wait long enough is not
    /// found out. The sizes of the flash of GW1N-1, GW1N-2, GW1NZ-1 and GW1NS-2C are the next power of two above what their
    /// files and user flash need. The status bits of the maker's that nothing here can cause (power-on, valid, ready) are always set. Not
    /// modelled: reading SRAM and flash back, the processors' debug port (command 7A), encryption, the security bit.
    /// </summary>
    public class GowinFpga : JtagFamily, IJtagPins
    {
        public static readonly string[] Families = { "gowin" };

        public GowinFpga(JtagDevice device, uint idcode) : base(device, idcode)
        {
            var family = device.Part.Family.ToUpperInvariant();
            arora5 = family.StartsWith("GW5");
            arora2 = family.StartsWith("GW2");
            var part = idcode & 0x0FFFFFFF;
            if(!arora2 && !arora5)
            {
                var kilobytes = part == 0x0900281B || part == 0x0100681B ? 64 : part == 0x0120681B ? 128 : part == 0x0100481B || part == 0x0100581B ? 512 : 256;
                flash = Enumerable.Repeat((byte)0xFF, kilobytes * 1024).ToArray();
            }
            eraseScans = part == 0x0900281B ? 65 : 1;
            mirroredPins = part == 0x0100981B;
            stream = new GowinBitstream(idcode, !arora5);
            pins = new FlashPins(device);
        }

        public bool TakesPins { get; private set; }

        public override void PowerOn()
        {
            edit = TakesPins = spiNext = false;
            busyUntil = 0;
            Boot();
        }

        /// <summary>The internal flash; each word of 32 bits has its highest byte first, as the files have it.</summary>
        public override byte[] Cells => flash;

        public override string Describe()
        {
            return $"{(Device.Configured ? "configured" : "empty")}, status 0x{Status:X8}, user code 0x{userCode:X8}"
                + (flash == null ? "" : $", flash {flash.Count(b => b != 0xFF)} of {flash.Length} bytes not blank");
        }

        public override void Reset()
        {
            if(TakesPins)
            {
                return;                                                                // TMS is the chip select now
            }
            base.Reset();
            if(spiNext)
            {
                spiNext = false;
                TakesPins = !Device.Configured;
                pulses = low = high = 0;
                answers = 7;
            }
        }

        public bool PinOut => (answers & 4) != 0;

        /// <summary>One clock while the JTAG pins are SPI: a high TMS deselects the flash.</summary>
        public void Pins(bool tms, bool tdi)
        {
            answers = answers << 1 | (!tms && pins.Level ? 1 : 0) | (tms ? 1 : 0);
            if(tms)
            {
                if(low > 0)
                {
                    pins.Release();
                    pulses = low < 8 ? pulses + 1 : 0;                                 // a command has at least 8 clocks
                }
                low = 0;
                if(++high >= 8 && pulses >= 15)
                {
                    TakesPins = false;
                    base.Reset();
                }
                return;
            }
            if(low++ == 0)
            {
                pins.Select();
            }
            high = 0;
            pins.Clock(tdi);
        }

        protected override void Instruction(ulong code)
        {
            spiNext &= code == 0;
            switch(code)
            {
            case 0x11:
                Select(new ShiftRegister(32, IdCode));
                break;
            case 0x13:
                Select(new ShiftRegister(32, () => userCode));
                break;
            case 0x41:
                Select(new ShiftRegister(32, () => Status));
                break;
            case 0x15:
                edit = true;
                break;
            case 0x3A:
                edit = false;
                Start();
                break;
            case 0x05:
                if(edit)
                {
                    Device.Clear();
                    stream.Restart();
                    arrived = refused = timeout = false;
                    userCode = 0;
                    busyUntil = Now + 0.002;
                }
                break;
            case 0x12:
                stream.Restart();
                arrived = refused = false;
                break;
            case 0x17:
                Select(new StreamRegister(value =>
                {
                    if(edit)
                    {
                        arrived = true;
                        stream.Feed(value);
                    }
                }, end: Judge));
                break;
            case 0x0A:
                Select(new ShiftRegister(32, 0, value => userCode = edit ? (uint)value : userCode));
                break;
            case 0x08:                                                                 // the data are complete
                stream.Finish();
                break;
            case 0x3C:
                edit = false;
                Boot();
                break;
            case 0x3F:
                timeout &= !edit;
                break;
            case 0x75:
                scans = 0;
                if(edit && flash != null)
                {
                    Select(new ShiftRegister(32, 0, _ =>
                    {
                        if(++scans == eraseScans)
                        {
                            flash = Enumerable.Repeat((byte)0xFF, flash.Length).ToArray();
                        }
                    }));
                }
                break;
            case 0x71:
                address = -1;
                if(edit && flash != null)
                {
                    Select(new ShiftRegister(32, 0, Program));
                }
                break;
            case 0x3D:
                if(edit && flash != null && !Device.Configured)
                {
                    levels = 0xFF;
                    Select(new ShiftRegister(8, () => (ulong)Turn(levels & 0x7F | (pins.Level ? 0x80 : 0)), value => Drive(Turn((int)value))));
                }
                break;
            case 0x16:
                if(arora2 && !Device.Configured)
                {
                    Select(new BitRegister(Device.Spi.Bit, Device.Spi.Select, Device.Spi.Release));
                }
                spiNext = arora5;                                                      // from the next Test-Logic-Reset on
                break;
            case 0x7A:
                Device.Log(LogLevel.Warning, "The debug port of the processor is not emulated");
                break;
            }
        }

        /// <summary>The first word is the address, the others go into its row.</summary>
        private void Program(ulong value)
        {
            if(address < 0)
            {
                address = (long)(value & 0xFFFFFFC0);
                left = 64;
                return;
            }
            if(left == 0 || 4 * address + 4 > flash.Length)
            {
                Device.Log(LogLevel.Warning, "The flash has no word 0x{0:X}", address);
                return;
            }
            for(var i = 0; i < 4; i++)
            {
                flash[4 * address + i] &= (byte)(value >> 24 - 8 * i);
            }
            address++;
            left--;
        }

        /// <summary>
        /// The boundary register: for each pin of the flash a level and, below it, 1 if the chip does not drive the pin;
        /// from bit 0 on clock, select, data out, data in. On the GW1NSR-4C the order of the pins is the other way round.
        /// </summary>
        private void Drive(int value)
        {
            bool Pin(int number) => (value >> 2 * number & 3) != 0;                    // not driven: pulled up
            var before = levels;
            levels = value;
            if(Pin(1))
            {
                if(selected)
                {
                    pins.Release();
                }
                selected = false;
                return;
            }
            if(!selected)
            {
                pins.Select();
                selected = true;
            }
            else if(Pin(0) && (before & 2) == 0)
            {
                pins.Clock(Pin(2));
            }
        }

        private int Turn(int value)
        {
            return !mirroredPins ? value : value >> 6 & 3 | value >> 2 & 0x0C | value << 2 & 0x30 | value << 6 & 0xC0;
        }

        private void Judge()
        {
            if(arrived && !refused && stream.Problem != "")
            {
                refused = true;
                Device.Refuse(stream.Problem);
            }
        }

        private void Start()
        {
            if(!arrived)
            {
                return;
            }
            arrived = false;
            if(stream.Complete)
            {
                userCode = stream.UserCode ?? userCode;
                Device.Configure(stream.Data);
            }
            else if(!refused)
            {
                refused = true;
                Device.Refuse("the data end before the command that starts the design");
            }
        }

        /// <summary>The chip configures itself: from its own flash if that has the mark, else from the SPI flash.</summary>
        private void Boot()
        {
            Device.Clear();
            Device.Problem = "";
            arrived = refused = timeout = false;
            userCode = 0;
            stream.Restart();
            if(flash != null && flash[0] == 'G' && flash[1] == 'W' && flash[2] == '1' && flash[3] == 'N')
            {
                for(var i = 24; i < flash.Length && !stream.Over; i++)
                {
                    stream.Feed(flash[i]);
                }
            }
            else if(Device.HasFlash)
            {
                const int piece = 1 << 14;
                for(long at = 0; at < 1 << 25 && !stream.Over && (stream.Synchronized || at < 1 << 16); at += piece)
                {
                    foreach(var value in Device.Spi.Read(at, piece))
                    {
                        stream.Feed(value);
                        if(stream.Over)
                        {
                            break;
                        }
                    }
                }
            }
            if(stream.Complete)
            {
                userCode = stream.UserCode ?? 0;
                Device.Configure(stream.Data);
                return;
            }
            timeout = arora5 && stream.Problem == "";
            if(stream.Problem != "")
            {
                Device.Refuse(stream.Problem);
            }
            else if(stream.Synchronized)
            {
                Device.Refuse("the data end before the command that starts the design");
            }
        }

        private double Now => PartTime.Now(Device.GetMachine());

        private uint Status
        {
            get
            {
                var value = (stream.ChecksumError ? 1u : 0) | (stream.WrongPart ? 4u : 0) | (timeout ? 0x218u : 0)
                    | (busyUntil > 0 && Now < busyUntil ? 0 : 0x20u) | (stream.Synchronized && !Device.Configured ? 0x40u : 0) | (edit ? 0x80u : 0)
                    | (Device.Configured || (arrived && stream.Complete) ? 0x6000u : 0);
                if(arora5)
                {
                    return value | 0x30000000u | (Device.Configured ? 0x40040000u : 0);  // fuses read, initialised; woken up, checksum compared
                }
                return value | 0x19000u | (flash != null ? 0x20000u : 0);              // valid, ready, power-on; the flash is locked
            }
        }

        private readonly GowinBitstream stream;
        private readonly FlashPins pins;
        private readonly bool arora2, arora5, mirroredPins;
        private readonly int eraseScans;
        private byte[] flash;
        private bool edit, arrived, refused, timeout, spiNext, selected;
        private int scans, left, levels, answers, pulses, low, high;
        private long address;
        private uint userCode;
        private double busyUntil;
    }

    /// <summary>A port that can turn the JTAG pins themselves to another use; the chain gives it every clock then.</summary>
    public interface IJtagPins
    {
        bool TakesPins { get; }

        /// <summary>The level at TDO now, before the next rising edge of the clock.</summary>
        bool PinOut { get; }

        /// <summary>The rising edge of one clock.</summary>
        void Pins(bool tms, bool tdi);
    }

    /// <summary>
    /// A Gowin bitstream, byte by byte: the mark A5C3, then commands of 4 or 8 bytes and the frames. Every frame ends with
    /// its checksum and six bytes FF; that is also how the end of a frame is found, so no table of lengths is needed and
    /// compressed files work alike. A frame whose checksum is wrong has no end, which is refused as a checksum error.
    /// </summary>
    public class GowinBitstream
    {
        public GowinBitstream(uint idcode, bool checksums)
        {
            this.idcode = idcode;
            this.checksums = checksums;
            Restart();
        }

        public bool Synchronized { get; private set; }
        public bool Complete { get; private set; }
        public bool WrongPart { get; private set; }
        public bool ChecksumError { get; private set; }
        public string Problem { get; private set; } = "";
        public uint? UserCode { get; private set; }
        public bool Over => Complete || Problem != "";
        /// <summary>From the mark on.</summary>
        public byte[] Data => data.ToArray();

        public void Restart()
        {
            data.Clear();
            Synchronized = Complete = WrongPart = ChecksumError = framesSeen = false;
            Problem = "";
            UserCode = null;
            crc = 0;
            steps = Steps().GetEnumerator();
            steps.MoveNext();
        }

        public void Feed(byte value)
        {
            input = value;
            if(Synchronized)
            {
                data.Add(value);
            }
            if(!Over)
            {
                steps.MoveNext();
            }
        }

        /// <summary>The tool says that the data are complete: counts where the end is not recognized here.</summary>
        public void Finish()
        {
            Complete |= !checksums && framesSeen && Problem == "";
        }

        /// <summary>The way through the bitstream; each step takes the next byte in <c>input</c>.</summary>
        private IEnumerable<bool> Steps()
        {
            byte before = 0;
            while(true)
            {
                yield return true;
                if(before == 0xA5 && input == 0xC3)
                {
                    break;
                }
                before = input;
            }
            data.Clear();
            data.AddRange(new byte[] { 0xA5, 0xC3 });
            Synchronized = true;
            while(true)
            {
                yield return true;
                var command = input & 0x7F;
                if(input == 0xFF)
                {
                    continue;
                }
                var length = Array.IndexOf(shortCommands, command) >= 0 ? 4 : Array.IndexOf(longCommands, command) >= 0 ? 8 : 0;
                if(length == 0)
                {
                    break;
                }
                var counts = command != 0x52;                                          // the address in the SPI flash is not summed up
                ulong word = input;
                if(counts)
                {
                    Sum(input);
                }
                for(var i = 1; i < length; i++)
                {
                    yield return true;
                    word = word << 8 | input;
                    if(counts)
                    {
                        Sum(input);
                    }
                }
                switch(command)
                {
                case 0x06:
                    if((((uint)word ^ idcode) & 0x0FFFFFFF) != 0)                      // the highest digit is the revision
                    {
                        WrongPart = true;
                        Problem = $"the file is for another part (IDCODE 0x{(uint)word:X8}, this one has 0x{idcode:X8})";
                    }
                    break;
                case 0x0A:
                    UserCode = (uint)word;
                    break;
                case 0x08:
                    Complete = framesSeen;
                    break;
                }
                if(command != 0x3B)
                {
                    continue;
                }
                framesSeen = true;
                if(!checksums || (word >> 23 & 1) == 0)
                {
                    break;
                }
                for(var frame = (int)(word & 0xFFFF); frame >= 0; frame--)
                {
                    // the last 8 bytes must be the sum of all before them and six times FF; after the last frame: 18 times FF and the sum
                    ulong last = 0;
                    var sums = new int[8];
                    var end = false;
                    for(var i = 0; !end; i++)
                    {
                        yield return true;
                        last = last << 8 | input;
                        sums[i & 7] = crc;
                        var sum = sums[i + 1 & 7];                                     // before the last 8 bytes
                        Sum(input);
                        end = frame > 0 ? i >= 7 && last == ((ulong)(sum & 0xFF) << 56 | (ulong)(sum >> 8) << 48 | 0xFFFFFFFFFFFF)
                            : i == 19 && (last & 0xFFFF) == (ulong)((tail & 0xFF) << 8 | tail >> 8);
                        tail = frame == 0 && i == 17 ? crc : tail;
                        if(i > (frame == 0 ? 19 : 8192))
                        {
                            ChecksumError = true;
                            Problem = "the checksum is wrong";
                            yield break;
                        }
                    }
                    crc = 0;
                    for(var i = 0; frame > 0 && i < 6; i++)
                    {
                        Sum(0xFF);
                    }
                }
            }
            // the rest is not looked at; the end is the user code, 8 times FF and the command that starts the design
            var window = new Queue<byte>();
            while(true)
            {
                yield return true;
                window.Enqueue(input);
                if(window.Count > 20)
                {
                    window.Dequeue();
                }
                if(input == 0 && window.Count == 20)
                {
                    var bytes = window.ToArray();
                    if(bytes[0] == 0x0A && bytes[16] == 0x08 && bytes[17] == 0 && bytes[18] == 0 && bytes.Skip(8).Take(8).All(b => b == 0xFF))
                    {
                        UserCode = (uint)(bytes[4] << 24 | bytes[5] << 16 | bytes[6] << 8 | bytes[7]);
                        Complete = true;
                    }
                }
            }
        }

        private void Sum(byte value)
        {
            crc = crc >> 8 ^ table[(crc ^ value) & 0xFF];
        }

        private static int[] MakeTable()
        {
            return Enumerable.Range(0, 256).Select(value =>
            {
                for(var bit = 0; bit < 8; bit++)
                {
                    value = (value & 1) != 0 ? value >> 1 ^ 0xA001 : value >> 1;
                }
                return value;
            }).ToArray();
        }

        private readonly uint idcode;
        private readonly bool checksums;
        private readonly List<byte> data = new List<byte>();
        private IEnumerator<bool> steps;
        private byte input;
        private int crc, tail;
        private bool framesSeen;

        private static readonly int[] table = MakeTable();
        private static readonly int[] shortCommands = { 0x08, 0x0B, 0x12, 0x3B };
        private static readonly int[] longCommands = { 0x06, 0x0A, 0x10, 0x51, 0x52, 0x62, 0x68 };
    }
}
