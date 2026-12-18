//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// The part the Solomon Systech 16-grey OLED controllers (<see cref="SSD1322"/>, <see cref="SSD1325"/>,
    /// <see cref="SSD1362"/>) share: the host interface, the command parser, the RAM window with its address
    /// pointers and the row (COM) side of the scan. Each controller adds its RAM layout, its column (SEG) mapping
    /// and its own commands.
    /// <list type="bullet">
    /// <item>Interfaces: 4-wire SPI (GPIO input 0 is D/C#: low command, high data), the 8080 bus on GPIO pins
    /// (<see cref="Parallel8080"/>: 0 D/C#, 1 WR#, 3 CS#, 4 RES#, 8-15 D0-D7) and I2C (a control byte before the
    /// bytes: Co bit 7, D/C# bit 6). A falling edge on input 4 (RES#) is the hardware reset.</item>
    /// <item>Parameters: the SSD1322 takes command parameters with D/C# high (its command table), the SSD1325 and
    /// SSD1362 with D/C# low (theirs).</item>
    /// <item>Window: column address 15h (start, end) and row address 75h (start, end) set the window and move the
    /// pointers to its start; data fills it row by row (horizontal increment) or column by column (vertical),
    /// wrapping at its ends (SSD1322 data sheet 10.1.2, SSD1325 Table 15, SSD1362 9.1.1).</item>
    /// <item>Rows: COM pin p shows scan row k (after the display offset A2h, the COM scan direction and the odd/even
    /// COM split), and scan row k shows RAM row (start line A1h + k) (data sheet GDDRAM tables). The glass is
    /// wired to the COM pins once, when the module is made: under the configuration its usual driver sends
    /// (U8g2's init sequence for the module), glass row y shows RAM row y; under any other configuration it shows
    /// what that wiring then shows (flipped, interleaved or shifted).</item>
    /// <item>Command lock FDh with A[2] = 1: every command but FDh and every RAM access is ignored until FDh 12h.</item>
    /// </list>
    /// The remap bits are applied when the glass is read (display time). On the chips the column and nibble
    /// remaps act on RAM access; both give the same picture when the remap is set before the data is written,
    /// as drivers do.
    /// </summary>
    public abstract class SolomonGreyOled : DotMatrixPanel, ISPIPeripheral, II2CPeripheral, IGPIOReceiver
    {
        protected SolomonGreyOled(int width, int height, int bytesPerRow, int ramRows, int bytesPerAddress,
            bool parametersOnData) : base(width, height)
        {
            this.bytesPerRow = bytesPerRow;
            RamRows = ramRows;
            this.bytesPerAddress = bytesPerAddress;
            this.parametersOnData = parametersOnData;
            ram = new byte[bytesPerRow * ramRows];
            bus = new Parallel8080((dc, d) => Byte(dc, (byte)d), Reset);
            bondPin = Enumerable.Range(0, height).ToArray();
        }

        public override int MaxLevel => 15;
        public int RamRows { get; }
        public bool DisplayOn { get; protected set; }
        public bool Locked { get; private set; }
        public int StartLine => startLine;
        public int DisplayOffset => displayOffset;
        public int Mux => mux;
        /// <summary>0 normal, 1 all on (GS15), 2 all off, 3 inverse.</summary>
        public int DisplayMode { get; protected set; }
        public int Commands { get; private set; }
        public long DataWrites { get; private set; }
        public int Column => column;
        public int Row => row;

        public override void Reset()
        {
            Array.Clear(ram, 0, ram.Length);
            command = -1;
            parameters.Clear();
            ramWrite = false;
            Locked = false;
            DisplayOn = false;
            DisplayMode = 0;
            Commands = 0;
            DataWrites = 0;
            sub = 0;
            segRam = null;
            ResetRegisters();
        }

        /// <summary>The registers to their reset values (the subclass sets its own, then calls this).</summary>
        protected virtual void ResetRegisters()
        {
            columnStart = column = 0;
            columnEnd = ColumnAddresses - 1;
            rowStart = row = 0;
            rowEnd = RamRows - 1;
            startLine = 0;
            displayOffset = 0;
            mux = Coms;
            comReverse = false;
            comSplit = false;
            verticalIncrement = false;
        }

        // ---- host interfaces ----

        public byte Transmit(byte data)
        {
            Byte(bus.DataSelected, data);
            return 0;
        }

        public void FinishTransmission()
        {
        }

        public void OnGPIO(int number, bool value)
        {
            bus.OnGPIO(number, value);
        }

        public void Write(byte[] data)
        {
            var i = 0;
            while(i < data.Length)
            {
                var control = data[i++];
                var dc = (control & 0x40) != 0;
                if((control & 0x80) != 0)
                {
                    if(i < data.Length)
                    {
                        Byte(dc, data[i++]);
                    }
                    continue;
                }
                for(; i < data.Length; i++)
                {
                    Byte(dc, data[i]);
                }
            }
        }

        public byte[] Read(int count = 1)
        {
            return new byte[count];
        }

        /// <summary>One byte with D/C# low (command or, on parts that take them so, parameter) or high.</summary>
        public void Byte(bool dc, byte b)
        {
            var wantsParameter = command >= 0 && parameters.Count < needed;
            if(wantsParameter && dc == parametersOnData)
            {
                parameters.Add(b);
                if(parameters.Count == needed)
                {
                    Run();
                }
                return;
            }
            if(!dc)
            {
                Commands++;
                command = b;
                parameters.Clear();
                ramWrite = false;
                needed = ParameterCount(b);
                if(needed == 0)
                {
                    Run();
                }
                return;
            }
            if(Locked || !(ramWrite || !NeedsWriteCommand))
            {
                return;
            }
            WriteData(b);
        }

        private void Run()
        {
            var c = (byte)command;
            if(Locked && c != 0xFD)
            {
                return;
            }
            if(c == 0xFD && parameters.Count == 1)
            {
                Locked = (parameters[0] & 0x04) != 0;
                return;
            }
            Execute(c, parameters);
        }

        // ---- RAM ----

        /// <summary>True when data goes to RAM only after a write RAM command (SSD1322 5Ch).</summary>
        protected virtual bool NeedsWriteCommand => false;

        protected int ColumnAddresses => bytesPerRow / bytesPerAddress;

        protected void StartRamWrite()
        {
            ramWrite = true;
            sub = 0;
        }

        protected byte RamByte(int ramRow, int index) => ram[ramRow * bytesPerRow + index];

        protected void SetRamByte(int ramRow, int index, byte value)
        {
            if(ramRow >= 0 && ramRow < RamRows && index >= 0 && index < bytesPerRow)
            {
                ram[ramRow * bytesPerRow + index] = value;
            }
        }

        private void WriteData(byte b)
        {
            DataWrites++;
            SetRamByte(row, column * bytesPerAddress + sub, b);
            if(++sub < bytesPerAddress)
            {
                return;
            }
            sub = 0;
            if(verticalIncrement)
            {
                if(row++ >= rowEnd)
                {
                    row = rowStart;
                    if(column++ >= columnEnd)
                    {
                        column = columnStart;
                    }
                }
            }
            else if(column++ >= columnEnd)
            {
                column = columnStart;
                if(row++ >= rowEnd)
                {
                    row = rowStart;
                }
            }
        }

        protected void SetColumnWindow(int start, int end)
        {
            columnStart = column = Math.Min(start, ColumnAddresses - 1);
            columnEnd = Math.Min(end, ColumnAddresses - 1);
            sub = 0;
        }

        protected void SetRowWindow(int start, int end)
        {
            rowStart = row = Math.Min(start, RamRows - 1);
            rowEnd = Math.Min(end, RamRows - 1);
            sub = 0;
        }

        // ---- rows ----

        /// <summary>COM pins of the chip (the odd/even split pairs pin n with pin n + Coms / 2).</summary>
        protected abstract int Coms { get; }

        /// <summary>The RAM row COM pin <paramref name="pin"/> shows now, or -1 when that pin is not scanned.</summary>
        protected int ScanRow(int pin)
        {
            var coms = Coms;
            if(pin < 0 || pin >= coms)
            {
                return -1;
            }
            var index = comSplit ? (pin < coms / 2 ? 2 * pin : 2 * (pin - coms / 2) + 1) : pin;
            index = ((index - displayOffset) % coms + coms) % coms;
            if(index >= mux)
            {
                return -1;
            }
            var k = comReverse ? mux - 1 - index : index;
            return (startLine + k) % RamRows;
        }

        /// <summary>Wire the glass: glass row y to the COM pin that shows RAM row <paramref name="firstRow"/> + y
        /// under the configuration <paramref name="configure"/> sets and, when <paramref name="glassPixel"/> is given,
        /// glass column x to the SEG pin that shows RAM byte column c, nibble n (1 high) = glassPixel(x) under it.</summary>
        protected void BondRows(Action configure, int firstRow, Func<int, (int, int)> glassPixel = null)
        {
            configure();
            if(glassPixel != null)
            {
                glassSeg = new int[Width];
                for(var x = 0; x < Width; x++)
                {
                    var (c, n) = glassPixel(x);
                    glassSeg[x] = SegOf(c, n);
                }
            }
            for(var y = 0; y < Height; y++)
            {
                bondPin[y] = -1;
                for(var p = 0; p < Coms; p++)
                {
                    if(ScanRow(p) == (firstRow + y) % RamRows)
                    {
                        bondPin[y] = p;
                        break;
                    }
                }
            }
            Reset();
        }

        // ---- the glass ----

        protected override int Level(int x, int y)
        {
            if(!DisplayOn)
            {
                return 0;
            }
            var r = ScanRow(bondPin[y]);
            if(r < 0)
            {
                return 0;
            }
            switch(DisplayMode)
            {
            case 1: return 15;
            case 2: return 0;
            }
            var v = RamLevel(x, r);
            return DisplayMode == 3 ? 15 - v : v;
        }

        /// <summary>The 4-bit value of the RAM row <paramref name="ramRow"/> that glass column x shows now (by default
        /// through the SEG wiring <see cref="BondRows"/> made and <see cref="SegOf"/>).</summary>
        protected virtual int RamLevel(int x, int ramRow)
        {
            if(glassSeg == null)
            {
                return 0;
            }
            if(segRam == null)
            {
                segRam = new int[2 * bytesPerRow];
                for(var i = 0; i < segRam.Length; i++)
                {
                    segRam[i] = -1;
                }
                for(var c = 0; c < bytesPerRow; c++)
                {
                    for(var n = 0; n < 2; n++)
                    {
                        var seg = SegOf(c, n);
                        if(seg >= 0 && seg < segRam.Length)
                        {
                            segRam[seg] = 2 * c + n;
                        }
                    }
                }
            }
            var g = glassSeg[x];
            var r = g < 0 || g >= segRam.Length ? -1 : segRam[g];
            if(r < 0)
            {
                return 0;
            }
            var b = RamByte(ramRow, r / 2);
            return (r & 1) != 0 ? b >> 4 : b & 0x0F;
        }

        /// <summary>The SEG pin RAM byte column <paramref name="c"/>, nibble <paramref name="n"/> (1: D[7:4]) drives under
        /// the current re-map (two pixels a byte parts); -1 when none.</summary>
        protected virtual int SegOf(int c, int n)
        {
            return -1;
        }

        /// <summary>Call when a re-map that moves columns changed.</summary>
        protected void ColumnsChanged()
        {
            segRam = null;
        }

        protected abstract int ParameterCount(byte command);

        protected abstract void Execute(byte command, List<byte> p);

        protected readonly Parallel8080 bus;
        protected int columnStart, columnEnd, rowStart, rowEnd, column, row;
        protected int startLine, displayOffset, mux;
        protected bool comReverse, comSplit, verticalIncrement;
        private readonly byte[] ram;
        private readonly int bytesPerRow, bytesPerAddress;
        private readonly bool parametersOnData;
        private readonly int[] bondPin;
        private int[] glassSeg, segRam;
        private readonly List<byte> parameters = new List<byte>();
        private int command, needed, sub;
        private bool ramWrite;
    }
}
