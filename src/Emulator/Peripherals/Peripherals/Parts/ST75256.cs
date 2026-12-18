//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Sitronix ST75256, 256 x 162 dot matrix LCD controller-driver (monochrome or 4-level grey), on SPI with A0 on
    /// GPIO input 0 or the 8080 bus on GPIO pins (<see cref="Parallel8080"/>: 0 A0, 1 WR#, 3 CS#, 4 RST#, 8-15 D0-D7);
    /// a falling edge on input 4 is the hardware reset. Level 1 (mono) / 3 (grey) is the darkest dot.
    /// Facts: ST75256 data sheet V1.6 (Sitronix), command table and 9.2.
    /// <list type="bullet">
    /// <item>Extension command sets: 30h EXT1=0 ("EXT0"), 31h EXT1=1, 38h / 39h; every command parameter comes with
    /// A0 high. EXT0: 94h / 95h sleep out / in, AEh / AFh display, A6h / A7h normal / inverse, 22h / 23h all pixels
    /// off / on, 75h page window (start, end), 15h column window (start, end), BCh data scan direction (MV bit 2:
    /// page direction first, MX bit 1: column reverse, MY bit 0: page inverse), 5Ch write data (address back to
    /// the window start; the data after it goes to RAM until the next command), 08h / 0Ch data format DO (0: LSB on
    /// the bottom, 1: LSB on top - command table), CAh display control (CLD, duty DT: DT + 1 lines, frame inversion),
    /// F0h display mode (bit 0: 4-grey), ABh start line, AAh scroll area (4), 81h Vop (2), 20h power control (1),
    /// A8h / A9h partial in / out, E0h / EEh read-modify-write, D1h / D2h oscillator, D6h / D7h Vop control,
    /// 76h / 77h icon, 6Eh / 6Fh master / slave, 25h NOP. EXT1: 32h analog set-up (3), 51h booster (1), D7h auto read
    /// (1), F0h frame rate (4), F2h temperature range (3), F4h (8), 20h grey levels (16).</item>
    /// <item>RAM 256 columns x 21 pages of 8 rows (mono) or 41 pages of 4 rows (grey, 2 bits a dot). The write fills
    /// the column window and moves to the next page (MV = 0) or the page window first (MV = 1).</item>
    /// <item>Display: line k (0 to duty) shows address row k + start line; MY shows page 20 - p in place of page p
    /// (U8g2's flip sequences rely on that: BCh 03h with the page offset 21 - pages), MX column 255 - x. Both act at
    /// display time here (they do the same as at write time when set before the data, as drivers do).</item>
    /// <item>The glass: <paramref name="width"/> x <paramref name="height"/>, glass column x on SEG x, glass row y on
    /// display line y (the JLX256128 / JLX256160 modules U8g2 drives with BCh 00h, DO = 1).</item>
    /// </list>
    /// </summary>
    public class ST75256 : DotMatrixPanel, ISPIPeripheral, IGPIOReceiver
    {
        public ST75256(IMachine machine, int width = 256, int height = 128) : base(width, height)
        {
            bus = new Parallel8080((dc, d) => Byte(dc, (byte)d), Reset);
            Reset();
        }

        public override int MaxLevel => Grey ? 3 : 1;

        public int Extension { get; private set; }
        public bool Grey { get; private set; }
        public bool DisplayOn { get; private set; }
        public bool Sleep { get; private set; }
        public bool Inverse { get; private set; }
        public bool AllOn { get; private set; }
        public int ScanDirection { get; private set; }
        public bool LsbOnTop { get; private set; }
        public int Duty { get; private set; }
        public int StartLine { get; private set; }
        public int Vop { get; private set; }
        public int PowerControl { get; private set; }
        public int Page => page;
        public int Column => column;
        public int Commands { get; private set; }
        public long DataWrites { get; private set; }

        public override void Reset()
        {
            Array.Clear(dots, 0, dots.Length);
            Extension = 0;
            Grey = false;
            DisplayOn = false;
            Sleep = true;
            Inverse = false;
            AllOn = false;
            ScanDirection = 0;
            LsbOnTop = false;
            Duty = 162;
            StartLine = 0;
            Vop = 0;
            PowerControl = 0;
            xs = 0;
            xe = 255;
            ys = 0;
            ye = 20;
            page = column = 0;
            command = -1;
            writing = false;
            parameters.Clear();
            Commands = 0;
            DataWrites = 0;
        }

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

        public void Byte(bool a0, byte b)
        {
            if(a0)
            {
                if(command >= 0 && parameters.Count < needed)
                {
                    parameters.Add(b);
                    if(parameters.Count == needed)
                    {
                        Run(command, parameters);
                        command = -1;
                    }
                }
                else if(writing)
                {
                    WriteData(b);
                }
                return;
            }
            Commands++;
            writing = false;
            parameters.Clear();
            command = -1;
            switch(b)
            {
            case 0x30: Extension = 0; return;
            case 0x31: Extension = 1; return;
            case 0x38: Extension = 2; return;
            case 0x39: Extension = 3; return;
            }
            needed = ParameterCount(b);
            if(needed == 0)
            {
                Run(b, parameters);
            }
            else
            {
                command = b;
            }
        }

        private int ParameterCount(byte c)
        {
            if(Extension == 0)
            {
                switch(c)
                {
                case 0x15: case 0x75: case 0x81: return 2;
                case 0xBC: case 0xAB: case 0x20: case 0xF0: return 1;
                case 0xCA: return 3;
                case 0xAA: return 4;
                default: return 0;
                }
            }
            if(Extension == 1)
            {
                switch(c)
                {
                case 0x32: case 0xF2: return 3;
                case 0x51: case 0xD7: return 1;
                case 0xF0: return 4;
                case 0xF4: return 8;
                case 0x20: return 16;
                default: return 0;
                }
            }
            return 0;
        }

        private void Run(int c, List<byte> p)
        {
            if(Extension != 0)
            {
                return;
            }
            switch(c)
            {
            case 0x94: Sleep = false; break;
            case 0x95: Sleep = true; break;
            case 0xAE: DisplayOn = false; break;
            case 0xAF: DisplayOn = true; break;
            case 0xA6: Inverse = false; break;
            case 0xA7: Inverse = true; break;
            case 0x22: AllOn = false; break;
            case 0x23: AllOn = true; break;
            case 0x08: LsbOnTop = false; break;
            case 0x0C: LsbOnTop = true; break;
            case 0x15:
                xs = Math.Min(255, (int)p[0]);
                xe = Math.Min(255, (int)p[1]);
                column = xs;
                break;
            case 0x75:
                ys = Math.Min(MaxPage, (int)p[0]);
                ye = Math.Min(MaxPage, (int)p[1]);
                page = ys;
                break;
            case 0x5C:
                page = ys;
                column = xs;
                writing = true;
                break;
            case 0xBC: ScanDirection = p[0] & 7; break;
            case 0xCA: Duty = Math.Min(162, p[1] + 1); break;
            case 0xF0: Grey = (p[0] & 1) != 0; break;
            case 0xAB: StartLine = p[0]; break;
            case 0x81: Vop = (p[0] & 0x3F) | ((p[1] & 0x07) << 6); break;
            case 0x20: PowerControl = p[0]; break;
            }
        }

        private int MaxPage => Grey ? 40 : 20;

        private void WriteData(byte b)
        {
            DataWrites++;
            var rowsPerPage = Grey ? 4 : 8;
            for(var i = 0; i < rowsPerPage; i++)
            {
                int v;
                if(Grey)
                {
                    var shift = LsbOnTop ? 2 * i : 6 - 2 * i;
                    v = (b >> shift) & 3;
                }
                else
                {
                    v = ((b >> (LsbOnTop ? i : 7 - i)) & 1) * 3;
                }
                var r = page * rowsPerPage + i;
                if(r < RamRows)
                {
                    dots[r * 256 + column] = (byte)v;
                }
            }
            if((ScanDirection & 4) == 0)
            {
                if(column++ >= xe)
                {
                    column = xs;
                    if(page++ >= ye)
                    {
                        page = ys;
                    }
                }
            }
            else if(page++ >= ye)
            {
                page = ys;
                if(column++ >= xe)
                {
                    column = xs;
                }
            }
        }

        protected override int Level(int x, int y)
        {
            if(!DisplayOn || Sleep || y >= Duty)
            {
                return 0;
            }
            var max = Grey ? 3 : 1;
            if(AllOn)
            {
                return max;
            }
            var rowsPerPage = Grey ? 4 : 8;
            var a = (y + StartLine) % RamRows;
            var p = a / rowsPerPage;
            if((ScanDirection & 1) != 0)
            {
                p = MaxPage - p;
            }
            var r = p * rowsPerPage + a % rowsPerPage;
            var col = (ScanDirection & 2) != 0 ? 255 - x : x;
            if(r < 0 || r >= RamRows || col < 0 || col > 255)
            {
                return 0;
            }
            var v = dots[r * 256 + col];
            var level = Grey ? v : (v != 0 ? 1 : 0);
            return Inverse ? max - level : level;
        }

        private const int RamRows = 168;
        private readonly byte[] dots = new byte[256 * RamRows];
        private readonly Parallel8080 bus;
        private readonly List<byte> parameters = new List<byte>();
        private int xs, xe, ys, ye, page, column, command, needed;
        private bool writing;
    }
}
