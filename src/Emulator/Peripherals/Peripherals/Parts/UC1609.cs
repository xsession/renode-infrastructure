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
    /// UltraChip UC1609(C), 192 x 64 STN LCD controller-driver, on SPI with CD on GPIO input 0 or the 8080 bus on
    /// GPIO pins (<see cref="Parallel8080"/>: 0 CD, 1 WR#, 3 CS#, 4 RST#, 8-15 D0-D7); a falling edge on input 4 is the
    /// hardware reset. Level 1 is a dark dot. No UC1609 data sheet could be read for this model: the commands follow the
    /// sibling UC1601s data sheet (UltraChip) and the UC1609 notes of U8g2 and of an open UC1609 Arduino driver.
    /// <list type="bullet">
    /// <item>RAM 192 columns x 8 pages (64 rows); a data byte is 8 rows of a column, D0 on top. Column address
    /// 00h-0Fh (low 4 bits) / 10h-1Fh (high 4 bits), page B0h-B7h.</item>
    /// <item>Address control 88h-8Fh: AC[0] wrap around (on at reset), AC[1] page first, AC[2] page decrement. With
    /// wrap on, the column (column first) goes back to 0 past 191 and the page moves on; with it off the column stops
    /// at the end.</item>
    /// <item>Mapping C0h-C7h: LC[2] MY reverses the COM order at once (display time); LC[1] MX writes column CA at
    /// 191 - CA, so it shows only on data written after it (UC1601s: "only take effect after rewriting").</item>
    /// <item>Scroll line 40h-7Fh (the image scrolled up by SL rows), COM end F1h + 1 (CEN, rows after it blank),
    /// inverse A6h / A7h, all pixels on A4h / A5h, display AEh / AFh, potentiometer 81h + 1, bias E8h-EBh, power
    /// 28h-2Fh, temperature 20h-27h, frame rate A0h-A3h, partial display 84h / 85h and F2h / F3h + 1 (kept), system
    /// reset E2h (registers to their defaults, RAM kept), NOP E3h. Parameters come with CD low.</item>
    /// <item>The glass: <paramref name="width"/> x <paramref name="height"/>, glass x on SEG x, wired so that with
    /// MY = 1 (U8g2's set-up C4h) glass row y shows RAM row y.</item>
    /// </list>
    /// </summary>
    public class UC1609 : DotMatrixPanel, ISPIPeripheral, IGPIOReceiver
    {
        public UC1609(IMachine machine, int width = 192, int height = 64) : base(width, height)
        {
            bus = new Parallel8080((dc, d) => Byte(dc, (byte)d), Reset);
            Reset();
        }

        public bool DisplayOn { get; private set; }
        public bool Inverse { get; private set; }
        public bool AllOn { get; private set; }
        public bool MirrorX => (mapping & 2) != 0;
        public bool MirrorY => (mapping & 4) != 0;
        public int Mapping => mapping;
        public int ScrollLine { get; private set; }
        public int ComEnd { get; private set; }
        public int Potentiometer { get; private set; }
        public int Bias { get; private set; }
        public int PowerControl { get; private set; }
        public int AddressControl { get; private set; }
        public int Column => column;
        public int Page => page;
        public int Commands { get; private set; }
        public long DataWrites { get; private set; }

        public override void Reset()
        {
            Array.Clear(ram, 0, ram.Length);
            SystemReset();
        }

        private void SystemReset()
        {
            DisplayOn = false;
            Inverse = false;
            AllOn = false;
            mapping = 0;
            ScrollLine = 0;
            ComEnd = 63;
            Potentiometer = 0xC0;
            Bias = 3;
            PowerControl = 6;
            AddressControl = 1;
            column = 0;
            page = 0;
            command = -1;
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

        public void Byte(bool cd, byte b)
        {
            if(cd)
            {
                WriteData(b);
                return;
            }
            if(command >= 0)
            {
                var c = command;
                command = -1;
                switch(c)
                {
                case 0x81: Potentiometer = b; break;
                case 0xF1: ComEnd = b & 0x3F; break;
                }
                return;
            }
            Commands++;
            if(b < 0x10)
            {
                column = (column & 0xF0) | b;
            }
            else if(b < 0x20)
            {
                column = ((b & 0x0F) << 4) | (column & 0x0F);
            }
            else if(b < 0x28)
            {
            }
            else if(b < 0x30)
            {
                PowerControl = b & 7;
            }
            else if(b >= 0x40 && b < 0x80)
            {
                ScrollLine = b & 0x3F;
            }
            else if(b >= 0x88 && b < 0x90)
            {
                AddressControl = b & 7;
            }
            else if(b >= 0xB0 && b < 0xB8)
            {
                page = b & 7;
            }
            else if(b >= 0xC0 && b < 0xC8)
            {
                mapping = b & 7;
            }
            else if(b >= 0xE8 && b < 0xEC)
            {
                Bias = b & 3;
            }
            else
            {
                switch(b)
                {
                case 0x81: case 0xF1: case 0xF2: case 0xF3: command = b; break;
                case 0xA4: AllOn = false; break;
                case 0xA5: AllOn = true; break;
                case 0xA6: Inverse = false; break;
                case 0xA7: Inverse = true; break;
                case 0xAE: DisplayOn = false; break;
                case 0xAF: DisplayOn = true; break;
                case 0xE2: SystemReset(); break;
                }
            }
        }

        private void WriteData(byte b)
        {
            DataWrites++;
            var ca = MirrorX ? Columns - 1 - column : column;
            if(column < Columns && ca >= 0 && ca < Columns)
            {
                ram[page * Columns + ca] = b;
            }
            var wrap = (AddressControl & 1) != 0;
            var step = (AddressControl & 4) != 0 ? Pages - 1 : 1;
            if((AddressControl & 2) == 0)
            {
                if(column < Columns - 1)
                {
                    column++;
                }
                else if(wrap)
                {
                    column = 0;
                    page = (page + step) % Pages;
                }
            }
            else
            {
                if(page != ((AddressControl & 4) != 0 ? 0 : Pages - 1))
                {
                    page = (page + step) % Pages;
                }
                else if(wrap)
                {
                    page = (page + step) % Pages;
                    column = (column + 1) % Columns;
                }
            }
        }

        protected override int Level(int x, int y)
        {
            if(!DisplayOn || x >= Columns)
            {
                return 0;
            }
            // glass row y is wired to COM 63 - y (MY = 1 shows RAM row y there)
            var pin = 63 - y;
            if(pin < 0 || pin > ComEnd)
            {
                return 0;
            }
            if(AllOn)
            {
                return 1;
            }
            var k = MirrorY ? ComEnd - pin : pin;
            var r = (k + ScrollLine) % 64;
            var v = (ram[(r / 8) * Columns + x] >> (r % 8)) & 1;
            return Inverse ? 1 - v : v;
        }

        private const int Columns = 192, Pages = 8;
        private readonly byte[] ram = new byte[Columns * Pages];
        private readonly Parallel8080 bus;
        private int mapping, column, page, command;
    }
}
