//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Toshiba T6963C (and RA6963) graphic LCD controller with its display RAM, on its 8-bit parallel bus driven from GPIO
    /// (the <see cref="Parallel8080"/> inputs: 0 C/D - high: command, low: data -, 1 /WR, 2 /RD, 3 /CE, 4 /RESET,
    /// 8-15 D0-D7). Commands follow their data bytes (one or two, low byte first). Command set (Toshiba T6963C application
    /// note / data sheet, as summarised by the hallikainen.org T6963C page):
    /// <list type="bullet">
    /// <item>Register set: 21 cursor pointer (X, Y), 22 offset register (CG RAM at offset x 0x800), 24 address pointer.
    /// Control word set: 40 text home, 41 text area (bytes a line), 42 graphic home, 43 graphic area.</item>
    /// <item>Mode set 80-8F: CG (bit 3: external CG RAM for all codes), MD2-0 000 OR, 001 XOR, 010 AND, 100 text attribute.
    /// Display mode 90-9F: GRPH (bit 3), TEXT (bit 2), CUR (bit 1), BLK (bit 0). Cursor pattern A0-A7 (1-8 lines).</item>
    /// <item>Data auto write B0 (each data byte to the address pointer, then +1), auto read B1, auto reset B2; data write
    /// C0 (+1), C2 (-1), C4 (pointer unchanged); bit set/reset F0-FF (S/R bit 3, bit 2-0 with 7 the left dot).</item>
    /// </list>
    /// The glass: <paramref name="width"/> x <paramref name="height"/> dots with <paramref name="fontWidth"/> (FS pin: 8 or
    /// 6) dots a byte or character: graphics bytes with the left dot in the highest of the used bits; text codes are
    /// ASCII - 0x20 (codes 0x80-0xFF from CG RAM with internal CG, all codes from CG RAM with external CG), combined with
    /// the graphics by the mode (OR, XOR, AND). <see cref="Pixel"/> is 1 for a dark dot.
    /// Not modelled / chosen here: the bus is write only (status and data reads are not driven back: the
    /// <see cref="Parallel8080"/> does not drive pins), screen peek/copy, the cursor and blinking, text attribute mode
    /// (shows the text only); the internal CG ROM is drawn with the HD44780 A00 5 x 7 glyphs of the same ASCII codes (the
    /// T6963C ROM's own glyph shapes are not in any source here).
    /// </summary>
    public class T6963C : DotMatrixPanel, IGPIOReceiver
    {
        public T6963C(IMachine machine, int width = 240, int height = 128, int fontWidth = 8, int ramSize = 8192) : base(width, height)
        {
            if(fontWidth != 6 && fontWidth != 8)
            {
                throw new ArgumentException("fontWidth must be 6 or 8");
            }
            this.fontWidth = fontWidth;
            ram = new byte[Math.Max(1024, Math.Min(65536, ramSize))];
            bus = new Parallel8080((dc, value) => Bus(dc, (byte)value), Reset);
            Reset();
        }

        public override void Reset()
        {
            Array.Clear(ram, 0, ram.Length);
            args.Clear();
            Address = 0;
            TextHome = GraphicHome = 0;
            TextArea = GraphicArea = 0;
            Offset = 0;
            Mode = 0;
            DisplayMode = 0;
            CursorX = CursorY = 0;
            autoWrite = autoRead = false;
            Commands = 0;
        }

        public void OnGPIO(int number, bool value)
        {
            bus.OnGPIO(number, value);
        }

        public int Address { get; private set; }
        public int TextHome { get; private set; }
        public int TextArea { get; private set; }
        public int GraphicHome { get; private set; }
        public int GraphicArea { get; private set; }
        public int Offset { get; private set; }
        public int Mode { get; private set; }
        public int DisplayMode { get; private set; }
        public int CursorX { get; private set; }
        public int CursorY { get; private set; }
        public int Commands { get; private set; }
        public bool GraphicsOn => (DisplayMode & 0x08) != 0;
        public bool TextOn => (DisplayMode & 0x04) != 0;
        public bool AutoWrite => autoWrite;

        /// <summary>Display RAM byte.</summary>
        public int Ram(int address) => address >= 0 && address < ram.Length ? ram[address] : -1;

        protected override int Level(int x, int y)
        {
            bool graphic = false, text = false;
            var column = x / fontWidth;
            var bit = fontWidth - 1 - x % fontWidth;
            if(GraphicsOn && (Mode & 0x04) == 0)
            {
                var a = GraphicHome + y * GraphicArea + column;
                graphic = (ram[a & (ram.Length - 1)] >> bit & 1) != 0;
            }
            if(TextOn)
            {
                var code = ram[(TextHome + y / 8 * TextArea + column) & (ram.Length - 1)];
                text = Glyph(code, x % fontWidth, y % 8);
            }
            if(!TextOn)
            {
                return graphic ? 1 : 0;
            }
            if(!GraphicsOn || (Mode & 0x04) != 0)
            {
                return text ? 1 : 0;
            }
            switch(Mode & 0x07)
            {
            case 1: return graphic != text ? 1 : 0;
            case 3: return graphic && text ? 1 : 0;
            default: return graphic || text ? 1 : 0;
            }
        }

        private bool Glyph(byte code, int dx, int dy)
        {
            if((Mode & 0x08) != 0 || code >= 0x80)
            {
                var row = ram[(Offset * 0x800 + code * 8 + dy) & (ram.Length - 1)];
                return (row >> (fontWidth - 1 - dx) & 1) != 0;
            }
            if(dx >= 5 || dy >= 7)
            {
                return false;
            }
            return (HD44780Controller.GlyphColumn(code + 0x20, dx) >> dy & 1) != 0;
        }

        private void Bus(bool command, byte value)
        {
            if(!command)
            {
                if(autoWrite)
                {
                    ram[Address & (ram.Length - 1)] = value;
                    Address = (Address + 1) & 0xFFFF;
                    return;
                }
                args.Add(value);
                if(args.Count > 2)
                {
                    args.RemoveAt(0);
                }
                return;
            }
            Commands++;
            var a0 = args.Count > 0 ? args[0] : 0;
            var a1 = args.Count > 1 ? args[1] : 0;
            var word = a0 | a1 << 8;
            switch(value)
            {
            case 0x21: CursorX = a0; CursorY = a1; break;
            case 0x22: Offset = a0 & 0x1F; break;
            case 0x24: Address = word; break;
            case 0x40: TextHome = word; break;
            case 0x41: TextArea = a0; break;
            case 0x42: GraphicHome = word; break;
            case 0x43: GraphicArea = a0; break;
            case 0xB0: autoWrite = true; autoRead = false; break;
            case 0xB1: autoRead = true; autoWrite = false; break;
            case 0xB2: autoWrite = autoRead = false; break;
            case 0xC0: case 0xC2: case 0xC4:
                ram[Address & (ram.Length - 1)] = (byte)a0;
                Address = (Address + (value == 0xC0 ? 1 : value == 0xC2 ? -1 : 0)) & 0xFFFF;
                break;
            case 0xC1: case 0xC3: case 0xC5:
                Address = (Address + (value == 0xC1 ? 1 : value == 0xC3 ? -1 : 0)) & 0xFFFF;
                break;
            default:
                if((value & 0xF0) == 0x80)
                {
                    Mode = value & 0x0F;
                }
                else if((value & 0xF0) == 0x90)
                {
                    DisplayMode = value & 0x0F;
                }
                else if((value & 0xF0) == 0xF0)
                {
                    var i = Address & (ram.Length - 1);
                    var mask = 1 << (value & 7);
                    ram[i] = (byte)((value & 0x08) != 0 ? ram[i] | mask : ram[i] & ~mask);
                }
                break;
            }
            args.Clear();
        }

        private readonly byte[] ram;
        private readonly int fontWidth;
        private readonly Parallel8080 bus;
        private readonly System.Collections.Generic.List<byte> args = new System.Collections.Generic.List<byte>();
        private bool autoWrite, autoRead;
    }
}
