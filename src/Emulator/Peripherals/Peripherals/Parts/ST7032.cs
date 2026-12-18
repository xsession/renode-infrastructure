//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Sitronix ST7032(i) dot matrix character LCD controller on I2C (address 0111110 = 0x3E, the only one; write only),
    /// as on the 8 x 2 / 16 x 2 COG modules (AQM0802, AQM1602, MCCOG21605 ...). Data sheet V1.9:
    /// <list type="bullet">
    /// <item>I2C: a control byte (Co bit 7, RS bit 6) before each data byte while Co = 1; after the last control byte
    /// (Co = 0) only data bytes follow, all instructions (RS = 0) or RAM data (RS = 1). Reads return 0 (the ST7032i cannot
    /// be read over I2C).</item>
    /// <item>The HD44780 instructions (clear, home, entry mode, display on/off, DDRAM address, data) go to the
    /// <see cref="HD44780Controller"/>. Function set 001 DL N DH 0 IS selects the instruction table: IS = 0 cursor/display
    /// shift (0001 S/C R/L x x) and CGRAM address (01 AC5-0); IS = 1 internal OSC (0001 BS F2 F1 F0), ICON address
    /// (0100 AC3-0), power/ICON/contrast (0101 Ion Bon C5 C4), follower control (0110 Fon Rab2-0) and contrast set
    /// (0111 C3-0). After an ICON address, data go to the 16 x 5-bit ICON RAM (address counting up) until a DDRAM or
    /// CGRAM address is set.</item>
    /// <item>After reset (section "Initializing by internal reset circuit"): 1-line mode, display off, OSC F = 100,
    /// ICON off, 1/5 bias, booster and follower off, contrast C5-C0 = 100000.</item>
    /// </list>
    /// Not modelled: the glass's dependence on contrast, booster and follower (the picture shows whenever the display is
    /// on), double height (DH: stored only) and the ICON segments on the glass (<see cref="Icon"/> reads the ICON RAM).
    /// </summary>
    public class ST7032 : II2CPeripheral, Video.IDisplayFrameSource
    {
        public ST7032(IMachine machine, int columns = 16, int rows = 2)
        {
            Controller = new HD44780Controller(columns, rows);
            Reset();
        }

        public HD44780Controller Controller { get; }

        public string Text => Controller.Text;

        public string Line(int row) => Controller.Line(row);

        public bool DisplayOn => Controller.DisplayOn;

        /// <summary>Instruction table 1 selected (IS).</summary>
        public bool ExtendedTable { get; private set; }

        public bool DoubleHeight { get; private set; }

        /// <summary>Contrast C5-C0 (0-63).</summary>
        public int Contrast { get; private set; }

        public bool IconOn { get; private set; }
        public bool BoosterOn { get; private set; }
        public bool FollowerOn { get; private set; }
        public int FollowerRatio { get; private set; }
        public bool QuarterBias { get; private set; }
        public int Oscillator { get; private set; }

        /// <summary>ICON RAM byte at address 0-15 (5 bits).</summary>
        public int Icon(int address) => address >= 0 && address < 16 ? icon[address] : -1;

        public void Reset()
        {
            Controller.Reset();
            Controller.Strobe(false, false, 0x30);      // 8-bit, 1 line
            ExtendedTable = DoubleHeight = false;
            Contrast = 0x20;
            IconOn = BoosterOn = FollowerOn = QuarterBias = false;
            FollowerRatio = 0;
            Oscillator = 4;
            Array.Clear(icon, 0, icon.Length);
            iconMode = false;
            iconAddress = 0;
        }

        public void Write(byte[] data)
        {
            var i = 0;
            while(i < data.Length)
            {
                var control = data[i++];
                var rs = (control & 0x40) != 0;
                if((control & 0x80) != 0)
                {
                    if(i < data.Length)
                    {
                        Byte(rs, data[i++]);
                    }
                    continue;
                }
                for(; i < data.Length; i++)
                {
                    Byte(rs, data[i]);
                }
            }
        }

        public byte[] Read(int count = 1) => new byte[count];

        public void FinishTransmission()
        {
        }

        public int FrameWidth => Controller.DotsWide;
        public int FrameHeight => Controller.DotsHigh;
        public bool FrameIsGrey => true;
        public byte[] RenderFrame() => Controller.RenderDots();

        private void Byte(bool rs, byte value)
        {
            if(rs)
            {
                if(iconMode)
                {
                    icon[iconAddress] = (byte)(value & 0x1F);
                    iconAddress = (iconAddress + 1) & 0x0F;
                    return;
                }
                Controller.Strobe(true, false, value);
                return;
            }
            if((value & 0xE0) == 0x20)
            {
                // function set: 001 DL N DH 0 IS; the controller sees DL and N
                ExtendedTable = (value & 0x01) != 0;
                DoubleHeight = (value & 0x04) != 0;
                Controller.Strobe(false, false, (byte)(value & 0xF8));
                return;
            }
            if((value & 0x80) != 0)
            {
                iconMode = false;
                Controller.Strobe(false, false, value);
                return;
            }
            if(ExtendedTable && value >= 0x10 && value < 0x80)
            {
                switch(value >> 4)
                {
                case 0x1:
                    QuarterBias = (value & 0x08) != 0;
                    Oscillator = value & 0x07;
                    break;
                case 0x4:
                    iconMode = true;
                    iconAddress = value & 0x0F;
                    break;
                case 0x5:
                    IconOn = (value & 0x08) != 0;
                    BoosterOn = (value & 0x04) != 0;
                    Contrast = (value & 0x03) << 4 | (Contrast & 0x0F);
                    break;
                case 0x6:
                    FollowerOn = (value & 0x08) != 0;
                    FollowerRatio = value & 0x07;
                    break;
                case 0x7:
                    Contrast = (Contrast & 0x30) | (value & 0x0F);
                    break;
                }
                return;
            }
            if((value & 0xC0) == 0x40 || value == 0x01 || (value & 0xFE) == 0x02)
            {
                // set CGRAM address, clear display and return home load the address counter with a CGRAM / DDRAM
                // address (HD44780 instruction set as the data sheet's table): ICON RAM writes end
                iconMode = false;
            }
            Controller.Strobe(false, false, value);
        }

        private readonly byte[] icon = new byte[16];
        private bool iconMode;
        private int iconAddress;
    }
}
