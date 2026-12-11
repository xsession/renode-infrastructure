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
    /// AiP31068L, the I2C character LCD controller of the LCD1602 I2C and LCD1602 RGB modules (address 0x3E): an
    /// HD44780 instruction set (<see cref="HD44780Controller"/>, 8-bit interface) behind a control byte before each
    /// byte or run: Co (bit 7, 1 = one more control byte follows the data byte) and RS (bit 6, 1 = DDRAM/CGRAM data).
    /// The glass is served dot for dot as the <see cref="HD44780"/> does (A00 character ROM and CGRAM). Reading
    /// returns the busy flag (always clear) and the address counter. The RGB backlight of the RGB module is a separate
    /// chip, a <see cref="PCA9633"/> at 0x60: give it as <c>backlight</c> and the frame becomes colour, dark
    /// characters on the backlight colour as on that module (an unlit backlight leaves the glass dark grey).
    /// </summary>
    public class AIP31068 : II2CPeripheral, Video.IDisplayFrameSource
    {
        public AIP31068(IMachine machine, int columns = 16, int rows = 2, PCA9633 backlight = null)
        {
            Controller = new HD44780Controller(columns, rows);
            this.backlight = backlight;
        }

        public HD44780Controller Controller { get; }

        public string Text => Controller.Text;

        public string Line(int row) => Controller.Line(row);

        public void Reset()
        {
            Controller.Reset();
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
                        Controller.Strobe(rs, false, data[i++]);
                    }
                    continue;
                }
                for(; i < data.Length; i++)
                {
                    Controller.Strobe(rs, false, data[i]);
                }
            }
        }

        public byte[] Read(int count = 1)
        {
            return Enumerable.Range(0, count).Select(_ => (byte)(Controller.Address & 0x7F)).ToArray();
        }

        public void FinishTransmission()
        {
        }

        public int FrameWidth => Controller.DotsWide;
        public int FrameHeight => Controller.DotsHigh;
        public bool FrameIsGrey => backlight == null;

        public byte[] RenderFrame()
        {
            var dots = Controller.RenderDots();
            if(backlight == null)
            {
                return dots;
            }
            var light = backlight.Colour;
            var frame = new byte[dots.Length * 3];
            for(var i = 0; i < dots.Length; i++)
            {
                for(var k = 0; k < 3; k++)
                {
                    var level = (int)(light >> (16 - 8 * k) & 0xFF);
                    frame[i * 3 + k] = dots[i] != 0 ? (byte)0x18 : (byte)Math.Max(0x28, level);
                }
            }
            return frame;
        }

        private readonly PCA9633 backlight;
    }
}
