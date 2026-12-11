//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Philips PCD8544, the 84 x 48 controller of the Nokia 5110 / 3310 modules, SPI with GPIO input 0 as D/C (low:
    /// command, high: display data) and input 1 as RES (low resets).
    /// <list type="bullet">
    /// <item>Display RAM: 6 banks of 84 bytes; a byte is 8 dots of one column, bit 0 the top one. X address 0x80|X
    /// (0 to 83), Y (bank) address 0x40|Y (0 to 5); data writes advance X then Y (horizontal) or Y then X (function
    /// set V bit), wrapping at the end of the RAM.</item>
    /// <item>Function set 0x20|PD|V|H: PD powers down (blank glass, RAM kept), H selects the extended set
    /// (temperature 0x04-0x07, bias 0x10-0x17, Vop 0x80|value). Display control 0x08|D|E: blank, all on, normal,
    /// inverse. After reset the chip is powered down and blank, as the datasheet says.</item>
    /// <item>The glass is wired as the modules are sold: RAM column 0 at the left, bank 0 at the top. Contrast (Vop)
    /// does not change the frame; a Vop of 0 (the reset value) is still shown, as a frame of a working glass.</item>
    /// </list>
    /// </summary>
    public class PCD8544 : ISPIPeripheral, IGPIOReceiver, Video.IDisplayFrameSource
    {
        public PCD8544(IMachine machine)
        {
            Reset();
        }

        public bool PowerDown => powerDown;
        public int DisplayMode => displayMode;
        public int Vop => vop;

        public void Reset()
        {
            Array.Clear(ram, 0, ram.Length);
            powerDown = true;
            vertical = extended = false;
            displayMode = 0;                            // blank
            vop = 0;
            x = y = 0;
            dc = false;
        }

        public byte Transmit(byte data)
        {
            if(dc)
            {
                Data(data);
            }
            else
            {
                Command(data);
            }
            return 0;
        }

        public void FinishTransmission()
        {
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                dc = value;
            }
            else if(number == 1 && !value)
            {
                Reset();
            }
        }

        public int FrameWidth => Columns;
        public int FrameHeight => Banks * 8;
        public bool FrameIsGrey => true;

        public byte[] RenderFrame()
        {
            var frame = new byte[Columns * Banks * 8];
            if(powerDown || displayMode == 0)
            {
                return frame;
            }
            for(var row = 0; row < Banks * 8; row++)
            {
                for(var column = 0; column < Columns; column++)
                {
                    var on = (ram[(row / 8) * Columns + column] >> (row % 8) & 1) != 0;
                    switch(displayMode)
                    {
                    case 1: on = true; break;          // all segments on
                    case 3: on = !on; break;           // inverse video
                    }
                    frame[row * Columns + column] = on ? (byte)255 : (byte)0;
                }
            }
            return frame;
        }

        private void Command(byte c)
        {
            if((c & 0xF8) == 0x20)                      // function set, in both instruction sets
            {
                powerDown = (c & 0x04) != 0;
                vertical = (c & 0x02) != 0;
                extended = (c & 0x01) != 0;
                return;
            }
            if(extended)
            {
                if((c & 0x80) != 0)
                {
                    vop = c & 0x7F;
                }
                return;                                 // temperature and bias do not change the picture
            }
            if((c & 0x80) != 0)
            {
                x = Math.Min(c & 0x7F, Columns - 1);
            }
            else if((c & 0xC0) == 0x40)
            {
                y = Math.Min(c & 0x07, Banks - 1);
            }
            else if((c & 0xF8) == 0x08)
            {
                displayMode = ((c & 0x04) >> 1) | (c & 0x01);   // D, E: 00 blank, 01 all on, 10 normal, 11 inverse
            }
        }

        private void Data(byte d)
        {
            ram[y * Columns + x] = d;
            if(vertical)
            {
                if(++y == Banks)
                {
                    y = 0;
                    x = (x + 1) % Columns;
                }
            }
            else if(++x == Columns)
            {
                x = 0;
                y = (y + 1) % Banks;
            }
        }

        private const int Columns = 84, Banks = 6;
        private readonly byte[] ram = new byte[Columns * Banks];
        private bool dc, powerDown, vertical, extended;
        private int displayMode, vop, x, y;
    }
}
