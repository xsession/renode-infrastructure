//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Lumissil IS31FL3741(A) 39 x 9 dot matrix LED driver (Adafruit's 13 x 9 RGB matrix and LED glasses), I2C address
    /// 01100 A2 A1 (0x30 ADDR to GND, 0x33 VCC, 0x31 SCL, 0x32 SDA). IS31FL3741A data sheet Rev. C:
    /// <list type="bullet">
    /// <item>FDh command register (write only) selects page 0-4; it is locked: writing C5h to FEh (write lock) allows one
    /// write of FDh, after which FEh reads 00h again. FCh ID register reads the device's 8-bit slave address (0x60 with
    /// ADDR to GND). F0h interrupt mask, F1h interrupt status (open/short detection: here never set).</item>
    /// <item>PG0 / PG1: PWM, one byte a dot; PG2 / PG3 scaling (same layout). PG0 00h-B3h is CS1-CS30 x SW1-SW6 (CS
    /// first: address = 30 x (SW - 1) + CS - 1); PG1 00h-59h is CS1-CS30 x SW7-SW9, 5Ah-AAh CS31-CS39 x SW1-SW9
    /// (address = 5Ah + CS - 31 + 9 x (SW - 1)) (figure 8).</item>
    /// <item>PG4 function: 00h configuration (SSD bit 0: 1 normal operation, 0 software shutdown; OSDE 2:1; LGC 3; SWS 7:4
    /// - 0000 SW1-9, 0001-0111 fewer SW lines, 1000 no scan), 01h global current GCC, 02h pull-up/down (55h),
    /// 03h-2Fh open/short (read only, 0 here), 36h PWM frequency, 3Fh reset (AEh resets all registers).</item>
    /// <item>Register addresses count up within a page on writes and reads.</item>
    /// </list>
    /// <see cref="Pwm"/>, <see cref="Scaling"/> read a dot (CS x = 1-39, SW y = 1-9); <see cref="Light"/> is the dot's
    /// output relative to full, PWM x scaling x GCC / 255^3 x 255 (0-255; formulas 1 and 3 with the peak current
    /// normalised), 0 in shutdown or on an SW line SWS leaves off. Not modelled: open/short detection, the de-ghosting
    /// resistors, the interrupt pin.
    /// </summary>
    public class IS31FL3741 : II2CPeripheral, Video.IDisplayFrameSource
    {
        public IS31FL3741(IMachine machine, int address = 0x30)
        {
            this.address = address;
            Reset();
        }

        public void Reset()
        {
            Array.Clear(pwm0, 0, pwm0.Length);
            Array.Clear(pwm1, 0, pwm1.Length);
            Array.Clear(scale0, 0, scale0.Length);
            Array.Clear(scale1, 0, scale1.Length);
            Array.Clear(function, 0, function.Length);
            function[0x02] = 0x55;
            Page = 0;
            unlocked = false;
            interruptMask = 0;
            pointer = 0;
            Writes = 0;
        }

        public int Page { get; private set; }
        public int Writes { get; private set; }
        public bool Shutdown => (function[0] & 1) == 0;
        public int GlobalCurrent => function[1];
        public int Configuration => function[0];

        public int Pwm(int cs, int sw) => Cell(cs, sw, pwm0, pwm1);
        public int Scaling(int cs, int sw) => Cell(cs, sw, scale0, scale1);

        public int Light(int cs, int sw)
        {
            if(Shutdown || cs < 1 || cs > 39 || sw < 1 || sw > 9)
            {
                return 0;
            }
            var sws = function[0] >> 4;
            var lines = sws == 0 ? 9 : sws <= 7 ? 9 - sws : sws == 8 ? 0 : 9;
            if(sw > lines)
            {
                return 0;
            }
            return (int)Math.Round((double)Pwm(cs, sw) * Scaling(cs, sw) * GlobalCurrent / (255.0 * 255.0 * 255.0) * 255.0);
        }

        /// <summary>Dots with a light above 0.</summary>
        public int LitDots
        {
            get
            {
                var n = 0;
                for(var sw = 1; sw <= 9; sw++)
                {
                    for(var cs = 1; cs <= 39; cs++)
                    {
                        if(Light(cs, sw) > 0)
                        {
                            n++;
                        }
                    }
                }
                return n;
            }
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            pointer = data[0];
            for(var i = 1; i < data.Length; i++)
            {
                WriteRegister(pointer, data[i]);
                if(pointer < 0xF0)
                {
                    pointer = (pointer + 1) & 0xFF;
                }
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = ReadRegister(pointer);
                if(pointer < 0xF0)
                {
                    pointer = (pointer + 1) & 0xFF;
                }
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        public int FrameWidth => 39;
        public int FrameHeight => 9;
        public bool FrameIsGrey => true;

        public byte[] RenderFrame()
        {
            var frame = new byte[39 * 9];
            for(var sw = 1; sw <= 9; sw++)
            {
                for(var cs = 1; cs <= 39; cs++)
                {
                    frame[(sw - 1) * 39 + cs - 1] = (byte)Light(cs, sw);
                }
            }
            return frame;
        }

        private static int Index(int cs, int sw, out bool second)
        {
            if(cs <= 30)
            {
                second = sw > 6;
                return second ? 30 * (sw - 7) + cs - 1 : 30 * (sw - 1) + cs - 1;
            }
            second = true;
            return 0x5A + cs - 31 + 9 * (sw - 1);
        }

        private static int Cell(int cs, int sw, byte[] first, byte[] second)
        {
            if(cs < 1 || cs > 39 || sw < 1 || sw > 9)
            {
                return -1;
            }
            var i = Index(cs, sw, out var two);
            return two ? second[i] : first[i];
        }

        private void WriteRegister(int register, byte value)
        {
            Writes++;
            switch(register)
            {
            case 0xFD:
                if(unlocked && value <= 4)
                {
                    Page = value;
                }
                unlocked = false;
                return;
            case 0xFE:
                unlocked = value == 0xC5;
                return;
            case 0xF0:
                interruptMask = value;
                return;
            case 0xF1:
            case 0xFC:
                return;
            }
            switch(Page)
            {
            case 0: if(register <= 0xB3) { pwm0[register] = value; } break;
            case 1: if(register <= 0xAA) { pwm1[register] = value; } break;
            case 2: if(register <= 0xB3) { scale0[register] = value; } break;
            case 3: if(register <= 0xAA) { scale1[register] = value; } break;
            case 4:
                if(register == 0x3F)
                {
                    if(value == 0xAE)
                    {
                        Reset();
                    }
                }
                else if(register == 0x00 || register == 0x01 || register == 0x02 || register == 0x36)
                {
                    function[register] = value;
                }
                break;
            }
        }

        private byte ReadRegister(int register)
        {
            switch(register)
            {
            case 0xFC: return (byte)(address << 1);
            case 0xFE: return (byte)(unlocked ? 0xC5 : 0x00);
            case 0xF0: return (byte)interruptMask;
            case 0xF1: return 0;
            case 0xFD: return 0;
            }
            switch(Page)
            {
            case 0: return register <= 0xB3 ? pwm0[register] : (byte)0;
            case 1: return register <= 0xAA ? pwm1[register] : (byte)0;
            case 2: return register <= 0xB3 ? scale0[register] : (byte)0;
            case 3: return register <= 0xAA ? scale1[register] : (byte)0;
            default: return register < function.Length ? function[register] : (byte)0;
            }
        }

        private readonly int address;
        private readonly byte[] pwm0 = new byte[0xB4], pwm1 = new byte[0xAB], scale0 = new byte[0xB4], scale1 = new byte[0xAB];
        private readonly byte[] function = new byte[0x40];
        private bool unlocked;
        private int interruptMask, pointer;
    }
}
