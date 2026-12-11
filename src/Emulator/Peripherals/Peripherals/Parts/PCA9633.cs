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
    /// NXP PCA9633, 4-channel I2C LED driver; on the Waveshare LCD1602 RGB module (address 0x60) it drives the
    /// backlight: PWM0 blue, PWM1 green, PWM2 red (constructor arguments change the order).
    /// <list type="bullet">
    /// <item>A write starts with the control register: bits 7-5 auto-increment (100 all registers, 101 PWM0-3,
    /// 110 GRPPWM/GRPFREQ, 111 PWM0 to GRPFREQ), bits 3-0 the register. Reads return the registers the same way.</item>
    /// <item>Registers: MODE1 (reset 0x91, bit 4 SLEEP stops the oscillator), MODE2 (bit 5 DMBLNK), PWM0-3, GRPPWM
    /// (reset 0xFF), GRPFREQ, LEDOUT (two bits per LED: 00 off, 01 fully on, 10 PWM, 11 PWM and group dimming or
    /// blinking), SUBADR1-3, ALLCALLADR.</item>
    /// <item><see cref="Brightness"/> is the average light of an LED (0 to 1); a blinking group counts with its duty
    /// cycle. Output polarity (INVRT, OUTDRV) is taken as wired for LEDs that light with the output on.</item>
    /// </list>
    /// </summary>
    public class PCA9633 : II2CPeripheral
    {
        public PCA9633(IMachine machine, int redChannel = 2, int greenChannel = 1, int blueChannel = 0)
        {
            this.redChannel = redChannel;
            this.greenChannel = greenChannel;
            this.blueChannel = blueChannel;
            Reset();
        }

        public void Reset()
        {
            Array.Clear(registers, 0, registers.Length);
            registers[0] = 0x91;
            registers[1] = 0x01;
            registers[6] = 0xFF;
            registers[9] = 0xE2;
            registers[10] = 0xE4;
            registers[11] = 0xE8;
            registers[12] = 0xE0;
            pointer = 0;
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            pointer = data[0];
            foreach(var b in data.Skip(1))
            {
                registers[pointer & 0x0F] = b;
                Advance();
            }
        }

        public byte[] Read(int count = 1)
        {
            var result = new byte[count];
            for(var i = 0; i < count; i++)
            {
                result[i] = registers[pointer & 0x0F];
                Advance();
            }
            return result;
        }

        public void FinishTransmission()
        {
        }

        public byte this[int register] => registers[register & 0x0F];

        /// <summary>Average light of LED <paramref name="led"/> (0 to 3), 0 to 1.</summary>
        public double Brightness(int led)
        {
            var mode = (registers[8] >> (2 * led)) & 3;
            var sleep = (registers[0] & 0x10) != 0;
            var pwm = registers[2 + led] / 256.0;
            switch(mode)
            {
            case 1:
                return 1;
            case 2:
                return sleep ? 0 : pwm;
            case 3:
                if(sleep)
                {
                    return 0;
                }
                var group = (registers[1] & 0x20) != 0 ? (registers[6] + 1) / 256.0 : registers[6] / 256.0;
                return pwm * group;
            default:
                return 0;
            }
        }

        /// <summary>The backlight colour, 0xRRGGBB.</summary>
        public uint Colour
        {
            get
            {
                uint Level(int led) => (uint)Math.Round(255 * Brightness(led));
                return Level(redChannel) << 16 | Level(greenChannel) << 8 | Level(blueChannel);
            }
        }

        private void Advance()
        {
            var ai = pointer & 0xE0;
            var reg = pointer & 0x0F;
            switch(ai)
            {
            case 0x80: reg = reg >= 0x0C ? 0 : reg + 1; break;
            case 0xA0: reg = reg >= 5 || reg < 2 ? 2 : reg + 1; break;
            case 0xC0: reg = reg == 6 ? 7 : 6; break;
            case 0xE0: reg = reg >= 7 || reg < 2 ? 2 : reg + 1; break;
            }
            pointer = (byte)(ai | reg);
        }

        private readonly byte[] registers = new byte[16];
        private readonly int redChannel, greenChannel, blueChannel;
        private byte pointer;
    }
}
