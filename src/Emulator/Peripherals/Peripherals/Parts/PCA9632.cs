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
    /// NXP PCA9632 4-bit Fm+ I2C low power LED driver (data sheet rev. 6, 21 September 2021). Address: 8-pin version
    /// 0x62 (fixed), 10-pin version 0x60 + A1 A0 (figure 5). It keeps the PCA9633's register map (Parts.PCA9633) but
    /// dims differently, so it is its own model:
    /// <list type="bullet">
    /// <item>Control register (7.2, reset 80h): AI2-AI0 and a 4-bit pointer; auto-increment as table 5 (100 all
    /// registers 00h-0Ch, 101 PWM0-3, 110 GRPPWM/GRPFREQ, 111 PWM0 to GRPFREQ). Registers (table 6): MODE1 (reset 91h:
    /// AI2 shown as 1, SLEEP 1, ALLCALL 1; the AI bits read as the control register's), MODE2 (reset 01h: DMBLNK bit 5,
    /// INVRT 4, OCH 3, OUTDRV 2), PWM0-3 (00h), GRPPWM (FFh), GRPFREQ (00h), LEDOUT (00h), SUBADR1-3 (E2h, E4h, E8h),
    /// ALLCALLADR (E0h).</item>
    /// <item>LEDOUT, 2 bits per LED: 00 off, 01 fully on, 10 individual PWM: duty = PWMx / 256 (eq. 1);
    /// 11 PWM and group control. In group dimming (DMBLNK 0) only PWMx[7:2] count (64 steps, eq. 2) and GRPPWM[7:4]
    /// (16 steps, eq. 4): duty = (PWMx &amp; FCh) / 256 · (GRPPWM &amp; F0h) / 256. In group blinking (DMBLNK 1) the
    /// outputs blink with period (GRPFREQ + 1) / 24 s (eq. 7) and on-ratio GRPPWM / 256, using GRPPWM[7:2] while
    /// the blink rate is 24 Hz..6 Hz (GRPFREQ 0..3) and all 8 bits for slower rates (eq. 5, 6); the individual duty
    /// is PWMx / 256 (eq. 3).</item>
    /// <item>SLEEP (MODE1 bit 4) stops the oscillator: PWM and blinking outputs are off (note 2 of table 7); fully on
    /// stays on (it needs no oscillator - an assumption).</item>
    /// </list>
    /// <see cref="Brightness"/>(led) is the average light, 0 to 1 (a blinking output counts with its blink duty);
    /// INVRT / OUTDRV are taken as wired for LEDs that light with the output on (sinking, as on the boards).
    /// <see cref="BlinkPeriod"/>, <see cref="Colour"/> (0xRRGGBB from <c>red/green/blueChannel</c>).
    /// </summary>
    public class PCA9632 : II2CPeripheral
    {
        public PCA9632(IMachine machine, int redChannel = 0, int greenChannel = 1, int blueChannel = 2)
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
            control = 0x80;
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            control = (byte)(data[0] & 0xEF);
            foreach(var b in data.Skip(1))
            {
                var reg = control & 0x0F;
                if(reg == 0)
                {
                    registers[0] = (byte)((registers[0] & 0xE0) | (b & 0x1F));
                }
                else if(reg <= 12)
                {
                    registers[reg] = reg >= 9 ? (byte)(b & 0xFE) : b;
                }
                Advance();
            }
        }

        public byte[] Read(int count = 1)
        {
            var result = new byte[count];
            for(var i = 0; i < count; i++)
            {
                var reg = control & 0x0F;
                result[i] = reg == 0 ? (byte)((control & 0xE0) | (registers[0] & 0x1F)) : reg <= 12 ? registers[reg] : (byte)0;
                Advance();
            }
            return result;
        }

        public void FinishTransmission()
        {
        }

        public byte RegisterValue(int register) => (register & 0x0F) == 0 ? (byte)((control & 0xE0) | (registers[0] & 0x1F)) : registers[register & 0x0F];

        /// <summary>The group blink period in seconds (eq. 7).</summary>
        public double BlinkPeriod => (registers[7] + 1) / 24.0;

        public double Brightness(int led)
        {
            var mode = (registers[8] >> (2 * (led & 3))) & 3;
            var sleep = (registers[0] & 0x10) != 0;
            var pwm = registers[2 + (led & 3)];
            var blink = (registers[1] & 0x20) != 0;
            switch(mode)
            {
            case 1:
                return 1;
            case 2:
                return sleep ? 0 : pwm / 256.0;
            case 3:
                if(sleep)
                {
                    return 0;
                }
                if(!blink)
                {
                    return (pwm & 0xFC) / 256.0 * (registers[6] & 0xF0) / 256.0;
                }
                var group = registers[7] <= 3 ? (registers[6] & 0xFC) : registers[6];
                return pwm / 256.0 * group / 256.0;
            default:
                return 0;
            }
        }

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
            var ai = control & 0xE0;
            var reg = control & 0x0F;
            switch(ai)
            {
            case 0x80: reg = reg >= 0x0C ? 0 : reg + 1; break;
            case 0xA0: reg = reg >= 5 || reg < 2 ? 2 : reg + 1; break;
            case 0xC0: reg = reg == 6 ? 7 : 6; break;
            case 0xE0: reg = reg >= 7 || reg < 2 ? 2 : reg + 1; break;
            }
            control = (byte)(ai | reg);
        }

        private readonly byte[] registers = new byte[16];
        private readonly int redChannel, greenChannel, blueChannel;
        private byte control;
    }
}
