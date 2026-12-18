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
    /// TI TLC59116 16-channel I2C constant-current LED sink driver (data sheet SLDS157E, February 2008, revised
    /// December 2014); I2C 0x60 + A3..A0 (all call D0h, software reset D6h).
    /// <list type="bullet">
    /// <item>Control register: AI2-AI0 and a 5-bit pointer (table 14): 100 all registers (rolls over to 00h after 1Bh),
    /// 101 PWM0-15 (02h-11h), 110 GRPPWM/GRPFREQ (12h-13h), 111 PWM0 to GRPFREQ (02h-13h).</item>
    /// <item>Registers (table 3): 00h MODE1 (OSC bit 4 = oscillator off, default; ALLCALL bit 0 default 1; the AI bits
    /// read as the control register's), 01h MODE2 (EFCLR bit 7, DMBLNK bit 5, OCH bit 3), 02h-11h PWM0-15 (00h),
    /// 12h GRPPWM (FFh), 13h GRPFREQ (00h), 14h-17h LEDOUT0-3 (00h), 18h-1Ah SUBADR1-3 (D2h, D4h, D8h), 1Bh ALLCALLADR
    /// (D0h), 1Ch IREF (FFh: CM 1, HC 1, CC 3Fh), 1Dh-1Eh EFLAG1-2 (read only).</item>
    /// <item>LEDOUT, 2 bits per channel: 00 off, 01 fully on, 10 PWMx / 256, 11 PWMx / 256 with the group: dimming
    /// (DMBLNK 0) GRPPWM / 256, blinking (DMBLNK 1) period (GRPFREQ + 1) / 24 s at duty GRPPWM / 256 (eq. 2).</item>
    /// <item>OSC = 1 (oscillator off): every output is off ("Setting the bit to a 1 will turn all channels off").</item>
    /// <item>Output current (9.5.9): IOUT = 1.26 V / Rext · 15 · CG, VG = (1 + HC)(1 + D/64) / 4, CG = VG · 3^(CM-1)
    /// (<c>rext</c> ohms; the data sheet example boards' value is not given: 1 kΩ default).</item>
    /// <item>Error flags (9.3.1, 9.3.2, table 13): a channel's EFLAG bit is 1 when it is fully on (LDR = 01: on with
    /// the PWM off) and its LED draws at least half the target current; 0 when it is off or PWM controlled (no
    /// detection), open (<see cref="SetOpen"/>) or after an over-temperature (<see cref="SetOverTemperature"/>, latched
    /// until EFCLR is written 1). EFLAG1 holds channels 0-7, EFLAG2 8-15.</item>
    /// <item>RESET pin (GPIO input 0, active low): registers to the defaults.</item>
    /// </list>
    /// <see cref="Brightness"/>(n) (average on fraction), <see cref="Current"/>(n) (mA while on),
    /// <see cref="RegisterValue"/>(r).
    /// </summary>
    public class TLC59116 : II2CPeripheral, IGPIOReceiver
    {
        public TLC59116(IMachine machine, double rext = 1000)
        {
            Rext = rext;
            Reset();
        }

        public double Rext { get; set; }

        public void Reset()
        {
            Array.Clear(registers, 0, registers.Length);
            registers[0x00] = 0x11;
            registers[0x12] = 0xFF;
            registers[0x18] = 0xD2;
            registers[0x19] = 0xD4;
            registers[0x1A] = 0xD8;
            registers[0x1B] = 0xD0;
            registers[0x1C] = 0xFF;
            control = 0;
            overTemperature = 0;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0 && !value)
            {
                Reset();
            }
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            control = (byte)(data[0] & 0xFF);
            for(var i = 1; i < data.Length; i++)
            {
                var reg = control & 0x1F;
                if(reg == 0)
                {
                    registers[0] = (byte)((registers[0] & 0xE0) | (data[i] & 0x1F));
                }
                else if(reg == 1)
                {
                    registers[1] = (byte)(data[i] & 0xA8);
                    if((data[i] & 0x80) != 0)
                    {
                        overTemperature = 0;
                    }
                }
                else if(reg >= 0x18 && reg <= 0x1B)
                {
                    registers[reg] = (byte)(data[i] & 0xFE);
                }
                else if(reg < 0x1D)
                {
                    registers[reg] = data[i];
                }
                Advance();
            }
        }

        public byte[] Read(int count = 1)
        {
            var result = new byte[count];
            for(var i = 0; i < count; i++)
            {
                result[i] = RegisterValue(control & 0x1F);
                Advance();
            }
            return result;
        }

        public void FinishTransmission()
        {
        }

        public byte RegisterValue(int register)
        {
            register &= 0x1F;
            switch(register)
            {
            case 0x00: return (byte)((control & 0xE0) | (registers[0] & 0x1F));
            case 0x1D: return ErrorFlags(0);
            case 0x1E: return ErrorFlags(8);
            default: return register < 0x1D ? registers[register] : (byte)0;
            }
        }

        public void SetOpen(int channel, bool open)
        {
            if(open)
            {
                this.open |= 1 << (channel & 15);
            }
            else
            {
                this.open &= ~(1 << (channel & 15));
            }
        }

        /// <summary>A channel's over-temperature trip (-1 = the global sensor: all channels).</summary>
        public void SetOverTemperature(int channel)
        {
            overTemperature |= channel < 0 ? 0xFFFF : 1 << (channel & 15);
        }

        public int Mode(int channel) => (registers[0x14 + ((channel & 15) >> 2)] >> (2 * (channel & 3))) & 3;

        public bool OscillatorOff => (registers[0] & 0x10) != 0;

        public double GainCG
        {
            get
            {
                var iref = registers[0x1C];
                var cm = (iref >> 7) & 1;
                var hc = (iref >> 6) & 1;
                var d = iref & 0x3F;
                var vg = (1 + hc) * (1 + d / 64.0) / 4;
                return cm == 1 ? vg : vg / 3;
            }
        }

        public double Current(int channel) => 1.26 / Rext * 15 * GainCG * 1000;

        public double Brightness(int channel)
        {
            if(OscillatorOff)
            {
                return 0;
            }
            var pwm = registers[2 + (channel & 15)] / 256.0;
            switch(Mode(channel))
            {
            case 1: return 1;
            case 2: return pwm;
            case 3: return pwm * registers[0x12] / 256.0;
            default: return 0;
            }
        }

        public double BlinkPeriod => (registers[0x13] + 1) / 24.0;

        private byte ErrorFlags(int first)
        {
            var v = 0;
            for(var k = 0; k < 8; k++)
            {
                var ch = first + k;
                var ok = !OscillatorOff && Mode(ch) == 1 && (open & (1 << ch)) == 0 && (overTemperature & (1 << ch)) == 0;
                if(ok)
                {
                    v |= 1 << k;
                }
            }
            return (byte)v;
        }

        private void Advance()
        {
            var ai = control & 0xE0;
            var reg = control & 0x1F;
            switch(ai)
            {
            case 0x80: reg = reg >= 0x1B ? 0 : reg + 1; break;
            case 0xA0: reg = reg >= 0x11 || reg < 2 ? 2 : reg + 1; break;
            case 0xC0: reg = reg == 0x12 ? 0x13 : 0x12; break;
            case 0xE0: reg = reg >= 0x13 || reg < 2 ? 2 : reg + 1; break;
            default: return;
            }
            control = (byte)(ai | reg);
        }

        private readonly byte[] registers = new byte[32];
        private byte control;
        private int open, overTemperature;
    }
}
