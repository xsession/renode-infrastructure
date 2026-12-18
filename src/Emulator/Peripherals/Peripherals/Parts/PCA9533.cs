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
    /// NXP PCA9533 4-bit I2C LED dimmer (data sheet rev. 03, 27 April 2009); PCA9533/01 at 0x62, /02 at 0x63
    /// (figures 4, 5; no address pins).
    /// <list type="bullet">
    /// <item>Control register (6.2, reset 00h): bit 4 AI, bits 2-0 the register; with AI the 3 bits count up and roll
    /// over to 000 after the last register (LS0, 101).</item>
    /// <item>Registers (table 4): 0 INPUT (read only: the pin levels; writes acknowledged and ignored), 1 PSC0,
    /// 2 PWM0, 3 PSC1, 4 PWM1, 5 LS0. Defaults: PSC 00h, PWM 80h, LS0 00h.</item>
    /// <item>BLINKn period = (PSCn + 1) / 152 s, duty = PWMn / 256 (output low = LED on while the count is below
    /// PWMn; PWMn = 00h: always off).</item>
    /// <item>LS0, 2 bits per LED (LED3 in 7:6 ... LED0 in 1:0): 00 high impedance (off, default), 01 low (on),
    /// 10 BLINK0, 11 BLINK1.</item>
    /// <item>INPUT: a high-impedance pin reads its external level (<c>pullUp</c>, the usual LED to VDD: 1); a pin
    /// driven low reads 0; a blinking pin reads its level at the current virtual time (the phase starts at the
    /// register write).</item>
    /// </list>
    /// <see cref="Brightness"/>(led) = the average on time (0..1), <see cref="Output"/>(led) the pin level now,
    /// <see cref="Period"/>(n), <see cref="RegisterValue"/>(r). Not modelled: the software reset sequence (none exists
    /// in this part), power-on reset by VDD below 0.2 V.
    /// </summary>
    public class PCA9533 : II2CPeripheral
    {
        public PCA9533(IMachine machine, bool pullUp = true)
        {
            this.machine = machine;
            this.pullUp = pullUp;
            Reset();
        }

        public void Reset()
        {
            registers[1] = 0;
            registers[2] = 0x80;
            registers[3] = 0;
            registers[4] = 0x80;
            registers[5] = 0;
            control = 0;
            phaseStart[0] = phaseStart[1] = PartTime.Now(machine);
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            control = (byte)(data[0] & 0x17);
            for(var i = 1; i < data.Length; i++)
            {
                var reg = control & 7;
                if(reg >= 1 && reg <= 5)
                {
                    registers[reg] = data[i];
                    if(reg <= 4)
                    {
                        phaseStart[(reg - 1) / 2] = PartTime.Now(machine);
                    }
                }
                Advance();
            }
        }

        public byte[] Read(int count = 1)
        {
            var result = new byte[count];
            for(var i = 0; i < count; i++)
            {
                result[i] = RegisterValue(control & 7);
                Advance();
            }
            return result;
        }

        public void FinishTransmission()
        {
        }

        public byte RegisterValue(int register)
        {
            register &= 7;
            if(register == 0)
            {
                var v = 0;
                for(var led = 0; led < 4; led++)
                {
                    if(Output(led))
                    {
                        v |= 1 << led;
                    }
                }
                return (byte)v;
            }
            return register <= 5 ? registers[register] : (byte)0;
        }

        public double Period(int blink) => (registers[1 + 2 * (blink & 1)] + 1) / 152.0;

        public double Duty(int blink) => registers[2 + 2 * (blink & 1)] / 256.0;

        public int Selector(int led) => (registers[5] >> (2 * (led & 3))) & 3;

        /// <summary>Average on time of LED <paramref name="led"/> (0..1).</summary>
        public double Brightness(int led)
        {
            switch(Selector(led))
            {
            case 1: return 1;
            case 2: return Duty(0);
            case 3: return Duty(1);
            default: return 0;
            }
        }

        /// <summary>The pin level now (true = high: LED off).</summary>
        public bool Output(int led)
        {
            var sel = Selector(led);
            switch(sel)
            {
            case 0: return pullUp;
            case 1: return false;
            default:
                var b = sel - 2;
                var period = Period(b);
                var t = (PartTime.Now(machine) - phaseStart[b]) % period;
                return !(t < Duty(b) * period);
            }
        }

        private void Advance()
        {
            if((control & 0x10) == 0)
            {
                return;
            }
            var reg = control & 7;
            reg = reg >= 5 ? 0 : reg + 1;
            control = (byte)(0x10 | reg);
        }

        private readonly IMachine machine;
        private readonly bool pullUp;
        private readonly byte[] registers = new byte[8];
        private readonly double[] phaseStart = new double[2];
        private byte control;
    }
}
