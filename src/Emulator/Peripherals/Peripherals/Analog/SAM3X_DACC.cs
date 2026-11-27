//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Analog
{
    /// <summary>
    /// SAM3X DACC, the two-channel 12-bit DAC (SAM3X datasheet chapter 44): CR (SWRST), MR (TRGEN, WORD, USER_SEL,
    /// TAG), CHER/CHDR/CHSR, CDR, IER/IDR/IMR, ISR (TXRDY and EOC always set), WPMR. A conversion data write goes to
    /// the channel MR.USER_SEL selects (or, with TAG, the channel in bits 13:12 / 29:28 of each half-word). The
    /// outputs are <see cref="Voltage0"/> and <see cref="Voltage1"/> (DAC0/DAC1 on the Arduino Due): the SAM3X DAC
    /// spans 1/6 to 5/6 of VADVREF.
    /// </summary>
    public class SAM3X_DACC : IDoubleWordPeripheral, IKnownSize
    {
        public SAM3X_DACC(IMachine machine, double reference = 3.3)
        {
            this.reference = reference;
            Reset();
        }

        public long Size => 0x4000;

        public GPIO IRQ { get; } = new GPIO();

        public double Voltage0 => Voltage(0);

        public double Voltage1 => Voltage(1);

        public double Voltage(int channel)
        {
            if((chsr >> channel & 1) == 0)
            {
                return 0;
            }
            return reference * (1.0 / 6 + 4.0 / 6 * code[channel] / 4095.0);
        }

        public void Reset()
        {
            mr = 0;
            chsr = 0;
            imr = 0;
            code[0] = code[1] = 0;
            IRQ.Unset();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x04: return mr;
            case 0x18: return chsr;
            case 0x2C: return imr;
            case 0x30: return 0x3;      // TXRDY, EOC
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00:
                if((value & 1) != 0)
                {
                    Reset();
                }
                return;
            case 0x04:
                mr = value;
                return;
            case 0x10:
                chsr |= value & 3;
                return;
            case 0x14:
                chsr &= ~value;
                return;
            case 0x20:
                Convert(value & 0xFFFF);
                if((mr & (1u << 4)) != 0)       // WORD: two conversions per write
                {
                    Convert(value >> 16);
                }
                return;
            case 0x24:
                imr |= value;
                return;
            case 0x28:
                imr &= ~value;
                return;
            }
        }

        private void Convert(uint half)
        {
            var channel = (mr & (1u << 20)) != 0 ? (int)(half >> 12) & 3 : (int)(mr >> 16) & 3;   // TAG or USER_SEL
            if(channel < 2)
            {
                code[channel] = half & 0xFFF;
            }
        }

        private readonly double reference;
        private readonly uint[] code = new uint[2];
        private uint mr, chsr, imr;
    }
}
