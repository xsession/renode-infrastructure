//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Analog
{
    /// <summary>
    /// SAMD21 12-bit ADC (DS40001882 chapter 33): CTRLA (+0x00), REFCTRL (+0x01: REFSEL INT1V, INTVCC0 = VDDANA/1.48,
    /// INTVCC1 = VDDANA/2, AREFA, AREFB), AVGCTRL, SAMPCTRL, CTRLB (+0x04: RESSEL 12/16/10/8 bit, FREERUN, LEFTADJ),
    /// SWTRIG (+0x0C: START), INPUTCTRL (+0x10: MUXPOS, MUXNEG, GAIN x1..x16 or DIV2), INTENCLR/INTENSET
    /// (+0x16/+0x17), INTFLAG (+0x18: RESRDY), STATUS (+0x19: SYNCBUSY never set), RESULT (+0x1A), GAINCORR,
    /// OFFSETCORR, CALIB. A conversion of AIN[MUXPOS] (<see cref="SetVoltage"/>; internal inputs: bandgap 1.1 V,
    /// scaled core and I/O supplies, temperature) completes at once: RESULT, RESRDY. Arduino's AR_DEFAULT
    /// (INTVCC1 with gain DIV2) gives full scale at <see cref="Supply"/> (3.3 V). GPIO output: RESRDY interrupt.
    /// </summary>
    public class SAMD21_ADC : IBytePeripheral, IWordPeripheral, IDoubleWordPeripheral, IKnownSize, Parts.IAnalogInputs
    {
        public SAMD21_ADC(IMachine machine, double supply = 3.3)
        {
            Supply = supply;
            IRQ = new GPIO();
            Reset();
        }

        public long Size => 0x30;

        public GPIO IRQ { get; }

        public double Supply { get; set; }

        public double ExternalReference { get; set; } = 3.3;

        public double Temperature { get; set; } = 25;

        public void SetVoltage(int channel, double volts)
        {
            if(channel >= 0 && channel < voltages.Length)
            {
                voltages[channel] = volts;
            }
        }

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            IRQ.Unset();
        }

        public byte ReadByte(long offset)
        {
            return offset >= 0 && offset < regs.Length ? regs[offset] : (byte)0;
        }

        public void WriteByte(long offset, byte value)
        {
            if(offset < 0 || offset >= regs.Length)
            {
                return;
            }
            switch(offset)
            {
            case 0x0C:
                if((value & 0x02) != 0)
                {
                    Convert();
                }
                return;
            case 0x16: regs[0x17] &= (byte)~value; break;
            case 0x17: regs[0x17] |= value; break;
            case 0x18: regs[0x18] &= (byte)~value; break;
            case 0x19: case 0x1A: case 0x1B: return;
            default:
                regs[offset] = value;
                if(offset == 0x00 && (value & 0x01) != 0)
                {
                    regs[0] &= 0xFE;    // SWRST self-clears
                    Array.Clear(regs, 1, regs.Length - 1);
                }
                break;
            }
            Update();
        }

        public ushort ReadWord(long offset) => (ushort)(ReadByte(offset) | ReadByte(offset + 1) << 8);

        public void WriteWord(long offset, ushort value)
        {
            WriteByte(offset, (byte)value);
            WriteByte(offset + 1, (byte)(value >> 8));
        }

        public uint ReadDoubleWord(long offset) => (uint)(ReadWord(offset) | ReadWord(offset + 2) << 16);

        public void WriteDoubleWord(long offset, uint value)
        {
            WriteWord(offset, (ushort)value);
            WriteWord(offset + 2, (ushort)(value >> 16));
        }

        private void Convert()
        {
            var inputctrl = (uint)(regs[0x10] | regs[0x11] << 8 | regs[0x12] << 16 | regs[0x13] << 24);
            var mux = (int)(inputctrl & 0x1F);
            double vin;
            switch(mux)
            {
            case 0x18: vin = 0.667 + (Temperature - 25) * 0.0024; break;    // temperature sensor
            case 0x19: vin = 1.1; break;                                    // bandgap
            case 0x1A: vin = 1.2 / 4; break;                                // scaled core supply
            case 0x1B: vin = Supply / 4; break;                             // scaled I/O supply
            default: vin = mux < voltages.Length ? voltages[mux] : 0; break;
            }
            double vref;
            switch(regs[0x01] & 0x0F)
            {
            case 0: vref = 1.0; break;
            case 1: vref = Supply / 1.48; break;
            case 2: vref = Supply / 2; break;
            default: vref = ExternalReference; break;
            }
            var gainSel = (int)((inputctrl >> 24) & 0xF);
            var gain = gainSel == 0xF ? 0.5 : (1 << Math.Min(4, gainSel));
            int bits;
            switch((regs[0x04] >> 4) & 3)
            {
            case 0: bits = 12; break;
            case 1: bits = 16; break;
            case 2: bits = 10; break;
            default: bits = 8; break;
            }
            var max = (1 << bits) - 1;
            var code = (int)Math.Floor(vin * gain / vref * (max + 1));
            code = Math.Max(0, Math.Min(max, code));
            if((regs[0x04] & 0x02) != 0)
            {
                code <<= 16 - bits;     // LEFTADJ
            }
            regs[0x1A] = (byte)code;
            regs[0x1B] = (byte)(code >> 8);
            regs[0x18] |= 0x01;         // RESRDY
            Update();
        }

        private void Update()
        {
            IRQ.Set((regs[0x18] & regs[0x17] & 0x07) != 0);
        }

        private readonly byte[] regs = new byte[0x30];
        private readonly double[] voltages = new double[20];
    }
}
