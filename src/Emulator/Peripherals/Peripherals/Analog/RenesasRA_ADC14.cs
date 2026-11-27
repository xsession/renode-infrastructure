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
    /// Renesas RA 14-bit successive-approximation ADC (ADC140 of the RA4M1/RA2 family, R7FA4M1AB.h): ADCSR (+0x00,
    /// ADST starts a single scan and reads 1 until it ends), ADANSA0/1 (+0x04, channels of the scan), ADADC
    /// (+0x0C), ADCER (+0x0E: ADPRC resolution 12/14 bits, ADRFMT left alignment), ADSTRGR, ADANSB, ADTSDR (+0x1A,
    /// temperature), ADOCDR (+0x1C, internal reference), ADDR0-27 (+0x20). The other registers are storage.
    /// A scan converts each selected channel from <see cref="SetVoltage"/> against <see cref="Reference"/>
    /// (AVCC0 = 5 V on the Arduino Uno R4), clears ADST and pulses <see cref="ScanEnd"/> (ADC140_ADI).
    /// </summary>
    public class RenesasRA_ADC14 : IBytePeripheral, IWordPeripheral, IKnownSize, Parts.IAnalogInputs
    {
        public RenesasRA_ADC14(IMachine machine, double reference = 5.0)
        {
            Reference = reference;
            ScanEnd = new GPIO();
            Reset();
        }

        public long Size => 0x100;

        public GPIO ScanEnd { get; }

        public double Reference { get; set; }

        public double Temperature { get; set; } = 25.0;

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
            ScanEnd.Unset();
        }

        public byte ReadByte(long offset)
        {
            return offset < regs.Length ? regs[offset] : (byte)0;
        }

        public void WriteByte(long offset, byte value)
        {
            if(offset >= regs.Length)
            {
                return;
            }
            regs[offset] = value;
            if(offset == 1 && (value & 0x80) != 0)
            {
                Scan();
            }
        }

        public ushort ReadWord(long offset)
        {
            return (ushort)(ReadByte(offset) | (ReadByte(offset + 1) << 8));
        }

        public void WriteWord(long offset, ushort value)
        {
            if(offset + 1 >= regs.Length)
            {
                return;
            }
            regs[offset] = (byte)value;
            regs[offset + 1] = (byte)(value >> 8);
            if(offset == 0 && (value & 0x8000) != 0)
            {
                Scan();
            }
        }

        private int Bits
        {
            get
            {
                var adprc = (regs[0x0E] >> 1) & 3;
                return adprc == 3 ? 14 : adprc == 1 ? 10 : 12;
            }
        }

        private void Scan()
        {
            var selected = (uint)(regs[4] | regs[5] << 8 | regs[6] << 16 | regs[7] << 24);
            var max = (1 << Bits) - 1;
            var leftAligned = (regs[0x0F] & 0x80) != 0;
            for(var ch = 0; ch < 28; ch++)
            {
                if((selected & (1u << ch)) == 0)
                {
                    continue;
                }
                var code = (int)Math.Floor(voltages[ch] / Reference * (max + 1));
                code = Math.Max(0, Math.Min(max, code));
                if(leftAligned)
                {
                    code <<= 16 - Bits;
                }
                regs[0x20 + 2 * ch] = (byte)code;
                regs[0x21 + 2 * ch] = (byte)(code >> 8);
            }
            // temperature sensor and internal reference (1.43 V) when requested through ADEXICR
            var temp = (int)Math.Round((1.24 + (Temperature - 25) * 0.0041) / Reference * max);
            regs[0x1A] = (byte)temp;
            regs[0x1B] = (byte)(temp >> 8);
            var vref = (int)Math.Round(1.43 / Reference * max);
            regs[0x1C] = (byte)vref;
            regs[0x1D] = (byte)(vref >> 8);
            regs[1] &= 0x7F;    // ADST: the scan ended
            ScanEnd.Blink();
        }

        private readonly byte[] regs = new byte[0x100];
        private readonly double[] voltages = new double[28];
    }
}
