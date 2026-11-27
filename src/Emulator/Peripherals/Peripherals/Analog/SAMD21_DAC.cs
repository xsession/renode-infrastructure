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
    /// SAMD21 10-bit DAC (DS40001882 chapter 35): CTRLA (SWRST, ENABLE), CTRLB (EOEN, LEFTADJ, REFSEL INT1V / AVCC /
    /// VREFP), INTENSET/CLR, INTFLAG (EMPTY always set, SYNCRDY), STATUS (never busy), DATA and DATABUF. The output
    /// is <see cref="Voltage"/> (V): DATA / 1023 of the selected reference while the DAC and its output are enabled.
    /// </summary>
    public class SAMD21_DAC : IBytePeripheral, IWordPeripheral, IKnownSize
    {
        public SAMD21_DAC(IMachine machine, double supply = 3.3, double vrefp = 3.3)
        {
            this.supply = supply;
            this.vrefp = vrefp;
            Reset();
        }

        public long Size => 0x10;

        public GPIO IRQ { get; } = new GPIO();

        /// <summary>Output voltage on VOUT (PA02, A0 on the Arduino SAMD boards).</summary>
        public double Voltage
        {
            get
            {
                if((ctrla & 2) == 0 || (ctrlb & 1) == 0)
                {
                    return 0;
                }
                var code = (ctrlb & 4) != 0 ? data >> 6 : data & 0x3FF;
                var reference = new[] { 1.0, supply, vrefp, vrefp }[(ctrlb >> 6) & 3];
                return reference * code / 1023.0;
            }
        }

        public void Reset()
        {
            ctrla = 0;
            ctrlb = 0;
            inten = 0;
            data = 0;
            IRQ.Unset();
        }

        public byte ReadByte(long offset)
        {
            switch(offset)
            {
            case 0x00:
                return ctrla;
            case 0x01:
                return ctrlb;
            case 0x04:
            case 0x05:
                return inten;
            case 0x06:
                return 0x02;    // EMPTY
            case 0x07:
                return 0;       // STATUS: SYNCBUSY never set
            }
            return (byte)(ReadWord(offset & ~1) >> (int)(8 * (offset & 1)));
        }

        public void WriteByte(long offset, byte value)
        {
            switch(offset)
            {
            case 0x00:
                if((value & 1) != 0)
                {
                    Reset();
                    return;
                }
                ctrla = value;
                return;
            case 0x01:
                ctrlb = value;
                return;
            case 0x04:
                inten &= (byte)~value;
                return;
            case 0x05:
                inten |= value;
                return;
            case 0x08:
            case 0x0C:
                data = (ushort)((data & 0xFF00) | value);
                return;
            case 0x09:
            case 0x0D:
                data = (ushort)((data & 0x00FF) | value << 8);
                return;
            }
        }

        public ushort ReadWord(long offset)
        {
            if(offset == 0x08 || offset == 0x0C)
            {
                return data;
            }
            return (ushort)(ReadByte(offset) | ReadByte(offset + 1) << 8);
        }

        public void WriteWord(long offset, ushort value)
        {
            if(offset == 0x08 || offset == 0x0C)
            {
                data = value;
                return;
            }
            WriteByte(offset, (byte)value);
            WriteByte(offset + 1, (byte)(value >> 8));
        }

        private readonly double supply;
        private readonly double vrefp;
        private byte ctrla, ctrlb, inten;
        private ushort data;
    }
}
