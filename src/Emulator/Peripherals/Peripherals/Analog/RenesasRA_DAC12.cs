//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Analog
{
    /// <summary>
    /// Renesas RA 12-bit D/A converter (RA4M1 hardware manual chapter 32): DADR0, DACR (DAOE0, DAE), DADPR (DPSEL:
    /// left-justified data), DAADSCR, DAVREFCR, DAAMPCR and DAPC are kept. The output is <see cref="Voltage"/>:
    /// DADR0 / 4096 of <c>reference</c> (AVCC0, 5 V on the Arduino Uno R4) while DAOE0 is set.
    /// </summary>
    public class RenesasRA_DAC12 : IBytePeripheral, IWordPeripheral, IKnownSize
    {
        public RenesasRA_DAC12(IMachine machine, double reference = 5.0)
        {
            this.reference = reference;
            Reset();
        }

        public long Size => 0x20;

        public double Voltage
        {
            get
            {
                if((regs[4] & 0x40) == 0)
                {
                    return 0;
                }
                var code = (regs[5] & 0x80) != 0 ? Dadr >> 4 : Dadr & 0xFFF;
                return reference * code / 4096.0;
            }
        }

        public void Reset()
        {
            System.Array.Clear(regs, 0, regs.Length);
            regs[4] = 0x1F;     // DACR reset value
        }

        public byte ReadByte(long offset) => offset < Size ? regs[offset] : (byte)0;

        public void WriteByte(long offset, byte value)
        {
            if(offset < Size)
            {
                regs[offset] = value;
            }
        }

        public ushort ReadWord(long offset) => (ushort)(ReadByte(offset) | ReadByte(offset + 1) << 8);

        public void WriteWord(long offset, ushort value)
        {
            WriteByte(offset, (byte)value);
            WriteByte(offset + 1, (byte)(value >> 8));
        }

        private int Dadr => regs[0] | regs[1] << 8;

        private readonly double reference;
        private readonly byte[] regs = new byte[0x20];
    }
}
