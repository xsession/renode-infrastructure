//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>
    /// Base of the dsPIC30F SFR blocks: 16-bit registers with byte access. Byte writes are merged
    /// into the word by the peripheral (no read side effects), as in the device.
    /// </summary>
    public abstract class dsPIC30_Sfr : IWordPeripheral, IBytePeripheral, IKnownSize
    {
        protected dsPIC30_Sfr(IMachine machine, long size)
        {
            this.machine = machine;
            Size = size;
        }

        public long Size { get; }

        public ushort ReadWord(long offset)
        {
            return Read(offset & ~1L);
        }

        public void WriteWord(long offset, ushort value)
        {
            Write(offset & ~1L, value, 0xFFFF);
        }

        public byte ReadByte(long offset)
        {
            return (byte)(Read(offset & ~1L) >> (int)(8 * (offset & 1)));
        }

        public void WriteByte(long offset, byte value)
        {
            var shift = (int)(8 * (offset & 1));
            Write(offset & ~1L, (ushort)(value << shift), (ushort)(0xFF << shift));
        }

        public abstract void Reset();

        /// <summary>Read the word at even <paramref name="offset"/>.</summary>
        protected abstract ushort Read(long offset);

        /// <summary>Write the bits of <paramref name="mask"/> (0xFFFF, 0x00FF or 0xFF00).</summary>
        protected abstract void Write(long offset, ushort value, ushort mask);

        protected static ushort Merge(ushort old, ushort value, ushort mask)
        {
            return (ushort)((old & ~mask) | (value & mask));
        }

        protected static bool Bit(ushort value, int bit) => (value & (1 << bit)) != 0;

        protected readonly IMachine machine;
    }
}
