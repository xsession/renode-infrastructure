//
// Copyright (c) 2010-2026 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    // Base for MPC5200 on-chip modules. Their registers are 32 bits wide and big-endian, but the
    // drivers mix 8-, 16- and 32-bit accesses (for example an 8-bit write to the top byte of a
    // PSC command register, or a 16-bit read of the PSC status half). Every access is turned
    // into one call on the aligned 32-bit register with a mask of the bytes it touches, so a
    // model can see exactly which part was accessed and never gets a read-modify-write it did
    // not ask for (which would pop FIFOs or repeat commands).
    public abstract class MPC5200_RegisterBlock : IDoubleWordPeripheral, IWordPeripheral, IBytePeripheral, IKnownSize
    {
        protected MPC5200_RegisterBlock(IMachine machine, long size)
        {
            this.machine = machine;
            Size = size;
        }

        public uint ReadDoubleWord(long offset)
        {
            return ReadRegister(offset & ~3, 0xFFFFFFFF);
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            WriteRegister(offset & ~3, value, 0xFFFFFFFF);
        }

        public ushort ReadWord(long offset)
        {
            var shift = (2 - (int)(offset & 2)) * 8;
            return (ushort)(ReadRegister(offset & ~3, 0xFFFFu << shift) >> shift);
        }

        public void WriteWord(long offset, ushort value)
        {
            var shift = (2 - (int)(offset & 2)) * 8;
            WriteRegister(offset & ~3, (uint)value << shift, 0xFFFFu << shift);
        }

        public byte ReadByte(long offset)
        {
            var shift = (3 - (int)(offset & 3)) * 8;
            return (byte)(ReadRegister(offset & ~3, 0xFFu << shift) >> shift);
        }

        public void WriteByte(long offset, byte value)
        {
            var shift = (3 - (int)(offset & 3)) * 8;
            WriteRegister(offset & ~3, (uint)value << shift, 0xFFu << shift);
        }

        public abstract void Reset();

        public long Size { get; }

        // mask selects the bytes accessed; the returned value is placed in a full 32-bit word
        protected abstract uint ReadRegister(long offset, uint mask);

        // only the bits under mask carry data; the rest of value is zero
        protected abstract void WriteRegister(long offset, uint value, uint mask);

        protected static uint Merge(uint old, uint value, uint mask)
        {
            return (old & ~mask) | (value & mask);
        }

        protected readonly IMachine machine;
    }
}
