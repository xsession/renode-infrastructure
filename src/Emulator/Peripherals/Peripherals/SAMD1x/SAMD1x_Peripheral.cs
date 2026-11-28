//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;
using System.Collections.Generic;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// <summary>
    /// Register file of the Microchip SAM D09/D10/D11 (SAMD1x) peripherals. Their registers are 8, 16 or 32 bits
    /// wide and packed, and many are write-one-to-clear or set/clear pairs, so an access of any width is split into
    /// the registers it covers: each register sees one read, or one write with the mask of the bytes written.
    /// Registers that are not defined read as zero and ignore writes.
    /// </summary>
    public abstract class SAMD1x_Peripheral : IBytePeripheral, IWordPeripheral, IDoubleWordPeripheral, IKnownSize
    {
        protected SAMD1x_Peripheral(IMachine machine, long size)
        {
            this.machine = machine;
            Size = size;
        }

        public virtual void Reset()
        {
            foreach(var store in stores)
            {
                store.Value = store.ResetValue;
            }
        }

        public long Size { get; }

        public byte ReadByte(long offset) => (byte)Read(offset, 1);

        public void WriteByte(long offset, byte value) => Write(offset, 1, value);

        public ushort ReadWord(long offset) => (ushort)Read(offset, 2);

        public void WriteWord(long offset, ushort value) => Write(offset, 2, value);

        public uint ReadDoubleWord(long offset) => Read(offset, 4);

        public void WriteDoubleWord(long offset, uint value) => Write(offset, 4, value);

        /// <summary>A register of <paramref name="width"/> bytes at <paramref name="offset"/>.
        /// <paramref name="write"/> gets the value and the mask of the bits written, both aligned to the register.</summary>
        protected void Define(long offset, int width, Func<uint> read, Action<uint, uint> write, string name = null)
        {
            var register = new Register { Offset = offset, Width = width, Read = read, Write = write, Name = name ?? "0x" + offset.ToString("X") };
            for(var i = 0; i < width; i++)
            {
                registers[offset + i] = register;
            }
        }

        /// <summary>A read/write register whose writable bits are <paramref name="writable"/>.</summary>
        protected Store DefineStore(long offset, int width, uint writable = 0xFFFFFFFF, uint resetValue = 0, Action<uint, uint> changed = null, string name = null)
        {
            var store = new Store { ResetValue = resetValue, Value = resetValue };
            stores.Add(store);
            Define(offset, width, () => store.Value, (value, mask) =>
            {
                var old = store.Value;
                mask &= writable;
                store.Value = (old & ~mask) | (value & mask);
                changed?.Invoke(old, store.Value);
            }, name);
            return store;
        }

        /// <summary>INTENCLR / INTENSET at the two offsets over one enable mask; INTFLAG (write one to clear) at the third.</summary>
        protected void DefineInterruptRegisters(long clear, long set, long flagOffset, int width, Store enable, Func<uint> flags, Action<uint> clearFlags)
        {
            Define(clear, width, () => enable.Value, (value, mask) => { enable.Value &= ~(value & mask); UpdateInterrupts(); }, "INTENCLR");
            Define(set, width, () => enable.Value, (value, mask) => { enable.Value |= value & mask; UpdateInterrupts(); }, "INTENSET");
            Define(flagOffset, width, flags, (value, mask) => { clearFlags(value & mask); UpdateInterrupts(); }, "INTFLAG");
        }

        protected Store NewStore(uint resetValue = 0)
        {
            var store = new Store { ResetValue = resetValue, Value = resetValue };
            stores.Add(store);
            return store;
        }

        protected virtual void UpdateInterrupts()
        {
        }

        protected readonly IMachine machine;

        private uint Read(long offset, int width)
        {
            uint result = 0;
            var i = 0;
            while(i < width)
            {
                if(!registers.TryGetValue(offset + i, out var register))
                {
                    this.Log(LogLevel.Noisy, "Read from undefined offset 0x{0:X}", offset + i);
                    i++;
                    continue;
                }
                var value = register.Read();
                // the bytes of this register the access covers
                var first = offset + i - register.Offset;
                var count = (int)Math.Min(register.Width - first, width - i);
                var part = (uint)((value >> (int)(8 * first)) & (count == 4 ? 0xFFFFFFFF : ((1u << (8 * count)) - 1)));
                result |= part << (8 * i);
                i += count;
            }
            return result;
        }

        private void Write(long offset, int width, uint value)
        {
            var i = 0;
            while(i < width)
            {
                if(!registers.TryGetValue(offset + i, out var register))
                {
                    this.Log(LogLevel.Noisy, "Write to undefined offset 0x{0:X}: 0x{1:X}", offset + i, (value >> (8 * i)) & 0xFF);
                    i++;
                    continue;
                }
                var first = (int)(offset + i - register.Offset);
                var count = Math.Min(register.Width - first, width - i);
                var mask = (count == 4 ? 0xFFFFFFFF : ((1u << (8 * count)) - 1));
                var part = (value >> (8 * i)) & mask;
                register.Write(part << (8 * first), mask << (8 * first));
                i += count;
            }
        }

        private readonly Dictionary<long, Register> registers = new Dictionary<long, Register>();
        private readonly List<Store> stores = new List<Store>();

        protected class Store
        {
            public uint Value;
            public uint ResetValue;

            public bool Bit(int bit) => (Value & (1u << bit)) != 0;

            public uint Field(int shift, int bits) => (Value >> shift) & (bits == 32 ? 0xFFFFFFFF : ((1u << bits) - 1));
        }

        private class Register
        {
            public long Offset;
            public int Width;
            public Func<uint> Read;
            public Action<uint, uint> Write;
            public string Name;
        }
    }
}
