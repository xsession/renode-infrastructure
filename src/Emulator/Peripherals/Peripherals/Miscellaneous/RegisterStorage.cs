//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// <summary>
    /// Register storage for peripheral blocks that firmware only configures: byte, word and double-word accesses
    /// read what was last written (little-endian), except the bytes given in <paramref name="fixedBits"/>
    /// ("offset=bits offset=bits", hex, bits of the 32-bit word at that offset), which always read with those
    /// bits set: ready and status flags that firmware waits for (e.g. a USB controller's clock-usable bit).
    /// </summary>
    public class RegisterStorage : IBytePeripheral, IWordPeripheral, IDoubleWordPeripheral, IKnownSize
    {
        public RegisterStorage(long size = 0x1000, string fixedBits = "")
        {
            this.size = size;
            data = new byte[size];
            foreach(var item in (fixedBits ?? "").Split(new[] { ' ', ',' }, StringSplitOptions.RemoveEmptyEntries))
            {
                var kv = item.Split('=');
                var offset = Convert.ToInt64(kv[0], 16);
                var bits = Convert.ToUInt32(kv[1], 16);
                for(var i = 0; i < 4; i++)
                {
                    fixedSet[offset + i] = (byte)(bits >> (8 * i));
                }
            }
        }

        public long Size => size;

        public void Reset()
        {
            Array.Clear(data, 0, data.Length);
        }

        public byte ReadByte(long offset)
        {
            if(offset < 0 || offset >= size)
            {
                return 0;
            }
            var v = data[offset];
            if(fixedSet.TryGetValue(offset, out var bits))
            {
                v |= bits;
            }
            return v;
        }

        public void WriteByte(long offset, byte value)
        {
            if(offset >= 0 && offset < size)
            {
                data[offset] = value;
            }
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

        private readonly long size;
        private readonly byte[] data;
        private readonly Dictionary<long, byte> fixedSet = new Dictionary<long, byte>();
    }
}
