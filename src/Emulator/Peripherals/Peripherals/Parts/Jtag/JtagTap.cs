//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

namespace Antmicro.Renode.Peripherals.Parts.Jtag
{
    /// <summary>
    /// One test access port. A family's logic derives from it: <see cref="Instruction"/> is called when an
    /// instruction arrives and selects a data register with <see cref="Select"/>; registers with a behaviour of their
    /// own (a stream, SPI) override the Dr methods of <see cref="DataRegister"/>.
    /// </summary>
    public class JtagTap
    {
        public JtagTap(int irLength, uint idcode)
        {
            IrLength = irLength;
            IdCode = idcode;
            data = bypass;
        }

        public int IrLength { get; }
        public uint IdCode { get; }
        /// <summary>The instruction in force.</summary>
        public ulong Ir { get; private set; }

        /// <summary>Test-Logic-Reset: the identification register is selected.</summary>
        public virtual void Reset()
        {
            Ir = ulong.MaxValue;
            Select(new ShiftRegister(32, IdCode));
        }

        /// <summary>What Capture-IR puts into the instruction register; the two lowest bits are always 01.</summary>
        protected virtual ulong IrStatus => 1;

        /// <summary>A new instruction; a family selects its data register here.</summary>
        protected virtual void Instruction(ulong code)
        {
        }

        /// <summary>One clock in Run-Test/Idle.</summary>
        public virtual void Idle()
        {
        }

        /// <summary>The register between TDI and TDO; null is the bypass bit.</summary>
        protected void Select(DataRegister register)
        {
            data = register ?? bypass;
        }

        public bool IrOut => (ir & 1) != 0;

        public void CaptureIr()
        {
            ir = IrStatus;
        }

        public void ShiftIr(bool bit)
        {
            ir = ir >> 1 | (bit ? 1UL << IrLength - 1 : 0);
        }

        public void UpdateIr()
        {
            Ir = ir;
            Select(null);
            Instruction(ir);
        }

        public bool DrOut => data.Out;

        public void CaptureDr() => data.Capture();

        public void ShiftDr(bool bit) => data.Shift(bit);

        public void UpdateDr() => data.Update();

        private readonly DataRegister bypass = new ShiftRegister(1, 0);
        private DataRegister data;
        private ulong ir;
    }

    public abstract class DataRegister
    {
        /// <summary>The bit at TDO now.</summary>
        public abstract bool Out { get; }

        public virtual void Capture()
        {
        }

        public abstract void Shift(bool bit);

        public virtual void Update()
        {
        }
    }

    /// <summary>
    /// A register of fixed length: loaded at Capture-DR (from <c>read</c>, else the value given), handed to
    /// <c>write</c> at Update-DR. Bit 0 of byte 0 leaves and arrives first.
    /// </summary>
    public class ShiftRegister : DataRegister
    {
        public ShiftRegister(int length, ulong value, Action<ulong> write = null)
            : this(length, () => Bytes(length, value), write == null ? (Action<byte[]>)null : b => write(Number(b)))
        {
        }

        public ShiftRegister(int length, Func<ulong> read, Action<ulong> write = null)
            : this(length, () => Bytes(length, read()), write == null ? (Action<byte[]>)null : b => write(Number(b)))
        {
        }

        public ShiftRegister(int length, Func<byte[]> read, Action<byte[]> write = null)
        {
            this.length = length;
            this.read = read;
            this.write = write;
            bits = new bool[Math.Max(1, length)];
        }

        public override bool Out => bits[at];

        public override void Capture()
        {
            at = 0;
            var value = read?.Invoke();
            for(var i = 0; i < length; i++)
            {
                bits[i] = value != null && i / 8 < value.Length && (value[i / 8] >> (i % 8) & 1) != 0;
            }
        }

        public override void Shift(bool bit)
        {
            bits[at] = bit;
            at = at + 1 == length ? 0 : at + 1;
        }

        public override void Update()
        {
            if(write == null)
            {
                return;
            }
            var value = new byte[(length + 7) / 8];
            for(var i = 0; i < length; i++)
            {
                if(bits[(at + i) % length])
                {
                    value[i / 8] |= (byte)(1 << (i % 8));
                }
            }
            write(value);
        }

        private static byte[] Bytes(int length, ulong value)
        {
            var bytes = new byte[(length + 7) / 8];
            for(var i = 0; i < bytes.Length && i < 8; i++)
            {
                bytes[i] = (byte)(value >> 8 * i);
            }
            return bytes;
        }

        private static ulong Number(byte[] bytes)
        {
            ulong value = 0;
            for(var i = 0; i < bytes.Length && i < 8; i++)
            {
                value |= (ulong)bytes[i] << 8 * i;
            }
            return value;
        }

        private readonly int length;
        private readonly Func<byte[]> read;
        private readonly Action<byte[]> write;
        private readonly bool[] bits;
        private int at;
    }

    /// <summary>
    /// A register without an end: every byte that arrives goes to <c>sink</c>, in the order of the wire, its first bit
    /// as the highest (<c>highFirst</c>, as configuration files count) or the lowest. <c>start</c> runs when the scan
    /// begins and <c>end</c> when it is over; a scan may pause between its bytes.
    /// </summary>
    public class StreamRegister : DataRegister
    {
        public StreamRegister(Action<byte> sink, bool highFirst = true, Action start = null, Action end = null)
        {
            this.sink = sink;
            this.highFirst = highFirst;
            this.start = start;
            this.end = end;
        }

        public override bool Out => last;

        public override void Capture()
        {
            count = value = 0;
            start?.Invoke();
        }

        public override void Shift(bool bit)
        {
            last = bit;
            value |= bit ? highFirst ? 0x80 >> count : 1 << count : 0;
            if(++count == 8)
            {
                sink((byte)value);
                count = value = 0;
            }
        }

        public override void Update() => end?.Invoke();

        private readonly Action<byte> sink;
        private readonly Action start, end;
        private readonly bool highFirst;
        private int count, value;
        private bool last;
    }

    /// <summary>A register whose bits go through functions; for bit-level protocols such as SPI through a design.</summary>
    public class BitRegister : DataRegister
    {
        /// <param name="exchange">gets the bit at TDI, gives the bit that is at TDO from the next clock on</param>
        public BitRegister(Func<bool, bool> exchange, Action start = null, Action end = null)
        {
            this.exchange = exchange;
            this.start = start;
            this.end = end;
        }

        public override bool Out => output;

        public override void Capture()
        {
            output = false;
            start?.Invoke();
        }

        public override void Shift(bool bit) => output = exchange(bit);

        public override void Update() => end?.Invoke();

        private readonly Func<bool, bool> exchange;
        private readonly Action start, end;
        private bool output;
    }
}
