//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;

namespace Antmicro.Renode.Peripherals.AVR
{
    // The older megaAVR generation (ATmega8/16/32/64/128, ...) has the same peripherals as the ATmega328P/644P family
    // with a different register map: the registers sit at other I/O addresses, several timers share TIMSK/TIFR, a
    // timer's control bits live in one TCCRn, the external interrupts are configured in MCUCR/MCUCSR/GICR, and so on.
    // Their platforms place the newer-layout models in a hidden "shadow" block of data space and forward the old
    // addresses to it with the two peripherals below (see tools/avr/gen_platform.py).

    /// <summary>
    /// One byte of data space forwarded byte-for-byte to another bus address (e.g. the old ATmega16 UBRRL at 0x29 to
    /// the USART model's UBRR0L in the shadow block). Accesses keep their order, so 16-bit TEMP registers work.
    /// </summary>
    public class AVR_ByteForward : IBytePeripheral, IKnownSize
    {
        public AVR_ByteForward(IMachine machine, ulong target)
        {
            this.machine = machine;
            this.target = target;
        }

        public long Size => 1;

        public byte ReadByte(long offset)
        {
            return machine.SystemBus.ReadByte(target, Context());
        }

        public void WriteByte(long offset, byte value)
        {
            machine.SystemBus.WriteByte(target, value, Context());
        }

        public void Reset()
        {
        }

        private ICPU Context()
        {
            return machine.SystemBus.TryGetCurrentCPU(out var cpu) ? cpu : null;
        }

        private readonly IMachine machine;
        private readonly ulong target;
    }

    /// <summary>
    /// A register whose bits belong to other registers. <c>map</c> lists the bits:
    /// <list type="bullet">
    /// <item><c>S:ADDR.D</c> — bit S of this register is bit D of the register at bus address ADDR.</item>
    /// <item><c>S:ADDR!.D</c> — the same for a write-one-to-clear flag register: a write sends only the mapped bits
    ///   (the target is not read first, so other flags stay set).</item>
    /// <item><c>+ADDR.D</c> — on every write to this register, bit D of ADDR is set (a constant 1).</item>
    /// </list>
    /// Writes update every target register once (read, change the mapped bits, write back; write-one-to-clear targets
    /// get only their mapped bits). Reads gather the mapped bits; unmapped bits read 0.
    /// Example (ATmega16 TIMSK): <c>map: "0:0x80F06E.0 1:0x80F06E.1 2:0x80F06F.0 ..."</c>.
    /// </summary>
    public class AVR_BitMapRegister : IBytePeripheral, IKnownSize
    {
        public AVR_BitMapRegister(IMachine machine, string map)
        {
            this.machine = machine;
            foreach(var item in (map ?? "").Split(new[] { ' ', ',', ';', '\n', '\t' }, StringSplitOptions.RemoveEmptyEntries))
            {
                try
                {
                    if(item.StartsWith("+"))
                    {
                        var (address, _, bit) = ParseTarget(item.Substring(1));
                        constants.Add((address, bit));
                        continue;
                    }
                    var colon = item.IndexOf(':');
                    var source = int.Parse(item.Substring(0, colon), CultureInfo.InvariantCulture);
                    var (a, w1c, b) = ParseTarget(item.Substring(colon + 1));
                    if(source < 0 || source > 7 || b < 0 || b > 7)
                    {
                        throw new FormatException();
                    }
                    bits.Add(new Bit { Source = source, Address = a, Target = b, WriteOneToClear = w1c });
                }
                catch(Exception e) when(e is FormatException || e is ArgumentException || e is OverflowException)
                {
                    throw new ConstructionException($"AVR_BitMapRegister: bad map entry '{item}'");
                }
            }
        }

        public long Size => 1;

        public byte ReadByte(long offset)
        {
            var values = new Dictionary<ulong, byte>();
            var result = 0;
            foreach(var b in bits)
            {
                if(!values.TryGetValue(b.Address, out var v))
                {
                    v = machine.SystemBus.ReadByte(b.Address, Context());
                    values[b.Address] = v;
                }
                if((v & (1 << b.Target)) != 0)
                {
                    result |= 1 << b.Source;
                }
            }
            return (byte)result;
        }

        public void WriteByte(long offset, byte value)
        {
            var targets = bits.Select(b => b.Address).Concat(constants.Select(c => c.Address)).Distinct();
            foreach(var address in targets)
            {
                var mine = bits.Where(b => b.Address == address).ToList();
                var w1c = mine.Any(b => b.WriteOneToClear);
                var mask = 0;
                var set = 0;
                foreach(var b in mine)
                {
                    mask |= 1 << b.Target;
                    if((value & (1 << b.Source)) != 0)
                    {
                        set |= 1 << b.Target;
                    }
                }
                foreach(var c in constants.Where(c => c.Address == address))
                {
                    mask |= 1 << c.Bit;
                    set |= 1 << c.Bit;
                }
                var updated = w1c ? set : (machine.SystemBus.ReadByte(address, Context()) & ~mask) | set;
                machine.SystemBus.WriteByte(address, (byte)updated, Context());
            }
        }

        public void Reset()
        {
        }

        private static (ulong, bool, int) ParseTarget(string text)
        {
            var dot = text.LastIndexOf('.');
            var address = text.Substring(0, dot);
            var w1c = address.EndsWith("!");
            if(w1c)
            {
                address = address.Substring(0, address.Length - 1);
            }
            var value = address.StartsWith("0x", StringComparison.OrdinalIgnoreCase)
                ? ulong.Parse(address.Substring(2), NumberStyles.HexNumber, CultureInfo.InvariantCulture)
                : ulong.Parse(address, CultureInfo.InvariantCulture);
            return (value, w1c, int.Parse(text.Substring(dot + 1), CultureInfo.InvariantCulture));
        }

        private ICPU Context()
        {
            return machine.SystemBus.TryGetCurrentCPU(out var cpu) ? cpu : null;
        }

        private readonly IMachine machine;
        private readonly List<Bit> bits = new List<Bit>();
        private readonly List<(ulong Address, int Bit)> constants = new List<(ulong, int)>();

        private struct Bit
        {
            public int Source;
            public ulong Address;
            public int Target;
            public bool WriteOneToClear;
        }
    }

    /// <summary>
    /// The shared UBRRH/UCSRC address of the older megaAVR USART: a write with URSEL (bit 7) set goes to UCSRC, any
    /// other write to UBRRH. A read returns UBRRH (on the chip a second read in the very next cycle returns UCSRC;
    /// firmware does not rely on that, and the debugger reads UCSRC at the shadow address).
    /// </summary>
    public class AVR_UrselRegister : IBytePeripheral, IKnownSize
    {
        public AVR_UrselRegister(IMachine machine, ulong ubrrh, ulong ucsrc)
        {
            this.machine = machine;
            this.ubrrh = ubrrh;
            this.ucsrc = ucsrc;
        }

        public long Size => 1;

        public byte ReadByte(long offset)
        {
            return (byte)(machine.SystemBus.ReadByte(ubrrh, Context()) & 0x0F);
        }

        public void WriteByte(long offset, byte value)
        {
            if((value & 0x80) != 0)
            {
                // UMSEL (bit 6) is UMSEL00 of the newer USART; UPM, USBS, UCSZ1:0 and UCPOL keep their positions
                machine.SystemBus.WriteByte(ucsrc, (byte)(value & 0x7F), Context());
            }
            else
            {
                machine.SystemBus.WriteByte(ubrrh, (byte)(value & 0x0F), Context());
            }
        }

        public void Reset()
        {
        }

        private ICPU Context()
        {
            return machine.SystemBus.TryGetCurrentCPU(out var cpu) ? cpu : null;
        }

        private readonly IMachine machine;
        private readonly ulong ubrrh;
        private readonly ulong ucsrc;
    }
}
