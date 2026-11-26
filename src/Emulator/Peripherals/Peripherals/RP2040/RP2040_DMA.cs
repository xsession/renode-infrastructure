//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.RP2040
{
    /// <summary>
    /// DMA (2.5): 12 channels, each READ_ADDR, WRITE_ADDR, TRANS_COUNT, CTRL_TRIG and the three alias layouts
    /// (writing the last register of a layout triggers; a zero written there is the null trigger, which ends a
    /// control-block chain and raises the IRQ of an IRQ_QUIET channel). CTRL: EN, HIGH_PRIORITY, DATA_SIZE,
    /// INCR_READ/WRITE, RING_SIZE/RING_SEL, CHAIN_TO, TREQ_SEL, IRQ_QUIET, BSWAP, SNIFF_EN, BUSY. Globals: INTR,
    /// INTE0/1, INTF0/1, INTS0/1 (DMA_IRQ_0/1), TIMER0-3 (X/Y fractional pacing of clk_sys), MULTI_CHAN_TRIGGER,
    /// SNIFF_CTRL/SNIFF_DATA (CRC-32, bit-reversed CRC-32, CRC-16-CCITT and reversed, XOR, sum; BSWAP, OUT_REV,
    /// OUT_INV), FIFO_LEVELS, CHAN_ABORT, N_CHANNELS and the debug TCR/CTDREQ registers.
    /// Transfers happen at once while the channel's request is up: DREQ 0-39 from the peripherals passed in,
    /// 0x3B-0x3E the pacing timers, 0x3F always.
    /// </summary>
    public class RP2040_DMA : RP2040_Peripheral, IGPIOSender
    {
        public RP2040_DMA(IMachine machine, RP2040_Clocks clocks = null,
            IRP2040DreqSource pio0 = null, IRP2040DreqSource pio1 = null, IRP2040DreqSource spi0 = null, IRP2040DreqSource spi1 = null,
            IRP2040DreqSource uart0 = null, IRP2040DreqSource uart1 = null, IRP2040DreqSource pwm = null,
            IRP2040DreqSource i2c0 = null, IRP2040DreqSource i2c1 = null, IRP2040DreqSource adc = null,
            IRP2040DreqSource xip = null, IRP2040DreqSource ssi = null, int resetBit = 2) : base(machine, resetBit)
        {
            this.clocks = clocks;
            IRQ0 = new GPIO();
            IRQ1 = new GPIO();
            void Map(IRP2040DreqSource s, params int[] dreqs)
            {
                if(s == null)
                {
                    return;
                }
                foreach(var d in dreqs)
                {
                    sources[d] = s;
                }
                if(!hooked.Contains(s))
                {
                    hooked.Add(s);
                    s.DreqChanged += Run;
                }
            }
            Map(pio0, 0, 1, 2, 3, 4, 5, 6, 7);
            Map(pio1, 8, 9, 10, 11, 12, 13, 14, 15);
            Map(spi0, 16, 17);
            Map(spi1, 18, 19);
            Map(uart0, 20, 21);
            Map(uart1, 22, 23);
            Map(pwm, 24, 25, 26, 27, 28, 29, 30, 31);
            Map(i2c0, 32, 33);
            Map(i2c1, 34, 35);
            Map(adc, 36);
            Map(xip, 37);
            Map(ssi, 38, 39);
            for(var i = 0; i < 4; i++)
            {
                var n = i;
                pacers[i] = new LimitTimer(machine.ClockSource, 1000000, this, "pace" + i, limit: 1, direction: Direction.Ascending,
                    workMode: WorkMode.Periodic, eventEnabled: true);
                pacers[i].LimitReached += () =>
                {
                    if(credits[n] < 1 << 20)
                    {
                        credits[n]++;
                    }
                    Run();
                };
            }
            continuation = new LimitTimer(machine.ClockSource, 1000000, this, "more", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            continuation.LimitReached += Run;
            Reset();
        }

        public GPIO IRQ0 { get; }
        public GPIO IRQ1 { get; }
        /// <summary>Transfers in one go before the engine lets the CPU run again (the rest follow 1 us later).</summary>
        public int BurstLimit { get; set; } = 65536;

        public override void Reset()
        {
            for(var i = 0; i < Channels; i++)
            {
                ch[i] = new Channel { Ctrl = (uint)i << 11 };
            }
            intr = 0;
            inte[0] = inte[1] = intf[0] = intf[1] = 0;
            for(var i = 0; i < 4; i++)
            {
                timer[i] = 0;
                credits[i] = 0;
                pacers[i].Enabled = false;
            }
            sniffCtrl = sniffData = 0;
            continuation.Enabled = false;
            Update();
        }

        protected override uint Read(long offset)
        {
            if(offset < 0x300)
            {
                var c = ch[offset / 0x40];
                switch(offset % 0x40)
                {
                case 0x00: case 0x14: case 0x28: case 0x3C: return c.Read;
                case 0x04: case 0x18: case 0x2C: case 0x34: return c.Write;
                case 0x08: case 0x1C: case 0x24: case 0x38: return c.Count;
                default: return c.Ctrl | (c.Busy ? 1u << 24 : 0) | Errors(c);
                }
            }
            if(offset >= 0x800 && offset < 0xB00)
            {
                var c = ch[(offset - 0x800) / 0x40];
                return (offset % 0x40) == 4 ? c.Reload : 0;
            }
            switch(offset)
            {
            case 0x400: return intr;
            case 0x404: return inte[0];
            case 0x408: return intf[0];
            case 0x40C: return Ints(0);
            case 0x414: return inte[1];
            case 0x418: return intf[1];
            case 0x41C: return Ints(1);
            case 0x420: case 0x424: case 0x428: case 0x42C: return timer[(offset - 0x420) / 4];
            case 0x434: return sniffCtrl;
            case 0x438: return SniffOut;
            case 0x440: return 0;
            case 0x444: return 0;
            case 0x448: return Channels;
            default: return 0;
            }
        }

        protected override void Write(long offset, uint value, uint mask)
        {
            if(offset < 0x300)
            {
                var n = (int)(offset / 0x40);
                var c = ch[n];
                var r = offset % 0x40;
                var trigger = r == 0x0C || r == 0x1C || r == 0x2C || r == 0x3C;
                switch(r)
                {
                case 0x00: case 0x14: case 0x28: case 0x3C: c.Read = Merge(c.Read, value, mask); break;
                case 0x04: case 0x18: case 0x2C: case 0x34: c.Write = Merge(c.Write, value, mask); break;
                case 0x08: case 0x1C: case 0x24: case 0x38:
                    c.Reload = Merge(c.Reload, value, mask);
                    if(!c.Busy)
                    {
                        c.Count = c.Reload;
                    }
                    break;
                default:
                    var v = Merge(c.Ctrl, value, mask);
                    if((value & mask & 0x60000000) != 0)
                    {
                        c.ReadError = c.WriteError = false;
                    }
                    c.Ctrl = v & 0x00FFFFFF;
                    break;
                }
                if(trigger)
                {
                    if(Merge(0, value, mask) == 0)
                    {
                        if((c.Ctrl & (1u << 21)) != 0)
                        {
                            intr |= 1u << n;
                            Update();
                        }
                    }
                    else
                    {
                        Trigger(n);
                    }
                }
                Run();
                return;
            }
            if(offset >= 0x800 && offset < 0xB00)
            {
                return;
            }
            switch(offset)
            {
            case 0x400: intr &= ~W1C(value, mask); Update(); break;
            case 0x404: inte[0] = Merge(inte[0], value, mask) & 0xFFFF; Update(); break;
            case 0x408: intf[0] = Merge(intf[0], value, mask) & 0xFFFF; Update(); break;
            case 0x40C: intr &= ~W1C(value, mask); Update(); break;
            case 0x414: inte[1] = Merge(inte[1], value, mask) & 0xFFFF; Update(); break;
            case 0x418: intf[1] = Merge(intf[1], value, mask) & 0xFFFF; Update(); break;
            case 0x41C: intr &= ~W1C(value, mask); Update(); break;
            case 0x420: case 0x424: case 0x428: case 0x42C:
                var t = (int)(offset - 0x420) / 4;
                timer[t] = Merge(timer[t], value, mask);
                Pace(t);
                break;
            case 0x430:
                var m = value & mask & 0xFFF;
                for(var i = 0; i < Channels; i++)
                {
                    if((m & (1u << i)) != 0)
                    {
                        Trigger(i);
                    }
                }
                Run();
                break;
            case 0x434: sniffCtrl = Merge(sniffCtrl, value, mask) & 0xFFF; break;
            case 0x438: sniffData = Merge(sniffData, value, mask); break;
            case 0x444:
                var a = value & mask & 0xFFF;
                for(var i = 0; i < Channels; i++)
                {
                    if((a & (1u << i)) != 0)
                    {
                        ch[i].Busy = false;
                    }
                }
                break;
            }
        }

        private static uint Errors(Channel c) => (c.ReadError ? 1u << 30 : 0) | (c.WriteError ? 1u << 29 : 0) |
            (c.ReadError || c.WriteError ? 1u << 31 : 0);

        private uint Ints(int line) => (intr & inte[line]) | intf[line];

        private void Trigger(int n)
        {
            var c = ch[n];
            if((c.Ctrl & 1) == 0)
            {
                return;
            }
            c.Count = c.Reload;
            c.Busy = true;
            if(c.Count == 0)
            {
                Complete(n);
            }
        }

        private void Pace(int t)
        {
            var x = timer[t] >> 16;
            var y = timer[t] & 0xFFFF;
            pacers[t].Enabled = false;
            if(x == 0 || y == 0)
            {
                return;
            }
            var sys = clocks?.SysHz ?? 125000000;
            if(sys <= 0)
            {
                sys = 125000000;
            }
            // x/y of clk_sys: count events at sys * x / y per second
            pacers[t].Frequency = (ulong)sys;
            pacers[t].Value = 0;
            pacers[t].Limit = Math.Max(1UL, (ulong)Math.Round((double)y / x));
            pacers[t].Enabled = true;
        }

        private bool Ready(int n)
        {
            var treq = (int)((ch[n].Ctrl >> 15) & 0x3F);
            if(treq == 0x3F)
            {
                return true;
            }
            if(treq >= 0x3B)
            {
                return credits[treq - 0x3B] > 0;
            }
            return sources[treq] != null && sources[treq].IsDreqActive(treq);
        }

        private void Run()
        {
            if(running)
            {
                again = true;
                return;
            }
            running = true;
            try
            {
                var budget = BurstLimit;
                do
                {
                    again = false;
                    for(var n = 0; n < Channels; n++)
                    {
                        var c = ch[n];
                        while(c.Busy && c.Count > 0 && Ready(n))
                        {
                            if(budget-- <= 0)
                            {
                                continuation.Enabled = false;
                                continuation.Value = 0;
                                continuation.Enabled = true;
                                return;
                            }
                            Transfer(n);
                            if(!c.Busy)
                            {
                                break;
                            }
                            if(c.Count == 0)
                            {
                                Complete(n);
                                again = true;
                                break;
                            }
                        }
                    }
                }
                while(again);
            }
            finally
            {
                running = false;
            }
        }

        private void Transfer(int n)
        {
            var c = ch[n];
            var size = 1 << (int)((c.Ctrl >> 2) & 3);
            var bus = machine.SystemBus;
            uint data;
            try
            {
                switch(size)
                {
                case 1: data = bus.ReadByte(c.Read); break;
                case 2: data = bus.ReadWord(c.Read); break;
                default: data = bus.ReadDoubleWord(c.Read); break;
                }
            }
            catch(Exception)
            {
                c.ReadError = true;
                c.Busy = false;
                return;
            }
            if((c.Ctrl & (1u << 22)) != 0)
            {
                data = Swap(data, size);
            }
            if((c.Ctrl & (1u << 23)) != 0 && (sniffCtrl & 1) != 0 && ((sniffCtrl >> 1) & 0xF) == n)
            {
                Sniff(data, size);
            }
            try
            {
                switch(size)
                {
                case 1: bus.WriteByte(c.Write, (byte)data); break;
                case 2: bus.WriteWord(c.Write, (ushort)data); break;
                default: bus.WriteDoubleWord(c.Write, data); break;
                }
            }
            catch(Exception)
            {
                c.WriteError = true;
                c.Busy = false;
                return;
            }
            var ring = (int)((c.Ctrl >> 6) & 0xF);
            var ringOnWrite = (c.Ctrl & (1u << 10)) != 0;
            if((c.Ctrl & (1u << 4)) != 0)
            {
                c.Read = Advance(c.Read, size, ring != 0 && !ringOnWrite ? ring : 0);
            }
            if((c.Ctrl & (1u << 5)) != 0)
            {
                c.Write = Advance(c.Write, size, ring != 0 && ringOnWrite ? ring : 0);
            }
            c.Count--;
            var treq = (int)((c.Ctrl >> 15) & 0x3F);
            if(treq < 0x3B)
            {
                sources[treq]?.DreqAcknowledge(treq);
            }
            else if(treq < 0x3F && credits[treq - 0x3B] > 0)
            {
                credits[treq - 0x3B]--;
            }
        }

        private static uint Advance(uint addr, int size, int ring)
        {
            if(ring == 0)
            {
                return addr + (uint)size;
            }
            var m = (1u << ring) - 1;
            return (addr & ~m) | ((addr + (uint)size) & m);
        }

        private static uint Swap(uint d, int size)
        {
            if(size == 2)
            {
                return (uint)(((d & 0xFF) << 8) | ((d >> 8) & 0xFF));
            }
            if(size == 4)
            {
                return (d >> 24) | ((d >> 8) & 0xFF00) | ((d << 8) & 0xFF0000) | (d << 24);
            }
            return d;
        }

        private void Complete(int n)
        {
            var c = ch[n];
            c.Busy = false;
            if((c.Ctrl & (1u << 21)) == 0)
            {
                intr |= 1u << n;
                Update();
            }
            var chain = (int)((c.Ctrl >> 11) & 0xF);
            if(chain != n && chain < Channels)
            {
                Trigger(chain);
            }
        }

        private void Sniff(uint data, int size)
        {
            if((sniffCtrl & (1u << 9)) != 0)
            {
                data = Swap(data, size);
            }
            var calc = (sniffCtrl >> 5) & 0xF;
            switch(calc)
            {
            case 0x0: case 0x1: case 0x2: case 0x3:
                for(var i = 0; i < size; i++)
                {
                    var b = (byte)(data >> (8 * i));
                    switch(calc)
                    {
                    case 0: sniffData = Crc32(sniffData, b); break;
                    case 1: sniffData = Reverse(Crc32(Reverse(sniffData), Reverse8(b))); break;
                    case 2: sniffData = (sniffData & 0xFFFF0000) | Crc16(sniffData & 0xFFFF, b); break;
                    default: sniffData = (sniffData & 0xFFFF0000) | (Reverse(Crc16(Reverse(sniffData) >> 16, Reverse8(b))) >> 16); break;
                    }
                }
                break;
            case 0xE:
                sniffData ^= data;
                sniffData = (sniffData & ~1u) | (uint)(Parity(sniffData) & 1);
                break;
            case 0xF:
                sniffData += data;
                break;
            }
        }

        private uint SniffOut
        {
            get
            {
                var v = sniffData;
                if((sniffCtrl & (1u << 10)) != 0)
                {
                    v = Reverse(v);
                }
                if((sniffCtrl & (1u << 11)) != 0)
                {
                    v = ~v;
                }
                return v;
            }
        }

        private static int Parity(uint v)
        {
            var p = 0;
            while(v != 0)
            {
                p ^= (int)(v & 1);
                v >>= 1;
            }
            return p;
        }

        private static uint Crc32(uint crc, byte b)
        {
            crc ^= (uint)b << 24;
            for(var i = 0; i < 8; i++)
            {
                crc = (crc & 0x80000000) != 0 ? (crc << 1) ^ 0x04C11DB7 : crc << 1;
            }
            return crc;
        }

        private static uint Crc16(uint crc, byte b)
        {
            crc ^= (uint)b << 8;
            for(var i = 0; i < 8; i++)
            {
                crc = (crc & 0x8000) != 0 ? ((crc << 1) ^ 0x1021) & 0xFFFF : (crc << 1) & 0xFFFF;
            }
            return crc;
        }

        private static uint Reverse(uint v)
        {
            uint r = 0;
            for(var i = 0; i < 32; i++)
            {
                r = (r << 1) | (v & 1);
                v >>= 1;
            }
            return r;
        }

        private static byte Reverse8(byte b) => (byte)(Reverse(b) >> 24);

        private void Update()
        {
            IRQ0.Set(Ints(0) != 0);
            IRQ1.Set(Ints(1) != 0);
        }

        private const int Channels = 12;
        private readonly RP2040_Clocks clocks;
        private readonly Channel[] ch = new Channel[Channels];
        private readonly IRP2040DreqSource[] sources = new IRP2040DreqSource[64];
        private readonly HashSet<IRP2040DreqSource> hooked = new HashSet<IRP2040DreqSource>();
        private readonly LimitTimer[] pacers = new LimitTimer[4];
        private readonly LimitTimer continuation;
        private readonly uint[] timer = new uint[4];
        private readonly int[] credits = new int[4];
        private readonly uint[] inte = new uint[2], intf = new uint[2];
        private uint intr, sniffCtrl, sniffData;
        private bool running, again;

        private class Channel
        {
            public uint Read, Write, Count, Reload, Ctrl;
            public bool Busy, ReadError, WriteError;
        }
    }
}
