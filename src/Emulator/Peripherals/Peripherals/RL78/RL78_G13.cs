//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Peripherals.UART;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.RL78
{
    /// <summary>
    /// RL78/G13 interrupt controller: the request flags IF0L-IF2H, masks MK0L-MK2H and priorities PR00L-PR12H, at
    /// 0xFFFE0 (IF0, IF1, MK0, MK1, PR00, PR01, PR10, PR11) and, in the region "second", 0xFFFD0 (IF2, MK2, PR02,
    /// PR12). GPIO input n is request n (bit n of IF0L..IF2H); a rising edge sets its flag. Request n's vector is
    /// at 4 + 2n (INTWDTI 0x04 ... INTFL 0x62). The CPU is offered the unmasked request with the highest priority
    /// (level PR1:PR0, 0 highest; equal levels: the lower vector); taking it clears its flag.
    /// </summary>
    public class RL78_InterruptController : IBytePeripheral, IWordPeripheral, IGPIOReceiver, IKnownSize
    {
        public RL78_InterruptController(IMachine machine, CPU.RL78 cpu)
        {
            this.cpu = cpu;
            cpu.Acknowledged += vector =>
            {
                var n = (vector - 4) / 2;
                if(n >= 0 && n < Sources)
                {
                    SetFlag(flags, n, false);
                }
                Update();
            };
            Reset();
        }

        public long Size => 0x10;

        public void Reset()
        {
            Array.Clear(flags, 0, flags.Length);
            Fill(masks, 0xFF);
            Fill(pr0, 0xFF);
            Fill(pr1, 0xFF);
            Array.Clear(lines, 0, lines.Length);
            Update();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= Sources)
            {
                return;
            }
            if(value && !lines[number])
            {
                SetFlag(flags, number, true);
                Update();
            }
            lines[number] = value;
        }

        // 0xFFFE0: IF0L IF0H IF1L IF1H MK0L MK0H MK1L MK1H PR00L PR00H PR01L PR01H PR10L PR10H PR11L PR11H
        public byte ReadByte(long offset) => Register(offset, 0)[Index(offset, 0)];

        public void WriteByte(long offset, byte value)
        {
            Register(offset, 0)[Index(offset, 0)] = value;
            Update();
        }

        public ushort ReadWord(long offset) => (ushort)(ReadByte(offset) | ReadByte(offset + 1) << 8);

        public void WriteWord(long offset, ushort value)
        {
            WriteByte(offset, (byte)value);
            WriteByte(offset + 1, (byte)(value >> 8));
        }

        // 0xFFFD0: IF2L IF2H - - MK2L MK2H - - PR02L PR02H - - PR12L PR12H - -
        [ConnectionRegion("second")]
        public byte ReadByteFromSecond(long offset) => (offset & 2) != 0 ? (byte)0 : Register(offset, 1)[4 + (offset & 1)];

        [ConnectionRegion("second")]
        public void WriteByteToSecond(long offset, byte value)
        {
            if((offset & 2) == 0)
            {
                Register(offset, 1)[4 + (offset & 1)] = value;
                Update();
            }
        }

        [ConnectionRegion("second")]
        public ushort ReadWordFromSecond(long offset) => (ushort)(ReadByteFromSecond(offset) | ReadByteFromSecond(offset + 1) << 8);

        [ConnectionRegion("second")]
        public void WriteWordToSecond(long offset, ushort value)
        {
            WriteByteToSecond(offset, (byte)value);
            WriteByteToSecond(offset + 1, (byte)(value >> 8));
        }

        /// <summary>The flags of request n (for tests and the monitor).</summary>
        public bool IsPending(int n) => n >= 0 && n < Sources && GetFlag(flags, n);

        private byte[] Register(long offset, int block)
        {
            var group = (offset >> 2) & 3;
            return group == 0 ? flags : group == 1 ? masks : group == 2 ? pr0 : pr1;
        }

        private static long Index(long offset, int block) => offset & 3;

        private void Update()
        {
            var best = -1;
            var bestLevel = 4;
            for(var n = 0; n < Sources; n++)
            {
                if(!GetFlag(flags, n) || GetFlag(masks, n))
                {
                    continue;
                }
                var level = (GetFlag(pr1, n) ? 2 : 0) | (GetFlag(pr0, n) ? 1 : 0);
                if(level < bestLevel)
                {
                    best = n;
                    bestLevel = level;
                }
            }
            cpu.RequestInterrupt(best < 0 ? -1 : 4 + 2 * best, best < 0 ? 3 : bestLevel);
        }

        private static bool GetFlag(byte[] array, int n) => (array[n / 8] & (1 << (n % 8))) != 0;

        private static void SetFlag(byte[] array, int n, bool value)
        {
            if(value)
            {
                array[n / 8] |= (byte)(1 << (n % 8));
            }
            else
            {
                array[n / 8] &= (byte)~(1 << (n % 8));
            }
        }

        private static void Fill(byte[] array, byte value)
        {
            for(var i = 0; i < array.Length; i++)
            {
                array[i] = value;
            }
        }

        private const int Sources = 48;

        private readonly CPU.RL78 cpu;
        // bytes 0-3: IF0L IF0H IF1L IF1H (0xFFFE0), 4-5: IF2L IF2H (0xFFFD0); the same layout for MK, PR0, PR1
        private readonly byte[] flags = new byte[6];
        private readonly byte[] masks = new byte[6];
        private readonly byte[] pr0 = new byte[6];
        private readonly byte[] pr1 = new byte[6];
        private readonly bool[] lines = new bool[Sources];
    }

    /// <summary>
    /// RL78 ports P0-P15: the data registers Pn at 0xFFF00 + n, in the region "mode" the mode registers PMn
    /// (0xFFF20 + n, 1 = input, reset 0xFF) and in the region "pullup" PUn (0xF0030 + n). Pin m of port n is GPIO
    /// 8n + m both ways: an output pin (PM = 0) drives its connection with the output latch; an input pin reads the
    /// level given to OnGPIO, or high with its pull-up on and nothing driving it.
    /// </summary>
    public class RL78_Ports : IBytePeripheral, INumberedGPIOOutput, IGPIOReceiver, IKnownSize
    {
        public RL78_Ports(IMachine machine)
        {
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 8 * Ports; i++)
            {
                c[i] = new GPIO();
            }
            Connections = c;
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public long Size => Ports;

        public void Reset()
        {
            Array.Clear(latch, 0, Ports);
            Array.Clear(pullup, 0, Ports);
            for(var i = 0; i < Ports; i++)
            {
                mode[i] = 0xFF;
            }
            Array.Clear(driven, 0, driven.Length);
            Refresh();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= 8 * Ports)
            {
                return;
            }
            driven[number] = true;
            level[number] = value;
        }

        /// <summary>Let an input pin float again (it reads its pull-up).</summary>
        public void Release(int number)
        {
            if(number >= 0 && number < 8 * Ports)
            {
                driven[number] = false;
            }
        }

        public byte ReadByte(long offset)
        {
            if(offset >= Ports)
            {
                return 0;
            }
            var value = 0;
            for(var m = 0; m < 8; m++)
            {
                var pin = (int)offset * 8 + m;
                bool high;
                if((mode[offset] & (1 << m)) == 0)
                {
                    high = (latch[offset] & (1 << m)) != 0;
                }
                else
                {
                    high = driven[pin] ? level[pin] : (pullup[offset] & (1 << m)) != 0;
                }
                if(high)
                {
                    value |= 1 << m;
                }
            }
            return (byte)value;
        }

        public void WriteByte(long offset, byte value)
        {
            if(offset < Ports)
            {
                latch[offset] = value;
                Refresh();
            }
        }

        [ConnectionRegion("mode")]
        public byte ReadByteFromMode(long offset) => offset < Ports ? mode[offset] : (byte)0;

        [ConnectionRegion("mode")]
        public void WriteByteToMode(long offset, byte value)
        {
            if(offset < Ports)
            {
                mode[offset] = value;
                Refresh();
            }
        }

        [ConnectionRegion("pullup")]
        public byte ReadByteFromPullup(long offset) => offset < Ports ? pullup[offset] : (byte)0;

        [ConnectionRegion("pullup")]
        public void WriteByteToPullup(long offset, byte value)
        {
            if(offset < Ports)
            {
                pullup[offset] = value;
            }
        }

        private void Refresh()
        {
            for(var n = 0; n < Ports; n++)
            {
                for(var m = 0; m < 8; m++)
                {
                    var output = (mode[n] & (1 << m)) == 0;
                    Connections[n * 8 + m].Set(output && (latch[n] & (1 << m)) != 0);
                }
            }
        }

        private const int Ports = 16;

        private readonly byte[] latch = new byte[Ports];
        private readonly byte[] mode = new byte[Ports];
        private readonly byte[] pullup = new byte[Ports];
        private readonly bool[] driven = new bool[8 * Ports];
        private readonly bool[] level = new bool[8 * Ports];
    }

    /// <summary>
    /// RL78 serial array unit (SAU0 at 0xF0100, SAU1 at 0xF0140) in UART mode, with the UART on channels 0 (send) and
    /// 1 (receive): UART0 on SAU0, UART2 on SAU1. Control registers: SSRmn +0x00 (TSF, BFF, FEF/PEF/OVF), SIRmn +0x08,
    /// SMRmn +0x10, SCRmn +0x18, SEm +0x20 (read-only), SSm +0x22 (start), STm +0x24 (stop), SPSm +0x26, SOm +0x28,
    /// SOEm +0x2A, SOLm +0x34, SSCm +0x38. The serial data registers are elsewhere: SDRm0/SDRm1 in the region "data"
    /// (SAU0 0xFFF10, SAU1 0xFFF48), SDRm2/SDRm3 in "data2" (SAU0 0xFFF44, SAU1 0xFFF14); their upper 7 bits set the
    /// baud rate. Writing the low byte of SDRm0 while channel 0 runs sends it at once (TransmitIRQ, INTSTn); a
    /// received byte waits in SDRm1 (BFF, ReceiveIRQ, INTSRn) until read. Channels 2 and 3 only store their data.
    /// </summary>
    public class RL78_SAU : UARTBase, IBytePeripheral, IWordPeripheral, IKnownSize
    {
        public RL78_SAU(IMachine machine, long frequency = 32000000) : base(machine)
        {
            this.frequency = frequency;
            Reset();
        }

        public GPIO TransmitIRQ { get; } = new GPIO();

        public GPIO ReceiveIRQ { get; } = new GPIO();

        public GPIO ErrorIRQ { get; } = new GPIO();

        public long Size => 0x40;

        public override Bits StopBits => (scr[0] & 0x30) == 0x20 ? Bits.Two : Bits.One;

        public override Parity ParityBit => Parity.None;

        public override uint BaudRate
        {
            get
            {
                var prescaler = 1u << (sps & 0xF);
                var divider = (uint)(sdr[0] >> 9) + 1;
                return (uint)(frequency / prescaler / divider / 2);
            }
        }

        public override void Reset()
        {
            base.Reset();
            Array.Clear(ssr, 0, 4);
            Array.Clear(smr, 0, 4);
            for(var i = 0; i < 4; i++)
            {
                smr[i] = 0x0020;
                scr[i] = 0x0087;
                sdr[i] = 0;
            }
            se = 0;
            sps = 0;
            so = 0x0F0F;
            soe = 0;
            sol = 0;
            ssc = 0;
            received = 0;
            TransmitIRQ.Unset();
            ReceiveIRQ.Unset();
            ErrorIRQ.Unset();
        }

        public byte ReadByte(long offset) => (byte)(ReadWord(offset & ~1L) >> (int)(8 * (offset & 1)));

        public void WriteByte(long offset, byte value)
        {
            var old = ReadWord(offset & ~1L);
            WriteWord(offset & ~1L, (offset & 1) == 0 ? (ushort)((old & 0xFF00) | value) : (ushort)((old & 0x00FF) | (value << 8)));
        }

        public ushort ReadWord(long offset)
        {
            var ch = (int)((offset >> 1) & 3);
            switch(offset & ~7L)
            {
            case 0x00: return ssr[ch];
            case 0x08: return 0;
            case 0x10: return smr[ch];
            case 0x18: return scr[ch];
            }
            switch(offset)
            {
            case 0x20: return se;
            case 0x26: return sps;
            case 0x28: return so;
            case 0x2A: return soe;
            case 0x34: return sol;
            case 0x38: return ssc;
            }
            return 0;
        }

        public void WriteWord(long offset, ushort value)
        {
            var ch = (int)((offset >> 1) & 3);
            switch(offset & ~7L)
            {
            case 0x08:                                  // SIRmn: clear the error flags
                ssr[ch] &= (ushort)~(value & 0x07);
                return;
            case 0x10: smr[ch] = value; return;
            case 0x18: scr[ch] = value; return;
            }
            switch(offset)
            {
            case 0x22: se |= (ushort)(value & 0x0F); return;
            case 0x24: se &= (ushort)~(value & 0x0F); return;
            case 0x26: sps = value; return;
            case 0x28: so = value; return;
            case 0x2A: soe = value; return;
            case 0x34: sol = value; return;
            case 0x38: ssc = value; return;
            }
            this.Log(LogLevel.Noisy, "unhandled write 0x{0:X} at 0x{1:X}", value, offset);
        }

        [ConnectionRegion("data")]
        public byte ReadByteFromData(long offset) => (byte)(ReadData(offset & ~1L) >> (int)(8 * (offset & 1)));

        [ConnectionRegion("data")]
        public void WriteByteToData(long offset, byte value)
        {
            var ch = (int)((offset >> 1) & 1);
            if((offset & 1) == 0)
            {
                sdr[ch] = (ushort)((sdr[ch] & 0xFE00) | value);
                if(ch == 0)
                {
                    Send(value);
                }
            }
            else
            {
                sdr[ch] = (ushort)((sdr[ch] & 0x00FF) | (value << 8));
            }
        }

        [ConnectionRegion("data")]
        public ushort ReadWordFromData(long offset) => ReadData(offset);

        [ConnectionRegion("data")]
        public void WriteWordToData(long offset, ushort value)
        {
            var ch = (int)((offset >> 1) & 1);
            sdr[ch] = value;
            if(ch == 0 && (se & 1) != 0)
            {
                Send((byte)value);                      // a 16-bit write while running: its low byte is data
            }
        }

        [ConnectionRegion("data2")]
        public byte ReadByteFromData2(long offset) => (byte)(sdr[2 + ((offset >> 1) & 1)] >> (int)(8 * (offset & 1)));

        [ConnectionRegion("data2")]
        public void WriteByteToData2(long offset, byte value)
        {
            var ch = 2 + (int)((offset >> 1) & 1);
            sdr[ch] = (offset & 1) == 0 ? (ushort)((sdr[ch] & 0xFF00) | value) : (ushort)((sdr[ch] & 0x00FF) | (value << 8));
        }

        [ConnectionRegion("data2")]
        public ushort ReadWordFromData2(long offset) => sdr[2 + ((offset >> 1) & 1)];

        [ConnectionRegion("data2")]
        public void WriteWordToData2(long offset, ushort value) => sdr[2 + ((offset >> 1) & 1)] = value;

        protected override void CharWritten()
        {
            if(received == 0)
            {
                Receive();
            }
        }

        protected override void QueueEmptied()
        {
        }

        private ushort ReadData(long offset)
        {
            var ch = (int)((offset >> 1) & 1);
            if(ch == 1)
            {
                var value = (ushort)((sdr[1] & 0xFE00) | received);
                if((ssr[1] & BufferFull) != 0)
                {
                    ssr[1] &= unchecked((ushort)~BufferFull);
                    received = 0;
                    Receive();                          // the next byte waiting, if any
                }
                return value;
            }
            return sdr[ch];
        }

        private void Send(byte value)
        {
            if((se & 1) == 0)
            {
                this.Log(LogLevel.Debug, "TXD written while channel 0 is stopped: 0x{0:X2} dropped", value);
                return;
            }
            TransmitCharacter(value);
            TransmitIRQ.Blink();
        }

        private void Receive()
        {
            if((se & 2) == 0 || (ssr[1] & BufferFull) != 0)
            {
                return;
            }
            if(TryGetCharacter(out var character))
            {
                received = character;
                ssr[1] |= BufferFull;
                ReceiveIRQ.Blink();
            }
        }

        private const ushort BufferFull = 0x20;

        private readonly long frequency;
        private readonly ushort[] ssr = new ushort[4];
        private readonly ushort[] smr = new ushort[4];
        private readonly ushort[] scr = new ushort[4];
        private readonly ushort[] sdr = new ushort[4];
        private ushort se, sps, so, soe, sol, ssc;
        private byte received;
    }

    /// <summary>
    /// RL78/G13 multiplier and divider: MDAL 0xFFFF0, MDAH 0xFFFF2, MDBH 0xFFFF4, MDBL 0xFFFF6 (this region), and in
    /// the region "control" MDCL 0xF00E0, MDCH 0xF00E2, MDUC 0xF00E8 (DIVMODE 0x80, MACMODE 0x40, MDSM 0x08 signed,
    /// DIVST 0x01). Multiplication (and multiply-accumulate into MDC) runs when MDAL and MDAH have both been
    /// written: MDAH x MDAL -> MDBH:MDBL. Division (32/32 unsigned) runs when DIVST is set: MDAH:MDAL / MDBH:MDBL ->
    /// quotient MDAH:MDAL, remainder MDCH:MDCL; DIVST clears and IRQ (INTMD) pulses. Results are ready at once.
    /// </summary>
    public class RL78_MDU : IBytePeripheral, IWordPeripheral, IKnownSize
    {
        public RL78_MDU(IMachine machine)
        {
            Reset();
        }

        public GPIO IRQ { get; } = new GPIO();

        public long Size => 8;

        public void Reset()
        {
            mdal = mdah = mdbl = mdbh = mdcl = mdch = 0;
            mduc = 0;
            written = 0;
        }

        public byte ReadByte(long offset) => (byte)(ReadWord(offset & ~1L) >> (int)(8 * (offset & 1)));

        public void WriteByte(long offset, byte value)
        {
            var old = ReadWord(offset & ~1L);
            Store(offset & ~1L, (offset & 1) == 0 ? (ushort)((old & 0xFF00) | value) : (ushort)((old & 0x00FF) | (value << 8)));
            written |= 1 << (int)(offset & 3);
            Compute();
        }

        public ushort ReadWord(long offset)
        {
            switch(offset)
            {
            case 0: return mdal;
            case 2: return mdah;
            case 4: return mdbh;
            case 6: return mdbl;
            }
            return 0;
        }

        public void WriteWord(long offset, ushort value)
        {
            Store(offset, value);
            if(offset < 4)
            {
                written |= 3 << (int)offset;
            }
            Compute();
        }

        [ConnectionRegion("control")]
        public byte ReadByteFromControl(long offset) => (byte)(ReadWordFromControl(offset & ~1L) >> (int)(8 * (offset & 1)));

        [ConnectionRegion("control")]
        public void WriteByteToControl(long offset, byte value)
        {
            if(offset == 8)
            {
                mduc = value;
                if((mduc & 0x81) == 0x81)
                {
                    Divide();
                }
                return;
            }
            var old = ReadWordFromControl(offset & ~1L);
            WriteWordToControl(offset & ~1L, (offset & 1) == 0 ? (ushort)((old & 0xFF00) | value) : (ushort)((old & 0x00FF) | (value << 8)));
        }

        [ConnectionRegion("control")]
        public ushort ReadWordFromControl(long offset)
        {
            switch(offset)
            {
            case 0: return mdcl;
            case 2: return mdch;
            case 8: return mduc;
            }
            return 0;
        }

        [ConnectionRegion("control")]
        public void WriteWordToControl(long offset, ushort value)
        {
            switch(offset)
            {
            case 0: mdcl = value; break;
            case 2: mdch = value; break;
            case 8: WriteByteToControl(8, (byte)value); break;
            }
        }

        private void Store(long offset, ushort value)
        {
            switch(offset)
            {
            case 0: mdal = value; break;
            case 2: mdah = value; break;
            case 4: mdbh = value; break;
            case 6: mdbl = value; break;
            }
        }

        private void Compute()
        {
            if(written != 0xF)
            {
                return;
            }
            written = 0;
            if((mduc & 0x80) != 0)
            {
                return;
            }
            var product = (mduc & 0x08) != 0 ? (uint)((short)mdah * (short)mdal) : (uint)mdah * mdal;
            mdbl = (ushort)product;
            mdbh = (ushort)(product >> 16);
            if((mduc & 0x40) != 0)
            {
                var c = (uint)(mdcl | mdch << 16) + product;
                mdcl = (ushort)c;
                mdch = (ushort)(c >> 16);
            }
        }

        private void Divide()
        {
            var a = (uint)(mdal | mdah << 16);
            var b = (uint)(mdbl | mdbh << 16);
            var q = b == 0 ? 0xFFFFFFFFu : a / b;
            var r = b == 0 ? 0xFFFFFFFFu : a % b;
            mdal = (ushort)q;
            mdah = (ushort)(q >> 16);
            mdcl = (ushort)r;
            mdch = (ushort)(r >> 16);
            mduc &= 0xFE;
            IRQ.Blink();
        }

        private ushort mdal, mdah, mdbl, mdbh, mdcl, mdch;
        private byte mduc;
        private int written;
    }

    /// <summary>
    /// RL78 12-bit interval timer: ITMC at 0xFFF90 (RINTE bit 15 runs it, ITCMP bits 11-0: the period is ITCMP + 1
    /// clocks of the low-speed oscillator fIL, 15 kHz, or of fSUB). IRQ is INTIT.
    /// </summary>
    public class RL78_IntervalTimer : IWordPeripheral, IBytePeripheral, IKnownSize
    {
        public RL78_IntervalTimer(IMachine machine, long frequency = 15000)
        {
            timer = new LimitTimer(machine.ClockSource, (ulong)frequency, this, "it", 0xFFF, Direction.Ascending, enabled: false,
                eventEnabled: true, workMode: WorkMode.Periodic);
            timer.LimitReached += () => IRQ.Blink();
            Reset();
        }

        public GPIO IRQ { get; } = new GPIO();

        public long Size => 2;

        public void Reset()
        {
            itmc = 0x0FFF;
            timer.Reset();
            timer.Enabled = false;
        }

        public ushort ReadWord(long offset) => itmc;

        public void WriteWord(long offset, ushort value)
        {
            itmc = (ushort)(value & 0x8FFF);
            timer.Limit = (ulong)(itmc & 0xFFF) + 1;
            var run = (itmc & 0x8000) != 0;
            if(run && !timer.Enabled)
            {
                timer.Value = 0;
            }
            timer.Enabled = run;
        }

        public byte ReadByte(long offset) => (byte)(itmc >> (int)(8 * (offset & 1)));

        public void WriteByte(long offset, byte value)
        {
            WriteWord(0, (offset & 1) == 0 ? (ushort)((itmc & 0xFF00) | value) : (ushort)((itmc & 0x00FF) | (value << 8)));
        }

        private readonly LimitTimer timer;
        private ushort itmc;
    }

    /// <summary>
    /// RL78 clock generator registers at 0xFFFA0: CMC, CSC, OSTC (oscillation stable: reads 0xFF), OSTS, CKC (CLS
    /// follows CSS, MCS follows MCM0), CKS0, CKS1. Clocks start at once; the models use their own frequencies.
    /// </summary>
    public class RL78_ClockGenerator : IBytePeripheral, IKnownSize
    {
        public RL78_ClockGenerator(IMachine machine)
        {
            Reset();
        }

        public long Size => 8;

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[1] = 0xC0;                             // CSC: X1 and XT1 stopped
            regs[3] = 0x07;                             // OSTS
        }

        public byte ReadByte(long offset)
        {
            switch(offset)
            {
            case 2: return 0xFF;                        // OSTC
            case 4:
                var ckc = regs[4] & 0x50;
                return (byte)(ckc | ((ckc & 0x40) << 1) | ((ckc & 0x10) << 1));
            }
            return offset < regs.Length ? regs[offset] : (byte)0;
        }

        public void WriteByte(long offset, byte value)
        {
            if(offset < regs.Length && offset != 2)
            {
                regs[offset] = value;
            }
        }

        private readonly byte[] regs = new byte[8];
    }
}
