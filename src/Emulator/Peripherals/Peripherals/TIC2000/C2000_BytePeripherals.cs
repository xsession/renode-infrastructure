//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.CAN;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CAN;
using Antmicro.Renode.Peripherals.Concerto;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Peripherals.UART;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.TIC2000
{
    /// <summary>
    /// Base of the modules behind the byte-addressed bridge (DCAN, LIN): CPU word address base + n is byte n of the
    /// module's 32-bit registers, so a 16-bit access at n covers bytes n and n + 1 and a 32-bit access the whole
    /// register.
    /// </summary>
    public abstract class C2000_BytePeripheral : IWordPeripheral, IDoubleWordPeripheral, IKnownSize
    {
        protected C2000_BytePeripheral(IMachine machine, int words)
        {
            this.machine = machine;
            Size = 2L * words;
        }

        public long Size { get; }
        public IC2000_System System { get; set; }
        public int ClockRegister { get; set; } = -1;
        public int ClockBit { get; set; } = -1;

        public uint ReadDoubleWord(long offset) => Clocked ? ReadRegister((int)(offset >> 1) & ~3) : 0;

        public void WriteDoubleWord(long offset, uint value)
        {
            if(Clocked)
            {
                C2000_Peripheral.SyncTime(machine);
                WriteRegister((int)(offset >> 1) & ~3, value, 0xFFFFFFFF);
            }
        }

        public ushort ReadWord(long offset)
        {
            if(!Clocked)
            {
                return 0;
            }
            var n = (int)(offset >> 1);
            var value = ReadRegister(n & ~3) >> (8 * (n & 3));
            // a byte access at byte 3 reads the word across two registers; the CPU uses the low byte only
            return (ushort)value;
        }

        public void WriteWord(long offset, ushort value)
        {
            if(!Clocked)
            {
                return;
            }
            C2000_Peripheral.SyncTime(machine);
            var n = (int)(offset >> 1);
            var shift = 8 * (n & 3);
            WriteRegister(n & ~3, (uint)value << shift, 0xFFFFu << shift);
        }

        public abstract void Reset();

        /// <summary>Register at byte offset <paramref name="offset"/> (a multiple of 4).</summary>
        protected abstract uint ReadRegister(int offset);

        /// <summary>Write the bits of <paramref name="mask"/>.</summary>
        protected abstract void WriteRegister(int offset, uint value, uint mask);

        protected bool Clocked => System == null || ClockRegister < 0 || System.ClockEnabled(ClockRegister, ClockBit);

        protected ulong SysClk => System?.SysClk ?? 100000000;

        protected static uint Merge(uint old, uint value, uint mask) => (old & ~mask) | (value & mask);

        protected readonly IMachine machine;
    }

    /// <summary>
    /// DCAN module of the F28004x (CANA 0x48000, CANB 0x4A000): the D_CAN core of <see cref="Concerto_DCAN"/> behind the byte
    /// bridge, with the RAM_INIT register and the C2000 interrupt gates (CAN_GLB_INT_EN, FLG, CLR): an interrupt
    /// line pulses INT0/INT1 once, and again only after its GLB_INT_FLG bit was cleared. IF1 and IF2 are the DMA
    /// requests of the message interfaces (IF3's automatic update is not modelled). A write to the low half of an IFxCMD register starts the transfer, like on the chip.
    /// </summary>
    public class C2000_DCAN : C2000_BytePeripheral, ICAN, IGPIOReceiver
    {
        public C2000_DCAN(IMachine machine) : base(machine, 0x200)
        {
            core = new Concerto_DCAN(machine);
            INT0 = new GPIO();
            INT1 = new GPIO();
            IF1 = new GPIO();
            IF2 = new GPIO();
            IF3 = new GPIO();
            core.INT0.Connect(this, 0);
            core.INT1.Connect(this, 1);
            core.FrameSent += frame => FrameSent?.Invoke(frame);
            Reset();
        }

        public event Action<CANMessageFrame> FrameSent;

        public GPIO INT0 { get; }
        public GPIO INT1 { get; }
        public GPIO IF1 { get; }
        public GPIO IF2 { get; }
        public GPIO IF3 { get; }

        public override void Reset()
        {
            core.Reset();
            enable = flags = ramInit = 0;
            command[0] = command[1] = 0;
        }

        public void OnFrameReceived(CANMessageFrame frame)
        {
            if(Clocked)
            {
                core.OnFrameReceived(frame);
            }
        }

        public void OnGPIO(int line, bool value)
        {
            lines = value ? lines | (1u << line) : lines & ~(1u << line);
            Evaluate();
        }

        protected override uint ReadRegister(int offset)
        {
            switch(offset)
            {
            case 0x40: return ramInit;
            case 0x50: return enable;
            case 0x54: return flags;
            case 0x58: return 0;
            default: return core.ReadDoubleWord(offset);
            }
        }

        protected override void WriteRegister(int offset, uint value, uint mask)
        {
            switch(offset)
            {
            case 0x40:
                ramInit = value & 0xF;          // TI's driver writes it without EALLOW
                if((value & 0x1F) == 0x1A)
                {
                    ramInit = 0x25;             // key back to 5, done
                }
                return;
            case 0x50: enable = Merge(enable, value, mask) & 3; Evaluate(); return;
            case 0x58:
                flags &= ~(value & 3);
                Evaluate();
                return;
            case 0x100: case 0x120:
            {
                var n = (offset - 0x100) / 0x20;
                command[n] = Merge(command[n], value, mask);
                if((mask & 0xFF) != 0)
                {
                    core.WriteDoubleWord(offset, command[n]);
                    // DMAactive with CTL.DE1 or DE2: a request when the transfer is complete
                    if((command[n] & 0x4000) != 0 && (core.ReadDoubleWord(0) & (1u << (18 + n))) != 0)
                    {
                        (n == 0 ? IF1 : IF2).Blink();
                    }
                }
                return;
            }
            case 0x04:
                core.WriteDoubleWord(offset, value & mask);
                return;
            }
            core.WriteDoubleWord(offset, mask == 0xFFFFFFFF ? value : Merge(Peek(offset), value, mask));
        }

        private uint Peek(int offset) => offset == 0x14 ? core.ReadDoubleWord(offset) & ~0x80u : core.ReadDoubleWord(offset);

        private void Evaluate()
        {
            for(var n = 0; n < 2; n++)
            {
                var bit = 1u << n;
                if((lines & enable & bit) != 0 && (flags & bit) == 0)
                {
                    flags |= bit;
                    (n == 0 ? INT0 : INT1).Blink();
                }
            }
        }

        private uint enable, flags, ramInit, lines;
        private readonly uint[] command = new uint[2];
        private readonly Concerto_DCAN core;
    }

    /// <summary>
    /// LIN/SCI module of the F28004x (LINA, 0x6A00).
    ///
    /// LIN mode: a commander sends the header (break, 0x55, identifier) when the ID byte is written; a node whose transmit
    /// filter matches (TXIDMASK against IDBYTE, or the responder task byte with HGENCTRL) answers with LENGTH + 1 bytes (or the length coded in
    /// ID4/ID5 with COMMMODE) from TD0/TD1 and the classic or enhanced checksum (CTYPE); one whose receive filter matches collects
    /// the response in RD0/RD1 and checks it. A node hears its own frames. Baud rate from BRSR (P, M) and SYSCLK. Flags and interrupts: TXRDY,
    /// TXEMPTY, RXRDY, IDTXFLAG, IDRXFLAG, parity (of the identifier), checksum, overrun, no response, bus idle time-out and wake-up.
    ///
    /// SCI mode (LINMODE = 0): single characters (SCITD/SCIRD) or buffers of LENGTH + 1 characters (MBUFMODE), break detect and
    /// internal loopback. DMA requests TXDMA and RXDMA. Not modelled: automatic baud rate (the rate of BRSR is used),
    /// physical bus and bit errors, multiprocessor sleep, and the IODFT error insertion (its loopback works).
    /// </summary>
    public class C2000_LIN : C2000_BytePeripheral, ILINController
    {
        public C2000_LIN(IMachine machine) : base(machine, 0x100)
        {
            INT0 = new GPIO();
            INT1 = new GPIO();
            TXDMA = new GPIO();
            RXDMA = new GPIO();
            line = new LimitTimer(machine.ClockSource, 1000000000, this, "lin", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            line.LimitReached += NextByte;
            silence = new LimitTimer(machine.ClockSource, 1000000000, this, "linwait", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            silence.LimitReached += Timeout;
            Reset();
        }

        public GPIO INT0 { get; }
        public GPIO INT1 { get; }
        public GPIO TXDMA { get; }
        public GPIO RXDMA { get; }

        [field: Transient]
        public event Action<byte> CharReceived;
        [field: Transient]
        public event Action BroadcastLINBreak;

        public uint BaudRate
        {
            get
            {
                var p = brsr & 0xFFFFFF;
                var m = (brsr >> 24) & 0xF;
                return (uint)Math.Round(SysClk / (16.0 * (p + 1 + m / 16.0)));
            }
        }

        public Bits StopBits => (gcr1 & 0x10) != 0 ? Bits.Two : Bits.One;
        public Parity ParityBit => (gcr1 & 4) == 0 || LinMode ? Parity.None : (gcr1 & 8) != 0 ? Parity.Even : Parity.Odd;

        public override void Reset()
        {
            gcr0 = gcr1 = gcr2 = enabled = levels = 0;
            format = brsr = comp = mask = id = mbrs = pio = 0;
            mbrs = 0xDAC;
            iodft = 0;
            globalEnable = globalFlags = 0;
            SoftReset();
        }

        public void ReceiveLINBreak()
        {
            if(!Running)
            {
                return;
            }
            if(LinMode)
            {
                state = State.Sync;
                received.Clear();
            }
            else
            {
                Raise(1);
            }
        }

        public void WriteChar(byte value)
        {
            if(!Loopback)
            {
                Receive(value);
            }
        }

        protected override uint ReadRegister(int offset)
        {
            switch(offset)
            {
            case 0x00: return gcr0;
            case 0x04: return gcr1;
            case 0x08: return gcr2;
            case 0x0C: case 0x10: return enabled;
            case 0x14: case 0x18: return levels;
            case 0x1C: return flags;
            case 0x20: return Acknowledge(Vector(0));
            case 0x24: return Acknowledge(Vector(1));
            case 0x28: return format;
            case 0x2C: return brsr;
            case 0x30: return rd;
            case 0x34: flags &= ~(1u << 9); return rd;
            case 0x38: return td;
            case 0x3C: return pio;
            case 0x44: return 6;            // both pins recessive
            case 0x60: return comp;
            case 0x64: if(!(LinMode || Buffered) || Length <= 4) { flags &= ~(1u << 9); } return rx0;
            case 0x68: flags &= ~(1u << 9); return rx1;
            case 0x6C: return mask;
            case 0x70: return id;
            case 0x74: return tx0;
            case 0x78: return tx1;
            case 0x7C: return mbrs;
            case 0x90: return iodft;
            case 0xE0: return globalEnable;
            case 0xE4: return globalFlags;
            default: return 0;
            }
        }

        protected override void WriteRegister(int offset, uint value, uint m)
        {
            switch(offset)
            {
            case 0x00:
                gcr0 = Merge(gcr0, value, m) & 1;
                if(gcr0 == 0)
                {
                    Reset();
                }
                return;
            }
            if(gcr0 == 0)
            {
                return;             // held in reset
            }
            switch(offset)
            {
            case 0x04:
            {
                var was = Running;
                gcr1 = Merge(gcr1, value, m) & 0x03033FFF;
                if(was != Running)
                {
                    SoftReset();
                    if(Running)
                    {
                        flags &= ~4u;           // the bus is idle: the receiver is ready
                        Evaluate();
                    }
                }
                break;
            }
            case 0x08:
                gcr2 = Merge(gcr2, value, m) & 0x00030101;
                if((gcr2 & 0x100) != 0 && Running)
                {
                    gcr2 &= ~0x100u;            // GENWU: the wake-up character goes out
                    Send(new[] { (byte)(tx0 >> 24) }, false);
                }
                if((gcr2 & 0x10000) != 0 && Running)
                {
                    gcr2 &= ~0x10000u;          // SC: send the checksum of an extended frame
                }
                gcr2 &= ~0x20000u;
                break;
            case 0x0C: enabled |= value & m; Evaluate(); break;
            case 0x10: enabled &= ~(value & m); break;
            case 0x14: levels |= value & m; Evaluate(); break;
            case 0x18: levels &= ~(value & m); Evaluate(); break;
            case 0x1C: flags &= ~(value & m & 0xFF0076D3); Evaluate(); break;
            case 0x28: format = Merge(format, value, m) & 0x00070007; break;
            case 0x2C: brsr = Merge(brsr, value, m); break;
            case 0x38:
                if((m & 0xFF) != 0)
                {
                    td = value & 0xFF;
                    if(Running && !LinMode && !Buffered)
                    {
                        Send(new[] { (byte)td }, false);
                    }
                }
                break;
            case 0x3C: pio = Merge(pio, value, m) & 7; break;
            case 0x60: comp = Merge(comp, value, m); break;
            case 0x6C: mask = Merge(mask, value, m) & 0x00FF00FF; break;
            case 0x70:
                id = Merge(id, value, m & 0xFFFF);
                if((m & 0xFF) != 0 && Running && LinMode && (gcr1 & 0x20) != 0)
                {
                    SendHeader();
                }
                break;
            case 0x74: case 0x78:
                if(offset == 0x74) { tx0 = Merge(tx0, value, m); } else { tx1 = Merge(tx1, value, m); }
                written |= Bytes(m) << (offset - 0x74);
                flags &= ~0x900u;               // TXRDY, TXEMPTY
                if(Running && !LinMode && Buffered)
                {
                    if((written & Needed) == Needed)
                    {
                        written = 0;
                        bufferPending = true;
                        if(sending.Count == 0)
                        {
                            Start(1);           // the buffer is read one bit later: byte writes may still follow
                        }
                    }
                }
                break;
            case 0x7C: mbrs = Merge(mbrs, value, m) & 0x1FFF; break;
            case 0x90: iodft = Merge(iodft, value, m); break;
            case 0xE0: globalEnable = Merge(globalEnable, value, m) & 3; Evaluate(); break;
            case 0xE8: globalFlags &= ~(value & m & 3); Evaluate(); break;
            }
        }

        private bool LinMode => (gcr1 & 0x40) != 0;
        private bool Running => (gcr1 & 0x80) != 0;
        private bool Buffered => (gcr1 & 0x400) != 0;
        private bool Loopback => (gcr1 & 0x10000) != 0 || ((iodft & 0xF00) == 0xA00 && (iodft & 2) != 0);
        private int Length => (int)((format >> 16) & 7) + 1;
        
        /// <summary>Bytes of TD0/TD1 (as register byte numbers) that make up a full buffer: the first character is byte 3.</summary>
        private uint Needed
        {
            get
            {
                uint needed = 0;
                for(var i = 0; i < Length; i++)
                {
                    needed |= 1u << (i ^ 3);
                }
                return needed;
            }
        }

        private static uint Bytes(uint m)
        {
            uint b = 0;
            for(var i = 0; i < 4; i++)
            {
                if(((m >> (8 * i)) & 0xFF) != 0)
                {
                    b |= 1u << i;
                }
            }
            return b;
        }

        private void SoftReset()
        {
            flags = 0x904;          // TXEMPTY, TXRDY, IDLE
            sending.Clear();
            received.Clear();
            state = State.Idle;
            written = 0;
            bufferPending = false;
            rd = td = rx0 = rx1 = tx0 = tx1 = 0;
            line.Enabled = false;
            silence.Enabled = false;
        }

        private void Start(double bits)
        {
            line.Limit = (ulong)Math.Max(1, Math.Round(bits * 1e9 / Math.Max(1, BaudRate)));
            line.Value = 0;
            line.Enabled = true;
        }

        private double CharBits => LinMode ? 10 : 3 + (format & 7) + ((gcr1 & 0x10) != 0 ? 1 : 0) + ((gcr1 & 4) != 0 ? 1 : 0);

        private void Send(byte[] data, bool header)
        {
            foreach(var b in data)
            {
                sending.Enqueue(b);
            }
            flags &= ~0x900u;
            if(!line.Enabled)
            {
                Start(header ? 13 + (comp & 7) + 1 + ((comp >> 8) & 3) + CharBits : CharBits);
            }
        }

        private void SendHeader()
        {
            BroadcastBreak();
            Send(new byte[] { 0x55, (byte)id }, true);
        }

        private void BroadcastBreak()
        {
            if(!Loopback)
            {
                BroadcastLINBreak?.Invoke();
            }
            ReceiveLINBreak();
        }

        private void NextByte()
        {
            line.Enabled = false;
            if(sending.Count > 0)
            {
                var value = sending.Dequeue();
                if(!Loopback)
                {
                    CharReceived?.Invoke(value);
                }
                if(LinMode || Loopback)
                {
                    Receive(value);
                }
            }
            if(sending.Count > 0)
            {
                Start(CharBits);
                return;
            }
            if(bufferPending)
            {
                bufferPending = false;
                for(var i = 0; i < Length; i++)
                {
                    sending.Enqueue(TxByte(i));
                }
                Start(CharBits);
                TxReady();
                return;
            }
            if(!line.Enabled && (flags & 0x800) == 0 && !(LinMode && state != State.Idle && state != State.Data))
            {
                flags |= 0x800;         // TXEMPTY
                if((flags & 0x100) == 0)
                {
                    TxReady();
                }
                else
                {
                    Evaluate();
                }
            }
        }

        private byte TxByte(int i) => (byte)((i < 4 ? tx0 : tx1) >> (8 * ((i & 3) ^ 3)));

        private void TxReady()
        {
            flags |= 0x100;
            if((enabled & 0x10000) != 0)
            {
                TXDMA.Blink();
            }
            Evaluate();
        }

        private int FrameLength(byte identifier)
        {
            if((gcr1 & 1) == 0)
            {
                return Length;
            }
            var code = (identifier >> 4) & 3;
            return code < 2 ? 2 : code == 2 ? 4 : 8;
        }

        private static byte Protect(int identifier)
        {
            int B(int n) => (identifier >> n) & 1;
            var p0 = B(0) ^ B(1) ^ B(2) ^ B(4);
            var p1 = 1 ^ B(1) ^ B(3) ^ B(4) ^ B(5);
            return (byte)((identifier & 0x3F) | (p0 << 6) | (p1 << 7));
        }

        private void Receive(byte value)
        {
            if(!Running || (gcr1 & (1u << 24)) == 0)
            {
                return;
            }
            if(!LinMode)
            {
                ReceiveSci(value);
                return;
            }
            switch(state)
            {
            case State.Sync:
                if(value != 0x55)
                {
                    Raise(1u << 28);            // inconsistent sync field
                    state = State.Idle;
                    break;
                }
                state = State.Identifier;
                break;
            case State.Identifier:
                ReceiveIdentifier(value);
                break;
            case State.Data:
                received.Add(value);
                if(received.Count > expected)
                {
                    silence.Enabled = false;
                    FinishFrame();
                }
                break;
            default:
                // a character without a header: wake-up signal
                Raise(2);
                break;
            }
        }

        private void ReceiveIdentifier(byte value)
        {
            id = (id & 0xFFFF) | ((uint)value << 16);
            identifier = value;
            if((gcr1 & 4) != 0 && Protect(value) != value)
            {
                Raise(1u << 24);                // identifier parity
                state = State.Idle;
                return;
            }
            // HGENCTRL: the responder task byte takes part in the filtering instead of IDBYTE
            var compare = (gcr1 & 0x1000) != 0 ? (id >> 8) & 0xFF : id & 0xFF;
            var txMatch = ((compare ^ value) & ~(mask & 0xFF) & 0xFF) == 0 && (gcr1 & (1u << 25)) != 0;
            var rxMatch = ((compare ^ value) & ~((mask >> 16) & 0xFF) & 0xFF) == 0;
            expected = FrameLength(value);
            received.Clear();
            listening = rxMatch;
            state = txMatch || rxMatch ? State.Data : State.Idle;
            if(txMatch)
            {
                flags |= 1u << 13;
                var data = new byte[expected + 1];
                for(var i = 0; i < expected; i++)
                {
                    data[i] = TxByte(i);
                }
                data[expected] = Checksum(data, expected);
                Send(data, false);
                written = 0;
                flags |= 0x100;
                if((enabled & 0x10000) != 0)
                {
                    TXDMA.Blink();
                }
            }
            if(rxMatch)
            {
                flags |= 1u << 14;
                if(!txMatch)
                {
                    silence.Limit = (ulong)(1e9 * 1.4 * 10 * (expected + 1) / Math.Max(1, BaudRate));
                    silence.Value = 0;
                    silence.Enabled = true;
                }
            }
            if(txMatch || rxMatch)
            {
                Evaluate();
            }
        }

        private byte Checksum(IList<byte> data, int count)
        {
            // CTYPE: enhanced (with the identifier) besides the diagnostic frames 0x3C and 0x3D
            var sum = (gcr1 & 0x800) != 0 && (identifier & 0x3F) < 0x3C ? identifier : 0;
            for(var i = 0; i < count; i++)
            {
                sum += data[i];
                if(sum > 0xFF)
                {
                    sum -= 0xFF;
                }
            }
            return (byte)~sum;
        }

        private void FinishFrame()
        {
            state = State.Idle;
            if(!listening)
            {
                return;
            }
            if(Checksum(received, expected) != received[expected])
            {
                Raise(1u << 29);
                return;
            }
            StoreBuffer(expected);
        }

        private void StoreBuffer(int count)
        {
            if((flags & (1u << 9)) != 0)
            {
                flags |= 1u << 25;              // overrun
            }
            uint a = rx0, b = rx1;
            for(var i = 0; i < count; i++)
            {
                var shift = 8 * ((i & 3) ^ 3);
                if(i < 4)
                {
                    a = (a & ~(0xFFu << shift)) | ((uint)received[i] << shift);
                }
                else
                {
                    b = (b & ~(0xFFu << shift)) | ((uint)received[i] << shift);
                }
            }
            rx0 = a;
            rx1 = b;
            received.Clear();
            RxReady();
        }

        private void RxReady()
        {
            flags |= 1u << 9;
            if((enabled & 0x20000) != 0)
            {
                RXDMA.Blink();
            }
            Evaluate();
        }

        private void ReceiveSci(byte value)
        {
            value &= (byte)((2 << (int)(format & 7)) - 1);
            if(Buffered)
            {
                received.Add(value);
                if(received.Count >= Length)
                {
                    StoreBuffer(Length);
                }
                return;
            }
            if((flags & (1u << 9)) != 0)
            {
                flags |= 1u << 25;
            }
            rd = value;
            RxReady();
        }

        private void Timeout()
        {
            silence.Enabled = false;
            if(state == State.Data)
            {
                state = State.Idle;
                Raise(1u << 27);                // no response
            }
        }

        private void Raise(uint flag)
        {
            flags |= flag;
            Evaluate();
        }

        private uint Pending(int level)
        {
            // the identifier interrupt belongs to both match flags
            var active = flags & 0xFF0003D3 & enabled;
            if((enabled & (1u << 13)) != 0 && (flags & 0x6000) != 0)
            {
                active |= 1u << 13;
            }
            return level == 0 ? active & ~levels : active & levels;
        }

        private uint Vector(int level)
        {
            var active = Pending(level);
            for(var i = 0; i < VectorOrder.Length; i++)
            {
                if((active & (1u << VectorOrder[i])) != 0)
                {
                    return (uint)i + 1;
                }
            }
            return 0;
        }

        /// <summary>Reading a vector clears its flags, besides RXRDY and TXRDY.</summary>
        private uint Acknowledge(uint vector)
        {
            if(vector > 0)
            {
                var flag = VectorOrder[vector - 1];
                if(flag != 9 && flag != 8)
                {
                    flags &= ~(flag == 13 ? 0x6000u : 1u << flag);
                }
            }
            return vector;
        }

        private void Evaluate()
        {
            for(var n = 0; n < 2; n++)
            {
                var bit = 1u << n;
                if(Pending(n) != 0 && (globalEnable & bit) != 0 && (globalFlags & bit) == 0)
                {
                    globalFlags |= bit;
                    (n == 0 ? INT0 : INT1).Blink();
                }
            }
        }

        private enum State
        {
            Idle,
            Sync,
            Identifier,
            Data
        }

        /// <summary>Flag bits by interrupt vector 1-16: wake-up, ISFE, PE, ID, PBE, FE, break, CE, OE, BE, RX, TX, NRE, time-outs.</summary>
        private static readonly int[] VectorOrder = { 1, 28, 24, 13, 30, 26, 0, 29, 25, 31, 9, 8, 27, 6, 7, 4 };

        private State state;
        private uint gcr0, gcr1, gcr2, enabled, levels, flags, format, brsr, comp, mask, id, mbrs, pio, iodft;
        private uint rd, td, rx0, rx1, tx0, tx1, written, globalEnable, globalFlags;
        private int expected;
        private int identifier;
        private bool listening, bufferPending;
        private readonly Queue<byte> sending = new Queue<byte>();
        private readonly List<byte> received = new List<byte>();
        private readonly LimitTimer line, silence;
    }
}
