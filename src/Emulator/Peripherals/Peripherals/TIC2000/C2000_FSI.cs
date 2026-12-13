//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.TIC2000
{
    /// <summary>
    /// A fast serial interface frame. On the wire, most significant bit first: preamble 1111, start 1001, type, then for data
    /// frames user data (8), words (16 each) and CRC (8), tag (4), end 0110, postamble 1111.
    /// </summary>
    public class C2000_FSIFrame
    {
        public const int Ping = 0, Error = 15;

        public int Type;
        public byte UserData;
        public ushort[] Words = new ushort[0];
        public byte Crc;
        public int Tag;
        /// <summary>The transmitter forced an end-of-frame error.</summary>
        public bool BadEnd;

        public bool IsData => Type != Ping && Type != Error;

        /// <summary>Words of the fixed-length frame types, 0 for the N word type, -1 for a type that does not exist.</summary>
        public static int Length(int type)
        {
            switch(type)
            {
            case 3: return 0;
            case 4: return 1;
            case 5: return 2;
            case 6: return 4;
            case 7: return 6;
            default: return -1;
            }
        }

        /// <summary>CRC-8 (x^8 + x^2 + x + 1) of the user data and the words.</summary>
        public byte ComputeCrc()
        {
            uint crc = 0;
            void Add(byte b)
            {
                crc ^= b;
                for(var i = 0; i < 8; i++)
                {
                    crc = (crc & 0x80) != 0 ? (crc << 1) ^ 0x107 : crc << 1;
                }
            }
            Add(UserData);
            foreach(var w in Words)
            {
                Add((byte)w);           // low byte first, like the CRC that TI's SPI examples compute for the FSI
                Add((byte)(w >> 8));
            }
            return (byte)crc;
        }

        /// <summary>The bits on the wire; in SPI mode without preamble and postamble.</summary>
        public List<bool> ToBits(bool spi = false)
        {
            var bits = new List<bool>();
            void Add(int value, int count)
            {
                while(count-- > 0)
                {
                    bits.Add((value >> count & 1) != 0);
                }
            }
            if(!spi)
            {
                Add(0xF, 4);
            }
            Add(0x9, 4);
            Add(Type, 4);
            if(IsData)
            {
                Add(UserData, 8);
                foreach(var w in Words)
                {
                    Add(w, 16);
                }
                Add(Crc, 8);
            }
            Add(Tag, 4);
            Add(BadEnd ? 0x9 : 0x6, 4);
            if(!spi)
            {
                Add(0xF, 4);
            }
            return bits;
        }
    }

    /// <summary>
    /// FSI transmitter (FSITXA, 0x6600): ping, error and data frames of 1 to 16 words, started by software, an external trigger or a write
    /// of the user data, the ping timer, CRC, ECC logic, DMA event and two interrupt lines.
    ///
    /// Frames go to <see cref="FrameSent"/> (the receiver uses it for its internal loopback) at the end of their time on the wire. With
    /// <see cref="DrivePins"/> the pins CLK, D0 and D1 carry the bits too, for a connection to another device or chip; it is off by default
    /// because every clock edge costs simulation time. Inputs: 0-31 external triggers (FSI_EXT_TRIGSRC_x).
    /// </summary>
    public class C2000_FSITX : C2000_Peripheral, IGPIOReceiver
    {
        public C2000_FSITX(IMachine machine) : base(machine, 0x50)
        {
            INT1 = new GPIO();
            INT2 = new GPIO();
            DMA = new GPIO();
            CLK = new GPIO();
            D0 = new GPIO();
            D1 = new GPIO();
            wire = new LimitTimer(machine.ClockSource, 100000000, this, "frame", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            wire.LimitReached += OnWire;
            ping = new LimitTimer(machine.ClockSource, 100000000, this, "ping", limit: 0xFFFFFFFF, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            ping.LimitReached += () => Queue(true);
            Reset();
        }

        public GPIO INT1 { get; }
        public GPIO INT2 { get; }
        public GPIO DMA { get; }
        public GPIO CLK { get; }
        public GPIO D0 { get; }
        public GPIO D1 { get; }

        public bool DrivePins { get; set; }
        /// <summary>The frame, the number of lanes (1 or 2) and SPI mode.</summary>
        public event Action<C2000_FSIFrame, int, bool> FrameSent;
        /// <summary>A frame begins (for the frame watchdog of a receiver in loopback).</summary>
        public event Action FrameStarted;

        public override void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[0] = 1;
            current = null;
            waiting = waitingPing = false;
            wire.Enabled = false;
            ping.Enabled = false;
            ping.Value = 0;
            ping.Limit = 0xFFFFFFFF;
            words = 0;
            CLK.Unset();
            D0.Unset();
            D1.Unset();
        }

        public void OnGPIO(int number, bool value)
        {
            if(!value)
            {
                return;
            }
            if((regs[4] >> 3 & 7) == 1 && (regs[5] & 0x1F) == number)
            {
                Queue(false);
            }
            if((regs[0xA] & 4) != 0 && (regs[0xA] >> 3 & 0x1F) == number)
            {
                Queue(true);
            }
        }

        protected override ushort Read(int word)
        {
            switch(word)
            {
            case 0x09: return (ushort)((regs[9] & 0xF) | (words << 8));
            case 0x0E: SyncTime(machine); return (ushort)ping.Value;
            case 0x0F: SyncTime(machine); return (ushort)(ping.Value >> 16);
            case 0x22: return C2000_FSIECC.Compute(regs[0x20] | ((uint)regs[0x21] << 16), (regs[5] & 0x40) != 0);
            default: return word < regs.Length ? regs[word] : (ushort)0;
            }
        }

        protected override void Write(int word, ushort value)
        {
            if(word >= 0x40 && word < 0x50)
            {
                regs[word] = value;
                words = Math.Min(16, words + 1);
                return;
            }
            var control = word <= 5 || word == 0xA || word == 0xB || word == 0xC || word == 0xD || word == 0x10 || word == 0x11;
            if(control && (!Eallow || (regs[0x12] & 1) != 0))
            {
                return;
            }
            switch(word)
            {
            case 0:
                if(value >> 8 == Key)
                {
                    regs[0] = (ushort)(value & 3);
                    if((value & 1) != 0)
                    {
                        wire.Enabled = false;
                        current = null;
                        waiting = waitingPing = false;
                        CLK.Unset();
                        D0.Unset();
                        D1.Unset();
                    }
                    else if((value & 2) != 0)
                    {
                        FrameStarted?.Invoke();     // flush: clock pulses without a frame
                    }
                }
                break;
            case 6:
                regs[6] = (ushort)(value & 0x7FFF);
                if((value & 0x8000) != 0 && (regs[4] >> 3 & 7) != 1)
                {
                    Queue(false);
                }
                break;
            case 7:
                regs[7] = value;
                if((regs[4] >> 3 & 7) == 2)
                {
                    Queue(false);
                }
                break;
            case 8:
                regs[9] = (ushort)(value & 0xF);
                words = 0;
                break;
            case 0xA:
                regs[0xA] = value;
                ping.Enabled = false;
                if((value & 1) != 0)
                {
                    ping.Value = 0;
                }
                else if((value & 2) != 0)
                {
                    ping.Frequency = Math.Max(1, SysClk);
                    ping.Limit = Math.Max(1u, regs[0xC] | ((uint)regs[0xD] << 16));
                    ping.Enabled = true;
                }
                break;
            case 0x12:
                if(Eallow && value >> 8 == Key)
                {
                    regs[0x12] |= (ushort)(value & 1);
                }
                break;
            case 0x16:
                regs[0x14] &= (ushort)~value;
                break;
            case 0x17:
                Raise((ushort)(value & 0xF));
                break;
            case 9: case 0xE: case 0xF: case 0x14: case 0x22:
                break;
            default:
                if(word < regs.Length)
                {
                    regs[word] = value;
                }
                break;
            }
        }

        private bool Running => (regs[0] & 1) == 0 && (regs[2] & 3) == 2;

        private void Queue(bool timed)
        {
            if(!Running)
            {
                return;
            }
            if(current != null)
            {
                if(timed)
                {
                    waitingPing = true;
                }
                else
                {
                    waiting = true;
                }
                return;
            }
            Start(timed);
        }

        private void Start(bool timed)
        {
            var type = timed ? C2000_FSIFrame.Ping : regs[6] & 0xF;
            current = new C2000_FSIFrame { Type = type, Tag = timed ? regs[0xB] & 0xF : regs[7] & 0xF, UserData = (byte)(regs[7] >> 8) };
            currentTimed = timed;
            if(current.IsData)
            {
                var count = C2000_FSIFrame.Length(type);
                if(count <= 0)
                {
                    count = ((regs[6] >> 4) & 0xF) + 1;
                }
                current.Words = new ushort[count];
                for(var i = 0; i < count; i++)
                {
                    current.Words[i] = regs[0x40 + (regs[9] + i) % 16];
                }
                regs[9] = (ushort)((regs[9] + count) % 16);
                if(words < count)
                {
                    Raise(2);           // the program did not write as many words as the frame needs
                }
                words = Math.Max(0, words - count);
                current.Crc = (regs[4] & 0x40) != 0 ? (byte)regs[0x18] : current.ComputeCrc();
                if((regs[5] & 0x20) != 0)
                {
                    current.Crc ^= 0xFF;
                }
            }
            else if(!timed && (regs[4] & 0x80) != 0)
            {
                ping.Value = 0;         // software frames restart the ping timer too
            }
            bits = current.ToBits((regs[4] & 4) != 0);
            position = 0;
            lanes = (regs[4] & 3) == 1 ? 2 : 1;
            FrameStarted?.Invoke();
            wire.Frequency = Math.Max(1, SysClk);
            if(DrivePins)
            {
                if((regs[4] & 4) != 0)
                {
                    D1.Unset();         // SPI mode: the chip select
                }
                OnWire();
            }
            else
            {
                wire.Limit = Math.Max(1, EdgeCycles((bits.Count + lanes - 1) / lanes));
                wire.Value = 0;
                wire.Enabled = true;
            }
        }

        /// <summary>SYSCLK cycles of a number of bit times: one bit per clock edge and lane, in SPI mode one per clock.</summary>
        private ulong EdgeCycles(int count)
        {
            var prescale = Math.Max(1, regs[2] >> 2 & 0xFF);
            return (ulong)((regs[4] & 4) != 0 ? count * prescale : Math.Max(1, count * prescale / 2));
        }

        private void OnWire()
        {
            wire.Enabled = false;
            if(current == null)
            {
                return;
            }
            if(DrivePins && position < bits.Count)
            {
                if((regs[4] & 4) != 0 && CLK.IsSet)
                {
                    CLK.Unset();        // SPI mode: data changes with the rising edge, is taken with the falling edge
                }
                D0.Set(bits[position]);
                if(lanes == 2)
                {
                    D1.Set(position + 1 < bits.Count && bits[position + 1]);
                }
                position += lanes;
                if((regs[4] & 4) != 0)
                {
                    CLK.Set();
                }
                else
                {
                    CLK.Toggle();
                }
                wire.Limit = EdgeCycles(1);
                wire.Value = 0;
                wire.Enabled = true;
                return;
            }
            if(DrivePins)
            {
                CLK.Unset();
                if((regs[4] & 4) != 0)
                {
                    D1.Set();
                }
            }
            var done = current;
            current = null;
            FrameSent?.Invoke(done, lanes, (regs[4] & 4) != 0);
            Raise((ushort)(currentTimed ? 9 : 1));
            if((regs[0x11] & 1) != 0 && done.IsData)
            {
                DMA.Blink();
            }
            if(current == null && waiting)
            {
                waiting = false;
                Start(false);
            }
            else if(current == null && waitingPing)
            {
                waitingPing = false;
                Start(true);
            }
        }

        private void Raise(ushort events)
        {
            regs[0x14] |= events;
            if((events & regs[0x10]) != 0)
            {
                INT1.Blink();
            }
            if((events & (regs[0x10] >> 8)) != 0)
            {
                INT2.Blink();
            }
        }

        internal const int Key = 0xA5;

        private C2000_FSIFrame current;
        private List<bool> bits;
        private int position, lanes, words;
        private bool waiting, waitingPing, currentTimed;
        private readonly ushort[] regs = new ushort[0x50];
        private readonly LimitTimer wire, ping;
    }

    /// <summary>
    /// FSI receiver (FSIRXA, 0x6680): frame checks (type, CRC, end of frame), 16-word buffer, ping and frame watchdogs, ECC logic,
    /// DMA event and two interrupt lines. Takes frames from the transmitter <see cref="C2000_FSITX"/> given to it when its internal loopback is
    /// on, else from the pins (inputs 0 CLK, 1 D0, 2 D1). The delay line setting is stored only.
    /// </summary>
    public class C2000_FSIRX : C2000_Peripheral, IGPIOReceiver
    {
        public C2000_FSIRX(IMachine machine, C2000_FSITX transmitter = null) : base(machine, 0x50)
        {
            INT1 = new GPIO();
            INT2 = new GPIO();
            DMA = new GPIO();
            frameWatchdog = Watchdog(1, "framewd", 0x10);
            pingWatchdog = Watchdog(0, "pingwd", 0x16);
            if(transmitter != null)
            {
                transmitter.FrameStarted += () =>
                {
                    if(Loopback)
                    {
                        Restart(frameWatchdog, 0x10, 0x12);
                    }
                };
                transmitter.FrameSent += (frame, lanes, spi) =>
                {
                    if(Loopback)
                    {
                        // a receiver set for another number of lanes sees a different bit stream
                        Receive(frame, lanes != ((regs[4] & 3) == 1 ? 2 : 1) || spi != ((regs[4] & 4) != 0));
                    }
                };
            }
            Reset();
        }

        public GPIO INT1 { get; }
        public GPIO INT2 { get; }
        public GPIO DMA { get; }

        public override void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            frameWatchdog.Enabled = false;
            pingWatchdog.Enabled = false;
            words = 0;
            stream.Clear();
            receiving = false;
        }

        /// <summary>Frame from another device (instead of its pins).</summary>
        public void ReceiveFrame(C2000_FSIFrame frame)
        {
            if(!Loopback)
            {
                Receive(frame, false);
            }
        }

        public void OnGPIO(int number, bool value)
        {
            switch(number)
            {
            case 0:
                if(value != clock)
                {
                    clock = value;
                    if(!Loopback && (regs[0] & 1) == 0 && ((regs[4] & 4) == 0 || !value))
                    {
                        Take(data0);
                        if((regs[4] & 3) == 1)
                        {
                            Take(data1);
                        }
                    }
                }
                break;
            case 1: data0 = value; break;
            case 2: data1 = value; break;
            }
        }

        protected override ushort Read(int word)
        {
            if(word >= 0x40 && word < 0x50)
            {
                words = Math.Max(0, words - 1);
                return regs[word];
            }
            switch(word)
            {
            case 0x0F: return (ushort)((regs[0xF] & 0xF) | (words << 8));
            case 0x14: SyncTime(machine); return (ushort)frameWatchdog.Value;
            case 0x15: SyncTime(machine); return (ushort)(frameWatchdog.Value >> 16);
            case 0x1A: SyncTime(machine); return (ushort)pingWatchdog.Value;
            case 0x1B: SyncTime(machine); return (ushort)(pingWatchdog.Value >> 16);
            case 0x24: case 0x25: case 0x26:
                var log = C2000_FSIECC.Check(regs[0x20] | ((uint)regs[0x21] << 16), regs[0x22], (regs[4] & 0x80) != 0, out var data);
                return word == 0x26 ? (ushort)log : (ushort)(data >> (16 * (word & 1)));
            default: return word < regs.Length ? regs[word] : (ushort)0;
            }
        }

        protected override void Write(int word, ushort value)
        {
            var control = word == 0 || word == 4 || word == 8 || word == 0x10 || word == 0x12 || word == 0x13 || word == 0x16 || word == 0x18 || word == 0x19
                || word == 0x1C || word == 0x1D || word == 0x30;
            if(control && (!Eallow || (regs[0x1E] & 1) != 0))
            {
                return;
            }
            switch(word)
            {
            case 0:
                if(value >> 8 == C2000_FSITX.Key)
                {
                    regs[0] = (ushort)(value & 7);
                    stream.Clear();
                    receiving = false;
                }
                break;
            case 0xC:
                regs[0xA] &= (ushort)~value;
                break;
            case 0xD:
                Raise((ushort)(value & 0xFFF));
                break;
            case 0xE:
                regs[0xF] = (ushort)(value & 0xF);
                words = 0;
                break;
            case 0x10:
                regs[0x10] = value;
                if((value & 3) != 2)
                {
                    frameWatchdog.Enabled = false;
                }
                if((value & 1) != 0)
                {
                    frameWatchdog.Value = 0;
                }
                break;
            case 0x16:
                regs[0x16] = value;
                if((value & 1) != 0)
                {
                    pingWatchdog.Enabled = false;
                    pingWatchdog.Value = 0;
                }
                else if((value & 2) != 0)
                {
                    Restart(pingWatchdog, 0x16, 0x18);
                }
                else
                {
                    pingWatchdog.Enabled = false;
                }
                break;
            case 0x1E:
                if(Eallow && value >> 8 == C2000_FSITX.Key)
                {
                    regs[0x1E] |= (ushort)(value & 1);
                }
                break;
            case 4: case 8: case 0x12: case 0x13: case 0x18: case 0x19: case 0x1C: case 0x1D: case 0x20: case 0x21: case 0x22: case 0x30:
                regs[word] = value;
                break;
            }
        }

        private bool Loopback => (regs[0] & 2) != 0;

        private LimitTimer Watchdog(int flag, string name, int control)
        {
            var t = new LimitTimer(machine.ClockSource, 100000000, this, name, limit: 0xFFFFFFFF, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            t.LimitReached += () =>
            {
                Raise((ushort)(1 << flag));
                if(control == 0x16)
                {
                    Restart(pingWatchdog, 0x16, 0x18);
                }
            };
            return t;
        }

        private void Restart(LimitTimer t, int control, int reference)
        {
            if((regs[control] & 3) == 2)
            {
                t.Enabled = false;
                t.Frequency = Math.Max(1, SysClk);
                t.Limit = Math.Max(1u, regs[reference] | ((uint)regs[reference + 1] << 16));
                t.Value = 0;
                t.Enabled = true;
            }
        }

        private void Receive(C2000_FSIFrame frame, bool garbled)
        {
            if((regs[0] & 1) != 0)
            {
                return;
            }
            frameWatchdog.Enabled = false;
            frameWatchdog.Value = 0;
            var length = C2000_FSIFrame.Length(frame.Type);
            if(garbled || (frame.IsData && length < 0))
            {
                Raise(8);
                return;
            }
            if(length == 0 && frame.Words.Length != (regs[4] >> 3 & 0xF) + 1)
            {
                Raise(0x10);    // the length does not match: the end of the frame is not where it should be
                return;
            }
            regs[6] = (ushort)frame.Type;
            if(frame.BadEnd)
            {
                Raise(0x10);
                return;
            }
            if(frame.Type == C2000_FSIFrame.Ping)
            {
                regs[0x17] = (ushort)(frame.Tag << 1);
                Restart(pingWatchdog, 0x16, 0x18);
                Raise(0x240);       // FRAME_DONE comes with every good frame
                return;
            }
            regs[7] = (ushort)(frame.Tag << 1 | (frame.IsData ? frame.UserData << 8 : 0));
            if((regs[4] & 0x100) != 0)
            {
                Restart(pingWatchdog, 0x16, 0x18);
            }
            if(frame.Type == C2000_FSIFrame.Error)
            {
                Raise(0x140);
                return;
            }
            var computed = frame.ComputeCrc();
            regs[0xB] = (ushort)(frame.Crc | computed << 8);
            foreach(var w in frame.Words)
            {
                regs[0x40 + (regs[0xF] & 0xF)] = w;
                regs[0xF] = (ushort)((regs[0xF] + 1) & 0xF);
                words++;
            }
            ushort events = 0x840;
            if(words > 16)
            {
                words = 16;
                events |= 0x20;
            }
            if((regs[0xA] & 0x800) != 0)
            {
                events |= 0x400;        // the program has not taken the frame before
            }
            if(frame.Crc != computed)
            {
                events |= 4;
            }
            Raise(events);
            if((regs[8] & 1) != 0)
            {
                DMA.Blink();
            }
        }

        private void Raise(ushort events)
        {
            regs[0xA] |= events;
            if((events & regs[0x1C]) != 0)
            {
                INT1.Blink();
            }
            if((events & regs[0x1D]) != 0)
            {
                INT2.Blink();
            }
        }

        // ---------------------------------------------------------------- pins

        private void Take(bool bit)
        {
            if(!receiving)
            {
                history = (history << 1 | (bit ? 1 : 0)) & 0xFF;
                if(history == 0xF9 || (regs[4] & 4) != 0 && (history & 0xF) == 9)
                {
                    receiving = true;
                    stream.Clear();
                    history = 0;
                    Restart(frameWatchdog, 0x10, 0x12);
                }
                return;
            }
            stream.Add(bit);
            if(stream.Count < 4)
            {
                return;
            }
            int Field(int at, int count)
            {
                var v = 0;
                for(var i = 0; i < count; i++)
                {
                    v = v << 1 | (stream[at + i] ? 1 : 0);
                }
                return v;
            }
            var type = Field(0, 4);
            var length = C2000_FSIFrame.Length(type);
            var isData = type != C2000_FSIFrame.Ping && type != C2000_FSIFrame.Error;
            if(isData && length < 0)
            {
                receiving = false;
                regs[6] = (ushort)type;
                frameWatchdog.Enabled = false;
                Raise(8);
                return;
            }
            if(length == 0)
            {
                length = (regs[4] >> 3 & 0xF) + 1;
            }
            var body = isData ? 16 + 16 * length : 0;
            if(stream.Count < 4 + body + 8)
            {
                return;
            }
            receiving = false;
            var frame = new C2000_FSIFrame { Type = type, Tag = Field(4 + body, 4), BadEnd = Field(8 + body, 4) != 6 };
            if(isData)
            {
                frame.UserData = (byte)Field(4, 8);
                frame.Words = new ushort[length];
                for(var i = 0; i < length; i++)
                {
                    frame.Words[i] = (ushort)Field(12 + 16 * i, 16);
                }
                frame.Crc = (byte)Field(12 + 16 * length, 8);
            }
            Receive(frame, false);
        }

        private bool clock, data0, data1, receiving;
        private int history, words;
        private readonly List<bool> stream = new List<bool>();
        private readonly ushort[] regs = new ushort[0x50];
        private readonly LimitTimer frameWatchdog, pingWatchdog;
    }

    /// <summary>
    /// SECDED code of the FSI ECC registers: six Hamming check bits and overall parity. TI does not publish the bit assignment, so the 7-bit
    /// values can differ from silicon; generating, checking and correcting work together.
    /// </summary>
    internal static class C2000_FSIECC
    {
        public static ushort Compute(uint data, bool half)
        {
            if(half)
            {
                data &= 0xFFFF;
            }
            var check = 0;
            var parity = 0;
            for(var i = 0; i < 32; i++)
            {
                if((data >> i & 1) != 0)
                {
                    check ^= Position(i);
                    parity ^= 1;
                }
            }
            for(var i = 0; i < 6; i++)
            {
                parity ^= check >> i & 1;
            }
            return (ushort)(check | parity << 6);
        }

        /// <summary>0 no error, 1 single (corrected), 2 multiple.</summary>
        public static int Check(uint data, ushort received, bool half, out uint corrected)
        {
            corrected = half ? data & 0xFFFF : data;
            var difference = (Compute(data, half) ^ received) & 0x7F;
            if(difference == 0)
            {
                return 0;
            }
            var syndrome = difference & 0x3F;
            var odd = false;
            for(var i = 0; i < 7; i++)
            {
                odd ^= (difference >> i & 1) != 0;
            }
            for(var i = 0; i < 32; i++)
            {
                if(Position(i) == syndrome)
                {
                    // a wrong data bit changes the check bits and the parity over data and check bits
                    var flipped = corrected ^ (1u << i);
                    if(Compute(flipped, half) == (received & 0x7F))
                    {
                        corrected = flipped;
                        return 1;
                    }
                }
            }
            return odd && (syndrome == 0 || (syndrome & (syndrome - 1)) == 0) ? 1 : 2;
        }

        private static int Position(int bit)
        {
            var p = 2;
            for(var n = -1; n < bit; )
            {
                p++;
                if((p & (p - 1)) != 0)
                {
                    n++;
                }
            }
            return p;
        }
    }
}
