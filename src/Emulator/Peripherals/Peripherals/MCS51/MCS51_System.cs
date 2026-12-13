//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Timers;

namespace Antmicro.Renode.Peripherals.MCS51
{
    /// <summary>
    /// The special function registers of an 8051: interrupts, timers 0, 1 and 2, power modes, the watchdog of the AT89S parts. The
    /// ports and the serial port are peripherals of their own (<see cref="MCS51_Port"/>, <see cref="MCS51_UART"/>).
    /// Timer 2 does not count down (DCEN). A register without a model keeps what is written to it.
    /// </summary>
    public class MCS51_System : IBytePeripheral, IKnownSize
    {
        /// <param name="frequency">The crystal.</param>
        /// <param name="clocks">Oscillator periods in a machine cycle.</param>
        /// <param name="timer2">The chip has timer 2 (8052).</param>
        /// <param name="watchdog">The chip has the watchdog of the AT89S51/52.</param>
        public MCS51_System(IMachine machine, CPU.MCS51 cpu, double frequency = 11059200, int clocks = 12, bool timer2 = true, bool watchdog = true)
        {
            this.machine = machine;
            this.cpu = cpu;
            this.clocks = (ulong)clocks;
            hasTimer2 = timer2;
            hasWatchdog = watchdog;
            Clock = new CycleClock(machine, this, frequency, "oscillator");
            Clock.Changed += () => cpu.CyclesPerSecond = Clock.Frequency / clocks;
            cpu.CyclesPerSecond = Clock.Frequency / clocks;
            low = new CycleCounter(Clock, "timer0", 65536, () => OnOverflow(0));
            split = new CycleCounter(Clock, "timer0-high", 256, () => Raise(TCON, 0x80));
            high = new CycleCounter(Clock, "timer1", 65536, () => OnOverflow(1));
            second = new CycleCounter(Clock, "timer2", 65536, OnTimer2);
            dog = Clock.NewAlarm("watchdog", OnWatchdog);
            cpu.InterruptEntered += OnInterrupt;
            cpu.CoreEvent += OnCoreEvent;
            cpu.WasReset += OnReset;
            OnReset();
        }

        public long Size => 0x200;

        /// <summary>The oscillator.</summary>
        public CycleClock Clock { get; }

        public double Frequency
        {
            get => Clock.Frequency;
            set => Clock.Frequency = value;
        }

        public ulong WatchdogResets { get; private set; }

        internal event Action<byte, byte> SerialWritten;        // SCON or SBUF
        internal event Action WasReset;

        internal Func<byte> SerialBuffer { get; set; }

        public byte this[int address]
        {
            get => registers[address & 0x7F];
            set => registers[address & 0x7F] = value;
        }

        public byte ReadByte(long offset)
        {
            var a = (int)offset & 0xFF;
            if(a < 0x80)
            {
                return 0;
            }
            if(a < 0xC0 && (a & 0xF) == 0)
            {
                var n = (a - 0x80) >> 4;
                return ports[n] == null ? (byte)0xFF : offset >= 0x100 ? ports[n].Latch : ports[n].Pins;
            }
            switch(a)
            {
            case 0x99: return SerialBuffer?.Invoke() ?? 0;
            case 0x8A: return Low(0);
            case 0x8C: return High(0);
            case 0x8B: return Low(1);
            case 0x8D: return High(1);
            case 0xCC: return hasTimer2 ? (byte)second.Value : (byte)0xFF;
            case 0xCD: return hasTimer2 ? (byte)(second.Value >> 8) : (byte)0xFF;
            case 0x81: case 0x82: case 0x83: case 0xD0: case 0xE0: case 0xF0:
                return (byte)cpu.Peek(0x100u | (uint)a);       // a debugger
            default: return this[a];
            }
        }

        public void WriteByte(long offset, byte value)
        {
            var a = (int)offset & 0xFF;
            if(a < 0x80)
            {
                return;
            }
            if(a < 0xC0 && (a & 0xF) == 0)
            {
                var n = (a - 0x80) >> 4;
                if(ports[n] != null)
                {
                    ports[n].Latch = value;
                }
                return;
            }
            var old = this[a];
            switch(a)
            {
            case 0x81: case 0x82: case 0x83: case 0xD0: case 0xE0: case 0xF0:
                cpu.Poke(0x100u | (uint)a, value);
                return;
            case 0x87:
                this[a] = value;
                if((value & 3) != 0)
                {
                    if((value & 2) != 0)
                    {
                        Clock.Stopped = true;               // power down
                    }
                    cpu.RequestSleep();
                }
                return;
            case 0x88:
                this[a] = value;
                Configure();
                break;
            case 0x89:
                Freeze();
                this[a] = value;
                Load(0);
                Load(1);
                Configure();
                break;
            case 0x8A: Write(0, value, High(0)); break;
            case 0x8C: Write(0, Low(0), value); break;
            case 0x8B: Write(1, value, High(1)); break;
            case 0x8D: Write(1, Low(1), value); break;
            case 0x98:
            case 0x99:
                if(a == 0x98)
                {
                    this[a] = value;
                }
                SerialWritten?.Invoke((byte)a, value);
                break;
            case 0xA6:
                if(hasWatchdog)
                {
                    if(value == 0xE1 && old == 0x1E)
                    {
                        dog.In(16383 * clocks);
                    }
                    this[a] = value;
                }
                break;
            case 0xC8:
                this[a] = value;
                ConfigureTimer2();
                break;
            case 0xC9: this[a] = value; ConfigureTimer2(); break;
            case 0xCA: case 0xCB:
                this[a] = value;
                second.Reload = Capture;
                break;
            case 0xCC: second.Set((second.Value & 0xFF00) | value); break;
            case 0xCD: second.Set((second.Value & 0xFF) | (ulong)value << 8); break;
            default: this[a] = value; break;
            }
            UpdateInterrupts();
        }

        public void Reset()
        {
            // the core's reset calls OnReset
        }

        /// <summary>Sets bits of a flag register.</summary>
        internal void Raise(int register, byte mask)
        {
            this[register] |= mask;
            UpdateInterrupts();
        }

        internal void AddPort(int number, MCS51_Port port)
        {
            ports[number] = port;
            if(number == 3)
            {
                port.PinChanged += OnPort3;
            }
            else if(number == 1 && hasTimer2)
            {
                port.PinChanged += OnPort1;
            }
        }

        /// <summary>Oscillator periods in a bit of the serial port in modes 1 and 3.</summary>
        internal double SerialBit(bool transmit)
        {
            if(hasTimer2 && (this[T2CON] & (transmit ? 0x10 : 0x20)) != 0)
            {
                return 16 * 2.0 * (65536 - Capture);
            }
            var mode = this[TMOD] >> 4 & 3;
            var length = mode == 2 ? 256 - this[TH1] : mode == 1 ? 65536 : 8192;
            return ((this[PCON] & 0x80) != 0 ? 16.0 : 32.0) * clocks * length;
        }

        private void OnReset()
        {
            Array.Clear(registers, 0, registers.Length);
            this[0xFF] = 0;
            service = 0;
            Clock.Stopped = false;
            dog.Cancel();
            foreach(var c in new[] { low, split, high, second })
            {
                c.Configure(false, clocks);
                c.Reload = 0;
                c.Modulo = c == split ? 256UL : 65536;
                c.Set(0);
            }
            foreach(var p in ports)
            {
                if(p != null)
                {
                    p.Latch = 0xFF;
                }
            }
            this[PCON] = resetByWatchdog ? (byte)0 : (byte)0x10;        // POF
            resetByWatchdog = false;
            Load(0);
            Load(1);
            Configure();
            WasReset?.Invoke();
            UpdateInterrupts();
        }

        private int Mode(int timer) => this[TMOD] >> (4 * timer) & 3;

        private byte Low(int timer)
        {
            var c = timer == 0 ? low : high;
            var m = Mode(timer);
            return m == 0 ? (byte)(c.Value & 0x1F) : (byte)c.Value;
        }

        private byte High(int timer)
        {
            var c = timer == 0 ? low : high;
            switch(Mode(timer))
            {
            case 0: return (byte)(c.Value >> 5);
            case 1: return (byte)(c.Value >> 8);
            case 2: return this[timer == 0 ? TH0 : TH1];
            default: return timer == 0 ? (byte)split.Value : (byte)(c.Value >> 8);
            }
        }

        private void Write(int timer, byte l, byte h)
        {
            this[timer == 0 ? TL0 : TL1] = l;
            this[timer == 0 ? TH0 : TH1] = h;
            Load(timer);
            if(timer == 0 && Mode(0) != 3)
            {
                split.Set(h);
            }
        }

        // the counts into the registers, before the mode changes
        private void Freeze()
        {
            for(var t = 0; t < 2; t++)
            {
                var (l, h) = (Low(t), High(t));
                this[t == 0 ? TL0 : TL1] = l;
                this[t == 0 ? TH0 : TH1] = h;
            }
        }

        private void Load(int timer)
        {
            var c = timer == 0 ? low : high;
            var l = (ulong)this[timer == 0 ? TL0 : TL1];
            var h = (ulong)this[timer == 0 ? TH0 : TH1];
            switch(Mode(timer))
            {
            case 0:
                c.Reload = 0;
                c.Modulo = 8192;
                c.Set(h << 5 | (l & 31));
                break;
            case 2:
                c.Reload = h;
                c.Modulo = 256;
                c.Set(l);
                break;
            case 3 when timer == 0:
                c.Reload = 0;
                c.Modulo = 256;
                c.Set(l);
                split.Set(h);
                break;
            default:
                c.Reload = 0;
                c.Modulo = 65536;
                c.Set(h << 8 | l);
                break;
            }
        }

        private bool Gate(int timer) => (this[TMOD] & (8 << (4 * timer))) == 0 || ports[3] == null || ports[3].GetPinLevel(2 + timer);

        private void Configure()
        {
            var tcon = this[TCON];
            var tmod = this[TMOD];
            var splitMode = Mode(0) == 3;
            low.Configure((tcon & 0x10) != 0 && Gate(0) && (tmod & 4) == 0, clocks);
            split.Configure(splitMode && (tcon & 0x40) != 0, clocks);
            // in mode 3 of timer 0, timer 1 runs by its mode alone
            high.Configure((splitMode || ((tcon & 0x40) != 0 && Gate(1))) && Mode(1) != 3 && (tmod & 0x40) == 0, clocks);
        }

        private void ConfigureTimer2()
        {
            if(!hasTimer2)
            {
                return;
            }
            var t2 = this[T2CON];
            var baud = (t2 & 0x30) != 0 || (this[T2MOD] & 2) != 0;
            second.Reload = baud || (t2 & 1) == 0 ? Capture : 0;
            second.Configure((t2 & 4) != 0 && ((t2 & 2) == 0 || (this[T2MOD] & 2) != 0), baud ? 2 : clocks);
        }

        private ulong Capture => (ulong)(this[RCAP2H] << 8 | this[RCAP2L]);

        private void OnOverflow(int timer)
        {
            if(timer == 1 && Mode(0) == 3)
            {
                return;                         // its flag belongs to TH0
            }
            Raise(TCON, (byte)(timer == 0 ? 0x20 : 0x80));
        }

        private void OnTimer2()
        {
            if((this[T2MOD] & 2) != 0)
            {
                clockOut = !clockOut;
                ports[1]?.SetOverride(0, true, clockOut, this);
            }
            else if((this[T2CON] & 0x30) == 0)
            {
                Raise(T2CON, 0x80);
            }
        }

        private void OnPort3(int pin, bool level)
        {
            switch(pin)
            {
            case 2:
            case 3:
            {
                var type = (byte)(pin == 2 ? 1 : 4);
                var flag = (byte)(type << 1);
                if((this[TCON] & type) != 0 && !level)
                {
                    this[TCON] |= flag;
                }
                Configure();                    // gates
                UpdateInterrupts();
                break;
            }
            case 4:
                if(!level && (this[TMOD] & 4) != 0 && (this[TCON] & 0x10) != 0 && Gate(0))
                {
                    low.Count();
                }
                break;
            case 5:
                if(!level && (this[TMOD] & 0x40) != 0 && ((this[TCON] & 0x40) != 0 || Mode(0) == 3) && Gate(1))
                {
                    high.Count();
                }
                break;
            }
        }

        private void OnPort1(int pin, bool level)
        {
            if(level)
            {
                return;
            }
            var t2 = this[T2CON];
            if(pin == 0 && (t2 & 6) == 6 && (this[T2MOD] & 2) == 0)
            {
                second.Count();
            }
            else if(pin == 1 && (t2 & 8) != 0)
            {
                if((t2 & 0x30) == 0)
                {
                    if((t2 & 1) != 0)
                    {
                        this[RCAP2L] = (byte)second.Value;
                        this[RCAP2H] = (byte)(second.Value >> 8);
                    }
                    else
                    {
                        second.Set(Capture);
                    }
                }
                Raise(T2CON, 0x40);
            }
        }

        private byte Sources()
        {
            var tcon = this[TCON];
            if((tcon & 1) == 0)
            {
                tcon = (byte)((tcon & ~2) | (ports[3] != null && !ports[3].GetPinLevel(2) ? 2 : 0));
            }
            if((tcon & 4) == 0)
            {
                tcon = (byte)((tcon & ~8) | (ports[3] != null && !ports[3].GetPinLevel(3) ? 8 : 0));
            }
            this[TCON] = tcon;
            return (byte)((tcon >> 1 & 1) | (tcon >> 5 & 1) << 1 | (tcon >> 3 & 1) << 2 | (tcon >> 7) << 3 | ((this[SCON] & 3) != 0 ? 0x10 : 0)
                          | (hasTimer2 && (this[T2CON] & 0xC0) != 0 ? 0x20 : 0));
        }

        internal void UpdateInterrupts()
        {
            var active = Sources() & this[IE];
            var vector = -1;
            var level = 0;
            if((this[IE] & 0x80) != 0 && active != 0)
            {
                var first = active & this[IP];
                level = first != 0 ? 1 : 0;
                // not while one of the same or a higher priority is served
                if(service < (level == 1 ? 2 : 1))
                {
                    var n = 0;
                    for(var set = first != 0 ? first : active; (set & 1) == 0; set >>= 1)
                    {
                        n++;
                    }
                    vector = 8 * n + 3;
                }
            }
            cpu.SetInterrupt(vector, (uint)level, vector >= 0);
        }

        private void OnInterrupt(int vector)
        {
            var n = vector >> 3;
            service |= (this[IP] & 1 << n) != 0 ? 2 : 1;
            switch(n)
            {
            case 0: if((this[TCON] & 1) != 0) { this[TCON] &= 0xFD; } break;
            case 1: this[TCON] &= 0xDF; break;
            case 2: if((this[TCON] & 4) != 0) { this[TCON] &= 0xF7; } break;
            case 3: this[TCON] &= 0x7F; break;
            }
            UpdateInterrupts();
        }

        private void OnCoreEvent(uint events)
        {
            if((events & 0x100) != 0)           // RETI
            {
                service = (service & 2) != 0 ? service & 1 : 0;
                UpdateInterrupts();
            }
            if((events & 8) != 0)               // awake
            {
                this[PCON] &= 0xFC;
                Clock.Stopped = false;
            }
        }

        private void OnWatchdog()
        {
            WatchdogResets++;
            resetByWatchdog = true;
            this.Log(LogLevel.Info, "Watchdog time-out: reset");
            machine.RequestReset();
        }

        private const int TCON = 0x88, TMOD = 0x89, TL0 = 0x8A, TL1 = 0x8B, TH0 = 0x8C, TH1 = 0x8D, PCON = 0x87, SCON = 0x98, IE = 0xA8, IP = 0xB8,
            T2CON = 0xC8, T2MOD = 0xC9, RCAP2L = 0xCA, RCAP2H = 0xCB;

        private readonly IMachine machine;
        private readonly CPU.MCS51 cpu;
        private readonly ulong clocks;
        private readonly bool hasTimer2, hasWatchdog;
        private readonly CycleCounter low, split, high, second;
        private readonly CycleClock.Alarm dog;
        private readonly MCS51_Port[] ports = new MCS51_Port[4];
        private readonly byte[] registers = new byte[128];
        private int service;
        private bool clockOut, resetByWatchdog;
    }

    /// <summary>The internal RAM at 0x100000, for the debugger and the monitor; the program reaches it inside the core.</summary>
    public class MCS51_RAM : IBytePeripheral, IKnownSize
    {
        public MCS51_RAM(CPU.MCS51 cpu, int size = 256)
        {
            this.cpu = cpu;
            Size = size;
        }

        public long Size { get; }

        public byte ReadByte(long offset) => (byte)cpu.Peek((uint)offset);

        public void WriteByte(long offset, byte value) => cpu.Poke((uint)offset, value);

        public void Reset()
        {
        }

        private readonly CPU.MCS51 cpu;
    }
}
