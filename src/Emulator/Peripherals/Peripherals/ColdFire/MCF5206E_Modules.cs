//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.ColdFire
{
    /// <summary>A general-purpose timer: reference interrupt, capture and external clock at TIN (GPIO input 0), output TOUT.</summary>
    public class MCF5206E_Timer : IPeripheral, IGPIOReceiver, IMCFModule
    {
        public MCF5206E_Timer(MCF5206E_SIM sim, int number)
        {
            this.sim = sim;
            this.number = number;
            TOUT = new GPIO();
            counter = new CycleCounter(sim.Clock, "timer" + number, 65536, OnOverflow);
            match = sim.Clock.NewAlarm("timer" + number + "-reference", OnReference);
            counter.Moved += Arm;
            sim.AddModule(this, 0xE0 + 0x20 * number, 0x20);
            Reset();
        }

        public GPIO TOUT { get; }

        public void OnGPIO(int line, bool value)
        {
            if(line != 0 || value == input)
            {
                return;
            }
            input = value;
            if((mode & 1) == 0)
            {
                return;
            }
            if((mode >> 1 & 3) == 3 && !value && ++prescaled > mode >> 8)
            {
                prescaled = 0;
                if(counter.Value == reference)
                {
                    OnReference();
                    if((mode & 8) != 0)
                    {
                        return;
                    }
                }
                counter.Count();
            }
            if((mode >> 6 & (value ? 1 : 2)) != 0)
            {
                capture = (ushort)counter.Value;
                events |= 1;
                Update();
            }
        }

        public void Reset()
        {
            mode = 0;
            reference = 0xFFFF;
            capture = 0;
            events = 0;
            prescaled = 0;
            counter.Configure(false, 1);
            counter.Modulo = 65536;
            counter.Set(0);
            TOUT.Set(false);
            Update();
        }

        uint IMCFModule.Read(int offset, int size)
        {
            switch(offset)
            {
            case 0x00: return size == 4 ? (uint)mode << 16 : mode;
            case 0x04: return reference;
            case 0x08: return capture;
            case 0x0C: return (uint)counter.Value;
            case 0x11: return events;
            default: return 0;
            }
        }

        void IMCFModule.Write(int offset, int size, uint value)
        {
            switch(offset)
            {
            case 0x00:
            {
                var was = mode;
                if((was & 1) != 0 && (value & 1) == 0)
                {
                    Reset();
                }
                mode = (ushort)value;
                Configure();
                break;
            }
            case 0x04: reference = (ushort)value; Configure(); break;
            case 0x0C: counter.Set(0); break;
            case 0x11: events &= (byte)~value; break;
            }
            Update();
        }

        private void Configure()
        {
            var source = mode >> 1 & 3;
            var restart = (mode & 8) != 0;
            // restart: the count is back at 0 after the reference value has lasted a full count
            counter.Full = 65536;
            counter.Modulo = restart ? reference + 1UL : 65536;
            counter.Configure((mode & 1) != 0 && (source == 1 || source == 2), ((ulong)(mode >> 8) + 1) * (source == 2 ? 16UL : 1));
            Arm();
        }

        private void Arm()
        {
            // in free run the reference has its own event
            var next = (mode & 8) == 0 ? counter.CyclesUntil((reference + 1UL) & 0xFFFF) : null;
            if(next.HasValue)
            {
                match.In(next.Value);
            }
            else
            {
                match.Cancel();
            }
        }

        private void OnOverflow()
        {
            if((mode & 8) != 0)
            {
                OnReference();
            }
        }

        private void OnReference()
        {
            events |= 2;
            if((mode & 0x20) != 0)
            {
                TOUT.Set(!TOUT.IsSet);
            }
            Update();
            Arm();
        }

        private void Update()
        {
            sim.SetRequest(8 + number, ((events & 2) != 0 && (mode & 0x10) != 0) || ((events & 1) != 0 && (mode & 0xC0) != 0));
        }

        private readonly MCF5206E_SIM sim;
        private readonly int number;
        private readonly CycleCounter counter;
        private readonly CycleClock.Alarm match;
        private ushort mode, reference, capture;
        private byte events;
        private int prescaled;
        private bool input;
    }

    /// <summary>
    /// A UART with its three-character FIFO, the time of its frames, RTS (output, low when asserted) and CTS (GPIO input 0). Break and
    /// multidrop mode are not modelled.
    /// </summary>
    public class MCF5206E_UART : IUART, IPeripheral, IGPIOReceiver, IMCFModule
    {
        public MCF5206E_UART(MCF5206E_SIM sim, int number)
        {
            this.sim = sim;
            this.number = number;
            RTS = new GPIO();
            txEnd = sim.Clock.NewAlarm("uart" + number + "-tx", OnSent);
            rxEnd = sim.Clock.NewAlarm("uart" + number + "-rx", OnReceived);
            sim.AddModule(this, 0x100 + 0x40 * number, 0x40);
            sim.SetVectorSource(11 + number, () => vector);
            Reset();
        }

        [field: Transient]
        public event Action<byte> CharReceived;

        public GPIO RTS { get; }

        public uint BaudRate => (uint)Math.Round(sim.Clock.Frequency / (32.0 * Math.Max(2, (int)divider)));

        public Bits StopBits => (mode2 & 15) > 7 ? Bits.Two : Bits.One;

        public Parity ParityBit
        {
            get
            {
                switch(mode1 >> 3 & 3)
                {
                case 0: return (mode1 & 4) != 0 ? Parity.Odd : Parity.Even;
                case 1: return (mode1 & 4) != 0 ? Parity.Forced1 : Parity.Forced0;
                default: return Parity.None;
                }
            }
        }

        public void WriteChar(byte value)
        {
            waiting.Enqueue(value);
            StartReceive();
        }

        public void OnGPIO(int line, bool value)
        {
            if(line != 0 || value == cts)
            {
                return;
            }
            cts = value;
            changed = true;
            Update();
            if(!cts && held && !txEnd.Pending)
            {
                Send();
            }
        }

        public void Reset()
        {
            mode1 = mode2 = interruptMask = auxiliary = 0;
            clockSelect = 0xDD;
            vector = 0x0F;
            second = receive = transmit = held = overrun = changed = false;
            divider = 0;
            fifo.Clear();
            waiting.Clear();
            txEnd.Cancel();
            rxEnd.Cancel();
            RTS.Set(true);
            Update();
        }

        uint IMCFModule.Read(int offset, int size)
        {
            switch(offset)
            {
            case 0x00:
            {
                var v = second ? mode2 : mode1;
                second = true;
                return v;
            }
            case 0x04:
                return (uint)((fifo.Count > 0 ? 1 : 0) | (fifo.Count > 2 ? 2 : 0) | (transmit && !held ? 4 : 0)
                              | (transmit && !held && !txEnd.Pending ? 8 : 0) | (overrun ? 0x10 : 0));
            case 0x0C:
            {
                var v = fifo.Count > 0 ? fifo.Dequeue() : (byte)0xFF;
                Update();
                StartReceive();
                return v;
            }
            case 0x10:
            {
                var v = (changed ? 0x10u : 0) | 0x0E | (cts ? 1u : 0);
                changed = false;
                Update();
                return v;
            }
            case 0x14: return Status();
            case 0x30: return vector;
            case 0x34: return 0xFEu | (cts ? 1u : 0);
            default: return 0;
            }
        }

        void IMCFModule.Write(int offset, int size, uint value)
        {
            var v = (byte)value;
            switch(offset)
            {
            case 0x00:
                if(second)
                {
                    mode2 = v;
                }
                else
                {
                    mode1 = v;
                }
                second = true;
                break;
            case 0x04: clockSelect = v; break;
            case 0x08: Command(v); break;
            case 0x0C:
                if(transmit && !held)
                {
                    hold = v;
                    held = true;
                    if(!txEnd.Pending)
                    {
                        Send();
                    }
                }
                break;
            case 0x10: auxiliary = v; break;
            case 0x14: interruptMask = v; break;
            case 0x18: divider = (ushort)((divider & 0xFF) | v << 8); break;
            case 0x1C: divider = (ushort)((divider & 0xFF00) | v); break;
            case 0x30: vector = v; break;
            case 0x38:
                if((v & 1) != 0)
                {
                    RTS.Set(false);
                }
                break;
            case 0x3C:
                if((v & 1) != 0)
                {
                    RTS.Set(true);
                }
                break;
            }
            Update();
        }

        private ulong Frame
        {
            get
            {
                if(clockSelect != 0xDD)
                {
                    this.Log(LogLevel.Warning, "Clock select 0x{0:X2}: there is no external clock here, the timer is used", clockSelect);
                    clockSelect = 0xDD;
                }
                var bits = 5 + (mode1 & 3) + 2 + ((mode1 >> 3 & 3) == 2 ? 0 : 1) + ((mode2 & 15) > 7 ? 1 : 0);
                return 32UL * Math.Max(2UL, divider) * (ulong)bits;
            }
        }

        private void Command(byte v)
        {
            switch(v >> 4 & 7)
            {
            case 1: second = false; break;
            case 2: receive = false; fifo.Clear(); rxEnd.Cancel(); break;
            case 3: transmit = held = false; break;
            case 4: overrun = false; break;
            }
            switch(v >> 2 & 3)
            {
            case 1: transmit = true; break;
            case 2: transmit = false; break;
            }
            switch(v & 3)
            {
            case 1: receive = true; StartReceive(); break;
            case 2: receive = false; rxEnd.Cancel(); break;
            }
        }

        private void Send()
        {
            if((mode2 & 0x10) != 0 && cts)
            {
                return;                             // waits for clear to send
            }
            shift = hold;
            held = false;
            txEnd.In(Frame);
        }

        private void OnSent()
        {
            var b = (byte)(shift & (0xFF >> (3 - (mode1 & 3))));
            if((mode2 & 0xC0) == 0x80)              // local loopback
            {
                Receive(b);
            }
            else
            {
                CharReceived?.Invoke(b);
            }
            if(held)
            {
                Send();
            }
            else if((mode2 & 0x20) != 0)
            {
                RTS.Set(true);
            }
            Update();
        }

        private void StartReceive()
        {
            // with receiver control of RTS the sender waits while the FIFO is full
            if(waiting.Count > 0 && receive && !rxEnd.Pending && !((mode1 & 0x80) != 0 && fifo.Count >= 3))
            {
                rxEnd.In(Frame);
            }
        }

        private void OnReceived()
        {
            if(waiting.Count > 0)
            {
                Receive(waiting.Dequeue());
            }
            StartReceive();
        }

        private void Receive(byte b)
        {
            if(fifo.Count >= 3)
            {
                overrun = true;
                this.Log(LogLevel.Warning, "Byte 0x{0:X2} lost: the FIFO is full", b);
            }
            else
            {
                fifo.Enqueue(b);
            }
            Update();
        }

        private byte Status() => (byte)((transmit && !held ? 1 : 0) | (fifo.Count > ((mode1 & 0x40) != 0 ? 2 : 0) ? 2 : 0)
                                        | (changed && (auxiliary & 1) != 0 ? 0x80 : 0));

        private void Update() => sim.SetRequest(11 + number, (Status() & interruptMask) != 0);

        private readonly MCF5206E_SIM sim;
        private readonly int number;
        private readonly CycleClock.Alarm txEnd, rxEnd;
        private readonly Queue<byte> fifo = new Queue<byte>(), waiting = new Queue<byte>();
        private byte mode1, mode2, interruptMask, auxiliary, clockSelect, vector, hold, shift;
        private ushort divider;
        private bool second, receive, transmit, held, overrun, changed, cts;
    }

    /// <summary>The M-Bus (I2C) module as master. Slave mode is not modelled.</summary>
    public class MCF5206E_I2C : SimpleContainer<II2CPeripheral>, IMCFModule
    {
        public MCF5206E_I2C(IMachine machine, MCF5206E_SIM sim) : base(machine)
        {
            this.sim = sim;
            end = sim.Clock.NewAlarm("mbus", () =>
            {
                var a = action;
                action = null;
                a?.Invoke();
                status |= 0x82;                     // MCF, MIF
                Update();
            });
            sim.AddModule(this, 0x1E0, 0x14);
            Reset();
        }

        public override void Reset()
        {
            address = frequency = control = data = 0;
            status = 0x81;
            end.Cancel();
            action = null;
            target = null;
            sent.Clear();
            Update();
        }

        uint IMCFModule.Read(int offset, int size)
        {
            switch(offset)
            {
            case 0x00: return address;
            case 0x04: return frequency;
            case 0x08: return (byte)(control & ~4);
            case 0x0C: return status;
            case 0x10:
            {
                var v = data;
                // reading the data register as receiving master starts the next byte
                if((control & 0xB0) == 0xA0 && action == null)
                {
                    Run(() => data = target?.Read(1).DefaultIfEmpty((byte)0xFF).First() ?? 0xFF);
                }
                return v;
            }
            default: return 0;
            }
        }

        void IMCFModule.Write(int offset, int size, uint value)
        {
            var v = (byte)value;
            switch(offset)
            {
            case 0x00: address = v; break;
            case 0x04: frequency = (byte)(v & 0x3F); break;
            case 0x08:
            {
                var old = control;
                control = v;
                if((v & 0x80) == 0)
                {
                    Finish();
                    status = 0x81;
                    break;
                }
                if((v & 0x20) != 0 && ((old & 0x20) == 0 || (v & 4) != 0))      // start
                {
                    Finish();
                    status |= 0x20;
                    addressNext = true;
                }
                else if((v & 0x20) == 0 && (old & 0x20) != 0)                   // stop
                {
                    Finish();
                    status &= 0xDF;
                }
                break;
            }
            case 0x0C: status = (byte)(status & (v | 0xED)); break;
            case 0x10:
                data = v;
                if((control & 0xB0) == 0xB0 && action == null)
                {
                    Run(() => status = (byte)((status & 0xFE) | (Send(v) ? 0 : 1)));
                }
                break;
            }
            Update();
        }

        private void Run(Action then)
        {
            status &= 0x7F;
            action = then;
            end.In(9UL * Dividers[frequency]);
        }

        private bool Send(byte v)
        {
            if(addressNext)
            {
                addressNext = false;
                ChildCollection.TryGetValue(v >> 1, out target);
                return target != null;
            }
            if(target == null)
            {
                return false;
            }
            sent.Add(v);
            return true;
        }

        private void Finish()
        {
            if(target != null)
            {
                if(sent.Count > 0)
                {
                    target.Write(sent.ToArray());
                }
                target.FinishTransmission();
            }
            sent.Clear();
            target = null;
        }

        private void Update() => sim.SetRequest(11, (status & 2) != 0 && (control & 0x40) != 0);

        private static readonly ushort[] Dividers =
        {
            28, 30, 34, 40, 44, 48, 56, 68, 80, 88, 104, 128, 144, 160, 192, 240, 288, 320, 384, 480, 576, 640, 768, 960, 1152, 1280, 1536, 1920, 2304, 2560,
            3072, 3840, 20, 22, 24, 26, 28, 32, 36, 40, 48, 56, 64, 72, 80, 96, 112, 128, 160, 192, 224, 256, 320, 384, 448, 512, 640, 768, 896, 1024, 1280,
            1536, 1792, 2048
        };

        private readonly MCF5206E_SIM sim;
        private readonly CycleClock.Alarm end;
        private readonly List<byte> sent = new List<byte>();
        private II2CPeripheral target;
        private Action action;
        private byte address, frequency, control, status, data;
        private bool addressNext;
    }

    /// <summary>
    /// A DMA channel in dual address mode, started by the program or by its request input (GPIO input 0). A block is copied at
    /// once and ends after the time it takes. Single address mode, auto-alignment and bandwidth control are not modelled.
    /// </summary>
    public class MCF5206E_DMA : IPeripheral, IGPIOReceiver, IMCFModule
    {
        public MCF5206E_DMA(IMachine machine, MCF5206E_SIM sim, int number)
        {
            this.machine = machine;
            this.sim = sim;
            this.number = number;
            end = sim.Clock.NewAlarm("dma" + number, () =>
            {
                status &= 0xFD;
                if(count == 0)
                {
                    status |= 1;
                }
                Update();
                if(requested && (control & 0x4000) != 0 && count > 0)
                {
                    Transfer();
                }
            });
            sim.AddModule(this, 0x200 + 0x40 * number, 0x40);
            sim.SetVectorSource(14 + number, () => vector);
            Reset();
        }

        public void OnGPIO(int line, bool value)
        {
            if(line != 0)
            {
                return;
            }
            requested = value;
            if(value && (control & 0x4000) != 0 && !end.Pending && count > 0)
            {
                Transfer();
            }
        }

        public void Reset()
        {
            source = destination = 0;
            control = 0;
            count = 0;
            status = 0;
            vector = 0x0F;
            end.Cancel();
            Update();
        }

        uint IMCFModule.Read(int offset, int size)
        {
            switch(offset)
            {
            case 0x00: return source;
            case 0x04: return destination;
            case 0x08: return size == 4 ? (uint)control << 16 : control;
            case 0x0C: return size == 4 ? (uint)count << 16 : count;
            case 0x10: return status;
            case 0x14: return vector;
            default: return 0;
            }
        }

        void IMCFModule.Write(int offset, int size, uint value)
        {
            switch(offset)
            {
            case 0x00: source = value; break;
            case 0x04: destination = value; break;
            case 0x08:
                control = (ushort)((size == 4 ? value >> 16 : value) & 0xFFFE);
                if(((size == 4 ? value >> 16 : value) & 1) != 0 && !end.Pending)
                {
                    Transfer();
                }
                break;
            case 0x0C: count = (ushort)(size == 4 ? value >> 16 : value); break;
            case 0x10:
                if((value & 1) != 0)
                {
                    end.Cancel();
                    status = 0;
                }
                break;
            case 0x14: vector = (byte)value; break;
            }
            Update();
        }

        private void Transfer()
        {
            var read = new[] { 4, 1, 2, 16 }[control >> 4 & 3];
            var write = new[] { 4, 1, 2, 16 }[control >> 1 & 3];
            var unit = Math.Max(read, write);
            if(count % unit != 0 || source % (uint)read != 0 || destination % (uint)write != 0)
            {
                status = 0x41;                      // configuration error, done
                Update();
                return;
            }
            var total = (control & 0x2000) != 0 ? unit : count;
            var bus = machine.SystemBus;
            for(var done = 0; done < total; done += unit)
            {
                var block = new byte[unit];
                Move(read, unit, ref source, (control & 0x40) != 0, (a, n, i) =>
                {
                    var v = n == 1 ? bus.ReadByte(a) : n == 2 ? bus.ReadWord(a) : bus.ReadDoubleWord(a);
                    for(var k = 0; k < n; k++)
                    {
                        block[i + k] = (byte)(v >> (8 * (n - 1 - k)));
                    }
                });
                Move(write, unit, ref destination, (control & 8) != 0, (a, n, i) =>
                {
                    uint v = 0;
                    for(var k = 0; k < n; k++)
                    {
                        v = v << 8 | block[i + k];
                    }
                    switch(n)
                    {
                    case 1: bus.WriteByte(a, (byte)v); break;
                    case 2: bus.WriteWord(a, (ushort)v); break;
                    default: bus.WriteDoubleWord(a, v); break;
                    }
                });
                count -= (ushort)unit;
            }
            status = (byte)((status & 0xFE) | 2);
            end.In((ulong)(total / read + total / write) * 2);
            Update();
        }

        private static void Move(int access, int unit, ref uint address, bool increment, Action<ulong, int, int> action)
        {
            for(var i = 0; i < unit; i += access)
            {
                for(var k = 0; k < access; k += Math.Min(4, access))
                {
                    action(address + (uint)k, Math.Min(4, access), i + k);
                }
                if(increment)
                {
                    address += (uint)access;
                }
            }
        }

        private void Update() => sim.SetRequest(14 + number, (control & 0x8000) != 0 && (status & 0x71) != 0);

        private readonly IMachine machine;
        private readonly MCF5206E_SIM sim;
        private readonly int number;
        private readonly CycleClock.Alarm end;
        private uint source, destination;
        private ushort control, count;
        private byte status, vector;
        private bool requested;
    }
}
