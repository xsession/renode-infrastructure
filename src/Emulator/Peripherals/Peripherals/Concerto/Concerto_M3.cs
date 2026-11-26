//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Peripherals.UART;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Concerto
{
    /// <summary>
    /// The device pins GPIO0-135 shared by the M3 GPIO ports (PA = GPIO0-7, PB 8-15, PD 16-23, PE 24-31,
    /// PF 32-39, PG 40-47, PH 48-55, PJ 56-63, PC 64-71) and the C28 GPIO (SPRUH22 chapter 4). Each pin
    /// belongs to the M3 unless its port's GPIOCSEL bit gives it to the C28 (GPIO128-135 are always the
    /// C28's). A pin's level is its owner's output when that drives it, otherwise the external level
    /// (GPIO input n, e.g. a button) or the pull-up (high) / pull-down (low, the default).
    /// Outputs: GPIO n follows pin n (connect LEDs as <c>pins@n</c>). Recorder: <c>RecordPin n</c>,
    /// <c>PinEdges n</c> (times in s), <c>PinFrequency n</c>, <c>PinDuty n</c>, <c>PinLevel n</c>.
    /// </summary>
    public class Concerto_Pins : IKnownSize, IBytePeripheral, IGPIOReceiver, INumberedGPIOOutput,
        IRegisterablePeripheral<IGPIOReceiver, NumberRegistrationPoint<int>>, IRegisterablePeripheral<IGPIOSender, NumberRegistrationPoint<int>>
    {
        public Concerto_Pins(IMachine machine)
        {
            this.machine = machine;
            var d = new Dictionary<int, IGPIO>();
            for(var i = 0; i < Count; i++)
            {
                d[i] = new GPIO();
            }
            Connections = d;
            Reset();
        }

        public const int Count = 136;
        public long Size => 1;
        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        /// <summary>Pin <c>n</c> changed level (pin, new level).</summary>
        public event Action<int, bool> PinChanged;

        public void Reset()
        {
            for(var i = 0; i < Count; i++)
            {
                m3Drive[i] = c28Drive[i] = null;
                pull[i] = 0;
                c28Owned[i] = i >= 128;
                external[i] = null;
            }
            for(var i = 0; i < Count; i++)
            {
                Update(i);
            }
        }

        public byte ReadByte(long offset) => 0;
        public void WriteByte(long offset, byte value)
        {
        }

        /// <summary>External level of pin <paramref name="number"/> (a button, a jumper, another device).</summary>
        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= Count)
            {
                return;
            }
            external[number] = value;
            Update(number);
        }

        /// <summary>Jumper: pin <paramref name="to"/> follows the level of pin <paramref name="from"/> (as its
        /// external level), as the examples' board wiring does.</summary>
        public void Wire(int from, int to)
        {
            if(from < 0 || from >= Count || to < 0 || to >= Count || from == to)
            {
                return;
            }
            wires.Add(Tuple.Create(from, to));
            OnGPIO(to, level[from]);
        }

        /// <summary>Stop driving pin <paramref name="pin"/> from outside.</summary>
        public void Release(int pin)
        {
            external[pin] = null;
            Update(pin);
        }

        public bool PinLevel(int pin) => level[pin];

        private readonly List<Tuple<int, int>> wires = new List<Tuple<int, int>>();
        public bool C28Owns(int pin) => c28Owned[pin];

        public void SetOwner(int pin, bool c28)
        {
            if(pin >= 128 || c28Owned[pin] == c28)
            {
                return;
            }
            c28Owned[pin] = c28;
            Update(pin);
        }

        /// <summary>Pull: 1 up, -1 down, 0 none (reads low).</summary>
        public void SetPull(int pin, int p)
        {
            pull[pin] = p;
            Update(pin);
        }

        public void DriveM3(int pin, bool? value)
        {
            m3Drive[pin] = value;
            Update(pin);
        }

        public void DriveC28(int pin, bool? value)
        {
            c28Drive[pin] = value;
            Update(pin);
        }

        public void RecordPin(int pin)
        {
            records[pin] = new List<double>();
        }

        public string PinEdges(int pin)
        {
            return records.TryGetValue(pin, out var l) ? string.Join(" ", l.Select(x => x.ToString("0.#########", System.Globalization.CultureInfo.InvariantCulture))) : "";
        }

        public double PinFrequency(int pin)
        {
            if(!records.TryGetValue(pin, out var l) || l.Count < 3)
            {
                return 0;
            }
            var periods = (l.Count - 1) / 2;
            return periods / (l[l.Count - 1] - l[l.Count - 1 - 2 * periods]);
        }

        public double PinDuty(int pin)
        {
            if(!records.TryGetValue(pin, out var l) || l.Count < 3)
            {
                return level[pin] ? 1 : 0;
            }
            // the last full period: the segment before the last edge has the opposite of the current level
            var n = l.Count;
            var p = l[n - 1] - l[n - 3];
            var last = l[n - 1] - l[n - 2];
            if(p <= 0)
            {
                return 0;
            }
            return level[pin] ? 1 - last / p : last / p;
        }

        public void Register(IGPIOReceiver peripheral, NumberRegistrationPoint<int> registrationPoint)
        {
            machine.RegisterAsAChildOf(this, peripheral, registrationPoint);
        }

        public void Unregister(IGPIOReceiver peripheral)
        {
            machine.UnregisterAsAChildOf(this, peripheral);
        }

        public void Register(IGPIOSender peripheral, NumberRegistrationPoint<int> registrationPoint)
        {
            machine.RegisterAsAChildOf(this, peripheral, registrationPoint);
        }

        public void Unregister(IGPIOSender peripheral)
        {
            machine.UnregisterAsAChildOf(this, peripheral);
        }

        private void Update(int pin)
        {
            var drive = c28Owned[pin] ? c28Drive[pin] : m3Drive[pin];
            var v = drive ?? external[pin] ?? pull[pin] > 0;
            if(v == level[pin] && initialised[pin])
            {
                return;
            }
            initialised[pin] = true;
            level[pin] = v;
            Connections[pin].Set(v);
            if(records.TryGetValue(pin, out var l))
            {
                l.Add(machine.ElapsedVirtualTime.TimeElapsed.TotalSeconds);
            }
            PinChanged?.Invoke(pin, v);
            foreach(var w in wires)
            {
                if(w.Item1 == pin)
                {
                    OnGPIO(w.Item2, level[pin]);
                }
            }
        }

        private readonly IMachine machine;
        private readonly bool?[] m3Drive = new bool?[Count], c28Drive = new bool?[Count], external = new bool?[Count];
        private readonly int[] pull = new int[Count];
        private readonly bool[] c28Owned = new bool[Count], level = new bool[Count], initialised = new bool[Count];
        private readonly Dictionary<int, List<double>> records = new Dictionary<int, List<double>>();
    }

    /// <summary>
    /// M3 GPIO port (SPRUH22 4.1, Stellaris style), 0x1000 bytes, eight pins starting at <c>firstPin</c>
    /// of <see cref="Concerto_Pins"/>. GPIODATA is masked by address bits 9:2; DIR, interrupt sense
    /// (IS level/edge, IBE both edges, IEV rising/high), IM, RIS, MIS, ICR; AFSEL, ODR (open drain: drives
    /// low only), PUR (pull-up), DEN (reads need it), LOCK/CR commit protection (0x4C4F434B; CR resets to
    /// <c>commitMask</c>), AMSEL, PCTL, APSEL, CSEL (core select: the C28 owns the pin). A pin is driven
    /// by the port when DEN, DIR, no AFSEL and no CSEL. IRQ is MIS != 0. Alternate functions (AFSEL/PCTL)
    /// are stored: peripherals connect to pins through the platform, not through the mux.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord | AllowedTranslation.WordToDoubleWord)]
    public class Concerto_GPIO : IDoubleWordPeripheral, IKnownSize
    {
        public Concerto_GPIO(IMachine machine, Concerto_Pins pins, int firstPin, uint commitMask = 0xFF)
        {
            this.pins = pins;
            this.firstPin = firstPin;
            this.commitMask = commitMask;
            IRQ = new GPIO();
            pins.PinChanged += OnPin;
            Reset();
        }

        public long Size => 0x1000;
        public GPIO IRQ { get; }

        public void Reset()
        {
            data = dir = isense = ibe = iev = im = ris = 0;
            afsel = odr = pur = den = amsel = apsel = csel = 0;
            pctl = 0;
            cr = commitMask;
            locked = true;
            for(var b = 0; b < 8; b++)
            {
                prev[b] = pins.PinLevel(firstPin + b);
                pins.SetOwner(firstPin + b, false);
                pins.SetPull(firstPin + b, 0);
            }
            Drive();
            UpdateIrq();
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset < 0x400)
            {
                var mask = (uint)(offset >> 2) & 0xFF;
                return Data() & mask;
            }
            switch(offset)
            {
            case 0x400: return dir;
            case 0x404: return isense;
            case 0x408: return ibe;
            case 0x40C: return iev;
            case 0x410: return im;
            case 0x414: return ris;
            case 0x418: return ris & im;
            case 0x420: return afsel;
            case 0x50C: return odr;
            case 0x510: return pur;
            case 0x51C: return den;
            case 0x520: return locked ? 1u : 0u;
            case 0x524: return cr;
            case 0x528: return amsel;
            case 0x52C: return pctl;
            case 0x530: return apsel;
            case 0x534: return csel;
            case 0xFE0: return 0x61;
            case 0xFE8: return 0x18;
            case 0xFEC: return 0x01;
            case 0xFF0: return 0x0D;
            case 0xFF4: return 0xF0;
            case 0xFF8: return 0x05;
            case 0xFFC: return 0xB1;
            default: return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset < 0x400)
            {
                var mask = (uint)(offset >> 2) & 0xFF;
                data = (data & ~mask) | (value & mask);
                Drive();
                return;
            }
            if(offset == 0x520)
            {
                locked = value != 0x4C4F434B;
                return;
            }
            value &= 0xFF;
            switch(offset)
            {
            case 0x400: dir = value; Drive(); break;
            case 0x404: isense = value; Evaluate(); break;
            case 0x408: ibe = value; break;
            case 0x40C: iev = value; Evaluate(); break;
            case 0x410: im = value; UpdateIrq(); break;
            case 0x41C: ris &= ~value; Evaluate(); break;
            case 0x420: afsel = Commit(afsel, value); Drive(); break;
            case 0x50C: odr = value; Drive(); break;
            case 0x510: pur = Commit(pur, value); Pulls(); break;
            case 0x51C: den = Commit(den, value); Drive(); break;
            case 0x524: if(!locked) { cr = value; } break;
            case 0x528: amsel = value; break;
            case 0x52C: break;
            case 0x530: apsel = value; break;
            case 0x534:
                csel = Commit(csel, value);
                for(var b = 0; b < 8; b++)
                {
                    pins.SetOwner(firstPin + b, (csel & (1u << b)) != 0);
                }
                Drive();
                break;
            }
        }

        private uint Commit(uint old, uint value)
        {
            return (old & ~cr) | (value & cr);
        }

        private uint Data()
        {
            uint v = 0;
            for(var b = 0; b < 8; b++)
            {
                var pin = firstPin + b;
                if((dir & (1u << b)) != 0 && (den & (1u << b)) != 0)
                {
                    v |= data & (1u << b);
                }
                else if((den & (1u << b)) != 0 && pins.PinLevel(pin))
                {
                    v |= 1u << b;
                }
            }
            return v;
        }

        private void Drive()
        {
            for(var b = 0; b < 8; b++)
            {
                var bit = 1u << b;
                bool? d = null;
                if((dir & bit) != 0 && (den & bit) != 0 && (afsel & bit) == 0)
                {
                    var high = (data & bit) != 0;
                    d = (odr & bit) != 0 && high ? (bool?)null : high;
                }
                pins.DriveM3(firstPin + b, d);
            }
        }

        private void Pulls()
        {
            for(var b = 0; b < 8; b++)
            {
                pins.SetPull(firstPin + b, (pur & (1u << b)) != 0 ? 1 : 0);
            }
        }

        private void OnPin(int pin, bool v)
        {
            var b = pin - firstPin;
            if(b < 0 || b >= 8)
            {
                return;
            }
            var bit = 1u << b;
            var was = prev[b];
            prev[b] = v;
            if((isense & bit) == 0 && was != v)
            {
                var rising = v;
                if((ibe & bit) != 0 || ((iev & bit) != 0) == rising)
                {
                    ris |= bit;
                }
            }
            Evaluate();
        }

        private void Evaluate()
        {
            for(var b = 0; b < 8; b++)
            {
                var bit = 1u << b;
                if((isense & bit) != 0 && pins.PinLevel(firstPin + b) == ((iev & bit) != 0))
                {
                    ris |= bit;
                }
            }
            UpdateIrq();
        }

        private void UpdateIrq()
        {
            IRQ.Set((ris & im) != 0);
        }

        private readonly Concerto_Pins pins;
        private readonly int firstPin;
        private readonly uint commitMask;
        private readonly bool[] prev = new bool[8];
        private uint data, dir, isense, ibe, iev, im, ris, afsel, odr, pur, den, amsel, apsel, csel, pctl, cr;
        private bool locked;
    }

    /// <summary>
    /// M3 UART (SPRUH22 chapter 21, PL011 with TI extensions): UARTDR (receive errors in bits 11:8),
    /// RSR/ECR, FR (TXFE, RXFF, TXFF, RXFE, BUSY), IBRD/FBRD (baud = clock / (16 or 8 with HSE) / BRD),
    /// LCRH (WLEN, FEN, STP2, EPS, PEN, BRK), CTL (UARTEN, TXE, RXE, LBE loopback, EOT, HSE), IFLS
    /// (1/8 .. 7/8 of the 16-entry FIFOs), IM/RIS/MIS/ICR (RX 4, TX 5, RT 6, FE 7, PE 8, BE 9, OE 10),
    /// DMACTL (RXDMAE, TXDMAE, DMAERR: outputs DmaRx/DmaTx, high while a request is pending; burst
    /// requests at the FIFO level, single requests for any data/space), LIN registers (stored).
    /// Characters leave at once (no bit timing), except in loopback (LBE): there they wait in the TX FIFO
    /// and come back one per frame time (start + data + parity + stop bits at the baud rate), so
    /// uDMA-driven loopback runs at the line rate (likewise with <c>PaceTransmit</c>). The receive timeout fires 32 bit times after the last
    /// character while data stays below the trigger level. IRQ = MIS != 0, pulsed when a uDMA transfer of
    /// this UART completes (<see cref="DmaDone"/>).
    /// </summary>
    public class Concerto_UART : UARTBase, IDoubleWordPeripheral, IBytePeripheral, IWordPeripheral, IKnownSize, IGPIOReceiver
    {
        // 8/16-bit accesses: aligned ones are zero-extended 32-bit accesses (data registers take them
        // as they are), unaligned ones read the register and pick the bytes
        public byte ReadByte(long offset) => (byte)(ReadDoubleWord(offset & ~3L) >> (int)(8 * (offset & 3)));
        public ushort ReadWord(long offset) => (ushort)(ReadDoubleWord(offset & ~3L) >> (int)(8 * (offset & 2)));
        public void WriteByte(long offset, byte value) => WriteDoubleWord(offset & ~3L, (uint)value << (int)(8 * (offset & 3)));
        public void WriteWord(long offset, ushort value) => WriteDoubleWord(offset & ~3L, (uint)value << (int)(8 * (offset & 2)));

        public Concerto_UART(IMachine machine, Concerto_Clocks clocks = null) : base(machine)
        {
            this.clocks = clocks;
            IRQ = new GPIO();
            DmaRx = new GPIO();
            DmaTx = new GPIO();
            // counting up from 0: LimitTimer.Value may not exceed the constructor limit
            timeout = new LimitTimer(machine.ClockSource, 1000000, this, "rt", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            timeout.LimitReached += () => { ris |= 1u << 6; Update(); };
            frameTimer = new LimitTimer(machine.ClockSource, 1000000000, this, "frame", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            frameTimer.LimitReached += OnFrame;
            Reset();
        }

        public long Size => 0x1000;
        public GPIO IRQ { get; }
        public GPIO DmaRx { get; }
        public GPIO DmaTx { get; }

        /// <summary>Send characters at the baud rate instead of at once (set for the SERPLOOP link to SCI-A).</summary>
        public bool PaceTransmit { get; set; }

        public override Bits StopBits => (lcrh & 8) != 0 ? Bits.Two : Bits.One;
        public override Parity ParityBit => (lcrh & 2) == 0 ? Parity.None : (lcrh & 4) != 0 ? Parity.Even : Parity.Odd;
        public override uint BaudRate
        {
            get
            {
                var brd = ibrd + fbrd / 64.0;
                var clk = clocks?.M3Clk ?? 75000000UL;
                return brd <= 0 ? 0 : (uint)(clk / ((ctl & (1u << 5)) != 0 ? 8.0 : 16.0) / brd);
            }
        }

        public override void Reset()
        {
            base.Reset();
            ibrd = fbrd = lcrh = 0;
            ctl = 0x300;
            ifls = 0x12;
            im = ris = 0;
            dmactl = 0;
            rsr = 0;
            lctl = lss = ltim = 0;
            timeout.Enabled = false;
            frameTimer.Enabled = false;
            txq.Clear();
            Update();
        }

        /// <summary>uDMA done (inputs 0 RX, 1 TX).</summary>
        public void OnGPIO(int number, bool value)
        {
            if(value)
            {
                DmaDone();
            }
        }

        /// <summary>A uDMA transfer for this UART finished: pulse the interrupt.</summary>
        public void DmaDone()
        {
            if(!IRQ.IsSet)
            {
                IRQ.Set(true);
                IRQ.Set(false);
            }
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x000:
            {
                if(!TryGetCharacter(out var c))
                {
                    return 0;
                }
                if(Count == 0)
                {
                    timeout.Enabled = false;
                }
                ris &= ~((1u << 4) | (1u << 6));
                Update();
                return c;
            }
            case 0x004: return rsr;
            case 0x018:
            {
                uint fr = 0;
                if(txq.Count == 0)
                {
                    fr |= 1u << 7;                  // TXFE (characters leave at once outside loopback)
                }
                if(txq.Count >= Depth)
                {
                    fr |= 1u << 5;                  // TXFF
                }
                if(txq.Count > 0 || frameTimer.Enabled)
                {
                    fr |= 1u << 3;                  // BUSY
                }
                if(Count == 0)
                {
                    fr |= 1u << 4;                  // RXFE
                }
                if(Count >= Depth)
                {
                    fr |= 1u << 6;                  // RXFF
                }
                return fr;
            }
            case 0x020: return ilpr;
            case 0x024: return ibrd;
            case 0x028: return fbrd;
            case 0x02C: return lcrh;
            case 0x030: return ctl;
            case 0x034: return ifls;
            case 0x038: return im;
            case 0x03C: return ris;
            case 0x040: return ris & im;
            case 0x048: return dmactl;
            case 0x090: return lctl;
            case 0x094: return lss;
            case 0x098: return ltim;
            case 0xFE0: return 0x11;
            case 0xFE4: return 0x00;
            case 0xFE8: return 0x18;
            case 0xFEC: return 0x01;
            case 0xFF0: return 0x0D;
            case 0xFF4: return 0xF0;
            case 0xFF8: return 0x05;
            case 0xFFC: return 0xB1;
            default: return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x000:
                Transmit((byte)value);
                break;
            case 0x004: rsr = 0; break;
            case 0x020: ilpr = value & 0xFF; break;
            case 0x024: ibrd = value & 0xFFFF; break;
            case 0x028: fbrd = value & 0x3F; break;
            case 0x02C: lcrh = value & 0xFF; Update(); break;
            case 0x030: ctl = value & 0x3FF; Update(); break;
            case 0x034: ifls = value & 0x3F; Update(); break;
            case 0x038: im = value & 0xFFF0; Update(); break;
            case 0x044: ris &= ~value; Update(); break;
            case 0x048: dmactl = value & 7; Update(); break;
            case 0x090: lctl = value; break;
            case 0x094: lss = value; break;
            case 0x098: ltim = value; break;
            }
        }

        public override void WriteChar(byte value)
        {
            if((ctl & 0x201) != 0x201)
            {
                return;     // UARTEN and RXE
            }
            Receive(value);
        }

        protected override void CharWritten()
        {
            Update();
        }

        protected override void QueueEmptied()
        {
            Update();
        }

        private bool FifoEnabled => (lcrh & 0x10) != 0;
        private int Depth => FifoEnabled ? 16 : 1;

        private void Receive(byte value)
        {
            if(Count >= Depth)
            {
                ris |= 1u << 10;    // overrun
                rsr |= 8;
                Update();
                return;
            }
            base.WriteChar(value);
            ris |= 1u << 4;
            if(Count < RxLevel)
            {
                ris &= ~(1u << 4);
                ArmTimeout();
            }
            Update();
        }

        private void Transmit(byte value)
        {
            if((ctl & 0x101) != 0x101)
            {
                return;     // UARTEN and TXE
            }
            if((ctl & (1u << 7)) != 0 || PaceTransmit)
            {
                if(txq.Count < Depth)
                {
                    txq.Enqueue(value);     // loopback (or an on-chip link): sent at the line rate
                }
                StartFrame();
                Update();
                return;
            }
            TransmitCharacter(value);
            ris |= 1u << 5;     // the TX FIFO passed its level (it empties at once)
            Update();
        }

        private void StartFrame()
        {
            if(frameTimer.Enabled || txq.Count == 0)
            {
                return;
            }
            var bits = 1 + 5 + ((lcrh >> 5) & 3) + ((lcrh & 8) != 0 ? 2 : 1) + ((lcrh & 2) != 0 ? 1 : 0);
            frameTimer.Value = 0;
            frameTimer.Limit = (ulong)Math.Max(1, Math.Round(bits * 1e9 / Math.Max(1u, BaudRate)));
            frameTimer.Enabled = true;
        }

        private void OnFrame()
        {
            frameTimer.Enabled = false;
            if(txq.Count > 0)
            {
                var c = txq.Dequeue();
                if((ctl & (1u << 7)) != 0 && (ctl & 0x201) == 0x201)
                {
                    Receive(c);
                }
                else if((ctl & (1u << 7)) == 0)
                {
                    TransmitCharacter(c);
                }
            }
            StartFrame();
            Update();
        }

        private int TxLevel => FifoEnabled ? new[] { 14, 12, 8, 4, 2, 2, 2, 2 }[ifls & 7] : 1;
        private int RxLevel => FifoEnabled ? new[] { 2, 4, 8, 12, 14, 14, 14, 14 }[(ifls >> 3) & 7] : 1;

        private void ArmTimeout()
        {
            var baud = Math.Max(1u, BaudRate);
            timeout.Enabled = false;
            timeout.Frequency = 1000000;
            timeout.Value = 0;
            timeout.Limit = Math.Max(1UL, (ulong)(32 * 1000000.0 / baud));
            timeout.Enabled = true;
        }

        private void Update()
        {
            if(Count >= RxLevel)
            {
                ris |= 1u << 4;
            }
            if(txq.Count > 0 && txq.Count <= TxLevel)
            {
                ris |= 1u << 5;     // TX FIFO at or below its level
            }
            IRQ.Set((ris & im) != 0);
            DmaRx.Set((dmactl & 1) != 0 && Count > 0);
            DmaTx.Set((dmactl & 2) != 0 && (ctl & 0x101) == 0x101 && txq.Count < Depth);
        }

        private readonly Concerto_Clocks clocks;
        private readonly LimitTimer timeout;
        private readonly LimitTimer frameTimer;
        private readonly Queue<byte> txq = new Queue<byte>();
        private uint ibrd, fbrd, lcrh, ctl, ifls, im, ris, dmactl, rsr, ilpr, lctl, lss, ltim;
    }

    /// <summary>
    /// M3 general-purpose timer (SPRUH22 chapter 2), timers A and B. GPTMCFG 0 = one 32-bit timer (A),
    /// 1 = 32-bit RTC (counts seconds of the 32.768 kHz clock), 4 = two 16-bit timers with 8-bit
    /// prescalers (TnPR). TnMR: one-shot (1), periodic (2), capture (3: TnCMR 0 edge count, 1 edge time),
    /// TnAMS PWM (16-bit periodic, output <c>CcpA</c>/<c>CcpB</c>: high from the load value to the match
    /// value, inverted by TnPWML), TnCDIR count up, TnMIE match interrupt, TnSNAPS snapshot (TnR holds the
    /// count at the time-out), TnWOT wait for the previous timer's time-out (<c>Previous</c>). CTL: TnEN,
    /// TnSTALL, TnEVENT edges (0 rising, 1 falling, 3 both), RTCEN. Interrupts TATO 0, CAM 1, CAE 2, RTC 3,
    /// TAM 4, TBTO 8, CBM 9, CBE 10, TBM 11. Capture inputs: GPIO 0 (CCP A), 1 (CCP B). TnV reads the free
    /// counter; writes to TnV load it. The clock is the M3 clock.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord | AllowedTranslation.WordToDoubleWord)]
    public class Concerto_GPTM : IDoubleWordPeripheral, IKnownSize, IGPIOReceiver
    {
        public Concerto_GPTM(IMachine machine, Concerto_Clocks clocks = null)
        {
            this.machine = machine;
            this.clocks = clocks;
            IRQ = new GPIO();
            CcpA = new GPIO();
            CcpB = new GPIO();
            TimeoutA = new GPIO();
            TimeoutB = new GPIO();
            halves = new[] { new Half(this, 0), new Half(this, 1) };
            if(clocks != null)
            {
                clocks.ClockChanged += () => { foreach(var h in halves) { h.Restart(false); } };
            }
            Reset();
        }

        public long Size => 0x1000;
        public GPIO IRQ { get; }
        public GPIO CcpA { get; }
        public GPIO CcpB { get; }
        /// <summary>Time-out pulses (uDMA requests, the next timer's wait-on-trigger).</summary>
        public GPIO TimeoutA { get; }
        public GPIO TimeoutB { get; }
        /// <summary>Timer whose time-out starts this one with TnWOT (daisy chain).</summary>
        public Concerto_GPTM Previous { get; set; }

        public void Reset()
        {
            cfg = 0;
            ctl = 0;
            imr = ris = 0;
            foreach(var h in halves)
            {
                h.Reset();
            }
            Update();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0 || number == 1)
            {
                halves[number].Edge(value);
            }
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x000: return cfg;
            case 0x004: return halves[0].Mode;
            case 0x008: return halves[1].Mode;
            case 0x00C: return ctl;
            case 0x018: return imr;
            case 0x01C: return ris;
            case 0x020: return ris & imr;
            case 0x028: return Wide ? halves[0].Load : halves[0].Load & 0xFFFF;
            case 0x02C: return halves[1].Load & 0xFFFF;
            case 0x030: return Wide ? halves[0].Match : halves[0].Match & 0xFFFF;
            case 0x034: return halves[1].Match & 0xFFFF;
            case 0x038: return halves[0].Prescale;
            case 0x03C: return halves[1].Prescale;
            case 0x040: return halves[0].PrescaleMatch;
            case 0x044: return halves[1].PrescaleMatch;
            case 0x048: return halves[0].Register();
            case 0x04C: return halves[1].Register();
            case 0x050: return halves[0].Count();
            case 0x054: return halves[1].Count();
            default: return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x000: cfg = value & 7; foreach(var h in halves) { h.Restart(true); } break;
            case 0x004: halves[0].Mode = value & 0xFF; break;
            case 0x008: halves[1].Mode = value & 0xFF; break;
            case 0x00C:
            {
                var old = ctl;
                ctl = value & 0x6F7F;
                if(((old ^ ctl) & 1) != 0)
                {
                    halves[0].Enable((ctl & 1) != 0);
                }
                if(((old ^ ctl) & 0x100) != 0)
                {
                    halves[1].Enable((ctl & 0x100) != 0);
                }
                if(cfg == 1 && ((old ^ ctl) & 0x10) != 0)
                {
                    halves[0].Restart(false);
                }
                halves[0].Pwm();
                halves[1].Pwm();
                break;
            }
            case 0x018: imr = value & 0xF1F; Update(); break;
            case 0x024: ris &= ~value; Update(); break;
            case 0x028: halves[0].Load = Wide ? value : value & 0xFFFF; halves[0].Reload(); break;
            case 0x02C: halves[1].Load = value & 0xFFFF; halves[1].Reload(); break;
            case 0x030: halves[0].Match = Wide ? value : value & 0xFFFF; halves[0].Restart(false); break;
            case 0x034: halves[1].Match = value & 0xFFFF; halves[1].Restart(false); break;
            case 0x038: halves[0].Prescale = value & 0xFF; halves[0].Restart(false); break;
            case 0x03C: halves[1].Prescale = value & 0xFF; halves[1].Restart(false); break;
            case 0x040: halves[0].PrescaleMatch = value & 0xFF; break;
            case 0x044: halves[1].PrescaleMatch = value & 0xFF; break;
            case 0x050: halves[0].SetCount(value); break;
            case 0x054: halves[1].SetCount(value); break;
            }
        }

        internal bool Wide => cfg < 4;
        internal bool Rtc => cfg == 1;
        internal ulong Clock => clocks?.M3Clk ?? 75000000UL;
        internal uint Ctl => ctl;

        internal void Raise(uint bits)
        {
            ris |= bits;
            Update();
        }

        internal void Output(int n, bool level)
        {
            (n == 0 ? CcpA : CcpB).Set(level);
        }

        internal void TimedOut(int n)
        {
            var g = n == 0 ? TimeoutA : TimeoutB;
            g.Set(true);
            g.Set(false);
            Next?.PreviousTimedOut();
        }

        internal Concerto_GPTM Next { get; set; }

        internal void PreviousTimedOut()
        {
            foreach(var h in halves)
            {
                h.Trigger();
            }
        }

        private void Update()
        {
            IRQ.Set((ris & imr) != 0);
        }

        private readonly IMachine machine;
        private readonly Concerto_Clocks clocks;
        private readonly Half[] halves;
        private uint cfg, ctl, imr, ris;

        private class Half
        {
            public Half(Concerto_GPTM owner, int n)
            {
                this.owner = owner;
                this.n = n;
                timer = new LimitTimer(owner.machine.ClockSource, 1000000, owner, n == 0 ? "A" : "B", limit: 0xFFFFFFFF,
                    direction: Direction.Descending, workMode: WorkMode.Periodic, eventEnabled: true);
                timer.LimitReached += Expired;
                matchTimer = new LimitTimer(owner.machine.ClockSource, 1000000, owner, n == 0 ? "Am" : "Bm", limit: 1,
                    direction: Direction.Ascending, workMode: WorkMode.OneShot, eventEnabled: true);
                matchTimer.LimitReached += MatchReached;
            }

            public uint Mode { get => mode; set { mode = value; Restart(true); } }
            public uint Load { get; set; }
            public uint Match { get; set; }
            public uint Prescale { get; set; }
            public uint PrescaleMatch { get; set; }

            public void Reset()
            {
                mode = 0;
                Load = 0xFFFFFFFF;
                Match = 0xFFFFFFFF;
                Prescale = PrescaleMatch = 0;
                snapshot = 0;
                captured = 0;
                running = false;
                waiting = false;
                timer.Enabled = false;
                matchTimer.Enabled = false;
                lastEdge = false;
            }

            public uint Register()
            {
                if(Capture && EdgeTime)
                {
                    return captured;
                }
                if(Snapshot)
                {
                    return snapshot;
                }
                return Count();
            }

            public uint Count()
            {
                if(Capture && !EdgeTime)
                {
                    return edgeCount;
                }
                if(!running)
                {
                    return countStopped;
                }
                var v = (uint)timer.Value;
                return Up ? (uint)(Top - v) : v;
            }

            public void SetCount(uint value)
            {
                countStopped = value;
                if(running)
                {
                    Start(value);
                }
            }

            public void Enable(bool on)
            {
                if(!on)
                {
                    countStopped = Count();
                    running = false;
                    waiting = false;
                    timer.Enabled = false;
                    matchTimer.Enabled = false;
                    return;
                }
                if((mode & 0x40) != 0)
                {
                    waiting = true;     // TnWOT: start on the previous timer's time-out
                    return;
                }
                StartFresh();
            }

            public void Trigger()
            {
                if(waiting)
                {
                    waiting = false;
                    StartFresh();
                }
            }

            public void Reload()
            {
                if(!running)
                {
                    countStopped = Up ? 0 : Top;
                }
            }

            public void Restart(bool fresh)
            {
                if(!running)
                {
                    return;
                }
                if(fresh)
                {
                    StartFresh();
                }
                else
                {
                    Start(Count());
                }
            }

            public void Edge(bool level)
            {
                var rising = level && !lastEdge;
                var falling = !level && lastEdge;
                lastEdge = level;
                if(!running || !Capture)
                {
                    return;
                }
                var evt = (owner.Ctl >> (n == 0 ? 2 : 10)) & 3;
                var hit = (evt == 0 && rising) || (evt == 1 && falling) || (evt == 3 && (rising || falling));
                if(!hit)
                {
                    return;
                }
                if(EdgeTime)
                {
                    captured = Count();
                    owner.Raise(n == 0 ? 1u << 2 : 1u << 10);   // CnE
                    return;
                }
                // edge count: counts down (or up) to the match value
                edgeCount = Up ? edgeCount + 1 : edgeCount - 1;
                if(edgeCount == (Match & Mask))
                {
                    owner.Raise(n == 0 ? 1u << 1 : 1u << 9);    // CnM
                    edgeCount = Up ? 0 : Top;
                    if(!Up)
                    {
                        running = false;    // the timer stops (TnEN cleared)
                    }
                }
            }

            public void Pwm()
            {
                if(!PwmMode)
                {
                    return;
                }
                var invert = (owner.Ctl & (n == 0 ? 0x40u : 0x4000u)) != 0;
                owner.Output(n, PwmHigh() ^ invert);
            }

            private bool Capture => (mode & 3) == 3 && (mode & 8) == 0;
            private bool EdgeTime => (mode & 4) != 0;
            private bool PwmMode => (mode & 8) != 0;
            private bool Up => (mode & 0x10) != 0 && !PwmMode;
            private bool Snapshot => (mode & 0x80) != 0;
            private bool OneShot => (mode & 3) == 1;
            private uint Mask => owner.Wide && n == 0 ? 0xFFFFFFFF : 0xFFFF;
            private uint Top => owner.Wide && n == 0 ? Load : (Load & 0xFFFF);

            private void StartFresh()
            {
                edgeCount = Up ? 0 : Top;
                Start(Up ? 0 : Top);
            }

            private void Start(uint count)
            {
                running = true;
                var hz = owner.Rtc ? 1UL : owner.Clock / (owner.Wide ? 1 : (Prescale + 1));
                timer.Enabled = false;
                timer.Frequency = Math.Max(1UL, hz);
                timer.Mode = WorkMode.Periodic;
                timer.Limit = Math.Max(1UL, (ulong)Top);
                timer.Direction = Direction.Descending;
                var remaining = Up ? Top - count : count;
                timer.Value = Math.Max(1UL, Math.Min(remaining, timer.Limit));
                timer.Enabled = !(Capture && !EdgeTime) || EdgeTime;
                ScheduleMatch();
                Pwm();
            }

            private void ScheduleMatch()
            {
                matchTimer.Enabled = false;
                if(!running || !(PwmMode || (mode & 0x20) != 0 || owner.Rtc))
                {
                    return;
                }
                var now = (uint)timer.Value;    // ticks to the time-out
                var match = Match & Mask;
                ulong ticks;
                if(owner.Rtc)
                {
                    var c = Count();
                    if(match <= c)
                    {
                        return;
                    }
                    ticks = match - c;
                }
                else if(Up)
                {
                    var c = Top - now;
                    if(match <= c || match > Top)
                    {
                        return;
                    }
                    ticks = match - c;
                }
                else
                {
                    if(match >= now)
                    {
                        return;
                    }
                    ticks = now - match;
                }
                matchTimer.Frequency = timer.Frequency;
                matchTimer.Limit = Math.Max(1UL, ticks);
                matchTimer.Value = 0;
                matchTimer.Enabled = true;
            }

            private bool PwmHigh()
            {
                // high from the load (counter reload) until the counter reaches the match value
                return running && Count() > (Match & 0xFFFF);
            }

            private void MatchReached()
            {
                if(PwmMode)
                {
                    Pwm();
                    return;
                }
                if(owner.Rtc)
                {
                    owner.Raise(1u << 3);
                    return;
                }
                owner.Raise(n == 0 ? 1u << 4 : 1u << 11);   // TnM
            }

            private void Expired()
            {
                if(owner.Rtc)
                {
                    return;
                }
                snapshot = Up ? Top : 0;
                if(Capture)
                {
                    return;
                }
                if(!PwmMode)
                {
                    owner.Raise(n == 0 ? 1u : 1u << 8);        // TnTO
                }
                owner.TimedOut(n);
                if(OneShot)
                {
                    running = false;
                    countStopped = Up ? Top : 0;
                    timer.Enabled = false;
                    return;
                }
                ScheduleMatch();
                Pwm();
            }

            private readonly Concerto_GPTM owner;
            private readonly int n;
            private readonly LimitTimer timer, matchTimer;
            private uint mode, snapshot, captured, countStopped, edgeCount;
            private bool running, waiting, lastEdge;
        }
    }

    /// <summary>
    /// M3 watchdog (SPRUH22 chapter 3): WDTLOAD, WDTVALUE (counts down at the M3 clock, or OSCCLK for
    /// WDT1 with <c>oscillatorClocked</c>), WDTCTL (INTEN starts it and cannot be cleared, RESEN; WRC
    /// always 1), WDTICR (any write clears the interrupt and reloads), RIS/MIS, WDTTEST.STALL, WDTLOCK
    /// (0x1ACCE551 unlocks; reads 1 when locked; WDTICR stays writable so a locked watchdog can be fed).
    /// The first time-out raises IRQ; the second with the
    /// interrupt still pending resets the machine when RESEN is set.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord | AllowedTranslation.WordToDoubleWord)]
    public class Concerto_WDT : IDoubleWordPeripheral, IKnownSize
    {
        public Concerto_WDT(IMachine machine, Concerto_Clocks clocks = null, bool oscillatorClocked = false, Concerto_SysCtl sysctl = null)
        {
            this.machine = machine;
            this.clocks = clocks;
            this.osc = oscillatorClocked;
            this.sysctl = sysctl;
            IRQ = new GPIO();
            timer = new LimitTimer(machine.ClockSource, 1000000, this, "wdt", limit: 0xFFFFFFFF, direction: Direction.Descending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            timer.LimitReached += Expired;
            Reset();
        }

        public long Size => 0x1000;
        public GPIO IRQ { get; }

        public void Reset()
        {
            load = 0xFFFFFFFF;
            ctl = 0;
            ris = false;
            locked = false;
            test = 0;
            timer.Enabled = false;
            IRQ.Set(false);
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x000: return load;
            case 0x004: return (ctl & 1) != 0 ? (uint)timer.Value : load;
            case 0x008: return ctl | 0x80000000;
            case 0x010: return ris ? 1u : 0u;
            case 0x014: return ris && (ctl & 1) != 0 ? 1u : 0u;
            case 0x418: return test;
            case 0xC00: return locked ? 1u : 0u;
            case 0xFE0: return 0x05;
            case 0xFE4: return 0x18;
            case 0xFE8: return 0x18;
            case 0xFEC: return 0x01;
            case 0xFF0: return 0x0D;
            case 0xFF4: return 0xF0;
            case 0xFF8: return 0x05;
            case 0xFFC: return 0xB1;
            default: return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset == 0xC00)
            {
                locked = value != 0x1ACCE551;
                return;
            }
            // the lock protects the configuration (SPRUH22 3.1.2); the interrupt clear (feeding) still works,
            // as TI's watchdog example relies on
            if(locked && offset != 0x00C)
            {
                return;
            }
            switch(offset)
            {
            case 0x000: load = value; Restart(); break;
            case 0x008:
                ctl = (ctl & 1) | (value & 3);  // INTEN can only be set
                Restart();
                break;
            case 0x00C:
                ris = false;
                IRQ.Set(false);
                Restart();
                break;
            case 0x418: test = value & 0x100; break;
            }
        }

        private void Restart()
        {
            timer.Enabled = false;
            if((ctl & 1) == 0)
            {
                return;
            }
            timer.Frequency = Math.Max(1UL, osc ? (clocks?.OscClk ?? 20000000UL) : (clocks?.M3Clk ?? 75000000UL));
            timer.Limit = Math.Max(1UL, (ulong)load);
            timer.Value = timer.Limit;
            timer.Enabled = true;
        }

        private void Expired()
        {
            if(ris && (ctl & 2) != 0)
            {
                this.Log(LogLevel.Info, "watchdog reset");
                sysctl?.SetResetCause(1u << 3);     // WDT0RESET (MRESC)
                machine.RequestReset();
                return;
            }
            ris = true;
            IRQ.Set(true);
        }

        private readonly IMachine machine;
        private readonly Concerto_Clocks clocks;
        private readonly bool osc;
        private readonly Concerto_SysCtl sysctl;
        private readonly LimitTimer timer;
        private uint load, ctl, test;
        private bool ris, locked;
    }
}
