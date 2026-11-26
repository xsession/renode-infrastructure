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
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Peripherals.UART;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.RP2040
{
    /// <summary>
    /// UART (4.2, ARM PL011 r1p5): DR (FE/PE/BE/OE flags on read), RSR, FR, ILPR, IBRD/FBRD, LCR_H, CR (UARTEN,
    /// LBE loopback, TXE, RXE, RTS/CTS), IFLS, IMSC, RIS, MIS, ICR, DMACR and the PrimeCell IDs. 32-entry FIFOs
    /// (FEN), interrupt levels from IFLS, the RX timeout after 32 bit times of silence, TX interrupt each time
    /// the transmit FIFO drains through its level. Characters leave at once (the line is not timed) through
    /// <see cref="CharReceived"/>; <see cref="WriteChar"/> delivers received ones. DREQ: TX while there is room
    /// (TXDMAE), RX while data waits (RXDMAE). Baud rate from clk_peri / (16 x (IBRD + FBRD/64)).
    /// On GPIO pins switched to the UART (function 2) the line also exists as a waveform: TX pins show each
    /// character bit by bit at the baud rate (idle high), RX pins are decoded from their edges (sampled at the
    /// bit centres; framing, parity and break errors), so the UART can talk to PIO programs or another UART
    /// through `io_bank0 Wire`.
    /// </summary>
    public class RP2040_UART : RP2040_Peripheral, IUART, IRP2040DreqSource, IGPIOSender
    {
        public RP2040_UART(IMachine machine, RP2040_Clocks clocks = null, RP2040_IOBank gpio = null, int index = 0, int txDreq = 20,
            int resetBit = 22) : base(machine, resetBit)
        {
            this.clocks = clocks;
            this.gpio = gpio;
            this.index = index;
            this.txDreq = txDreq;
            IRQ = new GPIO();
            bitTimer = new LimitTimer(machine.ClockSource, 115200, this, "txbit", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            bitTimer.LimitReached += NextTxBit;
            rxTimer = new LimitTimer(machine.ClockSource, 1000000000, this, "rxframe", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            rxTimer.LimitReached += DecodeFrame;
            if(gpio != null)
            {
                gpio.InputChanged += OnPin;
            }
            timeout = new LimitTimer(machine.ClockSource, 1000000, this, "rt", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            timeout.LimitReached += () =>
            {
                if(rx.Count > 0)
                {
                    ris |= RtBit;
                    Update();
                }
            };
            Reset();
        }

        public GPIO IRQ { get; }
        [field: Transient]
        public event Action<byte> CharReceived;
        public event Action DreqChanged;

        public uint BaudRate
        {
            get
            {
                var div = ibrd * 64 + fbrd;
                var clk = clocks?.PeriHz ?? 125000000;
                return div == 0 ? 0 : (uint)(clk * 4 / div);
            }
        }

        public Bits StopBits => (lcrh & 8) != 0 ? Bits.Two : Bits.One;
        public Parity ParityBit => (lcrh & 2) == 0 ? Parity.None : (lcrh & 0x80) != 0 ? ((lcrh & 4) != 0 ? Parity.Forced0 : Parity.Forced1)
            : (lcrh & 4) != 0 ? Parity.Even : Parity.Odd;

        public override void Reset()
        {
            rx.Clear();
            cr = 0x300;
            lcrh = 0;
            ibrd = fbrd = 0;
            ifls = 0x12;
            imsc = ris = dmacr = 0;
            ilpr = 0;
            rsr = 0;
            timeout.Enabled = false;
            bitTimer.Enabled = false;
            rxTimer.Enabled = false;
            txBits.Clear();
            rxEdges.Clear();
            receiving = false;
            SetTxPins(true);
            Update();
        }

        public void WriteChar(byte value)
        {
            if((cr & 0x201) != 0x201)
            {
                return;
            }
            Receive(value);
        }

        public bool IsDreqActive(int dreq)
        {
            if(dreq == txDreq)
            {
                return (dmacr & 2) != 0;
            }
            return dreq == txDreq + 1 && (dmacr & 1) != 0 && rx.Count > 0;
        }

        public void DreqAcknowledge(int dreq) { }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x00:
                if(rx.Count == 0)
                {
                    return 0;
                }
                var v = rx.Dequeue();
                rsr = (v >> 8) & 0xF;
                UpdateRx();
                if(rx.Count == 0)
                {
                    DreqChanged?.Invoke();
                }
                return v;
            case 0x04: return rsr;
            case 0x18:
                return (rx.Count == 0 ? 0x10u : 0) | (rx.Count >= Depth ? 0x40u : 0) | 0x80u;   // TX always empty
            case 0x20: return ilpr;
            case 0x24: return ibrd;
            case 0x28: return fbrd;
            case 0x2C: return lcrh;
            case 0x30: return cr;
            case 0x34: return ifls;
            case 0x38: return imsc;
            case 0x3C: return ris;
            case 0x40: return ris & imsc;
            case 0x48: return dmacr;
            case 0xFE0: return 0x11;
            case 0xFE4: return 0x10;
            case 0xFE8: return 0x34;
            case 0xFEC: return 0x00;
            case 0xFF0: return 0x0D;
            case 0xFF4: return 0xF0;
            case 0xFF8: return 0x05;
            case 0xFFC: return 0xB1;
            default: return 0;
            }
        }

        protected override uint Peek(long offset) => offset == 0 ? 0 : Read(offset);

        protected override void Write(long offset, uint value, uint mask)
        {
            switch(offset)
            {
            case 0x00:
                Transmit((byte)(value & mask));
                break;
            case 0x04: rsr = 0; break;
            case 0x20: ilpr = Merge(ilpr, value, mask) & 0xFF; break;
            case 0x24: ibrd = Merge(ibrd, value, mask) & 0xFFFF; break;
            case 0x28: fbrd = Merge(fbrd, value, mask) & 0x3F; break;
            case 0x2C:
                var fenWas = (lcrh & 0x10) != 0;
                lcrh = Merge(lcrh, value, mask) & 0xFF;
                if(fenWas && (lcrh & 0x10) == 0)
                {
                    while(rx.Count > 1)
                    {
                        rx.Dequeue();
                    }
                }
                UpdateRx();
                break;
            case 0x30: cr = Merge(cr, value, mask) & 0xFF87; break;
            case 0x34: ifls = Merge(ifls, value, mask) & 0x3F; UpdateRx(); break;
            case 0x38: imsc = Merge(imsc, value, mask) & 0x7FF; Update(); break;
            case 0x44: ris &= ~W1C(value, mask); Update(); break;
            case 0x48:
                dmacr = Merge(dmacr, value, mask) & 7;
                DreqChanged?.Invoke();
                break;
            }
        }

        private int Depth => (lcrh & 0x10) != 0 ? 32 : 1;

        private int Level(int sel)
        {
            switch(sel)
            {
            case 0: return 4;
            case 1: return 8;
            case 2: return 16;
            case 3: return 24;
            default: return 28;
            }
        }

        private void Transmit(byte b)
        {
            if((cr & 0x101) != 0x101)
            {
                return;
            }
            if((cr & 0x80) != 0)
            {
                if((cr & 0x200) != 0)
                {
                    Receive(b);
                }
            }
            else
            {
                CharReceived?.Invoke(b);
                SendOnPins(b);
            }
            // the FIFO drains at once: the TX interrupt marks it passing through its level
            ris |= TxBit;
            Update();
        }

        private void Receive(byte b)
        {
            if(rx.Count >= Depth)
            {
                ris |= 1u << 10;                                    // overrun
                Update();
                return;
            }
            rx.Enqueue(b);
            UpdateRx();
            DreqChanged?.Invoke();
            var baud = BaudRate == 0 ? 115200u : BaudRate;
            timeout.Enabled = false;
            timeout.Value = 0;
            timeout.Limit = Math.Max(1UL, 32UL * 1000000UL / baud);
            timeout.Enabled = true;
        }

        private void UpdateRx()
        {
            var rxLevel = (lcrh & 0x10) != 0 ? Level((int)(ifls >> 3) & 7) : 1;
            if(rx.Count >= rxLevel)
            {
                ris |= RxBit;
            }
            else
            {
                ris &= ~RxBit;
            }
            if(rx.Count == 0)
            {
                ris &= ~RtBit;
            }
            Update();
        }

        private void Update()
        {
            IRQ.Set((ris & imsc) != 0);
        }

        // ---- the line on the GPIO pins (function 2): TX as a waveform, RX decoded from the pin's edges ----

        // GPIO 0-3 UART0, 4-11 UART1, 12-19 UART0, 20-27 UART1, 28-29 UART0; pin % 4: TX, RX, CTS, RTS
        private bool IsPin(int pin, int role) => pin % 4 == role && ((pin + 4) / 8) % 2 == index;

        private IEnumerable<int> Pins(int role)
        {
            for(var p = 0; p < RP2040_IOBank.Pins; p++)
            {
                if(IsPin(p, role))
                {
                    yield return p;
                }
            }
        }

        private bool OnLine => gpio != null && Pins(0).Any(p => gpio.FunctionOf(p) == 2);
        private int DataBits => (int)((lcrh >> 5) & 3) + 5;
        private double BitTime => 1.0 / (BaudRate == 0 ? 115200 : BaudRate);

        private void SetTxPins(bool level)
        {
            if(gpio == null)
            {
                return;
            }
            foreach(var p in Pins(0))
            {
                gpio.SetFunctionOutput(2, p, level, true);
            }
        }

        private void SendOnPins(byte b)
        {
            if(!OnLine)
            {
                return;
            }
            txBits.Enqueue(false);
            var ones = 0;
            for(var i = 0; i < DataBits; i++)
            {
                var bit = ((b >> i) & 1) != 0;
                ones += bit ? 1 : 0;
                txBits.Enqueue(bit);
            }
            if((lcrh & 2) != 0)
            {
                var even = (lcrh & 4) != 0;
                txBits.Enqueue((lcrh & 0x80) != 0 ? !even : even ? ones % 2 != 0 : ones % 2 == 0);
            }
            txBits.Enqueue(true);
            if((lcrh & 8) != 0)
            {
                txBits.Enqueue(true);
            }
            if(!bitTimer.Enabled)
            {
                bitTimer.Frequency = BaudRate == 0 ? 115200 : BaudRate;
                bitTimer.Value = 0;
                txStart = gpio.PreciseNow;
                txBitIndex = 0;
                NextTxBit();
                bitTimer.Enabled = true;
            }
        }

        private void NextTxBit()
        {
            // every edge carries its exact time (start + k bit periods), whenever the timer event is delivered
            gpio.TimeOverride = txStart + txBitIndex * BitTime;
            txBitIndex++;
            try
            {
                if(txBits.Count == 0)
                {
                    bitTimer.Enabled = false;
                    SetTxPins(true);
                    return;
                }
                SetTxPins(txBits.Dequeue());
            }
            finally
            {
                gpio.TimeOverride = null;
            }
        }

        private void OnPin(int pin, bool level)
        {
            if(!IsPin(pin, 1) || gpio.FunctionOf(pin) != 2 || (cr & 0x201) != 0x201)
            {
                return;
            }
            var now = gpio.Now;
            if(!receiving)
            {
                if(level)
                {
                    return;
                }
                receiving = true;
                rxPin = pin;
                rxStart = now;
                rxEdges.Clear();
                rxEdges.Add(Tuple.Create(now, false));
                var frame = 1 + DataBits + ((lcrh & 2) != 0 ? 1 : 0) + 0.5;
                var delay = rxStart + frame * BitTime - gpio.PreciseNow;
                rxTimer.Enabled = false;
                rxTimer.Value = 0;
                rxTimer.Limit = (ulong)Math.Max(1, delay * 1e9);
                rxTimer.Enabled = true;
                return;
            }
            if(pin == rxPin)
            {
                rxEdges.Add(Tuple.Create(now, level));
            }
        }

        private bool LevelAt(double t)
        {
            var l = true;
            foreach(var e in rxEdges)
            {
                if(e.Item1 <= t)
                {
                    l = e.Item2;
                }
            }
            return l;
        }

        private void DecodeFrame()
        {
            gpio?.Synchronize();                                        // let a PIO transmitter finish the frame
            var t = BitTime;
            uint v = 0;
            var ones = 0;
            for(var i = 0; i < DataBits; i++)
            {
                if(LevelAt(rxStart + (1.5 + i) * t))
                {
                    v |= 1u << i;
                    ones++;
                }
            }
            var n = 1 + DataBits;
            uint flags = 0;
            if((lcrh & 2) != 0)
            {
                var p = LevelAt(rxStart + (n + 0.5) * t);
                var even = (lcrh & 4) != 0;
                var want = (lcrh & 0x80) != 0 ? !even : even ? ones % 2 != 0 : ones % 2 == 0;
                if(p != want)
                {
                    flags |= 0x200;
                }
                n++;
            }
            if(!LevelAt(rxStart + (n + 0.5) * t))
            {
                flags |= v == 0 ? 0x400u : 0x100u;                     // break or framing error
            }
            receiving = false;
            var last = rxEdges.Count > 0 ? rxEdges[rxEdges.Count - 1] : null;
            var edgesAfter = rxEdges.Where(e => e.Item1 > rxStart + (n + 0.5) * t).ToList();
            rxEdges.Clear();
            if((cr & 0x201) == 0x201)
            {
                ReceiveWithFlags((byte)v, flags);
            }
            // a falling edge already seen after this frame's stop bit starts the next one
            var start = edgesAfter.FirstOrDefault(e => !e.Item2);
            if(start != null)
            {
                receiving = true;
                rxStart = start.Item1;
                rxEdges.AddRange(edgesAfter.SkipWhile(e => e != start));
                var frame = 1 + DataBits + ((lcrh & 2) != 0 ? 1 : 0) + 0.5;
                var delay = rxStart + frame * BitTime - (gpio?.PreciseNow ?? 0);
                rxTimer.Value = 0;
                rxTimer.Limit = (ulong)Math.Max(1, delay * 1e9);
                rxTimer.Enabled = true;
            }
        }

        private void ReceiveWithFlags(byte b, uint flags)
        {
            if(rx.Count >= Depth)
            {
                ris |= 1u << 10;
                Update();
                return;
            }
            rx.Enqueue(b | flags);
            if((flags & 0x100) != 0) { ris |= 1u << 7; }
            if((flags & 0x200) != 0) { ris |= 1u << 8; }
            if((flags & 0x400) != 0) { ris |= 1u << 9; }
            UpdateRx();
            DreqChanged?.Invoke();
            var baud = BaudRate == 0 ? 115200u : BaudRate;
            timeout.Enabled = false;
            timeout.Value = 0;
            timeout.Limit = Math.Max(1UL, 32UL * 1000000UL / baud);
            timeout.Enabled = true;
        }

        private readonly RP2040_IOBank gpio;
        private readonly int index;
        private readonly LimitTimer bitTimer, rxTimer;
        private readonly Queue<bool> txBits = new Queue<bool>();
        private double txStart;
        private long txBitIndex;
        private readonly List<Tuple<double, bool>> rxEdges = new List<Tuple<double, bool>>();
        private bool receiving;
        private int rxPin;
        private double rxStart;

        private const uint RxBit = 1u << 4, TxBit = 1u << 5, RtBit = 1u << 6;
        private readonly RP2040_Clocks clocks;
        private readonly int txDreq;
        private readonly LimitTimer timeout;
        private readonly Queue<uint> rx = new Queue<uint>();
        private uint cr, lcrh, ibrd, fbrd, ifls, imsc, ris, dmacr, ilpr, rsr;
    }

    /// <summary>
    /// SPI (4.4, ARM PL022 r1p4) as master: CR0 (DSS 4-16 bits, FRF, SPO, SPH, SCR), CR1 (LBM loopback, SSE,
    /// MS, SOD), DR, SR (TFE, TNF, RNE, RFF, BSY), CPSR, IMSC, RIS, MIS, ICR, DMACR and the PrimeCell IDs.
    /// Each frame goes at once to the attached device (frames over 8 bits as two bytes, MSB first) and its
    /// answer enters the 8-entry receive FIFO (loopback: the frame itself; nothing attached: zero). The device
    /// sees the end of a transfer when the chip-select GPIO <c>csPin</c> rises (the SDK drives CS as a plain GPIO).
    /// DREQ: TX (room, TXDMAE), RX (data, RXDMAE).
    /// </summary>
    public class RP2040_SPI : RP2040_Peripheral, IPeripheralContainer<ISPIPeripheral, NullRegistrationPoint>, IRP2040DreqSource, IGPIOSender
    {
        public RP2040_SPI(IMachine machine, RP2040_Clocks clocks = null, RP2040_IOBank gpio = null, int csPin = -1, int txDreq = 16,
            int resetBit = 16) : base(machine, resetBit)
        {
            this.clocks = clocks;
            this.txDreq = txDreq;
            this.csPin = csPin;
            IRQ = new GPIO();
            shifter = new LimitTimer(machine.ClockSource, 1000000, this, "frame", limit: 8, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            shifter.LimitReached += FrameDone;
            if(gpio != null && csPin >= 0)
            {
                gpio.InputChanged += (pin, level) =>
                {
                    if(pin == this.csPin && level)
                    {
                        device?.FinishTransmission();
                    }
                };
            }
            Reset();
        }

        public GPIO IRQ { get; }
        public event Action DreqChanged;
        public IEnumerable<NullRegistrationPoint> GetRegistrationPoints(ISPIPeripheral peripheral) =>
            peripheral == device ? new[] { NullRegistrationPoint.Instance } : new NullRegistrationPoint[0];
        public IEnumerable<IRegistered<ISPIPeripheral, NullRegistrationPoint>> Children =>
            device == null ? new IRegistered<ISPIPeripheral, NullRegistrationPoint>[0]
                : new[] { Registered.Create(device, NullRegistrationPoint.Instance) };

        public void Register(ISPIPeripheral peripheral, NullRegistrationPoint registrationPoint)
        {
            if(device != null)
            {
                throw new RegistrationException("Only one device can be attached to this SPI controller");
            }
            device = peripheral;
            machine.RegisterAsAChildOf(this, peripheral, registrationPoint);
        }

        public void Unregister(ISPIPeripheral peripheral)
        {
            if(device == peripheral)
            {
                device = null;
                machine.UnregisterAsAChildOf(this, peripheral);
            }
        }

        public override void Reset()
        {
            cr0 = cr1 = cpsr = imsc = ris = dmacr = 0;
            rx.Clear();
            tx.Clear();
            shifter.Enabled = false;
            busy = false;
            Update();
        }

        public bool IsDreqActive(int dreq)
        {
            if(dreq == txDreq)
            {
                return (dmacr & 2) != 0 && (cr1 & 2) != 0 && tx.Count < 8;
            }
            return dreq == txDreq + 1 && (dmacr & 1) != 0 && rx.Count > 0;
        }

        public void DreqAcknowledge(int dreq) { }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x00: return cr0;
            case 0x04: return cr1;
            case 0x08:
                if(rx.Count == 0)
                {
                    return 0;
                }
                var v = rx.Dequeue();
                Update();
                if(rx.Count == 0)
                {
                    DreqChanged?.Invoke();
                }
                return v;
            case 0x0C:
                return (tx.Count == 0 ? 1u : 0) | (tx.Count < 8 ? 2u : 0) | (rx.Count > 0 ? 4u : 0) | (rx.Count >= 8 ? 8u : 0) |
                    (busy || tx.Count > 0 ? 0x10u : 0);
            case 0x10: return cpsr;
            case 0x14: return imsc;
            case 0x18: return Raw;
            case 0x1C: return Raw & imsc;
            case 0x24: return dmacr;
            case 0xFE0: return 0x22;
            case 0xFE4: return 0x10;
            case 0xFE8: return 0x34;
            case 0xFEC: return 0x00;
            case 0xFF0: return 0x0D;
            case 0xFF4: return 0xF0;
            case 0xFF8: return 0x05;
            case 0xFFC: return 0xB1;
            default: return 0;
            }
        }

        protected override uint Peek(long offset) => offset == 0x08 ? 0 : Read(offset);

        protected override void Write(long offset, uint value, uint mask)
        {
            switch(offset)
            {
            case 0x00: cr0 = Merge(cr0, value, mask) & 0xFFFF; break;
            case 0x04: cr1 = Merge(cr1, value, mask) & 0xF; Start(); DreqChanged?.Invoke(); break;
            case 0x08:
                if(tx.Count < 8)
                {
                    tx.Enqueue(value & mask);
                    Start();
                    Update();
                }
                break;
            case 0x10: cpsr = Merge(cpsr, value, mask) & 0xFE; break;
            case 0x14: imsc = Merge(imsc, value, mask) & 0xF; Update(); break;
            case 0x20: ris &= ~(W1C(value, mask) & 3); Update(); break;
            case 0x24: dmacr = Merge(dmacr, value, mask) & 3; DreqChanged?.Invoke(); break;
            }
        }

        private uint Raw => ris | (rx.Count >= 4 ? 4u : 0) | (tx.Count <= 4 ? 8u : 0);

        /// <summary>SPI clock: clk_peri / (CPSDVSR x (1 + SCR)).</summary>
        public long BitRate
        {
            get
            {
                var clk = clocks?.PeriHz ?? 125000000;
                if(clk <= 0)
                {
                    clk = 125000000;
                }
                var div = Math.Max(2u, cpsr) * (1 + ((cr0 >> 8) & 0xFF));
                return Math.Max(1, clk / div);
            }
        }

        // frames leave the TX FIFO one at a time, each taking its bits at the SPI clock
        private void Start()
        {
            if(busy || tx.Count == 0 || (cr1 & 2) == 0)
            {
                return;
            }
            busy = true;
            shifter.Frequency = (ulong)BitRate;
            shifter.Value = 0;
            shifter.Limit = (ulong)((cr0 & 0xF) + 1);
            shifter.Enabled = true;
        }

        private void FrameDone()
        {
            busy = false;
            if(tx.Count > 0)
            {
                Frame(tx.Dequeue());
            }
            Start();
            Update();
            DreqChanged?.Invoke();
        }

        private void Frame(uint value)
        {
            var bits = (int)(cr0 & 0xF) + 1;
            value &= (1u << bits) - 1;
            uint r;
            if((cr1 & 1) != 0)
            {
                r = value;
            }
            else if(device == null)
            {
                r = 0;
            }
            else if(bits > 8)
            {
                var hi = device.Transmit((byte)(value >> 8));
                var lo = device.Transmit((byte)value);
                r = ((uint)hi << 8 | lo) & ((1u << bits) - 1);
            }
            else
            {
                r = device.Transmit((byte)value) & ((1u << bits) - 1);
            }
            if(rx.Count >= 8)
            {
                ris |= 1;                                          // receive overrun
            }
            else
            {
                rx.Enqueue(r);
            }
            Update();
            DreqChanged?.Invoke();
        }

        private void Update()
        {
            IRQ.Set((Raw & imsc) != 0);
        }

        private readonly RP2040_Clocks clocks;
        private readonly int txDreq;
        private readonly int csPin;
        private ISPIPeripheral device;
        private readonly LimitTimer shifter;
        private readonly Queue<uint> rx = new Queue<uint>();
        private readonly Queue<uint> tx = new Queue<uint>();
        private bool busy;
        private uint cr0, cr1, cpsr, imsc, ris, dmacr;
    }

    /// <summary>
    /// I2C (4.3, Synopsys DW_apb_i2c) as master or slave. Master: IC_DATA_CMD writes and reads (RESTART, STOP)
    /// address the device at IC_TAR among those attached (`i2c0: Sensors.X @ i2c0 0x76`); a missing device
    /// aborts with 7B_ADDR_NOACK (TX_ABRT, then STOP_DET). Written bytes reach the device on STOP or RESTART,
    /// read bytes come from it one at a time. Slave (MASTER_MODE = 0, IC_SAR): when <see cref="SharedBus"/> is
    /// set on two controllers they are wired together (the SDK's slave_mem_i2c example): master writes fill
    /// the slave's RX FIFO (RX_FULL, START_DET, RESTART_DET, STOP_DET), master reads raise RD_REQ and complete
    /// when the slave firmware writes IC_DATA_CMD. Interrupts: RAW_INTR_STAT, INTR_MASK, INTR_STAT and the
    /// CLR_* registers; DMA: IC_DMA_CR with DREQ TX/RX. Master commands wait in the 16-entry TX FIFO and complete
    /// one byte time (9 SCL periods from the SS/FS counts and clk_sys) apart, so a slave's firmware keeps up.
    /// </summary>
    public class RP2040_I2C : RP2040_Peripheral, IPeripheralContainer<II2CPeripheral, NumberRegistrationPoint<int>>, IRP2040DreqSource,
        IGPIOSender
    {
        public RP2040_I2C(IMachine machine, RP2040_Clocks clocks = null, int txDreq = 32, int resetBit = 3) : base(machine, resetBit)
        {
            this.clocks = clocks;
            this.txDreq = txDreq;
            IRQ = new GPIO();
            byteTimer = new LimitTimer(machine.ClockSource, 1000000000, this, "byte", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            byteTimer.LimitReached += NextCommand;
            Reset();
        }

        public GPIO IRQ { get; }
        public event Action DreqChanged;
        /// <summary>Controllers with this set share one bus (a master reaches the others' slave addresses).</summary>
        public bool SharedBus { get; set; }

        public IEnumerable<NumberRegistrationPoint<int>> GetRegistrationPoints(II2CPeripheral peripheral) =>
            devices.Where(kv => kv.Value == peripheral).Select(kv => new NumberRegistrationPoint<int>(kv.Key));
        public IEnumerable<IRegistered<II2CPeripheral, NumberRegistrationPoint<int>>> Children =>
            devices.Select(kv => Registered.Create(kv.Value, new NumberRegistrationPoint<int>(kv.Key)));

        public void Register(II2CPeripheral peripheral, NumberRegistrationPoint<int> registrationPoint)
        {
            if(devices.ContainsKey(registrationPoint.Address))
            {
                throw new RegistrationException(string.Format("Address 0x{0:X} is already taken", registrationPoint.Address));
            }
            devices[registrationPoint.Address] = peripheral;
            machine.RegisterAsAChildOf(this, peripheral, registrationPoint);
        }

        public void Unregister(II2CPeripheral peripheral)
        {
            foreach(var k in devices.Where(kv => kv.Value == peripheral).Select(kv => kv.Key).ToList())
            {
                devices.Remove(k);
            }
            machine.UnregisterAsAChildOf(this, peripheral);
        }

        public override void Reset()
        {
            con = 0x65;
            tar = 0x55;
            sar = 0x55;
            enable = 0;
            mask = 0x8FF;
            raw = 0;
            rxTl = txTl = 0;
            abrt = 0;
            dmaCr = 0;
            rx.Clear();
            slaveTx.Clear();
            hcnt = new uint[4] { 0x28, 0x2F, 0x06, 0x0D };
            sdaHold = 1;
            spklen = 7;
            commands.Clear();
            byteTimer.Enabled = false;
            stopPending = false;
            EndMaster(false);
            Update();
        }

        public bool IsDreqActive(int dreq)
        {
            if(dreq == txDreq)
            {
                return (dmaCr & 2) != 0 && (enable & 1) != 0 && commands.Count < 16;
            }
            return dreq == txDreq + 1 && (dmaCr & 1) != 0 && rx.Count > 0;
        }

        public void DreqAcknowledge(int dreq) { }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x00: return con;
            case 0x04: return tar;
            case 0x08: return sar;
            case 0x10:
                if(rx.Count == 0)
                {
                    raw |= 1;                                       // RX_UNDER
                    Update();
                    return 0;
                }
                var v = rx.Dequeue();
                UpdateLevels();
                if(rx.Count == 0)
                {
                    DreqChanged?.Invoke();
                }
                return v;
            case 0x14: case 0x18: case 0x1C: case 0x20: return hcnt[(offset - 0x14) / 4];
            case 0x2C: return raw & mask;
            case 0x30: return mask;
            case 0x34: return raw;
            case 0x38: return rxTl;
            case 0x3C: return txTl;
            case 0x40: raw &= ~0x1EEBu; abrt = 0; Update(); return 0;
            case 0x44: return Clear(1u << 0);
            case 0x48: return Clear(1u << 1);
            case 0x4C: return Clear(1u << 3);
            case 0x50: return Clear(1u << 5);
            case 0x54:
                var had = (raw & (1u << 6)) != 0 ? 1u : 0;
                abrt = 0;
                Clear(1u << 6);
                return had;
            case 0x58: return Clear(1u << 7);
            case 0x5C: return Clear(1u << 8);
            case 0x60: return Clear(1u << 9);
            case 0x64: return Clear(1u << 10);
            case 0x68: return Clear(1u << 11);
            case 0x6C: return enable;
            case 0x70:
                return (masterActive || commands.Count > 0 ? 0x21u : 0) | (commands.Count < 16 ? 0x2u : 0) |
                    (commands.Count == 0 ? 0x4u : 0) | (rx.Count > 0 ? 0x8u : 0) | (rx.Count >= 16 ? 0x10u : 0);
            case 0x74: return (uint)commands.Count;
            case 0x78: return (uint)rx.Count;
            case 0x7C: return sdaHold;
            case 0x80: return abrt;
            case 0x88: return dmaCr;
            case 0x8C: return dmaTdlr;
            case 0x90: return dmaRdlr;
            case 0x94: return 0x64;
            case 0x98: return 1;
            case 0x9C: return enable & 1;
            case 0xA0: return spklen;
            case 0xA8: return Clear(1u << 12);
            case 0xF4: return 0x000F0FEE | ((16u - 1) << 16) | ((16u - 1) << 8);
            case 0xF8: return 0x3230312A;
            case 0xFC: return 0x44570140;
            default: return 0;
            }
        }

        protected override uint Peek(long offset) => offset == 0x10 || (offset >= 0x40 && offset <= 0x68) || offset == 0xA8 ? 0 : Read(offset);

        protected override void Write(long offset, uint value, uint mask)
        {
            switch(offset)
            {
            case 0x00: con = Merge(con, value, mask) & 0x7FF; break;
            case 0x04: tar = Merge(tar, value, mask) & 0xFFF; break;
            case 0x08: sar = Merge(sar, value, mask) & 0x3FF; break;
            case 0x10: DataCmd(value & mask); break;
            case 0x14: case 0x18: case 0x1C: case 0x20: hcnt[(offset - 0x14) / 4] = Merge(hcnt[(offset - 0x14) / 4], value, mask) & 0xFFFF; break;
            case 0x30: this.mask = Merge(this.mask, value, mask) & 0x1FFF; Update(); break;
            case 0x38: rxTl = Merge(rxTl, value, mask) & 0xFF; UpdateLevels(); break;
            case 0x3C: txTl = Merge(txTl, value, mask) & 0xFF; UpdateLevels(); break;
            case 0x6C:
                var was = enable & 1;
                enable = Merge(enable, value, mask) & 7;
                if((enable & 2) != 0)
                {
                    enable &= ~2u;
                    abrt |= 1u << 16;                                // ABRT_USER_ABRT
                    raw |= 1u << 6;
                    EndMaster(true);
                }
                if((enable & 1) == 0 && was != 0)
                {
                    // the SDK disables the block to change IC_TAR between the calls of a burst; a transfer left open
                    // without STOP keeps the bus (the next command continues it or sends a RESTART)
                    rx.Clear();
                    commands.Clear();
                    byteTimer.Enabled = false;
                    stopPending = false;
                }
                UpdateLevels();
                DreqChanged?.Invoke();
                break;
            case 0x7C: sdaHold = Merge(sdaHold, value, mask); break;
            case 0x88: dmaCr = Merge(dmaCr, value, mask) & 3; DreqChanged?.Invoke(); break;
            case 0x8C: dmaTdlr = Merge(dmaTdlr, value, mask) & 0xF; break;
            case 0x90: dmaRdlr = Merge(dmaRdlr, value, mask) & 0xF; break;
            case 0xA0: spklen = Merge(spklen, value, mask) & 0xFF; break;
            }
        }

        private bool IsMaster => (con & 1) != 0;

        private uint Clear(uint bit)
        {
            var had = (raw & bit) != 0 ? 1u : 0;
            raw &= ~bit;
            Update();
            return had;
        }

        private void DataCmd(uint v)
        {
            if((enable & 1) == 0)
            {
                return;
            }
            if(!IsMaster)
            {
                // slave: answer a pending master read
                if(pendingMasterRead != null)
                {
                    var m = pendingMasterRead;
                    pendingMasterRead = null;
                    raw &= ~(1u << 5);
                    Update();
                    m.SlaveAnswered((byte)v);
                }
                else
                {
                    slaveTx.Enqueue((byte)v);
                }
                return;
            }
            if(commands.Count >= 16)
            {
                raw |= 1u << 3;                                     // TX_OVER
                Update();
                return;
            }
            commands.Enqueue(v);
            UpdateLevels();
            if(!byteTimer.Enabled && !awaitingSlave && !stopPending)
            {
                Schedule(masterActive ? 1.0 : 2.0);                 // a new transfer also sends START and the address
            }
        }

        /// <summary>SCL frequency from the SS or FS high/low counts and clk_sys.</summary>
        private double SclHz
        {
            get
            {
                var sys = clocks?.SysHz ?? 125000000;
                var fast = ((con >> 1) & 3) >= 2;
                var counts = fast ? hcnt[2] + hcnt[3] : hcnt[0] + hcnt[1];
                return sys > 0 && counts > 0 ? (double)sys / counts : 100000;
            }
        }

        private void Schedule(double bytes)
        {
            // one byte on the bus: 8 data bits and the acknowledge
            byteTimer.Enabled = false;
            byteTimer.Value = 0;
            byteTimer.Limit = Math.Max(1UL, (ulong)(bytes * 9 / SclHz * 1e9));
            byteTimer.Enabled = true;
        }

        private void NextCommand()
        {
            if(stopPending)
            {
                // the STOP condition reaches a slave on the shared bus a little after the last byte
                stopPending = false;
                Stop();
                if(commands.Count > 0)
                {
                    Schedule(2.0);
                }
                UpdateLevels();
                return;
            }
            if(commands.Count == 0 || awaitingSlave)
            {
                return;
            }
            Execute(commands.Dequeue());
            if(commands.Count > 0 && !awaitingSlave && !stopPending)
            {
                Schedule(masterActive ? 1.0 : 2.0);
            }
            UpdateLevels();
            DreqChanged?.Invoke();
        }

        private void Execute(uint v)
        {
            var read = (v & 0x100) != 0;
            var stop = (v & 0x200) != 0;
            var restart = (v & 0x400) != 0;
            if(abortedUntilStop)
            {
                return;
            }
            if(!masterActive || restart || read != lastRead)
            {
                if(!Start(read))
                {
                    return;
                }
            }
            if(read)
            {
                FlushWrite();
                if(peer != null)
                {
                    awaitingSlave = true;
                    pendingStop = stop;
                    peer.MasterRead(this);
                    return;
                }
                var b = target?.Read(1);
                var data = b != null && b.Length > 0 ? b[0] : (byte)0xFF;
                PushRx(data);
            }
            else
            {
                if(peer != null)
                {
                    peer.SlaveReceive((byte)v, firstByte);
                }
                else
                {
                    writeBuf.Add((byte)v);
                }
                firstByte = false;
            }
            if(stop)
            {
                StopSoon();
            }
            UpdateLevels();
        }

        private void StopSoon()
        {
            if(peer == null)
            {
                Stop();
                return;
            }
            stopPending = true;
            Schedule(0.25);
        }

        private bool Start(bool read)
        {
            var restarting = masterActive;
            FlushWrite();
            var addr = (int)(tar & 0x3FF);
            if(!masterActive || (int)(tar & 0x3FF) != currentAddress)
            {
                target = null;
                peer = null;
                if(devices.TryGetValue(addr, out var dev))
                {
                    target = dev;
                }
                else if(SharedBus)
                {
                    peer = machine.GetPeripheralsOfType<RP2040_I2C>().FirstOrDefault(p => p != this && p.SharedBus && !p.IsMaster &&
                        (p.enable & 1) != 0 && (p.con & 0x40) == 0 && p.sar == addr);
                }
                if(target == null && peer == null)
                {
                    var flushed = (uint)commands.Count + 1;
                    commands.Clear();                               // the abort flushes the TX FIFO
                    abrt = 1u | (Math.Min(flushed, 0x1FFu) << 23);  // ABRT_7B_ADDR_NOACK, commands flushed
                    raw |= 1u << 6;
                    raw |= 1u << 9;
                    abortedUntilStop = false;
                    masterActive = false;
                    Update();
                    return false;
                }
                raw |= 1u << 10;                                    // START_DET
            }
            else if(restarting)
            {
                peer?.SlaveRestart();
            }
            currentAddress = addr;
            masterActive = true;
            lastRead = read;
            firstByte = true;
            peer?.SlaveStart(read);
            return true;
        }

        private void FlushWrite()
        {
            if(writeBuf.Count > 0)
            {
                target?.Write(writeBuf.ToArray());
                writeBuf.Clear();
            }
        }

        private void Stop()
        {
            FlushWrite();
            target?.FinishTransmission();
            peer?.SlaveStop();
            EndMaster(false);
            raw |= 1u << 9;                                         // STOP_DET
            Update();
        }

        private void EndMaster(bool abort)
        {
            if(abort)
            {
                target?.FinishTransmission();
                peer?.SlaveStop();
            }
            writeBuf.Clear();
            masterActive = false;
            target = null;
            peer = null;
            awaitingSlave = false;
            abortedUntilStop = false;
        }

        private void PushRx(byte b)
        {
            if(rx.Count >= 16)
            {
                raw |= 1u << 1;
            }
            else
            {
                rx.Enqueue(b);
            }
            UpdateLevels();
            DreqChanged?.Invoke();
        }

        // ---- slave side, driven by a master controller on the shared bus ----

        private void SlaveStart(bool masterReads)
        {
            raw |= 1u << 10;
            raw |= 1u << 8;
            Update();
        }

        private void SlaveRestart()
        {
            raw |= 1u << 12;
            Update();
        }

        private void SlaveReceive(byte b, bool first)
        {
            PushRx(b);
        }

        private void MasterRead(RP2040_I2C master)
        {
            if(slaveTx.Count > 0)
            {
                master.SlaveAnswered(slaveTx.Dequeue());
                return;
            }
            pendingMasterRead = master;
            raw |= 1u << 5;                                         // RD_REQ
            Update();
        }

        private void SlaveStop()
        {
            pendingMasterRead = null;
            raw &= ~(1u << 5);
            raw |= 1u << 9;
            raw &= ~(1u << 8);
            Update();
        }

        private void SlaveAnswered(byte b)
        {
            if(!awaitingSlave)
            {
                return;
            }
            awaitingSlave = false;
            PushRx(b);
            if(pendingStop)
            {
                StopSoon();
            }
            else if(commands.Count > 0)
            {
                Schedule(1.0);
            }
            UpdateLevels();
        }

        private void UpdateLevels()
        {
            if(rx.Count > rxTl)
            {
                raw |= 1u << 2;
            }
            else
            {
                raw &= ~(1u << 2);
            }
            if((enable & 1) != 0 && IsMaster && !awaitingSlave && commands.Count <= txTl)
            {
                raw |= 1u << 4;                                     // TX_EMPTY: at or below the TX threshold
            }
            else
            {
                raw &= ~(1u << 4);
            }
            Update();
        }

        private void Update()
        {
            IRQ.Set((raw & mask) != 0);
        }

        private readonly RP2040_Clocks clocks;
        private readonly LimitTimer byteTimer;
        private readonly Queue<uint> commands = new Queue<uint>();
        private readonly int txDreq;
        private readonly Dictionary<int, II2CPeripheral> devices = new Dictionary<int, II2CPeripheral>();
        private readonly Queue<byte> rx = new Queue<byte>();
        private readonly Queue<byte> slaveTx = new Queue<byte>();
        private readonly List<byte> writeBuf = new List<byte>();
        private uint con, tar, sar, enable, mask, raw, rxTl, txTl, abrt, dmaCr, dmaTdlr, dmaRdlr, sdaHold, spklen;
        private uint[] hcnt = new uint[4];
        private bool masterActive, lastRead, firstByte, abortedUntilStop, awaitingSlave, pendingStop, stopPending;
        private int currentAddress;
        private II2CPeripheral target;
        private RP2040_I2C peer;
        private RP2040_I2C pendingMasterRead;
    }
}
