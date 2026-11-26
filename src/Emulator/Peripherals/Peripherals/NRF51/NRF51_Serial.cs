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

namespace Antmicro.Renode.Peripherals.NRF51
{
    /// <summary>
    /// UART (Reference Manual 29): STARTRX, STOPRX, STARTTX, STOPTX, SUSPEND tasks; CTS, NCTS, RXDRDY, TXDRDY,
    /// ERROR, RXTO events; SHORTS CTS_STARTRX, NCTS_STOPRX; ERRORSRC, ENABLE (4), PSELRTS/TXD/CTS/RXD, RXD (6-byte
    /// FIFO), TXD, BAUDRATE, CONFIG (HWFC, PARITY). A byte written to TXD leaves one character time later
    /// (TXDRDY); received bytes (<see cref="WriteChar"/>) raise RXDRDY one at a time as RXD is read.
    /// </summary>
    public class NRF51_UART : NRF51_Peripheral, IUART
    {
        public NRF51_UART(IMachine machine) : base(machine)
        {
            txTimer = new LimitTimer(machine.ClockSource, 1000000000, this, "tx", limit: ulong.MaxValue, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            txTimer.LimitReached += TxDone;
            Reset();
        }

        [field: Transient]
        public event Action<byte> CharReceived;

        public uint BaudRate => (uint)(baud * 16000000.0 / 4294967296.0);
        public Bits StopBits => Bits.One;
        public Parity ParityBit => (config & 0xE) != 0 ? Parity.Even : Parity.None;

        public override void Reset()
        {
            base.Reset();
            txTimer.Enabled = false;
            rx.Clear();
            rxOn = txOn = false;
            enable = 0;
            baud = 0x04000000;
            config = 0;
            errorsrc = 0;
            rxdShown = false;
            Array.Clear(psel, 0, psel.Length);
            for(var i = 0; i < 4; i++)
            {
                psel[i] = 0xFFFFFFFF;
            }
        }

        public void WriteChar(byte value)
        {
            if(enable != 4 || !rxOn)
            {
                return;
            }
            if(rx.Count >= 6)
            {
                errorsrc |= 1;                                  // OVERRUN
                Event(9);
                return;
            }
            rx.Enqueue(value);
            ShowNext();
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x480: return errorsrc;
            case 0x500: return enable;
            case 0x508: return psel[0];
            case 0x50C: return psel[1];
            case 0x510: return psel[2];
            case 0x514: return psel[3];
            case 0x518:
                var v = rxdShown ? rxd : 0;
                rxdShown = false;
                ShowNext();
                return v;
            case 0x524: return baud;
            case 0x56C: return config;
            default: return 0;
            }
        }

        protected override void Write(long offset, uint value)
        {
            switch(offset)
            {
            case 0x480: errorsrc &= ~value; break;
            case 0x500: enable = value & 7; break;
            case 0x508: psel[0] = value; break;
            case 0x50C: psel[1] = value; break;
            case 0x510: psel[2] = value; break;
            case 0x514: psel[3] = value; break;
            case 0x51C:
                if(enable == 4 && txOn)
                {
                    pending.Enqueue((byte)value);
                    if(!txTimer.Enabled)
                    {
                        StartChar();
                    }
                }
                break;
            case 0x524: baud = value; break;
            case 0x56C: config = value & 0xF; break;
            }
        }

        protected override void Task(int index)
        {
            switch(index)
            {
            case 0: rxOn = true; ShowNext(); break;
            case 1: rxOn = false; Event(17); break;         // RXTO
            case 2: txOn = true; break;
            case 3: txOn = false; break;
            case 7: rxOn = txOn = false; break;
            }
        }

        private void ShowNext()
        {
            if(!rxdShown && rx.Count > 0)
            {
                rxd = rx.Dequeue();
                rxdShown = true;
                Event(2);
            }
        }

        private void StartChar()
        {
            var b = pending.Peek();
            CharReceived?.Invoke(b);
            var baudHz = Math.Max(1200, BaudRate);
            txTimer.Value = 0;
            txTimer.Limit = (ulong)(10e9 / baudHz);
            txTimer.Enabled = true;
        }

        private void TxDone()
        {
            pending.Dequeue();
            Event(7);                                           // TXDRDY
            if(pending.Count > 0)
            {
                StartChar();
            }
        }

        private readonly LimitTimer txTimer;
        private readonly Queue<byte> rx = new Queue<byte>();
        private readonly Queue<byte> pending = new Queue<byte>();
        private readonly uint[] psel = new uint[4];
        private uint enable, baud, config, errorsrc, rxd;
        private bool rxOn, txOn, rxdShown;
    }

    /// <summary>
    /// SPI master (Reference Manual 24): READY event; ENABLE (1), PSELSCK/MOSI/MISO, RXD, TXD (double buffered:
    /// up to two bytes queued), FREQUENCY (125 kbps-8 Mbps), CONFIG. Each byte takes 8 SCK periods; READY says a new
    /// byte is in RXD (reading RXD brings a waiting one forward with another READY). One device per instance; <c>csPin</c> rising ends its transfer.
    /// </summary>
    public class NRF51_SPI : NRF51_Peripheral, IPeripheralContainer<ISPIPeripheral, NullRegistrationPoint>,
        IRegisterablePeripheral<ISPIPeripheral, NullRegistrationPoint>
    {
        public NRF51_SPI(IMachine machine, NRF51_GPIO gpio = null, int csPin = -1) : base(machine)
        {
            CsPin = csPin;
            shifter = new LimitTimer(machine.ClockSource, 1000000000, this, "byte", limit: ulong.MaxValue, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            shifter.LimitReached += ByteDone;
            if(gpio != null)
            {
                gpio.InputChanged += (pin, l) =>
                {
                    if(pin == CsPin && l)
                    {
                        device?.FinishTransmission();
                    }
                };
            }
            Reset();
        }

        /// <summary>GPIO used as the device's chip select (the SDK drives it as a plain GPIO): its rising edge ends a transfer.</summary>
        public int CsPin { get; set; }

        public IEnumerable<NullRegistrationPoint> GetRegistrationPoints(ISPIPeripheral peripheral) =>
            peripheral == device ? new[] { NullRegistrationPoint.Instance } : new NullRegistrationPoint[0];
        public IEnumerable<IRegistered<ISPIPeripheral, NullRegistrationPoint>> Children =>
            device == null ? new IRegistered<ISPIPeripheral, NullRegistrationPoint>[0] : new[] { Registered.Create(device, NullRegistrationPoint.Instance) };

        public void Register(ISPIPeripheral peripheral, NullRegistrationPoint registrationPoint)
        {
            if(device != null)
            {
                throw new RegistrationException("Only one device can be attached");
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
            base.Reset();
            shifter.Enabled = false;
            tx.Clear();
            rx.Clear();
            rxShown = false;
            enable = 0;
            frequency = 0x04000000;
            config = 0;
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x500: return enable;
            case 0x518:
                // RXD shows the oldest received byte; reading it brings the next one forward (a new READY)
                var v = rxShown ? rxd : 0u;
                rxShown = false;
                ShowNext();
                return v;
            case 0x524: return frequency;
            case 0x554: return config;
            default: return 0;
            }
        }

        protected override void Write(long offset, uint value)
        {
            switch(offset)
            {
            case 0x500: enable = value & 7; break;
            case 0x51C:
                if(enable == 1 && tx.Count < 2)
                {
                    tx.Enqueue((byte)value);
                    if(!shifter.Enabled)
                    {
                        Start();
                    }
                }
                break;
            case 0x524: frequency = value; break;
            case 0x554: config = value & 7; break;
            }
        }

        protected override void Task(int index)
        {
        }

        private void Start()
        {
            shifter.Value = 0;
            shifter.Limit = (ulong)(8e9 / Math.Min(8000000, Math.Max(125000, (frequency >> 25) * 125000.0 * 1)));
            shifter.Enabled = true;
        }

        private void ByteDone()
        {
            var b = tx.Dequeue();
            var r = device?.Transmit(b) ?? (byte)0;
            if(rx.Count >= 2)
            {
                rx.Dequeue();
            }
            rx.Enqueue(r);
            ShowNext();
            if(tx.Count > 0)
            {
                Start();
            }
        }

        private void ShowNext()
        {
            if(!rxShown && rx.Count > 0)
            {
                rxd = rx.Dequeue();
                rxShown = true;
                Event(2);                                       // READY
            }
        }

        private readonly LimitTimer shifter;
        private readonly Queue<byte> tx = new Queue<byte>();
        private readonly Queue<uint> rx = new Queue<uint>();
        private ISPIPeripheral device;
        private uint enable, frequency, config, rxd;
        private bool rxShown;
    }

    /// <summary>
    /// TWI master (Reference Manual 28): STARTRX, STARTTX, STOP, SUSPEND, RESUME tasks; STOPPED, RXDREADY, TXDSENT,
    /// ERROR, BB, SUSPENDED events; SHORTS BB_SUSPEND, BB_STOP; ERRORSRC (OVERRUN, ANACK, DNACK), ENABLE (5),
    /// PSELSCL/SDA, RXD, TXD, FREQUENCY, ADDRESS. Bytes take 9 SCL periods. Written bytes reach the device at STOP
    /// or before a read; read bytes come from it one per byte time. A missing device answers ANACK (ERROR).
    /// </summary>
    public class NRF51_TWI : NRF51_Peripheral, IPeripheralContainer<II2CPeripheral, NumberRegistrationPoint<int>>
    {
        public NRF51_TWI(IMachine machine) : base(machine)
        {
            byteTimer = new LimitTimer(machine.ClockSource, 1000000000, this, "byte", limit: ulong.MaxValue, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            byteTimer.LimitReached += ByteTime;
            Reset();
        }

        public IEnumerable<NumberRegistrationPoint<int>> GetRegistrationPoints(II2CPeripheral peripheral) =>
            devices.Where(kv => kv.Value == peripheral).Select(kv => new NumberRegistrationPoint<int>(kv.Key));
        public IEnumerable<IRegistered<II2CPeripheral, NumberRegistrationPoint<int>>> Children =>
            devices.Select(kv => Registered.Create(kv.Value, new NumberRegistrationPoint<int>(kv.Key)));

        public void Register(II2CPeripheral peripheral, NumberRegistrationPoint<int> registrationPoint)
        {
            if(devices.ContainsKey(registrationPoint.Address))
            {
                throw new RegistrationException("Address taken");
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
            base.Reset();
            byteTimer.Enabled = false;
            enable = 0;
            address = 0;
            frequency = 0x01980000;
            errorsrc = 0;
            state = State.Idle;
            writeBuf.Clear();
            txdPending = false;
            suspended = false;
            target = null;
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x4C4: return errorsrc;
            case 0x500: return enable;
            case 0x508: return pselScl;
            case 0x50C: return pselSda;
            case 0x518: return rxd;
            case 0x524: return frequency;
            case 0x588: return address;
            default: return 0;
            }
        }

        protected override void Write(long offset, uint value)
        {
            switch(offset)
            {
            case 0x4C4: errorsrc &= ~value; break;
            case 0x500: enable = value & 7; break;
            case 0x508: pselScl = value; break;
            case 0x50C: pselSda = value; break;
            case 0x51C:
                txd = (byte)value;
                txdPending = true;
                if(state == State.Tx && !byteTimer.Enabled)
                {
                    Schedule(1);
                }
                break;
            case 0x524: frequency = value; break;
            case 0x588: address = value & 0x7F; break;
            }
        }

        protected override void Task(int index)
        {
            if(enable != 5)
            {
                return;
            }
            switch(index)
            {
            case 0:                                             // STARTRX
                if(!Begin())
                {
                    return;
                }
                FlushWrite();
                state = State.Rx;
                suspended = false;
                Schedule(2);
                break;
            case 2:                                             // STARTTX
                if(!Begin())
                {
                    return;
                }
                state = State.Tx;
                suspended = false;
                if(txdPending)
                {
                    Schedule(2);
                }
                break;
            case 5:                                             // STOP
                if(state == State.Rx && !suspended && byteTimer.Enabled)
                {
                    stopAfterByte = true;
                    return;
                }
                Stop();
                break;
            case 7:                                             // SUSPEND
                suspended = true;
                break;
            case 8:                                             // RESUME
                if(suspended)
                {
                    suspended = false;
                    if(state == State.Rx || (state == State.Tx && txdPending))
                    {
                        Schedule(1);
                    }
                }
                break;
            }
        }

        private bool Begin()
        {
            if(target == null || currentAddress != address)
            {
                FlushWrite();
                devices.TryGetValue((int)address, out target);
                currentAddress = address;
            }
            if(target == null)
            {
                errorsrc |= 2;                                  // ANACK
                state = State.Error;
                Schedule(1);
                return false;
            }
            stopAfterByte = false;
            return true;
        }

        private void Schedule(double bytes)
        {
            var khz = frequency == 0x06680000 ? 400 : frequency == 0x04000000 ? 250 : 100;
            byteTimer.Value = 0;
            byteTimer.Limit = (ulong)(bytes * 9e6 / khz);
            byteTimer.Enabled = true;
        }

        private void ByteTime()
        {
            switch(state)
            {
            case State.Error:
                Event(9);                                       // ERROR (address NACK)
                state = State.Idle;
                break;
            case State.Tx:
                if(!txdPending || suspended)
                {
                    return;
                }
                txdPending = false;
                writeBuf.Add(txd);
                Event(14);                                      // BB
                ApplyShorts();
                Event(7);                                       // TXDSENT
                break;
            case State.Rx:
                if(suspended)
                {
                    return;
                }
                Event(14);                                      // BB
                ApplyShorts();
                var b = target?.Read(1);
                rxd = b != null && b.Length > 0 ? b[0] : (byte)0xFF;
                Event(2);                                       // RXDREADY
                if(stopAfterByte)
                {
                    Stop();
                }
                else if(!suspended)
                {
                    Schedule(1);
                }
                break;
            }
        }

        private void ApplyShorts()
        {
            if(Short(0))
            {
                suspended = true;
            }
            if(Short(1))
            {
                stopAfterByte = true;
                if(state == State.Tx)
                {
                    // the STOP follows the byte being sent
                }
            }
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
            target = null;
            state = State.Idle;
            suspended = false;
            stopAfterByte = false;
            byteTimer.Enabled = false;
            Event(1);                                           // STOPPED
        }

        private enum State { Idle, Tx, Rx, Error }

        private readonly LimitTimer byteTimer;
        private readonly Dictionary<int, II2CPeripheral> devices = new Dictionary<int, II2CPeripheral>();
        private readonly List<byte> writeBuf = new List<byte>();
        private II2CPeripheral target;
        private uint enable, address, currentAddress, frequency, errorsrc, pselScl, pselSda, rxd;
        private byte txd;
        private bool txdPending, suspended, stopAfterByte;
        private State state;
    }

    /// <summary>
    /// The shared SPI0/TWI0 and SPI1/TWI1/SPIS1 instances (Reference Manual 10.4): one address, the block chosen by
    /// ENABLE (1 SPI, 2 SPIS, 5 TWI). Register accesses go to the model of the enabled block, ENABLE to all of them.
    /// The models themselves sit at an alias address (the registration of <c>spi</c> and <c>twi</c>).
    /// </summary>
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord | AllowedTranslation.WordToDoubleWord)]
    public class NRF51_SerialSelect : IDoubleWordPeripheral, IKnownSize
    {
        public NRF51_SerialSelect(IMachine machine, NRF51_SPI spi = null, NRF51_TWI twi = null)
        {
            this.spi = spi;
            this.twi = twi;
        }

        public long Size => 0x1000;

        public void Reset()
        {
            enable = 0;
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset == 0x500)
            {
                return enable;
            }
            return Selected?.ReadDoubleWord(offset) ?? 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset == 0x500)
            {
                enable = value & 7;
                spi?.WriteDoubleWord(offset, value);
                twi?.WriteDoubleWord(offset, value);
                return;
            }
            var s = Selected;
            if(s != null)
            {
                s.WriteDoubleWord(offset, value);
            }
            else
            {
                // before ENABLE the configuration is written to every block
                spi?.WriteDoubleWord(offset, value);
                twi?.WriteDoubleWord(offset, value);
            }
        }

        private IDoubleWordPeripheral Selected => enable == 1 ? spi : enable == 5 ? (IDoubleWordPeripheral)twi : null;

        private readonly NRF51_SPI spi;
        private readonly NRF51_TWI twi;
        private uint enable;
    }
}
