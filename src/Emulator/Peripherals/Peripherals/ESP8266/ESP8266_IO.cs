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
using Antmicro.Renode.Utilities;
using Antmicro.Renode.Peripherals.Memory;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Peripherals.UART;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.ESP8266
{
    /// <summary>
    /// GPIO (0x60000300) for GPIO0..15, plus GPIO16 driven from the RTC block: OUT / ENABLE / STATUS with their
    /// W1TS/W1TC aliases, IN (pin levels, boot strapping in [31:16]: flash boot), PIN0..15 (interrupt type
    /// [9:7]: 1 rising, 2 falling, 3 both, 4 low level, 5 high level; open drain [2]), SIGMA_DELTA, and the RTC
    /// clock calibration (RTC_CALIB_SYNC starts it, RTC_CALIB_VALUE answers at once with the 80 MHz cycles of
    /// the requested number of 150 kHz RTC periods). Pins nobody drives read their IO_MUX pull-up (FUNC_PU).
    /// Pins are also the GPIO outputs 0..16 (Connections), inputs come in through OnGPIO; Wire, RecordPin,
    /// PinEdges and PinLevel are for tests. Irq goes to DPORT input 7.
    /// </summary>
    public class ESP8266_GPIO : IDoubleWordPeripheral, IKnownSize, INumberedGPIOOutput, IGPIOReceiver,
        IRegisterablePeripheral<ESP8266_SoftI2C, NullRegistrationPoint>
    {
        public ESP8266_GPIO(IMachine machine, ESP8266_Registers iomux = null)
        {
            this.machine = machine;
            this.iomux = iomux;
            var d = new Dictionary<int, IGPIO>();
            for(var i = 0; i < PinCount; i++)
            {
                d[i] = new GPIO();
            }
            Connections = d;
            Irq = new GPIO();
            clock = new LimitTimer(machine.ClockSource, 1000000000, this, "ns", limit: ulong.MaxValue, direction: Direction.Ascending,
                enabled: true, eventEnabled: false);
            Reset();
        }

        public const int PinCount = 17;

        public long Size => 0x100;
        public IReadOnlyDictionary<int, IGPIO> Connections { get; }
        public GPIO Irq { get; }
        public event Action<int, bool> InputChanged;
        public double Now => clock.Value / 1e9;

        public void Reset()
        {
            outReg = enable = status = 0;
            sigmaDelta = calibSync = calibValue = 0;
            pin16Enable = pin16Out = false;
            Array.Clear(pinCfg, 0, pinCfg.Length);
            Update();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= PinCount)
            {
                return;
            }
            extDriven |= 1u << number;
            ext = value ? ext | (1u << number) : ext & ~(1u << number);
            Update();
        }

        public void Release(int pin)
        {
            extDriven &= ~(1u << pin);
            Update();
        }

        public void Wire(int from, int to)
        {
            wires.RemoveAll(w => w.Item2 == to);
            wires.Add(Tuple.Create(from, to));
            Update();
        }

        public void RecordPin(int pin) => recorded[pin] = new List<double>();

        public string PinEdges(int pin) => recorded.TryGetValue(pin, out var l)
            ? string.Join(" ", l.Select(t => t.ToString("0.000000", System.Globalization.CultureInfo.InvariantCulture))) : "";

        public int PinLevel(int pin) => (int)((levels >> pin) & 1);

        public void Register(ESP8266_SoftI2C peripheral, NullRegistrationPoint registrationPoint) =>
            machine.RegisterAsAChildOf(this, peripheral, registrationPoint);

        public void Unregister(ESP8266_SoftI2C peripheral) => machine.UnregisterAsAChildOf(this, peripheral);

        /// <summary>Called by the RTC block for GPIO16.</summary>
        public void SetPin16(bool enabled, bool level)
        {
            pin16Enable = enabled;
            pin16Out = level;
            Update();
        }

        public uint ReadDoubleWord(long offset)
        {
            Update();
            switch(offset)
            {
            case 0x00: return outReg;
            case 0x0C: return enable;
            case 0x18: return (levels & 0xFFFF) | (Strapping << 16);
            case 0x1C: return status;
            case 0x68: return sigmaDelta;
            case 0x6C: return calibSync;
            case 0x70: return calibValue;
            default:
                if(offset >= 0x28 && offset < 0x68)
                {
                    return pinCfg[(offset - 0x28) / 4];
                }
                return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00: outReg = value; break;
            case 0x04: outReg |= value & 0xFFFF; break;
            case 0x08: outReg &= ~(value & 0xFFFF); break;
            case 0x0C: enable = value; break;
            case 0x10: enable |= value & 0xFFFF; break;
            case 0x14: enable &= ~(value & 0xFFFF); break;
            case 0x1C: status = value & 0xFFFF; break;
            case 0x20: status |= value & 0xFFFF; break;
            case 0x24: status &= ~(value & 0xFFFF); break;
            case 0x68: sigmaDelta = value & 0x1FFFF; break;
            case 0x6C:
                calibSync = value;
                if((value & 0x80000000) != 0)
                {
                    var periods = value & 0x3FF;
                    calibValue = 0xC0000000u | (uint)Math.Min(0xFFFFF, periods * 80000000UL / ESP8266_RTC.RtcHz);
                }
                else
                {
                    calibValue = 0;
                }
                break;
            default:
                if(offset >= 0x28 && offset < 0x68)
                {
                    pinCfg[(offset - 0x28) / 4] = value & 0x1F85;
                }
                break;
            }
            Update();
        }

        private static readonly long[] IoMuxOffset = { 0x34, 0x18, 0x38, 0x14, 0x3C, 0x40, 0x1C, 0x20, 0x24, 0x28, 0x2C, 0x30, 0x04, 0x08, 0x0C, 0x10 };

        private const uint Strapping = 0x3;    // GPIO15 low, GPIO0 and GPIO2 high: boot from flash

        private bool PulledUp(int pin)
        {
            if(pin >= 16 || iomux == null)
            {
                return false;
            }
            return (iomux.Get(IoMuxOffset[pin]) & 0x80) != 0;
        }

        private void Update()
        {
            for(var pass = 0; pass < 4; pass++)
            {
                UpdateOnce();
                var changed = false;
                foreach(var w in wires)
                {
                    var b = 1u << w.Item2;
                    if((drivenMask & (1u << w.Item1)) == 0)
                    {
                        if((extDriven & b) != 0)
                        {
                            extDriven &= ~b;
                            changed = true;
                        }
                        continue;
                    }
                    var l = (levels & (1u << w.Item1)) != 0;
                    if((extDriven & b) == 0 || ((ext & b) != 0) != l)
                    {
                        extDriven |= b;
                        ext = l ? ext | b : ext & ~b;
                        changed = true;
                    }
                }
                if(!changed)
                {
                    break;
                }
            }
        }

        private void UpdateOnce()
        {
            uint lv = 0, driven = 0;
            for(var i = 0; i < PinCount; i++)
            {
                var b = 1u << i;
                bool outEn, outLevel;
                if(i == 16)
                {
                    outEn = pin16Enable;
                    outLevel = pin16Out;
                }
                else
                {
                    outEn = (enable & b) != 0;
                    outLevel = (outReg & b) != 0;
                    // open drain: only drives low
                    if(outEn && outLevel && (pinCfg[i] & 4) != 0)
                    {
                        outEn = false;
                    }
                }
                bool l;
                if(outEn)
                {
                    l = outLevel;
                    driven |= b;
                    if((extDriven & b) != 0 && ((ext & b) != 0) != l)
                    {
                        // an external driver wins on an open-drain style bus only when it pulls low
                        l = l && (ext & b) != 0;
                    }
                }
                else if((extDriven & b) != 0)
                {
                    l = (ext & b) != 0;
                }
                else
                {
                    l = PulledUp(i);
                }
                if(l)
                {
                    lv |= b;
                }
            }
            drivenMask = driven;
            var old = levels;
            levels = lv;
            for(var i = 0; i < PinCount; i++)
            {
                var b = 1u << i;
                var now = (lv & b) != 0;
                if(((old ^ lv) & b) != 0)
                {
                    Connections[i].Set(now);
                    if(recorded.TryGetValue(i, out var rec))
                    {
                        rec.Add(Now);
                    }
                    changes.Add(Tuple.Create(i, now));
                }
                if(i >= 16)
                {
                    continue;
                }
                var type = (pinCfg[i] >> 7) & 7;
                var rose = ((old ^ lv) & b) != 0 && now;
                var fell = ((old ^ lv) & b) != 0 && !now;
                if((type == 1 && rose) || (type == 2 && fell) || (type == 3 && (rose || fell))
                    || (type == 4 && !now) || (type == 5 && now))
                {
                    status |= b;
                }
            }
            Irq.Set((status & 0xFFFF) != 0);
            // listeners (UARTs on pins, the soft I2C bus) may drive pins in turn: tell them once the state is consistent
            var list = changes.ToList();
            changes.Clear();
            foreach(var c in list)
            {
                InputChanged?.Invoke(c.Item1, c.Item2);
            }
        }

        private readonly IMachine machine;
        private readonly ESP8266_Registers iomux;
        private readonly LimitTimer clock;
        private readonly uint[] pinCfg = new uint[16];
        private uint outReg, enable, status, sigmaDelta, calibSync, calibValue;
        private uint levels, ext, extDriven, drivenMask;
        private bool pin16Enable, pin16Out;
        private readonly List<Tuple<int, int>> wires = new List<Tuple<int, int>>();
        private readonly List<Tuple<int, bool>> changes = new List<Tuple<int, bool>>();
        private readonly Dictionary<int, List<double>> recorded = new Dictionary<int, List<double>>();
    }

    /// <summary>
    /// UART0 / UART1 (0x60000000, 0x60000F00): FIFO, INT_RAW/ST/ENA/CLR, CLKDIV (80 MHz / baud), STATUS (FIFO
    /// counts, line levels), CONF0 (format, loopback, FIFO resets), CONF1 (RX full / TX empty thresholds, RX
    /// timeout), DATE and ID. Characters leave at once through CharReceived, so the TX FIFO always reads empty;
    /// the 128-byte RX FIFO raises RXFIFO_FULL at its threshold, RXFIFO_TOUT after the configured number of idle
    /// byte times and RXFIFO_OVF when it overflows. Both UARTs share the core's UART interrupt (DPORT inputs 1, 2).
    /// </summary>
    public class ESP8266_UART : ESP8266_Peripheral, IUART
    {
        public ESP8266_UART(IMachine machine) : base(machine)
        {
            Irq = new GPIO();
            timeout = new LimitTimer(machine.ClockSource, 1000000, this, "rxtout", limit: 1UL << 40, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            timeout.LimitReached += () =>
            {
                if(rx.Count > 0 && (conf1 & 0x80000000) != 0)
                {
                    rawLatched |= ToutBit;
                    Update();
                }
            };
            Reset();
        }

        public GPIO Irq { get; }
        [field: Transient]
        public event Action<byte> CharReceived;

        public uint BaudRate => clkdiv == 0 ? 0 : 80000000u / clkdiv;
        public Bits StopBits => ((conf0 >> 4) & 3) == 3 ? Bits.Two : ((conf0 >> 4) & 3) == 2 ? Bits.OneAndAHalf : Bits.One;
        public Parity ParityBit => (conf0 & 2) == 0 ? Parity.None : (conf0 & 1) != 0 ? Parity.Odd : Parity.Even;

        public override void Reset()
        {
            rx.Clear();
            rawLatched = 0;
            intEna = 0;
            clkdiv = 80000000 / 115200;
            conf0 = 0x1C;
            conf1 = 0x02016060;
            autobaud = 0x1000;
            timeout.Enabled = false;
            Update();
        }

        public void WriteChar(byte value)
        {
            if(rx.Count >= FifoSize)
            {
                rawLatched |= OvfBit;
            }
            else
            {
                rx.Enqueue(value);
            }
            ArmTimeout();
            Update();
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x00:
                var v = rx.Count > 0 ? rx.Dequeue() : (byte)0;
                Update();
                return v;
            case 0x04: return Raw;
            case 0x08: return Raw & intEna;
            case 0x0C: return intEna;
            case 0x14: return clkdiv;
            case 0x18: return autobaud;
            case 0x1C:
                return (uint)Math.Min(rx.Count, 255) | (1u << 15) | (1u << 31) | (1u << 13) | (1u << 14);
            case 0x20: return conf0;
            case 0x24: return conf1;
            case 0x78: return 0x62000;
            case 0x7C: return 0x0500;
            default: return 0;
            }
        }

        protected override uint Peek(long offset) => offset == 0 ? 0 : Read(offset);

        protected override void Write(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00:
                var b = (byte)value;
                if((conf0 & (1u << 14)) != 0)
                {
                    WriteChar(b);
                }
                else
                {
                    CharReceived?.Invoke(b);
                }
                break;
            case 0x0C: intEna = value & 0x1FF; break;
            case 0x10: rawLatched &= ~value; break;
            case 0x14: clkdiv = value & 0xFFFFF; break;
            case 0x18: autobaud = value; break;
            case 0x20:
                conf0 = value & 0x01FFFFFF;
                if((value & (1u << 17)) != 0)
                {
                    rx.Clear();
                }
                break;
            case 0x24: conf1 = value; break;
            }
            Update();
        }

        private uint Raw
        {
            get
            {
                var full = conf1 & 0x7F;
                var r = rawLatched;
                if(rx.Count >= Math.Max(1u, full))
                {
                    r |= 1;
                }
                // the TX FIFO is always empty: below any non-zero threshold
                if((conf1 & 0x7F00) != 0)
                {
                    r |= 2;
                }
                return r;
            }
        }

        private void ArmTimeout()
        {
            timeout.Enabled = false;
            if((conf1 & 0x80000000) == 0 || BaudRate == 0)
            {
                return;
            }
            var bytes = Math.Max(1u, (conf1 >> 24) & 0x7F);
            // one byte time is 10 bit times
            var us = Math.Max(1UL, bytes * 10UL * 1000000UL / BaudRate);
            timeout.Value = 0;
            timeout.Limit = us;
            timeout.Enabled = true;
        }

        private void Update()
        {
            Irq.Set((Raw & intEna) != 0);
        }

        private const int FifoSize = 128;
        private const uint OvfBit = 1u << 4;
        private const uint ToutBit = 1u << 8;

        private readonly Queue<byte> rx = new Queue<byte>();
        private readonly LimitTimer timeout;
        private uint rawLatched, intEna, clkdiv, conf0, conf1, autobaud;
    }

    /// <summary>
    /// SPI controllers: SPI0 (0x60000200, the flash controller) and SPI1 / HSPI (0x60000100). Commands run at once
    /// when CMD is written and CMD reads back 0; SLAVE.TRANS_DONE is set (interrupt with TRANS_DONE_EN).
    /// SPI0 runs the flash command bits of CMD on the flash image given as <c>flash</c> (READ, WREN, WRDI, RDID, RDSR,
    /// WRSR, PP, SE, BE, CE: ADDR holds address [23:0] and byte count [31:24], data in W0..W15) and user
    /// commands (USR) with the common flash opcodes. SPI1 runs user transactions (command, address, MOSI from
    /// W0.. or W8.., MISO into the same buffer, byte order from USER) on the attached ISPIPeripheral; the
    /// address phase sends the low ADDR_BITLEN+1 bits of ADDR, most significant first.
    /// </summary>
    public class ESP8266_SPI : ESP8266_Peripheral, IPeripheralContainer<ISPIPeripheral, NullRegistrationPoint>,
        IRegisterablePeripheral<ISPIPeripheral, NullRegistrationPoint>
    {
        public ESP8266_SPI(IMachine machine, MappedMemory flash = null, uint flashId = 0) : base(machine)
        {
            this.flash = flash;
            Irq = new GPIO();
            if(flashId == 0 && flash != null)
            {
                // Winbond W25Qxx: manufacturer 0xEF, type 0x40, capacity log2(size)
                var log2 = 0;
                while((1L << log2) < flash.Size)
                {
                    log2++;
                }
                flashId = 0xEFu | (0x40u << 8) | ((uint)log2 << 16);
            }
            this.flashId = flashId;
            Reset();
        }

        public GPIO Irq { get; }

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
            Array.Clear(regs, 0, regs.Length);
            status = 0;
            wel = false;
            Irq.Set(false);
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x00: return 0;
            case 0x10: return regs[0x10 / 4];
            default: return regs[(offset & 0xFF) / 4];
            }
        }

        protected override void Write(long offset, uint value)
        {
            regs[(offset & 0xFF) / 4] = value;
            switch(offset)
            {
            case 0x00:
                if(value != 0)
                {
                    Command(value);
                }
                regs[0] = 0;
                break;
            case 0x30:
                UpdateIrq();
                break;
            }
        }

        private uint User => regs[0x1C / 4];
        private uint User1 => regs[0x20 / 4];
        private uint User2 => regs[0x24 / 4];

        private void Command(uint cmd)
        {
            if(flash != null)
            {
                FlashCommand(cmd);
            }
            else if((cmd & (1u << 18)) != 0)
            {
                UserTransaction();
            }
            regs[0x30 / 4] |= 1u << 4;
            UpdateIrq();
        }

        private void UpdateIrq()
        {
            var slave = regs[0x30 / 4];
            Irq.Set((slave & (slave >> 5) & 0x1F) != 0);
        }

        // ---- SPI0: flash ----

        private void FlashCommand(uint cmd)
        {
            var addrReg = regs[0x04 / 4];
            var addr = (long)(addrReg & 0xFFFFFF);
            var len = (int)Math.Min(64, addrReg >> 24);
            if((cmd & (1u << 31)) != 0)
            {
                var data = ReadFlash(addr, len);
                SetBuffer(0, data);
            }
            else if((cmd & (1u << 30)) != 0)
            {
                wel = true;
            }
            else if((cmd & (1u << 29)) != 0)
            {
                wel = false;
            }
            else if((cmd & (1u << 28)) != 0)
            {
                regs[0x40 / 4] = flashId;
            }
            else if((cmd & (1u << 27)) != 0)
            {
                regs[0x10 / 4] = status | (wel ? 2u : 0);
            }
            else if((cmd & (1u << 26)) != 0)
            {
                if(wel)
                {
                    status = regs[0x10 / 4] & 0xFFFC;
                    wel = false;
                }
            }
            else if((cmd & (1u << 25)) != 0)
            {
                Program(addr, GetBuffer(0, len));
            }
            else if((cmd & (1u << 24)) != 0)
            {
                Erase(addr & ~0xFFFL, 0x1000);
            }
            else if((cmd & (1u << 23)) != 0)
            {
                Erase(addr & ~0xFFFFL, 0x10000);
            }
            else if((cmd & (1u << 22)) != 0)
            {
                Erase(0, flash.Size);
            }
            else if((cmd & (1u << 18)) != 0)
            {
                FlashUser();
            }
        }

        private void FlashUser()
        {
            var user = User;
            var opcode = (user & (1u << 31)) != 0 ? User2 & 0xFF : 0;
            var addrBits = (user & (1u << 30)) != 0 ? (int)(User1 >> 26) + 1 : 0;
            var mosiBytes = (user & (1u << 27)) != 0 ? (int)(((User1 >> 17) & 0x1FF) + 8) / 8 : 0;
            var misoBytes = (user & (1u << 28)) != 0 ? (int)(((User1 >> 8) & 0x1FF) + 8) / 8 : 0;
            var addr = addrBits == 0 ? 0 : (long)(addrBits >= 32 ? regs[0x04 / 4] : regs[0x04 / 4] & ((1u << addrBits) - 1)) & 0xFFFFFF;
            var mosi = GetBuffer(0, mosiBytes);
            byte[] miso = null;
            switch(opcode)
            {
            case 0x9F:
                miso = new[] { (byte)flashId, (byte)(flashId >> 8), (byte)(flashId >> 16) };
                break;
            case 0x05: miso = new[] { (byte)(status | (wel ? 2u : 0)) }; break;
            case 0x35: miso = new[] { (byte)(status >> 8) }; break;
            case 0x15: miso = new byte[] { 0 }; break;
            case 0x06: wel = true; break;
            case 0x04: wel = false; break;
            case 0x01:
                if(wel)
                {
                    status = (uint)(mosi.Length > 0 ? mosi[0] : 0) | (mosi.Length > 1 ? (uint)mosi[1] << 8 : status & 0xFF00);
                    wel = false;
                }
                break;
            case 0x31:
                if(wel)
                {
                    status = (status & 0xFF) | (mosi.Length > 0 ? (uint)mosi[0] << 8 : 0);
                    wel = false;
                }
                break;
            case 0x03:
            case 0x0B:
                miso = ReadFlash(addr, misoBytes);
                break;
            case 0x02: Program(addr, mosi); break;
            case 0x20: Erase(addr & ~0xFFFL, 0x1000); break;
            case 0x52: Erase(addr & ~0x7FFFL, 0x8000); break;
            case 0xD8: Erase(addr & ~0xFFFFL, 0x10000); break;
            case 0x60:
            case 0xC7:
                Erase(0, flash.Size);
                break;
            case 0x4B: miso = Enumerable.Range(0, misoBytes).Select(i => (byte)(0x10 + i)).ToArray(); break;
            default:
                miso = Enumerable.Repeat((byte)0xFF, misoBytes).ToArray();
                break;
            }
            if(miso != null && misoBytes > 0)
            {
                var start = (user & (1u << 24)) != 0 ? 32 : 0;
                SetBuffer(start, miso.Take(misoBytes).ToArray());
                if(misoBytes <= 4)
                {
                    // flash status reads land in RD_STATUS as well
                    regs[0x10 / 4] = miso.Select((b, i) => (uint)b << (8 * i)).Aggregate(0u, (a, b) => a | b);
                }
            }
        }

        private byte[] ReadFlash(long addr, int len)
        {
            var r = new byte[len];
            for(var i = 0; i < len; i++)
            {
                r[i] = flash.ReadByte((addr + i) % flash.Size);
            }
            return r;
        }

        private void Program(long addr, byte[] data)
        {
            if(!wel || (status & 0x1C) != 0)
            {
                return;
            }
            for(var i = 0; i < data.Length; i++)
            {
                // page program wraps within its 256-byte page and can only clear bits
                var a = (addr & ~0xFFL) | ((addr + i) & 0xFF);
                a %= flash.Size;
                flash.WriteByte(a, (byte)(flash.ReadByte(a) & data[i]));
            }
            wel = false;
        }

        private void Erase(long addr, long len)
        {
            if(!wel || (status & 0x1C) != 0)
            {
                return;
            }
            var ff = Enumerable.Repeat((byte)0xFF, 0x1000).ToArray();
            for(var a = addr; a < addr + len && a < flash.Size; a += 0x1000)
            {
                flash.WriteBytes(a, ff, 0, (int)Math.Min(0x1000, flash.Size - a));
            }
            wel = false;
        }

        // ---- SPI1: user transactions ----

        private void UserTransaction()
        {
            var user = User;
            var tx = new List<byte>();
            if((user & (1u << 31)) != 0)
            {
                var bits = (int)(User2 >> 28) + 1;
                var value = User2 & 0xFFFF;
                for(var b = bits - 8; b >= 0; b -= 8)
                {
                    tx.Add((byte)(value >> b));
                }
                if(bits < 8)
                {
                    tx.Add((byte)(value << (8 - bits)));
                }
            }
            if((user & (1u << 30)) != 0)
            {
                var bits = (int)(User1 >> 26) + 1;
                var value = regs[0x04 / 4];
                for(var b = bits - 8; b > -8; b -= 8)
                {
                    tx.Add(b >= 0 ? (byte)(value >> b) : (byte)(value << -b));
                }
            }
            if((user & (1u << 29)) != 0)
            {
                var dummy = (int)(User1 & 0xFF) + 1;
                for(var i = 0; i < (dummy + 7) / 8; i++)
                {
                    tx.Add(0xFF);
                }
            }
            var header = tx.Count;
            var mosiBytes = 0;
            if((user & (1u << 27)) != 0)
            {
                mosiBytes = (int)(((User1 >> 17) & 0x1FF) + 8) / 8;
                tx.AddRange(GetBuffer((user & (1u << 25)) != 0 ? 32 : 0, mosiBytes, (user & (1u << 11)) != 0));
            }
            var misoBytes = (user & (1u << 28)) != 0 ? (int)(((User1 >> 8) & 0x1FF) + 8) / 8 : 0;
            var duplex = (user & 1) != 0;
            var rx = new List<byte>();
            foreach(var b in tx)
            {
                var r = device?.Transmit(b) ?? 0xFF;
                rx.Add(r);
            }
            byte[] miso;
            if(duplex)
            {
                miso = rx.Skip(header).Take(misoBytes).ToArray();
            }
            else
            {
                miso = new byte[misoBytes];
                for(var i = 0; i < misoBytes; i++)
                {
                    miso[i] = device?.Transmit(0x00) ?? 0xFF;
                }
            }
            device?.FinishTransmission();
            if(misoBytes > 0)
            {
                SetBuffer((user & (1u << 24)) != 0 ? 32 : 0, miso, (user & (1u << 10)) != 0);
            }
        }

        private byte[] GetBuffer(int start, int count, bool bigEndian = false)
        {
            var r = new byte[count];
            for(var i = 0; i < count && start + i < 64; i++)
            {
                var idx = start + i;
                var w = regs[0x40 / 4 + idx / 4];
                var sh = bigEndian ? 24 - 8 * (idx & 3) : 8 * (idx & 3);
                r[i] = (byte)(w >> sh);
            }
            return r;
        }

        private void SetBuffer(int start, byte[] data, bool bigEndian = false)
        {
            for(var i = 0; i < data.Length && start + i < 64; i++)
            {
                var idx = start + i;
                var reg = 0x40 / 4 + idx / 4;
                var sh = bigEndian ? 24 - 8 * (idx & 3) : 8 * (idx & 3);
                regs[reg] = (regs[reg] & ~(0xFFu << sh)) | ((uint)data[i] << sh);
            }
        }

        private readonly MappedMemory flash;
        private readonly uint flashId;
        private readonly uint[] regs = new uint[64];
        private ISPIPeripheral device;
        private uint status;
        private bool wel;
    }
}

namespace Antmicro.Renode.Peripherals.ESP8266
{
    /// <summary>
    /// An I2C bus on two GPIO pins, for the SDK's bit-banged I2C driver (the ESP8266 has no I2C controller). It
    /// watches SCL and SDA through the GPIO block, decodes START, STOP and bytes (sampled on SCL rising edges),
    /// acknowledges addresses of attached devices and written bytes by pulling SDA low, and shifts read bytes out
    /// on SCL falling edges. Bytes written to a device are passed on together at a repeated START or STOP (register
    /// address first, as Renode's I2C models expect); FinishTransmission follows each STOP. Both lines have
    /// pull-ups (the bridge drives them high when nobody pulls them low). Register it on the GPIO block with the
    /// pins, devices on it by 7-bit address:
    ///   i2c: ESP8266.ESP8266_SoftI2C @ gpio { gpio: gpio; scl: 2; sda: 14 }
    ///   mpu: Sensors.MPU6050 @ i2c 0x68
    /// </summary>
    public class ESP8266_SoftI2C : IPeripheral, IPeripheralContainer<II2CPeripheral, NumberRegistrationPoint<int>>,
        IRegisterablePeripheral<II2CPeripheral, NumberRegistrationPoint<int>>
    {
        public ESP8266_SoftI2C(IMachine machine, ESP8266_GPIO gpio, int scl, int sda)
        {
            this.machine = machine;
            this.gpio = gpio;
            this.scl = scl;
            this.sda = sda;
            gpio.InputChanged += OnPin;
            Reset();
        }

        public IEnumerable<NumberRegistrationPoint<int>> GetRegistrationPoints(II2CPeripheral peripheral) =>
            devices.Where(d => d.Value == peripheral).Select(d => new NumberRegistrationPoint<int>(d.Key));
        public IEnumerable<IRegistered<II2CPeripheral, NumberRegistrationPoint<int>>> Children =>
            devices.Select(d => Registered.Create(d.Value, new NumberRegistrationPoint<int>(d.Key)));

        public void Register(II2CPeripheral peripheral, NumberRegistrationPoint<int> registrationPoint)
        {
            if(devices.ContainsKey(registrationPoint.Address))
            {
                throw new RegistrationException("Address 0x{0:X} is already in use".FormatWith(registrationPoint.Address));
            }
            devices[registrationPoint.Address] = peripheral;
            machine.RegisterAsAChildOf(this, peripheral, registrationPoint);
        }

        public void Unregister(II2CPeripheral peripheral)
        {
            foreach(var k in devices.Where(d => d.Value == peripheral).Select(d => d.Key).ToList())
            {
                devices.Remove(k);
            }
            machine.UnregisterAsAChildOf(this, peripheral);
        }

        public void Reset()
        {
            state = State.Idle;
            current = null;
            pending.Clear();
            Drive(true);
            gpio.OnGPIO(scl, true);
        }

        private void OnPin(int pin, bool level)
        {
            if(busy || (pin != scl && pin != sda))
            {
                return;
            }
            var sclHigh = gpio.PinLevel(scl) != 0;
            if(pin == sda && sclHigh)
            {
                if(!level)
                {
                    Start();
                }
                else
                {
                    Stop();
                }
                return;
            }
            if(pin != scl || state == State.Idle)
            {
                return;
            }
            if(level)
            {
                Sample(gpio.PinLevel(sda) != 0);
            }
            else
            {
                Shift();
            }
        }

        private void Start()
        {
            FlushWrite();
            state = State.Address;
            bits = 0;
            shift = 0;
            Drive(true);
        }

        private void Stop()
        {
            FlushWrite();
            current?.FinishTransmission();
            current = null;
            state = State.Idle;
            Drive(true);
        }

        // SCL rising: the master or the slave has set SDA
        private void Sample(bool bit)
        {
            switch(state)
            {
            case State.Address:
            case State.Write:
                if(bits < 8)
                {
                    shift = (shift << 1) | (bit ? 1 : 0);
                    bits++;
                }
                else
                {
                    bits = 9;      // our ACK clock
                }
                break;
            case State.Read:
                if(bits == 8)
                {
                    // the master's ACK (low) asks for another byte, NACK ends the read
                    masterAck = !bit;
                    bits = 9;
                }
                else
                {
                    bits++;
                }
                break;
            }
        }

        // SCL falling: the slave changes SDA
        private void Shift()
        {
            switch(state)
            {
            case State.Address:
                if(bits == 8)
                {
                    var addr = shift >> 1;
                    reading = (shift & 1) != 0;
                    if(devices.TryGetValue(addr, out var d))
                    {
                        if(current != null && current != d)
                        {
                            current.FinishTransmission();
                        }
                        current = d;
                        Drive(false);      // ACK
                    }
                    else
                    {
                        current = null;
                        state = State.Nack;
                    }
                }
                else if(bits == 9)
                {
                    if(reading)
                    {
                        state = State.Read;
                        LoadReadByte();
                    }
                    else
                    {
                        state = State.Write;
                        bits = 0;
                        shift = 0;
                        Drive(true);
                    }
                }
                break;
            case State.Write:
                if(bits == 8)
                {
                    pending.Add((byte)shift);
                    Drive(false);          // ACK
                }
                else if(bits == 9)
                {
                    bits = 0;
                    shift = 0;
                    Drive(true);
                }
                break;
            case State.Read:
                if(bits < 8)
                {
                    Drive(((readByte >> (7 - bits)) & 1) != 0);
                }
                else if(bits == 8)
                {
                    Drive(true);           // release for the master's ACK
                }
                else if(bits == 9)
                {
                    if(masterAck)
                    {
                        LoadReadByte();
                    }
                    else
                    {
                        state = State.Nack;
                        Drive(true);
                    }
                }
                break;
            }
        }

        private void LoadReadByte()
        {
            FlushWrite();
            readByte = current?.Read(1).FirstOrDefault() ?? 0xFF;
            bits = 0;
            Drive(((readByte >> 7) & 1) != 0);
        }

        private void FlushWrite()
        {
            if(pending.Count > 0 && current != null)
            {
                current.Write(pending.ToArray());
            }
            pending.Clear();
        }

        private void Drive(bool high)
        {
            busy = true;
            try
            {
                gpio.OnGPIO(sda, high);
            }
            finally
            {
                busy = false;
            }
        }

        private enum State { Idle, Address, Write, Read, Nack }

        private readonly IMachine machine;
        private readonly ESP8266_GPIO gpio;
        private readonly int scl, sda;
        private readonly Dictionary<int, II2CPeripheral> devices = new Dictionary<int, II2CPeripheral>();
        private readonly List<byte> pending = new List<byte>();
        private II2CPeripheral current;
        private State state;
        private int bits, shift;
        private byte readByte;
        private bool reading, masterAck, busy;
    }
}
