//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
// I/O blocks of the classic ESP32: UART (128-byte FIFOs, interrupts, AHB FIFO alias), GPIO with the GPIO matrix
// and pin interrupts, the SPI controllers (SPI0/SPI1 in front of the flash chip, SPI2/SPI3 for user devices) and
// the command-list I2C controller.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.ESP8266;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Peripherals.UART;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.ESP32Classic
{
    /// <summary>UART0/1/2. Register it at both its DPORT-bus address and its AHB alias (0x6000xxxx), where ESP-IDF
    /// accesses the FIFO. Characters are sent at once; received characters raise RXFIFO_FULL and, after the
    /// configured idle time, RXFIFO_TOUT.</summary>
    public class ESP32_UART : ESP8266_Peripheral, IUART
    {
        public ESP32_UART(IMachine machine) : base(machine)
        {
            Irq = new GPIO();
            timeout = new LimitTimer(machine.ClockSource, 1000000, this, "rxtout", limit: 1,
                direction: Direction.Ascending, workMode: WorkMode.OneShot, eventEnabled: true);
            timeout.LimitReached += () =>
            {
                if(rx.Count > 0)
                {
                    raw |= RxTout;
                    UpdateIrq();
                }
            };
            Reset();
        }

        public GPIO Irq { get; }

        public event Action<byte> CharReceived;

        public override long Size => 0x100;

        public uint BaudRate
        {
            get
            {
                var div = (clkdiv & 0xFFFFF) + ((clkdiv >> 20) & 0xF) / 16.0;
                var clk = (conf0 & (1u << 27)) != 0 ? 80000000.0 : 1000000.0;
                return div == 0 ? 0 : (uint)Math.Round(clk / div);
            }
        }

        public Bits StopBits => ((conf0 >> 4) & 3) == 3 ? Bits.Two : ((conf0 >> 4) & 3) == 2 ? Bits.OneAndAHalf : Bits.One;

        public Parity ParityBit => (conf0 & 2) == 0 ? Parity.None : (conf0 & 1) != 0 ? Parity.Odd : Parity.Even;

        public override void Reset()
        {
            rx.Clear();
            rxRead = rxWritten = 0;
            raw = TxFifoEmpty;
            intEna = 0;
            clkdiv = 694;
            conf0 = 0x0800001C | (1u << 27);
            conf1 = 0x00006060;
            other.Clear();
            timeout.Enabled = false;
            Irq.Unset();
        }

        public void WriteChar(byte value)
        {
            if(rx.Count >= FifoSize)
            {
                raw |= RxFifoOvf;
                UpdateIrq();
                return;
            }
            rx.Enqueue(value);
            rxWritten++;
            CheckRxThreshold();
            RestartTimeout();
            UpdateIrq();
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x00:
                if(rx.Count == 0)
                {
                    return 0;
                }
                var b = rx.Dequeue();
                rxRead++;
                return b;
            case 0x04: return raw;
            case 0x08: return raw & intEna;
            case 0x0C: return intEna;
            case 0x14: return clkdiv;
            case 0x1C:
                // rxfifo_cnt, rxd/txd idle high, tx FIFO always drained
                return (uint)Math.Min(rx.Count, 0xFF) | (1u << 15) | (1u << 31) | (1u << 13) | (1u << 14);
            case 0x20: return conf0;
            case 0x24: return conf1;
            case 0x5C: return 0;                                   // MEM_TX_STATUS
            case 0x60: return ((rxRead % FifoSize) << 2) | ((rxWritten % FifoSize) << 13);   // MEM_RX_STATUS
            case 0x64: return (uint)((rx.Count >> 8) & 7);       // MEM_CNT_STATUS
            case 0x78: return 0x15122500;
            case 0x7C: return 0x500;
            default:
                return other.TryGetValue(offset, out var v) ? v : 0;
            }
        }

        protected override void Write(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00:
                CharReceived?.Invoke((byte)value);
                raw |= TxDone | TxFifoEmpty;
                UpdateIrq();
                break;
            case 0x04:
                break;
            case 0x0C:
                intEna = value;
                UpdateIrq();
                break;
            case 0x10:
                raw &= ~value;
                // conditions that still hold assert their status again
                raw |= TxFifoEmpty;
                CheckRxThreshold();
                UpdateIrq();
                break;
            case 0x14:
                clkdiv = value;
                break;
            case 0x20:
                conf0 = value & ~((1u << 17) | (1u << 18));
                if((value & (1u << 17)) != 0)
                {
                    rx.Clear();
                    rxRead = rxWritten = 0;
                }
                break;
            case 0x24:
                conf1 = value;
                break;
            default:
                other[offset] = value;
                break;
            }
        }

        private void CheckRxThreshold()
        {
            var thr = conf1 & 0x7F;
            if(rx.Count > 0 && rx.Count >= Math.Max(1u, thr))
            {
                raw |= RxFifoFull;
            }
        }

        private void RestartTimeout()
        {
            if((conf1 & (1u << 31)) == 0)
            {
                return;
            }
            var symbols = Math.Max(1u, (conf1 >> 24) & 0x7F);
            var baud = Math.Max(1200u, BaudRate);
            timeout.Enabled = false;
            timeout.Value = 0;
            timeout.Limit = Math.Max(1UL, (ulong)(symbols * 11 * 1000000.0 / baud));
            timeout.Enabled = true;
        }

        private void UpdateIrq() => Irq.Set((raw & intEna) != 0);

        private uint raw;
        private uint intEna;
        private uint clkdiv;
        private uint conf0;
        private uint conf1;
        private uint rxRead;
        private uint rxWritten;
        private readonly LimitTimer timeout;
        private readonly Queue<byte> rx = new Queue<byte>();
        private readonly Dictionary<long, uint> other = new Dictionary<long, uint>();

        private const int FifoSize = 128;
        private const uint RxFifoFull = 1u << 0, TxFifoEmpty = 1u << 1, RxFifoOvf = 1u << 4, RxTout = 1u << 8,
            TxDone = 1u << 14;
    }

    /// <summary>GPIO: 40 pads (34..39 input only), output/enable/status registers with W1TS/W1TC aliases, per-pin
    /// interrupt type and CPU routing, and the GPIO matrix registers. GPIO inputs 0..39 drive pad levels from outside
    /// (buttons, interrupt lines of devices); outputs 0..39 follow the pad levels the firmware drives. Pads without
    /// an external driver read their own output when it is enabled, else the IO_MUX pull-up.</summary>
    public class ESP32_GPIO : IDoubleWordPeripheral, IKnownSize, INumberedGPIOOutput, IGPIOReceiver,
        IRegisterablePeripheral<IGPIOReceiver, NumberRegistrationPoint<int>>,
        IRegisterablePeripheral<IGPIOSender, NumberRegistrationPoint<int>>
    {
        // parts on a pad (LEDs, buttons) register here by pad number, like on other GPIO ports
        public void Register(IGPIOReceiver peripheral, NumberRegistrationPoint<int> registrationPoint) =>
            machine.RegisterAsAChildOf(this, peripheral, registrationPoint);

        public void Unregister(IGPIOReceiver peripheral) => machine.UnregisterAsAChildOf(this, peripheral);

        public void Register(IGPIOSender peripheral, NumberRegistrationPoint<int> registrationPoint) =>
            machine.RegisterAsAChildOf(this, peripheral, registrationPoint);

        public void Unregister(IGPIOSender peripheral) => machine.UnregisterAsAChildOf(this, peripheral);

        public ESP32_GPIO(IMachine machine, ESP8266_Registers iomux = null)
        {
            this.machine = machine;
            this.iomux = iomux;
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < PinCount; i++)
            {
                c[i] = new GPIO();
            }
            Connections = c;
            Irq = new GPIO();
            NmiIrq = new GPIO();
            Reset();
        }

        public const int PinCount = 40;

        public long Size => 0x1000;

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        /// <summary>GPIO interrupt source (shared by both CPUs).</summary>
        public GPIO Irq { get; }

        public GPIO NmiIrq { get; }

        /// <summary>Value of GPIO_STRAP (boot mode pins), 0x13 for SPI flash boot.</summary>
        public uint Strapping { get; set; } = 0x13;

        public event Action<int, bool> PinChanged;

        public void Reset()
        {
            outReg = 0;
            enable = 0;
            status = 0;
            Array.Clear(pinCfg, 0, pinCfg.Length);
            Array.Clear(inSel, 0, inSel.Length);
            for(var i = 0; i < outSel.Length; i++)
            {
                outSel[i] = 0x100;
            }
            other.Clear();
            Refresh();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= PinCount)
            {
                return;
            }
            external[number] = value;
            driven |= 1UL << number;
            Refresh();
        }

        /// <summary>Stops driving pad <paramref name="pin"/> from outside.</summary>
        public void Release(int pin)
        {
            driven &= ~(1UL << pin);
            Refresh();
        }

        public int PinLevel(int pin) => (int)((levels >> pin) & 1);

        public void RecordPin(int pin) => recorded[pin] = new List<double>();

        public string PinEdges(int pin) => recorded.TryGetValue(pin, out var l)
            ? string.Join(" ", l.Select(t => t.ToString("F6", System.Globalization.CultureInfo.InvariantCulture)))
            : "";

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x04: return (uint)outReg;
            case 0x10: return (uint)(outReg >> 32) & 0xFF;
            case 0x20: return (uint)enable;
            case 0x2C: return (uint)(enable >> 32) & 0xFF;
            case 0x38: return Strapping;
            case 0x3C: return (uint)levels;
            case 0x40: return (uint)(levels >> 32) & 0xFF;
            case 0x44: return (uint)status;
            case 0x50: return (uint)(status >> 32) & 0xFF;
            case 0x60: return (uint)CpuStatus(13);
            case 0x68: return (uint)CpuStatus(15);
            case 0x74: return (uint)(CpuStatus(13) >> 32);
            case 0x7C: return (uint)(CpuStatus(15) >> 32);
            case 0x64: return (uint)CpuStatus(14);
            case 0x6C: return (uint)CpuStatus(16);
            case 0x78: return (uint)(CpuStatus(14) >> 32);
            case 0x80: return (uint)(CpuStatus(16) >> 32);
            default:
                if(offset >= 0x88 && offset < 0x88 + 4 * PinCount)
                {
                    return pinCfg[(offset - 0x88) / 4];
                }
                if(offset >= 0x130 && offset < 0x530)
                {
                    return inSel[(offset - 0x130) / 4];
                }
                if(offset >= 0x530 && offset < 0x530 + 4 * PinCount)
                {
                    return outSel[(offset - 0x530) / 4];
                }
                return other.TryGetValue(offset, out var v) ? v : 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x04: outReg = (outReg & ~0xFFFFFFFFUL) | value; break;
            case 0x08: outReg |= value; break;
            case 0x0C: outReg &= ~(ulong)value; break;
            case 0x10: outReg = (outReg & 0xFFFFFFFFUL) | ((ulong)(value & 0xFF) << 32); break;
            case 0x14: outReg |= (ulong)(value & 0xFF) << 32; break;
            case 0x18: outReg &= ~((ulong)(value & 0xFF) << 32); break;
            case 0x20: enable = (enable & ~0xFFFFFFFFUL) | value; break;
            case 0x24: enable |= value; break;
            case 0x28: enable &= ~(ulong)value; break;
            case 0x2C: enable = (enable & 0xFFFFFFFFUL) | ((ulong)(value & 0xFF) << 32); break;
            case 0x30: enable |= (ulong)(value & 0xFF) << 32; break;
            case 0x34: enable &= ~((ulong)(value & 0xFF) << 32); break;
            case 0x44: status = (status & ~0xFFFFFFFFUL) | value; break;
            case 0x48: status |= value; break;
            case 0x4C: status &= ~(ulong)value; break;
            case 0x50: status = (status & 0xFFFFFFFFUL) | ((ulong)(value & 0xFF) << 32); break;
            case 0x54: status |= (ulong)(value & 0xFF) << 32; break;
            case 0x58: status &= ~((ulong)(value & 0xFF) << 32); break;
            default:
                if(offset >= 0x88 && offset < 0x88 + 4 * PinCount)
                {
                    pinCfg[(offset - 0x88) / 4] = value;
                }
                else if(offset >= 0x130 && offset < 0x530)
                {
                    inSel[(offset - 0x130) / 4] = value;
                }
                else if(offset >= 0x530 && offset < 0x530 + 4 * PinCount)
                {
                    outSel[(offset - 0x530) / 4] = value;
                }
                else
                {
                    other[offset] = value;
                }
                break;
            }
            Refresh();
        }

        private ulong CpuStatus(int enableBit)
        {
            ulong r = 0;
            for(var i = 0; i < PinCount; i++)
            {
                if(((status >> i) & 1) != 0 && (pinCfg[i] & (1u << enableBit)) != 0)
                {
                    r |= 1UL << i;
                }
            }
            return r;
        }

        private void Refresh()
        {
            ulong newLevels = 0;
            for(var i = 0; i < PinCount; i++)
            {
                bool level;
                if(((driven >> i) & 1) != 0)
                {
                    level = external[i];
                }
                else if(i < 34 && ((enable >> i) & 1) != 0)
                {
                    level = ((outReg >> i) & 1) != 0;
                }
                else
                {
                    level = PullUp(i);
                }
                if(level)
                {
                    newLevels |= 1UL << i;
                }
            }
            var changed = newLevels ^ levels;
            var old = levels;
            levels = newLevels;
            for(var i = 0; i < PinCount; i++)
            {
                var level = ((levels >> i) & 1) != 0;
                var type = (pinCfg[i] >> 7) & 7;
                if(((changed >> i) & 1) != 0)
                {
                    if((type == 1 && level) || (type == 2 && !level) || type == 3)
                    {
                        status |= 1UL << i;
                    }
                }
                if((type == 4 && !level) || (type == 5 && level))
                {
                    status |= 1UL << i;
                }
            }
            // drive outputs after the state is consistent, so receivers that read back see the new levels
            for(var i = 0; i < PinCount; i++)
            {
                if(((changed >> i) & 1) == 0)
                {
                    continue;
                }
                var level = ((levels >> i) & 1) != 0;
                if(recorded.TryGetValue(i, out var list))
                {
                    list.Add(machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds);
                }
                Connections[i].Set(level);
                PinChanged?.Invoke(i, level);
            }
            Irq.Set((CpuStatus(13) | CpuStatus(15)) != 0);
            NmiIrq.Set((CpuStatus(14) | CpuStatus(16)) != 0);
        }

        private bool PullUp(int pin)
        {
            if(iomux == null || pin >= IoMuxOffset.Length || IoMuxOffset[pin] == 0)
            {
                return false;
            }
            return (iomux.Get(IoMuxOffset[pin]) & (1u << 8)) != 0;
        }

        private ulong outReg;
        private ulong enable;
        private ulong status;
        private ulong levels;
        private ulong driven;
        private readonly bool[] external = new bool[PinCount];
        private readonly uint[] pinCfg = new uint[PinCount];
        private readonly uint[] inSel = new uint[256];
        private readonly uint[] outSel = new uint[PinCount];
        private readonly Dictionary<long, uint> other = new Dictionary<long, uint>();
        private readonly Dictionary<int, List<double>> recorded = new Dictionary<int, List<double>>();
        private readonly IMachine machine;
        private readonly ESP8266_Registers iomux;

        internal static readonly long[] IoMuxOffset =
        {
            0x44, 0x88, 0x40, 0x84, 0x48, 0x6C, 0x60, 0x64, 0x68, 0x54, 0x58, 0x5C, 0x34, 0x38, 0x30, 0x3C,
            0x4C, 0x50, 0x70, 0x74, 0x78, 0x7C, 0x80, 0x8C, 0x00, 0x24, 0x28, 0x2C, 0x00, 0x00, 0x00, 0x00,
            0x1C, 0x20, 0x14, 0x18, 0x04, 0x08, 0x0C, 0x10,
        };
    }

    /// <summary>SPI controller. With <c>flash</c> set (SPI0/SPI1) it executes the built-in flash commands (READ, PP,
    /// SE, BE, CE, WREN, RDSR, WRSR, RDID ...) and user transactions on the flash chip. Without it (SPI2/HSPI,
    /// SPI3/VSPI) user transactions are exchanged with the attached ISPIPeripheral byte by byte (full duplex when
    /// USER.DOUTDIN is set). Chip select is left to the device (most ESP32 drivers drive CS as a GPIO); set
    /// <c>FinishTransmissionAfterTransaction</c> for devices that need FinishTransmission after every transaction.</summary>
    public class ESP32_SPI : ESP8266_Peripheral, IPeripheralContainer<ISPIPeripheral, NullRegistrationPoint>,
        IRegisterablePeripheral<ESP32_SpiFlash, NullRegistrationPoint>
    {
        /// <param name="flashController">SPI0 shares the flash chip registered at SPI1: pass spi1 here.</param>
        public ESP32_SPI(IMachine machine, ESP32_SPI flashController = null) : base(machine)
        {
            this.flashController = flashController;
            Irq = new GPIO();
            Reset();
        }

        /// <summary>The flash chip on this bus (registered here, or at the controller given as flashController).</summary>
        public ESP32_SpiFlash Flash => ownFlash ?? flashController?.Flash;

        /// <summary>Raised when a flash chip is registered at this controller.</summary>
        public event Action<ESP32_SpiFlash> FlashAttached;

        public void Register(ESP32_SpiFlash peripheral, NullRegistrationPoint registrationPoint)
        {
            if(ownFlash != null)
            {
                throw new RegistrationException("A flash chip is already attached");
            }
            ownFlash = peripheral;
            machine.RegisterAsAChildOf(this, peripheral, registrationPoint);
            FlashAttached?.Invoke(peripheral);
        }

        public void Unregister(ESP32_SpiFlash peripheral)
        {
            ownFlash = null;
            machine.UnregisterAsAChildOf(this, peripheral);
        }

        public GPIO Irq { get; }

        public override long Size => 0x1000;

        public bool FinishTransmissionAfterTransaction { get; set; }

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
            device = null;
            machine.UnregisterAsAChildOf(this, peripheral);
        }

        public override void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[User / 4] = (1u << 4) | (1u << 5);
            Irq.Unset();
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case Cmd: return 0;          // commands complete at once
            case Ext2: return 0;         // host state: idle
            case DateReg: return 0x1604270;
            default:
                return offset < 0x400 ? regs[offset / 4] : 0;
            }
        }

        protected override void Write(long offset, uint value)
        {
            if(offset >= 0x400)
            {
                return;
            }
            if(offset != Cmd)
            {
                regs[offset / 4] = value;
                if(offset == Slave)
                {
                    UpdateIrq();
                }
                return;
            }
            if(Flash != null)
            {
                FlashCommand(value);
            }
            else if((value & UsrBit) != 0)
            {
                UserTransaction();
            }
            regs[Slave / 4] |= 1u << 4;   // TRANS_DONE
            UpdateIrq();
        }

        private void UpdateIrq() => Irq.Set((regs[Slave / 4] & (1u << 4)) != 0 && (regs[Slave / 4] & (1u << 9)) != 0);

        private void FlashCommand(uint cmd)
        {
            var flash = Flash;
            var addr = (long)(regs[Addr / 4] & 0xFFFFFF);
            var len = (int)(regs[Addr / 4] >> 24);
            if((cmd & (1u << 31)) != 0)            // READ
            {
                var n = len != 0 ? len : (int)(regs[MisoDlen / 4] + 8) / 8;
                SetBuffer(0, flash.Execute(0x03, addr, new byte[0], Math.Min(64, n)));
            }
            else if((cmd & (1u << 30)) != 0)       // WREN
            {
                flash.Execute(0x06, 0, new byte[0], 0);
            }
            else if((cmd & (1u << 29)) != 0)       // WRDI
            {
                flash.Execute(0x04, 0, new byte[0], 0);
            }
            else if((cmd & (1u << 28)) != 0)       // RDID
            {
                SetBuffer(0, flash.Execute(0x9F, 0, new byte[0], 3));
            }
            else if((cmd & (1u << 27)) != 0)       // RDSR
            {
                var s = flash.Execute(0x05, 0, new byte[0], 1);
                var s2 = flash.Execute(0x35, 0, new byte[0], 1);
                regs[RdStatus / 4] = (regs[RdStatus / 4] & 0xFFFF0000) | s[0] | ((uint)s2[0] << 8);
            }
            else if((cmd & (1u << 26)) != 0)       // WRSR
            {
                var v = regs[RdStatus / 4];
                flash.Execute(0x01, 0, new[] { (byte)v, (byte)(v >> 8) }, 0);
            }
            else if((cmd & (1u << 25)) != 0)       // PP
            {
                flash.Execute(0x02, addr, GetBuffer(0, Math.Min(64, len)), 0);
            }
            else if((cmd & (1u << 24)) != 0)       // SE
            {
                flash.Execute(0x20, addr, new byte[0], 0);
            }
            else if((cmd & (1u << 23)) != 0)       // BE
            {
                flash.Execute(0xD8, addr, new byte[0], 0);
            }
            else if((cmd & (1u << 22)) != 0)       // CE
            {
                flash.Execute(0xC7, 0, new byte[0], 0);
            }
            else if((cmd & UsrBit) != 0)
            {
                FlashUser();
            }
        }

        private void FlashUser()
        {
            var flash = Flash;
            var user = regs[User / 4];
            var opcode = (user & (1u << 31)) != 0 ? (byte)regs[User2 / 4] : (byte)0;
            long address = 0;
            if((user & (1u << 30)) != 0)
            {
                var bits = (int)(regs[User1 / 4] >> 26) + 1;
                var raw = regs[Addr / 4];
                var value = bits >= 32 ? raw : raw >> (32 - bits);
                address = bits >= 24 ? value >> (bits - 24) : value;
            }
            var mosi = (user & (1u << 27)) != 0 ? GetBuffer(MosiStart(user), (int)(regs[MosiDlen / 4] + 8) / 8) : new byte[0];
            var misoLen = (user & (1u << 28)) != 0 ? (int)(regs[MisoDlen / 4] + 8) / 8 : 0;
            var miso = flash.Execute(opcode, address, mosi, Math.Min(64, misoLen));
            if(misoLen > 0)
            {
                SetBuffer(MisoStart(user), miso);
                if(misoLen <= 4)
                {
                    regs[RdStatus / 4] = miso.Select((b, i) => (uint)b << (8 * i)).Aggregate(0u, (a, b) => a | b);
                }
            }
        }

        private void UserTransaction()
        {
            var user = regs[User / 4];
            if(device == null)
            {
                this.Log(LogLevel.Debug, "Transaction without a device");
                return;
            }
            var mosiLen = (user & (1u << 27)) != 0 ? (int)(regs[MosiDlen / 4] + 8) / 8 : 0;
            var misoLen = (user & (1u << 28)) != 0 ? (int)(regs[MisoDlen / 4] + 8) / 8 : 0;
            var fullDuplex = (user & 1) != 0;
            if((user & (1u << 31)) != 0)
            {
                var bits = (int)(regs[User2 / 4] >> 28) + 1;
                var value = regs[User2 / 4] & 0xFFFF;
                for(var i = (bits + 7) / 8 - 1; i >= 0; i--)
                {
                    device.Transmit((byte)(value >> (8 * i)));
                }
            }
            if((user & (1u << 30)) != 0)
            {
                var bits = (int)(regs[User1 / 4] >> 26) + 1;
                var raw = regs[Addr / 4];
                for(var i = 0; i < (bits + 7) / 8; i++)
                {
                    device.Transmit((byte)(raw >> (24 - 8 * i)));
                }
            }
            var mosi = GetBuffer(MosiStart(user), Math.Min(64, mosiLen));
            if(fullDuplex)
            {
                var n = Math.Min(64, Math.Max(mosiLen, misoLen));
                var rx = new byte[n];
                for(var i = 0; i < n; i++)
                {
                    rx[i] = device.Transmit(i < mosi.Length ? mosi[i] : (byte)0);
                }
                SetBuffer((user & (1u << 24)) != 0 ? 32 : 0, rx);
            }
            else
            {
                foreach(var b in mosi)
                {
                    device.Transmit(b);
                }
                if(misoLen > 0)
                {
                    var rx = new byte[Math.Min(64, misoLen)];
                    for(var i = 0; i < rx.Length; i++)
                    {
                        rx[i] = device.Transmit(0xFF);
                    }
                    SetBuffer(MisoStart(user), rx);
                }
            }
            if(FinishTransmissionAfterTransaction)
            {
                device.FinishTransmission();
            }
        }

        private static int MosiStart(uint user) => (user & (1u << 25)) != 0 ? 32 : 0;

        private static int MisoStart(uint user) => (user & (1u << 24)) != 0 ? 32 : 0;

        private byte[] GetBuffer(int start, int length)
        {
            var r = new byte[length];
            for(var i = 0; i < length && start + i < 64; i++)
            {
                r[i] = (byte)(regs[(W0 + start + i) / 4 & 0xFF] >> (8 * ((start + i) & 3)));
            }
            return r;
        }

        private void SetBuffer(int start, byte[] data)
        {
            for(var i = 0; i < data.Length && start + i < 64; i++)
            {
                var idx = (W0 + start + i) / 4;
                var sh = 8 * ((start + i) & 3);
                regs[idx] = (regs[idx] & ~(0xFFu << sh)) | ((uint)data[i] << sh);
            }
        }

        private ISPIPeripheral device;
        private ESP32_SpiFlash ownFlash;
        private readonly ESP32_SPI flashController;
        private readonly uint[] regs = new uint[0x100];

        private const uint UsrBit = 1u << 18;
        private const long Cmd = 0x00, Addr = 0x04, RdStatus = 0x10, User = 0x1C, User1 = 0x20, User2 = 0x24,
            MosiDlen = 0x28, MisoDlen = 0x2C, Slave = 0x38, W0 = 0x80, Ext2 = 0xF8, DateReg = 0x3FC;
    }

    /// <summary>I2C controller (master mode): commands COMD0..15 (RSTART, WRITE, READ, STOP, END) run when
    /// CTR.TRANS_START is set, against the devices registered at their 7-bit addresses. Completion (and its
    /// interrupts) follows after the bus time of the bytes moved. Register at the DPORT-bus address and at the AHB
    /// alias (0x60013000 / 0x60027000) ESP-IDF uses for the FIFO.</summary>
    public class ESP32_I2C : ESP8266_Peripheral, IPeripheralContainer<II2CPeripheral, NumberRegistrationPoint<int>>
    {
        public ESP32_I2C(IMachine machine) : base(machine)
        {
            Irq = new GPIO();
            Reset();
        }

        public GPIO Irq { get; }

        public override long Size => 0x1000;

        public IEnumerable<NumberRegistrationPoint<int>> GetRegistrationPoints(II2CPeripheral peripheral) =>
            devices.Where(kv => kv.Value == peripheral).Select(kv => new NumberRegistrationPoint<int>(kv.Key));

        public IEnumerable<IRegistered<II2CPeripheral, NumberRegistrationPoint<int>>> Children =>
            devices.Select(kv => Registered.Create(kv.Value, new NumberRegistrationPoint<int>(kv.Key)));

        public void Register(II2CPeripheral peripheral, NumberRegistrationPoint<int> registrationPoint)
        {
            if(devices.ContainsKey(registrationPoint.Address))
            {
                throw new RegistrationException($"Address 0x{registrationPoint.Address:X} is already used");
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
            Array.Clear(regs, 0, regs.Length);
            regs[SclLow / 4] = 0;
            regs[FifoConf / 4] = (0xB << 0) | (4 << 5);
            rx.Clear();
            tx.Clear();
            EndTransaction();
            busy = false;
            Irq.Unset();
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case Sr:
                return (ackRec ? 1u : 0) | (busy ? 1u << 4 : 0) | ((uint)Math.Min(rx.Count, 63) << 8)
                    | ((uint)Math.Min(tx.Count, 63) << 18);
            case Data:
                return rx.Count > 0 ? rx.Dequeue() : 0u;
            case IntSt:
                return regs[IntRaw / 4] & regs[IntEna / 4];
            case DateReg:
                return 0x16042000;
            default:
                return offset < 0x400 ? regs[offset / 4] : 0;
            }
        }

        protected override void Write(long offset, uint value)
        {
            if(offset >= 0x400)
            {
                return;
            }
            switch(offset)
            {
            case Data:
                if(tx.Count < FifoDepth)
                {
                    tx.Enqueue((byte)value);
                }
                return;
            case IntClr:
                regs[IntRaw / 4] &= ~value;
                UpdateIrq();
                return;
            case IntEna:
                regs[offset / 4] = value;
                UpdateIrq();
                return;
            case FifoConf:
                regs[offset / 4] = value & ~((1u << 12) | (1u << 13));
                if((value & (1u << 12)) != 0)
                {
                    rx.Clear();
                }
                if((value & (1u << 13)) != 0)
                {
                    tx.Clear();
                }
                return;
            case Ctr:
                regs[offset / 4] = value & ~(1u << 5);
                if((value & (1u << 5)) != 0)
                {
                    Start();
                }
                return;
            }
            regs[offset / 4] = value;
        }

        private void Start()
        {
            busy = true;
            var bytes = 0;
            var stopped = false;
            var ended = false;
            var nack = false;
            for(var i = 0; i < 16; i++)
            {
                var c = regs[(Comd0 + 4 * i) / 4];
                var op = (c >> 11) & 7;
                var n = (int)(c & 0xFF);
                regs[(Comd0 + 4 * i) / 4] |= 1u << 31;
                if(op == OpRstart)
                {
                    FlushWrites(false);
                    addressPending = true;
                    current = null;
                }
                else if(op == OpWrite)
                {
                    for(var k = 0; k < n; k++)
                    {
                        var b = tx.Count > 0 ? tx.Dequeue() : (byte)0;
                        bytes++;
                        if(addressPending)
                        {
                            addressPending = false;
                            devices.TryGetValue(b >> 1, out current);
                            reading = (b & 1) != 0;
                            ackRec = current == null;
                            if(current == null)
                            {
                                this.Log(LogLevel.Debug, "No device at 0x{0:X2}", b >> 1);
                            }
                        }
                        else if(current != null)
                        {
                            pendingWrite.Add(b);
                        }
                        if(ackRec && (c & (1u << 8)) != 0 && ((c >> 9) & 1) == 0)
                        {
                            nack = true;
                            break;
                        }
                    }
                    if(nack)
                    {
                        break;
                    }
                }
                else if(op == OpRead)
                {
                    FlushWrites(false);
                    var data = current != null && n > 0 ? current.Read(n) : new byte[0];
                    for(var k = 0; k < n; k++)
                    {
                        if(rx.Count < FifoDepth)
                        {
                            rx.Enqueue(k < data.Length ? data[k] : (byte)0xFF);
                        }
                    }
                    bytes += n;
                }
                else if(op == OpStop)
                {
                    FlushWrites(true);
                    stopped = true;
                    break;
                }
                else if(op == OpEnd)
                {
                    ended = true;
                    break;
                }
            }
            var raw = 0u;
            if(nack)
            {
                raw |= AckErr | TransComplete;
                FlushWrites(true);
                stopped = true;
            }
            else if(stopped)
            {
                raw |= TransComplete | MasterTranComp;
            }
            else if(ended)
            {
                raw |= EndDetect | MasterTranComp;
            }
            // bus time: 9 clocks per byte at the configured SCL rate (APB 80 MHz / (low + high) periods)
            var period = Math.Max(100u, (regs[SclLow / 4] & 0x3FFF) + (regs[SclHigh / 4] & 0x3FFF));
            var micros = Math.Max(5.0, (bytes + 1) * 9 * period / 80.0);
            machine.ScheduleAction(TimeInterval.FromMicroseconds((ulong)micros), _ =>
            {
                if(stopped)
                {
                    busy = false;
                }
                regs[IntRaw / 4] |= raw;
                UpdateIrq();
            });
        }

        private void FlushWrites(bool finish)
        {
            if(current != null && pendingWrite.Count > 0)
            {
                current.Write(pendingWrite.ToArray());
            }
            pendingWrite.Clear();
            if(finish)
            {
                current?.FinishTransmission();
                EndTransaction();
            }
        }

        private void EndTransaction()
        {
            current = null;
            addressPending = false;
            pendingWrite.Clear();
        }

        private void UpdateIrq() => Irq.Set((regs[IntRaw / 4] & regs[IntEna / 4]) != 0);

        private bool busy;
        private bool ackRec;
        private bool reading;
        private bool addressPending;
        private II2CPeripheral current;
        private readonly List<byte> pendingWrite = new List<byte>();
        private readonly Queue<byte> rx = new Queue<byte>();
        private readonly Queue<byte> tx = new Queue<byte>();
        private readonly uint[] regs = new uint[0x100];
        private readonly Dictionary<int, II2CPeripheral> devices = new Dictionary<int, II2CPeripheral>();

        private const int FifoDepth = 32;
        private const uint OpRstart = 0, OpWrite = 1, OpRead = 2, OpStop = 3, OpEnd = 4;
        private const uint RxFifoFull = 1u << 0, EndDetect = 1u << 3, MasterTranComp = 1u << 6,
            TransComplete = 1u << 7, AckErr = 1u << 10;
        private const long SclLow = 0x00, Ctr = 0x04, Sr = 0x08, FifoConf = 0x18, Data = 0x1C, IntRaw = 0x20,
            IntClr = 0x24, IntEna = 0x28, IntSt = 0x2C, SclHigh = 0x38, Comd0 = 0x58, DateReg = 0xF8;
    }
}
