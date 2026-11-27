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
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.Memory;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.ESP8266
{
    /// <summary>Base of the ESP8266 register blocks: 32-bit registers; byte and half-word writes merge into them.</summary>
    public abstract class ESP8266_Peripheral : IDoubleWordPeripheral, IWordPeripheral, IBytePeripheral, IKnownSize
    {
        protected ESP8266_Peripheral(IMachine machine)
        {
            this.machine = machine;
        }

        public virtual long Size => 0x100;

        public abstract void Reset();

        public uint ReadDoubleWord(long offset) => Read(offset & ~3L);

        public void WriteDoubleWord(long offset, uint value) => Write(offset & ~3L, value);

        public byte ReadByte(long offset) => (byte)(Read(offset & ~3L) >> (int)(8 * (offset & 3)));

        public ushort ReadWord(long offset) => (ushort)(Read(offset & ~3L) >> (int)(8 * (offset & 2)));

        public void WriteByte(long offset, byte value)
        {
            var sh = (int)(8 * (offset & 3));
            Write(offset & ~3L, (Peek(offset & ~3L) & ~(0xFFu << sh)) | ((uint)value << sh));
        }

        public void WriteWord(long offset, ushort value)
        {
            var sh = (int)(8 * (offset & 2));
            Write(offset & ~3L, (Peek(offset & ~3L) & ~(0xFFFFu << sh)) | ((uint)value << sh));
        }

        protected abstract uint Read(long offset);
        protected abstract void Write(long offset, uint value);
        protected virtual uint Peek(long offset) => Read(offset);

        protected readonly IMachine machine;
    }

    /// <summary>A block of plain read/write registers (IO_MUX, analog, SLC, WiFi MAC stubs ...), with optional
    /// read-only values and a random-number register.</summary>
    public class ESP8266_Registers : ESP8266_Peripheral
    {
        public ESP8266_Registers(IMachine machine, long size = 0x100) : base(machine)
        {
            this.size = size;
            Reset();
        }

        public override long Size => size;

        /// <summary>Register that reads a new random value each time (WDEV_RAND, -1: none).</summary>
        public long RandomRegister { get; set; } = -1;

        public void SetFixed(long offset, uint value) => fixedValues[offset] = value;

        /// <summary>Register value without side effects (used by other models, e.g. GPIO pull-ups from IO_MUX).</summary>
        public uint Get(long offset) => Peek(offset);

        public override void Reset() => regs.Clear();

        protected override uint Read(long offset)
        {
            if(offset == RandomRegister)
            {
                var random = Random;
                return (uint)random.Next() ^ ((uint)random.Next() << 16);
            }
            if(fixedValues.TryGetValue(offset, out var f))
            {
                return f;
            }
            return regs.TryGetValue(offset, out var v) ? v : 0;
        }

        protected override uint Peek(long offset) => offset == RandomRegister ? 0 : Read(offset);

        protected override void Write(long offset, uint value) => regs[offset] = value;

        private readonly long size;
        private readonly Dictionary<long, uint> regs = new Dictionary<long, uint>();
        private readonly Dictionary<long, uint> fixedValues = new Dictionary<long, uint>();
        // one sequence per machine (seeded from its name), so several emulated chips do not draw the same numbers
        private Random Random => random ?? (random = new Random(8266 ^ StableHash(MachineName)));

        private string MachineName =>
            Antmicro.Renode.Core.EmulationManager.Instance.CurrentEmulation.TryGetMachineName(machine, out var n) ? n : "";

        internal static int StableHash(string text)
        {
            var h = 17;
            foreach(var c in text)
            {
                h = unchecked(h * 31 + c);
            }
            return h;
        }

        private Random random;
    }

    /// <summary>
    /// DPORT (0x3FF00000): NMI_INT_ENABLE (FRC1 to the NMI), EDGE_INT_ENABLE (WDT, FRC1 edge interrupts), cache
    /// control, DPORT_CTL (bit 0 doubles the CPU clock to 160 MHz: CCOUNT and the instruction rate follow),
    /// SPI_INT_STATUS, HOST_INF_SEL, and the eFuse words at 0x50..0x5C (factory MAC and chip ID).
    /// It is also the interrupt glue between the peripherals and the core's interrupt lines:
    /// inputs 0 FRC1 expiry (pulse), 1 UART0, 2 UART1, 3 SPI0, 4 SPI1 (HSPI), 5 I2S/SLC, 6 WDT stage 1 (pulse), 7 GPIO,
    /// 8 FRC2 alarm, 9 WiFi MAC (WDEV); outputs to the core: Wdev (int 0), Slc (1), Spi (2), Gpio (4), Uart (5), Wdt (8),
    /// Frc1 (9), Frc2 (10), Nmi (14). NMI_INT_ENABLE[4:0] = 1 sends the WiFi MAC interrupt to the NMI instead (the
    /// SDK's PWM driver times its edges with the MAC's TSF timer this way).
    /// </summary>
    public class ESP8266_DPORT : ESP8266_Peripheral, IGPIOReceiver
    {
        public ESP8266_DPORT(IMachine machine, Xtensa cpu = null) : base(machine)
        {
            this.cpu = cpu;
            Wdev = new GPIO();
            Slc = new GPIO();
            Spi = new GPIO();
            Gpio = new GPIO();
            Uart = new GPIO();
            Wdt = new GPIO();
            Frc1 = new GPIO();
            Frc2 = new GPIO();
            Nmi = new GPIO();
            // a valid factory eFuse block: MAC 5C:CF:7F:12:34:56 (Espressif OUI), chip ID and CRC as written by the factory
            efuse = new uint[] { 0x56000000, 0x00000000, 0x02003412, 0x00CF7F5C };
            Reset();
        }

        public GPIO Wdev { get; }
        public GPIO Slc { get; }
        public GPIO Spi { get; }
        public GPIO Gpio { get; }
        public GPIO Uart { get; }
        public GPIO Wdt { get; }
        public GPIO Frc1 { get; }
        public GPIO Frc2 { get; }
        public GPIO Nmi { get; }

        /// <summary>CPU clock in Hz (80 or 160 MHz).</summary>
        public ulong CpuHz => (ctl & 1) != 0 ? 160000000UL : 80000000UL;

        /// <summary>The four eFuse words (EFUSE_DATA0..3); writable from the monitor for another MAC.</summary>
        public void SetEfuse(int index, uint value) => efuse[index] = value;

        public override void Reset()
        {
            nmiEnable = edgeEnable = 0;
            cacheCtrl = 0;
            ctl = 0;
            hostInf = 0;
            levels = 0;
            wdevLevel = false;
            regs.Clear();
            ApplyClock();
            Route();
        }

        public void OnGPIO(int number, bool value)
        {
            switch(number)
            {
            case 0: // FRC1 expiry
                if(value)
                {
                    Pulse(Frc1);
                }
                return;
            case 9: // WiFi MAC (level)
                var was = wdevLevel;
                wdevLevel = value;
                Route();
                if(value && !was && (nmiEnable & 0x1F) == 1)
                {
                    Pulse(Nmi);
                }
                return;
            case 6: // WDT stage 1
                if(value && (edgeEnable & 1) != 0)
                {
                    Pulse(Wdt);
                }
                return;
            case 8: // FRC2 alarm
                if(value)
                {
                    Pulse(Frc2);
                }
                return;
            default:
                if(number < 0 || number > 7)
                {
                    return;
                }
                levels = value ? levels | (1u << number) : levels & ~(1u << number);
                Route();
                return;
            }
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x00: return nmiEnable;
            case 0x04: return edgeEnable;
            case 0x0C: return cacheCtrl;
            case 0x14: return ctl;
            case 0x20:
                return ((levels & (1u << 3)) != 0 ? 1u << 4 : 0) | ((levels & (1u << 4)) != 0 ? 1u << 7 : 0)
                    | ((levels & (1u << 5)) != 0 ? 1u << 9 : 0);
            case 0x28: return hostInf;
            case 0x50: case 0x54: case 0x58: case 0x5C:
                return efuse[(offset - 0x50) / 4];
            default:
                return regs.TryGetValue(offset, out var v) ? v : 0;
            }
        }

        protected override void Write(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00:
                nmiEnable = value;
                Route();
                if(wdevLevel && (nmiEnable & 0x1F) == 1)
                {
                    Pulse(Nmi);
                }
                break;
            case 0x04: edgeEnable = value; break;
            case 0x0C: cacheCtrl = value; break;
            case 0x14:
                ctl = value;
                ApplyClock();
                break;
            case 0x28: hostInf = value; break;
            case 0x50: case 0x54: case 0x58: case 0x5C:
                break;
            default:
                regs[offset] = value;
                break;
            }
        }

        private void ApplyClock()
        {
            if(cpu == null)
            {
                return;
            }
            // the core's cycle counter is built at 160 MHz; at 80 MHz it is divided by two
            cpu.CycleCounterDivider = (ctl & 1) != 0 ? 1UL : 2UL;
            cpu.PerformanceInMips = (ctl & 1) != 0 ? 160u : 80u;
        }

        private void Route()
        {
            Uart.Set((levels & 0x6) != 0);
            Spi.Set((levels & 0x18) != 0);
            Slc.Set((levels & 0x20) != 0);
            Gpio.Set((levels & 0x80) != 0);
            Wdev.Set(wdevLevel && (nmiEnable & 0x1F) != 1);
        }

        // Edge interrupts: the core latches the rising edge (INTSET) and software clears it; the line is
        // lowered just before the next edge rather than right after this one, since lowering a CPU input
        // at once would also withdraw the interrupt request before the core has taken it.
        private static void Pulse(GPIO g)
        {
            g.Set(false);
            g.Set(true);
        }

        private readonly Xtensa cpu;
        private readonly uint[] efuse;
        private readonly Dictionary<long, uint> regs = new Dictionary<long, uint>();
        private uint nmiEnable, edgeEnable, cacheCtrl, ctl, hostInf, levels;
        private bool wdevLevel;
    }

    /// <summary>
    /// FRC1 / FRC2 timers (0x60000600). FRC1: 23-bit down-counter from LOAD at 80 MHz / (1, 16, 256) (CTRL[3:2]),
    /// enable CTRL[7], auto-reload CTRL[6]; at zero it raises its interrupt (INT clears it; CTRL[8] reads the
    /// pending flag) and reloads, or rolls over to 0x7FFFFF without auto-reload. FRC2: 32-bit up-counter
    /// (LOAD sets the count) with ALARM: the count reaching ALARM raises its interrupt.
    /// Outputs: Frc1Irq (to DPORT input 0, a pulse), Frc2Irq (to DPORT input 8).
    /// </summary>
    public class ESP8266_Timer : ESP8266_Peripheral
    {
        public ESP8266_Timer(IMachine machine) : base(machine)
        {
            Frc1Irq = new GPIO();
            Frc2Irq = new GPIO();
            frc1 = new LimitTimer(machine.ClockSource, 80000000, this, "frc1", limit: 0x7FFFFF, direction: Direction.Descending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            frc1.LimitReached += Frc1Expired;
            frc2 = new LimitTimer(machine.ClockSource, 80000000, this, "frc2", limit: uint.MaxValue + 1UL, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            frc2.LimitReached += Frc2Wrapped;
            alarm = new LimitTimer(machine.ClockSource, 80000000, this, "frc2alarm", limit: uint.MaxValue + 1UL, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            alarm.LimitReached += Frc2Alarm;
            Reset();
        }

        public GPIO Frc1Irq { get; }
        public GPIO Frc2Irq { get; }

        public override void Reset()
        {
            frc1Load = 0;
            frc1Ctrl = frc2Ctrl = 0;
            frc1Pending = frc2Pending = false;
            frc2Load = frc2Alarm = 0;
            frc2Base = 0;
            frc1.Enabled = false;
            frc1.Value = 0;
            frc1.Limit = 0x7FFFFF;
            frc2.Enabled = false;
            frc2.Value = 0;
            alarm.Enabled = false;
            Frc1Irq.Set(false);
            Frc2Irq.Set(false);
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x00: return frc1Load;
            case 0x04: return frc1.Enabled ? (uint)frc1.Value & 0x7FFFFF : frc1Count;
            case 0x08: return (frc1Ctrl & 0xFF) | (frc1Pending ? 0x100u : 0);
            case 0x20: return frc2Load;
            case 0x24: return Frc2Count;
            case 0x28: return (frc2Ctrl & 0xFF) | (frc2Pending ? 0x100u : 0);
            case 0x30: return frc2Alarm;
            default: return 0;
            }
        }

        protected override void Write(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00:
                frc1Load = value & 0x7FFFFF;
                frc1Count = frc1Load;
                SetFrc1(frc1Load);
                break;
            case 0x08:
                frc1Ctrl = value & 0xFF;
                frc1.Divider = Div(frc1Ctrl);
                frc1.Enabled = (frc1Ctrl & 0x80) != 0 && frc1.Value > 0;
                break;
            case 0x0C:
                if((value & 1) != 0)
                {
                    frc1Pending = false;
                }
                break;
            case 0x20:
                frc2Load = value;
                SetFrc2Count(value);
                break;
            case 0x28:
            {
                var count = Frc2Count;
                frc2Ctrl = value & 0xFF;
                frc2.Divider = Div(frc2Ctrl);
                alarm.Divider = frc2.Divider;
                SetFrc2Count(count);
                break;
            }
            case 0x2C:
                if((value & 1) != 0)
                {
                    frc2Pending = false;
                }
                break;
            case 0x30:
                frc2Alarm = value;
                ArmAlarm();
                break;
            }
        }

        private static uint Div(uint ctrl)
        {
            switch((ctrl >> 2) & 3)
            {
            case 0: return 1;
            case 1: return 16;
            default: return 256;
            }
        }

        private uint Frc2Count => (frc2Ctrl & 0x80) != 0 ? (uint)(frc2Base + frc2.Value) : (uint)frc2Base;

        private void SetFrc1(uint load)
        {
            frc1.Enabled = false;
            frc1.Value = 0;
            frc1.Limit = Math.Max(1u, load);
            frc1.Value = Math.Max(1u, load);
            frc1.Enabled = (frc1Ctrl & 0x80) != 0 && load > 0;
        }

        private void SetFrc2Count(uint count)
        {
            frc2.Enabled = false;
            frc2.Value = 0;
            frc2Base = count;
            frc2.Enabled = (frc2Ctrl & 0x80) != 0;
            ArmAlarm();
        }

        private void ArmAlarm()
        {
            alarm.Enabled = false;
            if((frc2Ctrl & 0x80) == 0)
            {
                return;
            }
            var delta = (ulong)(uint)(frc2Alarm - Frc2Count);
            if(delta == 0)
            {
                delta = uint.MaxValue + 1UL;
            }
            alarm.Value = 0;
            alarm.Limit = delta;
            alarm.Enabled = true;
        }

        private void Frc1Expired()
        {
            frc1Pending = true;
            if((frc1Ctrl & 0x40) == 0)
            {
                // no auto-reload: the counter rolls over and keeps counting
                frc1.Value = 0;
                frc1.Limit = 0x7FFFFF;
                frc1.Value = 0x7FFFFF;
            }
            frc1Count = 0;
            Frc1Irq.Set(true);
            Frc1Irq.Set(false);
        }

        private void Frc2Wrapped()
        {
            frc2Base = (uint)(frc2Base + (uint.MaxValue + 1UL));
        }

        private void Frc2Alarm()
        {
            frc2Pending = true;
            Frc2Irq.Set(true);
            Frc2Irq.Set(false);
        }

        private readonly LimitTimer frc1, frc2, alarm;
        private uint frc1Load, frc1Count, frc1Ctrl, frc2Ctrl, frc2Load, frc2Alarm;
        private uint frc2Base;
        private bool frc1Pending, frc2Pending;
    }

    /// <summary>
    /// Hardware watchdog (0x60000900): CTL (EN bit 0, RSPMOD [2:1], RSTLEN [5:3]), OP (stage-1 timeout 2^n x 0.8 ms),
    /// OP_ND (stage-2), RST (feed with 0x73). Stage 1 raises the WDT interrupt (RSPMOD 0) and stage 2 resets
    /// the chip; with RSPMOD != 0 stage 1 resets at once. Output: Irq (DPORT input 6).
    /// </summary>
    public class ESP8266_WDT : ESP8266_Peripheral
    {
        public ESP8266_WDT(IMachine machine, ESP8266_RTC rtc = null) : base(machine)
        {
            this.rtc = rtc;
            Irq = new GPIO();
            timer = new LimitTimer(machine.ClockSource, 10000, this, "wdt", limit: 1UL << 40, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            timer.LimitReached += Expired;
            Reset();
        }

        public GPIO Irq { get; }

        public override void Reset()
        {
            ctl = 0x3C;
            op = 0xB;
            opNd = 0xB;
            stage = 0;
            timer.Enabled = false;
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x00: return ctl;
            case 0x04: return op;
            case 0x08: return opNd;
            default: return 0;
            }
        }

        protected override void Write(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00:
                var wasOn = (ctl & 1) != 0;
                ctl = value & 0x3F;
                if((ctl & 1) == 0)
                {
                    timer.Enabled = false;
                }
                else if(!wasOn)
                {
                    Start(0);
                }
                break;
            case 0x04: op = value & 0xF; break;
            case 0x08: opNd = value & 0xF; break;
            case 0x14:
                if(value == 0x73 && (ctl & 1) != 0)
                {
                    Start(0);
                }
                break;
            }
        }

        private void Start(int s)
        {
            stage = s;
            timer.Enabled = false;
            timer.Value = 0;
            // 0.8 ms units at 10 kHz: 8 ticks each
            timer.Limit = 8UL << (int)(s == 0 ? op : opNd);
            timer.Enabled = true;
        }

        private void Expired()
        {
            if(stage == 0 && ((ctl >> 1) & 3) == 0)
            {
                Irq.Set(true);
                Irq.Set(false);
                Start(1);
                return;
            }
            this.Log(LogLevel.Info, "Watchdog reset");
            rtc?.ChipReset(4);
        }

        private readonly ESP8266_RTC rtc;
        private readonly LimitTimer timer;
        private uint ctl, op, opNd;
        private int stage;
    }

    /// <summary>
    /// RTC block (0x60000700). 0x00 bit 31 is the software system reset (as rom_software_reboot uses it);
    /// SLP_VAL / SLP_CNT_VAL with the RTC counter at about 150 kHz (deep sleep wakes when it reaches SLP_VAL);
    /// RTC_STATE1 holds the reset cause (1 power-on, 2 external, 3 software, 4 watchdog, 5 deep-sleep wake),
    /// STORE0..3 scratch registers that survive resets, GPIO16 (OUT 0x68, ENABLE 0x74, IN 0x8C, CONF 0x90,
    /// PAD_XPD_DCDC_CONF 0xA0) driving pin 16 of the GPIO block. A chip reset keeps memories and flash.
    /// </summary>
    public class ESP8266_RTC : ESP8266_Peripheral
    {
        public ESP8266_RTC(IMachine machine, ESP8266_GPIO gpio = null) : base(machine)
        {
            this.gpio = gpio;
            counter = new LimitTimer(machine.ClockSource, RtcHz, this, "rtc", limit: uint.MaxValue + 1UL, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, enabled: true, eventEnabled: false);
            wake = new LimitTimer(machine.ClockSource, RtcHz, this, "rtcwake", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            wake.LimitReached += () => regs[0x28] = 1;
            cause = 1;
            Reset();
        }

        public const uint RtcHz = 150000;

        /// <summary>Reset cause the firmware sees after the next reset.</summary>
        public uint ResetCause => cause;

        public override void Reset()
        {
            var keep = store.ToArray();
            regs.Clear();
            for(var i = 0; i < 4; i++)
            {
                store[i] = keep[i];
            }
            wake.Enabled = false;
        }

        /// <summary>Resets the chip like a reset pin or watchdog would: cores and peripherals restart, RAM,
        /// RTC memory and flash keep their contents, RTC_STATE1 reports <paramref name="reason"/>.</summary>
        public void ChipReset(uint reason)
        {
            cause = reason;
            machine.LocalTimeSource.ExecuteInNearestSyncedState(_ =>
            {
                foreach(var p in machine.GetPeripheralsOfType<IPeripheral>().ToList())
                {
                    if(p is IMemory || p is ICPU || p is IBusController || p == this)
                    {
                        continue;
                    }
                    p.Reset();
                }
                Reset();
                foreach(var c in machine.SystemBus.GetCPUs().OfType<TranslationCPU>())
                {
                    c.Reset();
                    c.IsHalted = false;
                    c.Resume();
                }
            });
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x14: return cause;
            case 0x18: return cause == 5 ? 1u : 0u;
            case 0x1C: return (uint)counter.Value;
            case 0x30: case 0x34: case 0x38: case 0x3C:
                return store[(offset - 0x30) / 4];
            case 0x8C: return gpio != null && gpio.PinLevel(16) != 0 ? 1u : 0u;
            default:
                return regs.TryGetValue(offset, out var v) ? v : 0;
            }
        }

        protected override void Write(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00:
                regs[offset] = value & 0x7FFFFFFF;
                if((value & 0x80000000) != 0)
                {
                    ChipReset(3);
                }
                break;
            case 0x08:
                regs[offset] = value;
                // RTC_CTRL bit 20: enter sleep. The CPU keeps running (light sleep is modelled as time passing);
                // when the RTC counter reaches SLP_VAL the wake-up cause register 0x28 reports the timer.
                if((value & (1u << 20)) != 0)
                {
                    regs[0x28] = 0;
                    var now = (uint)counter.Value;
                    var target = regs.TryGetValue(0x04, out var t) ? t : 0;
                    var delta = (uint)(target - now);
                    if(delta == 0 || delta > 0x80000000u)
                    {
                        delta = 1;
                    }
                    wake.Enabled = false;
                    wake.Value = 0;
                    wake.Limit = delta;
                    wake.Enabled = true;
                }
                break;
            case 0x30: case 0x34: case 0x38: case 0x3C:
                store[(offset - 0x30) / 4] = value;
                break;
            case 0x68:
            case 0x74:
            case 0x90:
            case 0xA0:
                regs[offset] = value;
                UpdateGpio16();
                break;
            default:
                regs[offset] = value;
                break;
            }
        }

        private void UpdateGpio16()
        {
            if(gpio == null)
            {
                return;
            }
            var outV = regs.TryGetValue(0x68, out var o) ? o : 0;
            var en = regs.TryGetValue(0x74, out var e) ? e : 0;
            gpio.SetPin16((en & 1) != 0, (outV & 1) != 0);
        }

        private readonly ESP8266_GPIO gpio;
        private readonly LimitTimer counter, wake;
        private readonly Dictionary<long, uint> regs = new Dictionary<long, uint>();
        private readonly uint[] store = new uint[4];
        private uint cause;
    }
}

namespace Antmicro.Renode.Peripherals.ESP8266
{
    /// <summary>
    /// The timer part of the WiFi MAC block (WDEV, 0x3FF20000) that the SDK uses without the radio: the
    /// free-running microsecond counter WDEV_COUNT (0xC00), the TSF0 timer (TIME_LO/HI 0x1004/0x1008, set by writing
    /// TSFSW0_LO/HI 0x1018/0x101C) with its target (TSF0_TIMER_LO/HI 0x109C/0x10A0, enabled by bit 31 of 0x1098),
    /// the interrupt enable (0xC18), status (0xC20) and clear (0xC24) registers with TSF0_REACH (bit 27), and the
    /// random-number register (0xE44). Other offsets are plain storage. The interrupt goes to DPORT input 9, which
    /// sends it to the NMI when NMI_INT_ENABLE selects the WiFi MAC (the SDK PWM driver) or to core interrupt 0.
    /// </summary>
    public class ESP8266_WDEV : ESP8266_Peripheral
    {
        public ESP8266_WDEV(IMachine machine) : base(machine)
        {
            Irq = new GPIO();
            clock = new LimitTimer(machine.ClockSource, 1000000, this, "us", limit: ulong.MaxValue, direction: Direction.Ascending,
                enabled: true, eventEnabled: false);
            target = new LimitTimer(machine.ClockSource, 1000000, this, "tsf0", limit: 1UL << 62, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            target.LimitReached += () =>
            {
                status |= TsfReach;
                Update();
            };
            Reset();
        }

        public override long Size => 0x2000;
        public GPIO Irq { get; }

        public override void Reset()
        {
            regs.Clear();
            status = enable = 0;
            tsfBase = clock.Value;
            tsfOffset = 0;
            target.Enabled = false;
            Irq.Set(false);
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0xC00: return (uint)clock.Value;
            case 0xC18: return enable;
            case 0xC20: return status;
            case 0xE44: return (uint)random.Next() ^ ((uint)random.Next() << 16);
            case 0x1004: return (uint)Tsf;
            case 0x1008: return (uint)(Tsf >> 32);
            default:
                return regs.TryGetValue(offset, out var v) ? v : 0;
            }
        }

        protected override uint Peek(long offset) => offset == 0xE44 ? 0 : Read(offset);

        protected override void Write(long offset, uint value)
        {
            regs[offset] = value;
            switch(offset)
            {
            case 0xC18:
                enable = value;
                Update();
                break;
            case 0xC24:
                status &= ~value;
                Update();
                break;
            case 0x1018:
                SetTsf((Tsf & 0xFFFFFFFF00000000UL) | value);
                break;
            case 0x101C:
                SetTsf((Tsf & 0xFFFFFFFFUL) | ((ulong)value << 32));
                break;
            case 0x1098:
            case 0x109C:
            case 0x10A0:
                Arm();
                break;
            }
        }

        private ulong Tsf => clock.Value - tsfBase + tsfOffset;

        private void SetTsf(ulong value)
        {
            tsfBase = clock.Value;
            tsfOffset = value;
            Arm();
        }

        private void Arm()
        {
            target.Enabled = false;
            var ena = regs.TryGetValue(0x1098, out var e) ? e : 0;
            if((ena & 0x80000000) == 0)
            {
                return;
            }
            var lo = regs.TryGetValue(0x109C, out var l) ? l : 0;
            var hi = regs.TryGetValue(0x10A0, out var h) ? h : 0;
            var t = ((ulong)hi << 32) | lo;
            var now = Tsf;
            if(t <= now)
            {
                status |= TsfReach;
                Update();
                return;
            }
            target.Value = 0;
            target.Limit = t - now;
            target.Enabled = true;
        }

        private void Update()
        {
            Irq.Set((status & enable) != 0);
        }

        private const uint TsfReach = 1u << 27;

        private readonly LimitTimer clock, target;
        private readonly Dictionary<long, uint> regs = new Dictionary<long, uint>();
        private readonly Random random = new Random(8266);
        private uint status, enable;
        private ulong tsfBase, tsfOffset;
    }
}

namespace Antmicro.Renode.Peripherals.ESP8266
{
    /// <summary>
    /// SAR ADC part of the analog block (0x60000D00) as the SDK's PHY library uses it for the TOUT pin: conversions
    /// finish at once (the busy field [26:24] of 0x50 reads 0) and the eight sample registers 0x80..0x9C hold, inverted,
    /// codes that the library's correction (read_sar_dout) turns into 11/12 of 1023 x V / 1.0 V, so that adc_read(),
    /// which scales test_tout() by 12/11, reports 1023 x V / 1.0 V (to about one count). <see cref="Voltage"/> sets the
    /// TOUT voltage (0..1 V). Other offsets are storage.
    /// </summary>
    public class ESP8266_SAR : ESP8266_Peripheral
    {
        public ESP8266_SAR(IMachine machine) : base(machine)
        {
            Reset();
        }

        /// <summary>Voltage on the TOUT (ADC) pin in volts, 0 to 1.</summary>
        public double Voltage { get; set; }

        public override void Reset() => regs.Clear();

        protected override uint Read(long offset)
        {
            if(offset == 0x50)
            {
                return (regs.TryGetValue(offset, out var v) ? v : 0) & ~(7u << 24);
            }
            if(offset >= 0x80 && offset < 0xA0)
            {
                return ~SampleCode() & 0xFFFF;
            }
            return regs.TryGetValue(offset, out var r) ? r : 0;
        }

        protected override void Write(long offset, uint value) => regs[offset] = value;

        // the code x whose correction (x & 0x700) + (max((x & 0xFF) - 21, 0) * 279 >> 8) is twice the 10-bit result:
        // the library sums eight corrected samples and returns (sum + 8) >> 4
        private uint SampleCode()
        {
            var a = (int)Math.Round(Math.Max(0, Math.Min(1.0, Voltage)) * 1023 * 11 / 12);
            var s = 2 * a;
            var best = 0u;
            var bestErr = int.MaxValue;
            for(var x = 0u; x < 0x800; x++)
            {
                var b = (int)(x & 0xFF) - 21;
                var c = (int)(x & 0x700) + ((b < 0 ? 0 : b) * 279 >> 8);
                var err = Math.Abs(c - s);
                if(err < bestErr)
                {
                    best = x;
                    bestErr = err;
                }
            }
            return best;
        }

        private readonly Dictionary<long, uint> regs = new Dictionary<long, uint>();
    }
}
