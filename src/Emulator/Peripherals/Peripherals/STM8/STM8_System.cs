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

namespace Antmicro.Renode.Peripherals.STM8
{
    /// <summary>
    /// The middle of an STM8S at 0x5050 to 0x50FF: clock controller, external interrupts, reset status, both watchdogs, auto-wakeup
    /// and beeper; with the interrupt controller, whose registers are at <see cref="STM8_ITC"/>.
    /// </summary>
    public class STM8_System : IBytePeripheral, IKnownSize
    {
        /// <param name="crystal">Frequency of the crystal or clock at OSCIN, 0 for none.</param>
        /// <param name="options">The option bytes at 0x4800.</param>
        /// <param name="tli">Pins of the top level interrupt, as the timers' <c>pins</c>.</param>
        public STM8_System(IMachine machine, CPU.STM8 cpu, Memory.ArrayMemory options = null, double crystal = 0, string tli = "", string beeper = "")
        {
            this.machine = machine;
            this.cpu = cpu;
            this.options = options;
            Crystal = crystal;
            tliPins = PinRoute.Parse(tli);
            beepPins = PinRoute.Parse(beeper);
            Master = new CycleClock(machine, this, Hsi / 8, "fMASTER");
            Slow = new CycleClock(machine, this, Lsi, "LSI");
            Master.Changed += () => cpu.CyclesPerSecond = Master.Frequency / (1 << (this[CKDIVR] & 7));
            switched = Slow.NewAlarm("clock-switch", OnSwitched);
            iwdg = Slow.NewAlarm("iwdg", () => Watchdog("IWDG", 2));
            wwdg = new CycleCounter(Master, "wwdg", 64, () => Watchdog("WWDG", 1));
            awu = Slow.NewAlarm("awu", OnAutoWakeup);
            beep = Slow.NewAlarm("beep", OnBeep);
            cpu.InterruptEntered += OnInterrupt;
            cpu.CoreEvent += OnCoreEvent;
            cpu.WasReset += OnReset;
            OnReset();
        }

        public long Size => 0xB0;

        /// <summary>The clock of the peripherals.</summary>
        public CycleClock Master { get; }

        /// <summary>The 128 kHz oscillator.</summary>
        public CycleClock Slow { get; }

        public double Crystal { get; set; }

        public double Frequency => Master.Frequency;

        internal event Action WasReset;

        /// <summary>A peripheral's clock was switched on or off.</summary>
        internal event Action ClockGatesChanged;

        internal STM8_Flash Flash { get; set; }

        private byte this[int address]
        {
            get => registers[address - Base];
            set => registers[address - Base] = value;
        }

        public byte ReadByte(long offset)
        {
            var a = (int)offset + Base;
            switch(a)
            {
            case ICKR: return (byte)((this[a] & 0x2D) | ((this[a] & 1) != 0 ? 2 : 0) | ((this[a] & 8) != 0 ? 0x10 : 0));
            case ECKR: return (byte)((this[a] & 1) | ((this[a] & 1) != 0 && Crystal > 0 ? 2 : 0));
            case WWDG_CR: return (byte)((this[a] & 0x80) | (int)((wwdg.Running ? 0x7F - wwdg.Value : this[a]) & 0x7F));
            case AWU_CSR:
            {
                var v = this[a];
                this[a] &= 0xDF;
                SetLine(1, false);
                return v;
            }
            default:
                if(a < 0x5070 && Flash != null)
                {
                    return Flash.ReadRegister(a);
                }
                return this[a];
            }
        }

        public void WriteByte(long offset, byte value)
        {
            var a = (int)offset + Base;
            if(a < 0x5070)
            {
                Flash?.WriteRegister(a, value);
                return;
            }
            switch(a)
            {
            case EXTI_CR1:
            case EXTI_CR2:
                this[a] = value;
                UpdateInterrupts();
                break;
            case RST_SR: this[a] &= (byte)~value; break;
            case ICKR:
                if(this[CMSR] == 0xE1)
                {
                    value |= 1;
                }
                if(this[CMSR] == 0xD2)
                {
                    value |= 8;
                }
                this[a] = value;
                break;
            case ECKR: this[a] = this[CMSR] == 0xB4 ? (byte)(value | 1) : value; break;
            case CMSR: break;
            case SWR: RequestClock(value); break;
            case SWCR:
                this[a] = (byte)((this[a] & 1) | (value & 6) | (this[a] & value & 8));
                if((value & 2) != 0 && (this[a] & 8) != 0 && (this[a] & 1) != 0)
                {
                    UseClock();
                }
                UpdateClockInterrupt();
                break;
            case CKDIVR: this[a] = (byte)(value & 0x1F); ApplyClock(); break;
            case PCKENR1:
            case PCKENR2:
                this[a] = value;
                ClockGatesChanged?.Invoke();
                break;
            case WWDG_CR:
                // the watchdog cannot be stopped again
                this[a] = (byte)(value | (this[a] & 0x80));
                if(wwdg.Running && 0x7F - (int)wwdg.Value > (this[WWDG_WR] & 0x7F))
                {
                    Watchdog("WWDG (too early)", 1);
                    break;
                }
                if((this[a] & 0x80) != 0)
                {
                    if((value & 0x40) == 0)
                    {
                        Watchdog("WWDG", 1);
                        break;
                    }
                    wwdg.Configure(true, 12288UL << (this[CKDIVR] & 7));
                    wwdg.Set(0x7FUL - (value & 0x7FUL));
                }
                break;
            case IWDG_KR: OnWatchdogKey(value); break;
            case IWDG_PR:
            case IWDG_RLR:
                if(watchdogOpen)
                {
                    this[a] = a == IWDG_PR ? (byte)(value & 7) : value;
                }
                break;
            case AWU_CSR:
                this[a] = (byte)((this[a] & 0x20) | (value & 0x11));
                StartAutoWakeup();
                break;
            case AWU_APR:
            case AWU_TBR:
                this[a] = (byte)(value & (a == AWU_APR ? 0x3F : 0x0F));
                StartAutoWakeup();
                break;
            case BEEP_CSR:
                this[a] = value;
                StartBeep();
                break;
            default: this[a] = value; break;
            }
        }

        public void Reset()
        {
            // the core's reset calls OnReset
        }

        /// <summary>The request of an interrupt source: 0 TLI, 1 AWU, ... as numbered in the data sheet.</summary>
        internal void SetLine(int number, bool active)
        {
            var old = lines;
            lines = active ? lines | 1u << number : lines & ~(1u << number);
            if(old != lines)
            {
                UpdateInterrupts();
            }
        }

        internal bool Clocked(int bit) => ((bit < 8 ? this[PCKENR1] : this[PCKENR2]) & 1 << (bit & 7)) != 0;

        /// <summary>Alternate function option n (OPT2, AFRn).</summary>
        internal bool Remap(int n) => options != null && (options.ReadByte(3) & 1 << n) != 0 && (options.ReadByte(4) & 1 << n) == 0;

        internal void AddPort(STM8_Port port)
        {
            ports[port.Letter - 'A'] = port;
            var letter = port.Letter;
            port.PinChanged += (pin, level) =>
            {
                if(letter <= 'E' && (port.Enabled & 1 << pin) != 0)
                {
                    var mode = Sensitivity(letter - 'A');
                    if(level ? (mode & 1) != 0 : mode != 1)
                    {
                        external |= 1u << (3 + letter - 'A');
                    }
                }
                foreach(var r in tliPins)
                {
                    if(r.Letter == letter && r.Pin == pin && r.Applies(this) && level == ((this[EXTI_CR2] & 4) != 0))
                    {
                        external |= 1;
                    }
                }
                UpdateInterrupts();
            };
            port.EnabledChanged += UpdateInterrupts;
        }

        internal STM8_Port Port(char letter) => letter >= 'A' && letter <= 'I' ? ports[letter - 'A'] : null;

        internal void UpdateInterrupts()
        {
            var active = lines | external;
            // falling edge and low level: requested as long as a pin is low
            for(var p = 0; p < 5; p++)
            {
                if(ports[p] != null && Sensitivity(p) == 0 && (ports[p].Enabled & ~ports[p].Pins) != 0)
                {
                    active |= 1u << (3 + p);
                }
            }
            var best = -1;
            var level = 0;
            for(var n = 0; n < 30 && active != 0; n++)
            {
                if((active & 1u << n) == 0)
                {
                    continue;
                }
                var l = n == 0 ? 4 : new[] { 2, 1, 0, 3 }[Priority[n / 4] >> (2 * (n & 3)) & 3];
                if(l > level)
                {
                    level = l;
                    best = n;
                }
            }
            cpu.SetInterrupt(best < 0 ? -1 : best + 2, (uint)level, best >= 0);
        }

        /// <summary>ITC_SPR1 to 8.</summary>
        internal byte[] Priority { get; } = new byte[8];

        internal byte Configuration { get; set; }

        private int Sensitivity(int port) => port < 4 ? this[EXTI_CR1] >> (2 * port) & 3 : this[EXTI_CR2] & 3;

        private void OnReset()
        {
            Array.Clear(registers, 0, registers.Length);
            this[RST_SR] = resetCause;
            resetCause = 0;
            this[ICKR] = 1;
            this[CMSR] = this[SWR] = 0xE1;
            this[CKDIVR] = 0x18;
            this[PCKENR1] = this[PCKENR2] = 0xFF;
            this[WWDG_CR] = this[WWDG_WR] = 0x7F;
            this[IWDG_RLR] = 0xFF;
            this[AWU_APR] = 0x3F;
            this[BEEP_CSR] = 0x1F;
            for(var i = 0; i < 8; i++)
            {
                Priority[i] = 0xFF;
            }
            Configuration = 0;
            lines = external = 0;
            watchdogOpen = watchdogRuns = false;
            foreach(var a in new[] { switched, iwdg, awu, beep })
            {
                a.Cancel();
            }
            wwdg.Configure(false, 12288);
            wwdg.Set(0);
            Master.Stopped = false;
            ApplyClock();
            cpu.CyclesPerSecond = Master.Frequency / (1 << (this[CKDIVR] & 7));
            WasReset?.Invoke();
            // option bytes: watchdogs that run from the start
            if(options != null)
            {
                var o = options.ReadByte(5);
                if((o & 2) != 0 && (options.ReadByte(6) & 2) == 0)
                {
                    OnWatchdogKey(0xCC);
                }
            }
            UpdateInterrupts();
        }

        private void ApplyClock()
        {
            var div = this[CKDIVR];
            var source = this[CMSR];
            Master.Frequency = source == 0xD2 ? Lsi : source == 0xB4 ? Crystal : Hsi / (1 << (div >> 3 & 3));
            cpu.CyclesPerSecond = Master.Frequency / (1 << (div & 7));
            if(wwdg.Running)
            {
                wwdg.Configure(true, 12288UL << (div & 7));
            }
        }

        private void RequestClock(byte source)
        {
            if(source == this[CMSR] || (source != 0xE1 && source != 0xD2 && source != 0xB4))
            {
                return;
            }
            this[SWR] = source;
            this[SWCR] |= 1;                // busy
            if(source == 0xB4)
            {
                this[ECKR] |= 1;
                if(Crystal <= 0)
                {
                    this.Log(LogLevel.Warning, "The program switches to the crystal, but 'crystal' of this platform is 0");
                    return;
                }
            }
            if(source == 0xD2)
            {
                this[ICKR] |= 8;
            }
            if(source == 0xE1)
            {
                this[ICKR] |= 1;
            }
            // 2048 periods of the crystal; the internal oscillators start in microseconds
            switched.In(source == 0xB4 ? (ulong)Math.Max(1, 2048 * Lsi / Crystal) : 2);
        }

        private void OnSwitched()
        {
            this[SWCR] |= 8;
            if((this[SWCR] & 2) != 0)
            {
                UseClock();
            }
            UpdateClockInterrupt();
        }

        private void UseClock()
        {
            this[CMSR] = this[SWR];
            this[SWCR] &= 0xFE;
            ApplyClock();
        }

        private void UpdateClockInterrupt() => SetLine(2, (this[SWCR] & 0x0C) == 0x0C);

        private void OnWatchdogKey(byte key)
        {
            if(key == 0x55)
            {
                watchdogOpen = true;
                return;
            }
            if(key == 0xCC)
            {
                watchdogRuns = true;
                this[ICKR] |= 8;
            }
            if(key == 0xAA)
            {
                watchdogOpen = false;
            }
            if(watchdogRuns && (key == 0xAA || key == 0xCC))
            {
                iwdg.In(2UL * (4UL << this[IWDG_PR]) * (this[IWDG_RLR] + 1UL));
            }
        }

        private void Watchdog(string name, byte cause)
        {
            this.Log(LogLevel.Info, "{0}: reset", name);
            resetCause = cause;
            machine.RequestReset();
        }

        private void StartAutoWakeup()
        {
            awu.Cancel();
            var rank = this[AWU_TBR];
            if((this[AWU_CSR] & 0x10) != 0 && rank != 0)
            {
                var divider = (ulong)this[AWU_APR] + 2;
                awu.In(divider * (rank < 14 ? 1UL << (rank - 1) : rank == 14 ? 5UL << 11 : 30UL << 11));
            }
        }

        private void OnAutoWakeup()
        {
            this[AWU_CSR] |= 0x20;
            SetLine(1, true);
            StartAutoWakeup();
        }

        private void StartBeep()
        {
            beep.Cancel();
            var v = this[BEEP_CSR];
            if((v & 0x20) == 0)
            {
                beepLevel = false;
                PinRoute.Drive(this, beepPins, "1", false, false, beep);
                return;
            }
            // a period is 8, 4 or 2 times the divider
            beep.In(((ulong)(v & 0x1F) + 2) * (4UL >> Math.Min(2, v >> 6)));
        }

        private void OnBeep()
        {
            beepLevel = !beepLevel;
            PinRoute.Drive(this, beepPins, "1", true, beepLevel, beep);
            StartBeep();
        }

        private void OnInterrupt(int vector)
        {
            var n = vector - 2;
            if(n == 0 || (n >= 3 && n <= 7))
            {
                external &= ~(1u << n);
            }
            UpdateInterrupts();
        }

        private void OnCoreEvent(uint events)
        {
            if((events & 0x200) != 0)               // HALT: only the slow oscillator runs on, if something uses it
            {
                Master.Stopped = true;
            }
            if((events & 8) != 0)
            {
                Master.Stopped = false;
            }
            if((events & 0x800) != 0 && (Configuration & 2) != 0)
            {
                cpu.RequestSleep();                 // CFG_GCR.AL: back to sleep after the interrupt
            }
        }

        private const int Base = 0x5050;
        private const int EXTI_CR1 = 0x50A0, EXTI_CR2 = 0x50A1, RST_SR = 0x50B3, ICKR = 0x50C0, ECKR = 0x50C1, CMSR = 0x50C3, SWR = 0x50C4, SWCR = 0x50C5,
            CKDIVR = 0x50C6, PCKENR1 = 0x50C7, PCKENR2 = 0x50CA, WWDG_CR = 0x50D1, WWDG_WR = 0x50D2, IWDG_KR = 0x50E0, IWDG_PR = 0x50E1,
            IWDG_RLR = 0x50E2, AWU_CSR = 0x50F0, AWU_APR = 0x50F1, AWU_TBR = 0x50F2, BEEP_CSR = 0x50F3;
        private const double Hsi = 16e6, Lsi = 128e3;

        private readonly IMachine machine;
        private readonly CPU.STM8 cpu;
        private readonly Memory.ArrayMemory options;
        private readonly CycleClock.Alarm switched, iwdg, awu, beep;
        private readonly CycleCounter wwdg;
        private readonly STM8_Port[] ports = new STM8_Port[9];
        private readonly List<PinRoute> tliPins, beepPins;
        private readonly byte[] registers = new byte[0xB0];
        private uint lines, external;
        private bool watchdogOpen, watchdogRuns, beepLevel;
        private byte resetCause;
    }

    /// <summary>CFG_GCR and the interrupt priorities, at 0x7F60.</summary>
    public class STM8_ITC : IBytePeripheral, IKnownSize
    {
        public STM8_ITC(STM8_System system)
        {
            this.system = system;
        }

        public long Size => 0x20;

        public byte ReadByte(long offset) => offset == 0 ? system.Configuration : offset >= 0x10 && offset < 0x18 ? system.Priority[offset - 0x10] : (byte)0;

        public void WriteByte(long offset, byte value)
        {
            if(offset == 0)
            {
                system.Configuration = value;
            }
            else if(offset >= 0x10 && offset < 0x18)
            {
                system.Priority[offset - 0x10] = value;
                system.UpdateInterrupts();
            }
        }

        public void Reset()
        {
        }

        private readonly STM8_System system;
    }

    /// <summary>
    /// Where a signal of the chip comes to a pin: "1:C6@0 1N:C3 2:D4!0" - signal 1 at PC6 when option AFR0 is set, 1N at PC3,
    /// 2 at PD4 unless AFR0 is set.
    /// </summary>
    internal class PinRoute
    {
        internal static List<PinRoute> Parse(string text)
        {
            var list = new List<PinRoute>();
            foreach(var item in text.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries))
            {
                var p = item.Split(':');
                var pin = p.Length > 1 ? p[1] : p[0];
                list.Add(new PinRoute
                {
                    Signal = p.Length > 1 ? p[0] : "1",
                    Letter = pin[0],
                    Pin = pin[1] - '0',
                    Option = pin.Length > 3 ? pin[3] - '0' : -1,
                    Inverse = pin.Length > 3 && pin[2] == '!',
                });
            }
            return list;
        }

        internal static void Drive(STM8_System system, List<PinRoute> routes, string signal, bool enabled, bool level, object owner)
        {
            foreach(var r in routes)
            {
                if(r.Signal == signal)
                {
                    system.Port(r.Letter)?.SetOverride(r.Pin, enabled && r.Applies(system), level, owner);
                }
            }
        }

        internal bool Applies(STM8_System system) => Option < 0 || system.Remap(Option) != Inverse;

        internal string Signal { get; private set; }

        internal char Letter { get; private set; }

        internal int Pin { get; private set; }

        private int Option { get; set; }

        private bool Inverse { get; set; }
    }
}
