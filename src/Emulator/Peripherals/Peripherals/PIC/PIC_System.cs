//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.Timers;

namespace Antmicro.Renode.Peripherals.PIC
{
    // interrupts, reset causes, clock selection, sleep and the watchdog
    public partial class PIC_DataSpace
    {
        /// <summary>The chip is in SLEEP: its main oscillator is off.</summary>
        public bool Sleeping { get; private set; }

        public event Action SleepChanged;

        public ulong WatchdogResets { get; private set; }

        /// <summary>The watchdog's time-out in microseconds, 0 while it is off.</summary>
        public ulong WatchdogPeriod => watchdogTimer.Enabled ? watchdogTimer.Limit : 0;

        public ulong WatchdogAge => watchdogTimer.Enabled ? watchdogTimer.Limit - watchdogTimer.Value : 0;

        /// <summary>Configuration word (PIC18: byte) number <paramref name="index"/>, as programmed; 0 if there is none.</summary>
        public int Configuration(int index)
        {
            if(config == 0)
            {
                return 0;
            }
            return is18 ? machine.SystemBus.ReadByte(config + (ulong)index) : machine.SystemBus.ReadWord(config + 2 * (ulong)index) & 0x3FFF;
        }

        /// <summary>Raises an interrupt flag.</summary>
        public void Raise(PICField flag)
        {
            flag.Value = 1;
            UpdateInterrupts();
        }

        public void Set(PICField flag, bool value)
        {
            flag.Value = value ? 1 : 0;
            UpdateInterrupts();
        }

        public void UpdateInterrupts()
        {
            if(intcon == null)
            {
                return;
            }
            var low = false;
            var high = false;
            var gie = (intcon.Value & 0x80) != 0;
            var peie = (intcon.Value & 0x40) != 0;
            var priorities = is18 && ipen.IsSet;
            foreach(var s in sources)
            {
                var active = s.Flag.Value & s.Enable.Value;
                if(s.Peripheral)
                {
                    for(var bit = 0; active != 0 && bit < 8; bit++)
                    {
                        if((active & 1 << bit) == 0)
                        {
                            continue;
                        }
                        if(priorities && s.Priority != null && (s.Priority.Value & 1 << bit) == 0)
                        {
                            low = true;
                        }
                        else if(priorities)
                        {
                            high = true;
                        }
                        else
                        {
                            low = true;         // without priorities "low" stands for: gated by PEIE
                        }
                    }
                }
                else if((s.Flag.Value & s.FlagMask) != 0 && (s.Enable.Value & s.EnableMask) != 0)
                {
                    if(priorities && s.Priority != null && (s.Priority.Value & s.PriorityMask) == 0)
                    {
                        low = true;
                    }
                    else
                    {
                        high = true;
                    }
                }
            }
            if(priorities)
            {
                var vector = high && gie ? 0x08 : low && gie && peie ? 0x18 : -1;
                CPU.SetInterrupt(vector, 0, high || low);
            }
            else
            {
                var any = high || (low && peie);
                CPU.SetInterrupt(any && gie ? (is18 ? 0x08 : 4) : -1, 0, any);
            }
        }

        /// <summary>Resets the chip; <paramref name="cause"/> is written to the registers after it.</summary>
        public void RequestReset(Action cause)
        {
            resetCause = cause;
            machine.RequestReset();
        }

        private void FindInterrupts()
        {
            intcon = Register("INTCON");
            if(intcon == null)
            {
                return;
            }
            ipen = Field("RCON.IPEN");
            var intcon2 = Register("INTCON2");
            var intcon3 = Register("INTCON3");
            void Add(PICRegister f, int fb, PICRegister e, int eb, PICRegister p = null, int pb = 0) =>
                sources.Add(new Source { Flag = f, FlagMask = 1 << fb, Enable = e, EnableMask = 1 << eb, Priority = p, PriorityMask = 1 << pb });
            if(is18)
            {
                Add(intcon, 0, intcon, 3, intcon2, 0);      // RB change
                Add(intcon, 1, intcon, 4);                  // INT0: always high priority
                Add(intcon, 2, intcon, 5, intcon2, 2);      // Timer 0
                if(intcon3 != null)
                {
                    Add(intcon3, 0, intcon3, 3, intcon3, 6);
                    Add(intcon3, 1, intcon3, 4, intcon3, 7);
                }
            }
            else
            {
                for(var bit = 0; bit < 3; bit++)
                {
                    Add(intcon, bit, intcon, bit + 3);      // pin change, INT, Timer 0
                }
            }
            for(var i = 1; i <= 9; i++)
            {
                var f = Register("PIR" + i) ?? (i == 1 ? Register("PIR") : null);
                var e = Register("PIE" + i) ?? (i == 1 ? Register("PIE") : null);
                if(f != null && e != null)
                {
                    sources.Add(new Source { Flag = f, Enable = e, Priority = Register("IPR" + i), Peripheral = true });
                }
            }
            foreach(var r in sources.SelectMany(s => new[] { s.Flag, s.Enable, s.Priority }).Append(Register("RCON")).Where(r => r != null).Distinct())
            {
                r.Written += (o, n) => UpdateInterrupts();
            }
        }

        private void OnInterruptEntered(int vector)
        {
            intcon.Value &= unchecked((byte)(vector == 0x18 ? ~0x40 : ~0x80));
            UpdateInterrupts();
        }

        private void OnCoreEvent(uint events)
        {
            if((events & 0x200) != 0 && intcon != null)                                     // RETFIE
            {
                intcon.Value |= (byte)(is18 && ipen.IsSet && (intcon.Value & 0x80) != 0 ? 0x40 : 0x80);
                UpdateInterrupts();
            }
            if((events & 0x100) != 0)                                                       // CLRWDT, SLEEP
            {
                RestartWatchdog();
            }
            if((events & 0x2000) != 0)                                                      // SLEEP
            {
                if(is18)
                {
                    rcon.Value = (byte)((rcon.Value & ~0x04) | 0x08);                       // PD = 0, TO = 1
                    if(Field("OSCCON.IDLEN").IsSet)
                    {
                        return;                                                             // idle: the peripherals go on
                    }
                }
                Sleeping = true;
                Clock.Stopped = true;
                UpdateWatchdog();
                SleepChanged?.Invoke();
            }
            else if((events & 0x100) != 0 && is18)
            {
                rcon.Value |= 0x0C;
            }
            if((events & 0x08) != 0 && Sleeping)
            {
                WakeClock();
            }
            if((events & 0x400) != 0)
            {
                RequestReset(() =>
                {
                    if(is18)
                    {
                        rcon.Value &= unchecked((byte)~0x10);                               // RI
                    }
                    Field("PCON.nRI", "PCON0.nRI").Value = 0;
                });
            }
            if((events & 0x1800) != 0)
            {
                var overflow = (events & 0x800) != 0;
                this.Log(LogLevel.Warning, "The hardware stack {0}", overflow ? "is full: a return address was lost" : "is empty: a return without a call");
                if(is18 ? (Configuration(6) & 1) != 0 : core == "enhanced" && (Configuration(1) & 0x200) != 0)      // STVREN
                {
                    var flag = overflow ? Field("STKOVF") : Field("STKUNF");
                    RequestReset(() =>
                    {
                        flag.Value = 1;
                        if(is18)
                        {
                            CPU.Poke(0xFFC, overflow ? 0x80u : 0x40u);
                        }
                    });
                }
            }
        }

        private void WakeClock()
        {
            Sleeping = false;
            Clock.Stopped = false;
            UpdateWatchdog();
            SleepChanged?.Invoke();
        }

        private void OnCoreReset()
        {
            Sleeping = false;
            Clock.Stopped = false;
            LoadPowerOnValues();
            configured = false;
            WasReset?.Invoke();
            resetCause?.Invoke();
            resetCause = null;
            UpdateInterrupts();
            if(config == 0)
            {
                UpdateClock();
            }
        }

        private void InitSystem()
        {
            rcon = Register("RCON") ?? new PICRegister();
            option = Register("OPTION_REG", "OPTION");
            wdtcon = Register("WDTCON");
            osccon = Register("OSCCON");
            foreach(var r in new[] { osccon, Register("OSCTUNE") }.Where(r => r != null))
            {
                r.Written += (o, n) => UpdateClock();
            }
            foreach(var r in new[] { option, wdtcon }.Where(r => r != null))
            {
                r.Written += (o, n) => UpdateWatchdog();
            }
        }

        // once, when the program starts after a reset
        private void ReadConfiguration()
        {
            if(configured)
            {
                return;
            }
            configured = true;
            if(CPU is PIC18 p18 && (Configuration(6) & 0x40) != 0 && Configuration(6) != 0xFF)
            {
                p18.Extended = true;
            }
            if(is18 && (Configuration(5) & 2) == 0)         // PBADEN: port B starts digital
            {
                Field("PCFG").Value = 7;
            }
            UpdateClock();
            UpdateWatchdog();
        }

        private void UpdateClock()
        {
            var f = CrystalFrequency;
            var word = Configuration(0);
            int Bits(int shift, int mask) => osccon == null ? 0 : osccon.Value >> shift & mask;
            switch(oscillator)
            {
            case "12f675":                                  // FOSC2:0 = 100, 101: the internal 4 MHz
                if((word & 6) == 4)
                {
                    f = 4000000;
                }
                break;
            case "10f322":
                if((word & 1) == 0)
                {
                    f = new double[] { 31000, 250000, 500000, 1000000, 2000000, 4000000, 8000000, 16000000 }[Bits(4, 7)];
                }
                break;
            case "12f1822":
                if((Bits(0, 3) & 2) != 0 || (Bits(0, 3) == 0 && ((word & 7) == 4 || word == 0)))
                {
                    var ircf = Bits(3, 15);
                    f = ircf < 2 ? 31000 : ircf == 2 ? 31250 : ircf == 3 ? 31250 : ircf < 8 ? 62500 * (1 << (ircf - 4)) : 125000 * (1 << (ircf - 8));
                    if(ircf == 14 && Bits(0, 3) == 0 && (Bits(7, 1) != 0 || (word != 0 && (Configuration(1) & 0x100) != 0)))
                    {
                        f = 32000000;                       // 8 MHz times the 4x PLL
                    }
                }
                break;
            case "18f4520":
            {
                var fosc = Configuration(1) & 15;
                var pll = Field("OSCTUNE.PLLEN").IsSet;
                if(Bits(1, 1) != 0 || (Bits(0, 3) == 0 && (fosc == 8 || fosc == 9 || Configuration(1) == 0)))
                {
                    var ircf = Bits(4, 7);
                    f = ircf == 0 ? 31250 : 62500 * (1 << ircf);
                    if(pll && ircf >= 6 && Bits(0, 3) == 0)
                    {
                        f *= 4;
                    }
                }
                else if(Bits(0, 3) == 1)
                {
                    f = 32768;                              // the Timer 1 crystal
                }
                else if(fosc == 6)
                {
                    f *= 4;                                 // HSPLL
                }
                break;
            }
            default: break;
            }
            Clock.Frequency = f;
            // the oscillator is stable at once
            foreach(var ready in new[] { "OSCCON.IOFS", "OSCCON.OSTS", "OSCCON.HFIOFS", "OSCCON.LFIOFR", "OSCSTAT.HFIOFR", "OSCSTAT.HFIOFL", "OSCSTAT.HFIOFS", "OSCSTAT.LFIOFR",
                                         "OSCSTAT.MFIOFR", "OSCSTAT.PLLR", "OSCSTAT.OSTS", "FVRCON.FVRRDY" })
            {
                Field(ready).Value = 1;
            }
        }

        private void RestartWatchdog()
        {
            if(watchdogTimer.Enabled)
            {
                watchdogTimer.ResetValue();
            }
        }

        private void UpdateWatchdog()
        {
            var word = Configuration(0);
            bool on;
            ulong period;
            switch(watchdog)
            {
            case "option-bit2": case "option-bit3":         // a bit of the configuration word; prescaler shared with Timer 0
                on = (word & (watchdog == "option-bit2" ? 4 : 8)) != 0;
                period = 18000UL << (option != null && (option.Value & 8) != 0 ? option.Value & 7 : 0);
                break;
            case "wdtcon":                                  // enhanced core, PIC10F322: WDTE1:0 = configuration bits 4:3
            {
                var mode = word == 0 ? 0 : word >> 3 & 3;
                on = mode == 3 || (mode == 2 && !Sleeping) || (mode == 1 && wdtcon != null && (wdtcon.Value & 1) != 0);
                period = 1000UL << (wdtcon == null ? 11 : Math.Min(18, wdtcon.Value >> 1 & 31));
                break;
            }
            case "pic18":                                   // CONFIG2H: WDTEN, WDTPS3:0
            {
                var b = Configuration(3);
                on = (b != 0 && (b & 1) != 0) || (wdtcon != null && (wdtcon.Value & 1) != 0);
                period = 4000UL << (b >> 1 & 15);
                break;
            }
            default: return;
            }
            if(on == watchdogTimer.Enabled && period == watchdogTimer.Limit)
            {
                return;
            }
            watchdogTimer.Enabled = false;
            watchdogTimer.Limit = period;
            watchdogTimer.ResetValue();
            watchdogTimer.Enabled = on;
        }

        private void OnWatchdog()
        {
            if(Sleeping && core != "baseline")
            {
                // wakes the chip, which goes on after SLEEP
                if(is18)
                {
                    rcon.Value &= unchecked((byte)~0x0C);
                }
                else
                {
                    CPU.SetOption(0x10003, 0);
                }
                CPU.RequestWakeUpFromWfi();
                return;
            }
            WatchdogResets++;
            var slept = Sleeping;
            this.Log(LogLevel.Info, "Watchdog time-out after {0} ms: reset", watchdogTimer.Limit / 1000.0);
            WatchdogResetting?.Invoke();
            RequestReset(() =>
            {
                if(is18)
                {
                    rcon.Value &= unchecked((byte)~0x08);
                }
                else
                {
                    CPU.SetOption(0x10004, 0);
                    if(slept)
                    {
                        CPU.SetOption(0x10005, 0);
                    }
                }
                Field("PCON.nRWDT", "PCON0.nRWDT").Value = 0;
            });
        }

        public event Action WatchdogResetting;

        /// <summary>Baseline parts: a pin change ends SLEEP with a reset and sets GPWUF.</summary>
        public void WakeOnPin()
        {
            if(Sleeping && core == "baseline")
            {
                RequestReset(() => CPU.SetOption(0x10005, 0x90));
            }
        }

        // OPTION and TRIS of the baseline parts have no address
        private void WritePseudo(uint offset, byte value)
        {
            byAddress[offset]?.Write(value);
        }

        private class Source
        {
            public PICRegister Flag, Enable, Priority;
            public int FlagMask, EnableMask, PriorityMask;
            public bool Peripheral;
        }

        private readonly List<Source> sources = new List<Source>();
        private readonly LimitTimer watchdogTimer;
        private PICRegister intcon, rcon, option, wdtcon, osccon;
        private PICField ipen = NoField;
        private Action resetCause;
        private bool configured;
    }
}
