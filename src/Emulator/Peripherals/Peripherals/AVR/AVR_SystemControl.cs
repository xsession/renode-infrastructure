//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.CPU;

namespace Antmicro.Renode.Peripherals.AVR
{
    /// <summary>
    /// Classic megaAVR system control, reached through <see cref="AVR_RegisterAlias"/>: "SMCR" (sleep mode,
    /// read by the CPU at SLEEP), "MCUSR" (reset flags: PORF after power-on, EXTRF after a machine reset,
    /// WDRF after a watchdog reset), "MCUCR" (PUD disables the pull-ups of the given ports, IVSEL moves the
    /// vectors to <paramref name="bootStart"/>), "WDTCSR" (watchdog: interrupt and/or system reset after
    /// 2K..1024K cycles of the 128 kHz oscillator, change-enable sequence, WDR restarts it), "CLKPR",
    /// "PRR"/"PRR0"/"PRR1", "OSCCAL", "SPMCSR" and the general-purpose registers "GPIOR0".."GPIOR2"; any
    /// other name is a plain storage register (GTCCR, ACSR, XMCRA, ...).
    /// GPIO output 0: watchdog interrupt (connect to the WDT vector, <paramref name="watchdogVector"/>).
    /// </summary>
    public class AVR_SystemControl : IAVRRegisterAliasOwner, IAVRInterruptAcknowledge
    {
        public AVR_SystemControl(IMachine machine, CPU.AVR cpu, long frequency = 16000000, string ports = "portb portc portd",
                                 int watchdogVector = -1, uint bootStart = 0x7000, bool watchdogCcp = false)
        {
            this.watchdogCcp = watchdogCcp;
            this.machine = machine;
            this.cpu = cpu;
            this.frequency = frequency;
            this.portNames = ports.Split(new[] { ' ', ',' }, StringSplitOptions.RemoveEmptyEntries);
            this.hasJtag = Array.IndexOf(portNames, "porta") >= 0 || Array.IndexOf(portNames, "portf") >= 0;
            this.watchdogVector = watchdogVector;
            this.bootStart = bootStart;
            watchdog = new AVR_CycleClock(machine, this, frequency, "wdt");
            IRQ = new GPIO();
            cpu.WatchdogReset += RestartWatchdog;
            mcusr = 0x01;   // PORF
            Reset();
        }

        public GPIO IRQ { get; }

        public void Reset()
        {
            watchdog.Reset();
            smcr = mcucr = spmcsr = clkpr = osccal = 0;
            prr0 = prr1 = 0;
            gpior[0] = gpior[1] = gpior[2] = 0;
            other.Clear();
            mcusr |= nextResetFlags;
            nextResetFlags = 0x02;  // EXTRF: a reset that is not a watchdog reset
            // WDRF set keeps the watchdog enabled (WDE forced)
            wdtcsr = (byte)((mcusr & 0x08) != 0 ? 0x08 : 0x00);
            wdce = false;
            ApplyMcucr();
            RestartWatchdog();
            IRQ.Unset();
        }

        public byte ReadAlias(string register)
        {
            switch(register)
            {
            case "SMCR": return smcr;
            case "MCUSR": return mcusr;
            case "MCUCR": return mcucr;
            case "SPMCSR": return spmcsr;
            case "WDTCSR": return wdtcsr;
            case "CLKPR": return clkpr;
            case "PRR": case "PRR0": return prr0;
            case "PRR1": return prr1;
            case "OSCCAL": return osccal;
            case "GPIOR0": return gpior[0];
            case "GPIOR1": return gpior[1];
            case "GPIOR2": return gpior[2];
            default: return other.TryGetValue(register, out var v) ? v : (byte)0;
            }
        }

        public void WriteAlias(string register, byte value)
        {
            switch(register)
            {
            case "SMCR": smcr = (byte)(value & 0x0F); break;
            case "MCUSR": mcusr &= value; break;   // flags are cleared by writing 0
            case "MCUCR":
                // IVSEL changes only right after IVCE; PUD at once
                if((mcucr & 0x01) != 0 && (value & 0x01) == 0)
                {
                    mcucr = (byte)((mcucr & ~0x02) | (value & 0x02));
                }
                mcucr = (byte)((mcucr & 0x02) | (value & (hasJtag ? 0xB1 : 0x31)));     // BODS (bit 6) needs its own sequence and lasts 3 cycles
                if((value & 0x01) == 0)
                {
                    mcucr &= 0xFE;
                }
                ApplyMcucr();
                break;
            case "SPMCSR": spmcsr = value; break;
            case "WDTCSR": WriteWatchdog(value); break;
            case "CLKPR":
                if((value & 0x80) != 0)
                {
                    clkprChange = true;
                }
                else if(clkprChange)
                {
                    clkpr = (byte)(value & 0x0F);
                    clkprChange = false;
                    if(clkpr != 0)
                    {
                        this.Log(LogLevel.Warning, "system clock prescaler 1/{0} is not modelled (the CPU keeps its clock)", 1 << clkpr);
                    }
                }
                break;
            case "PRR": case "PRR0": prr0 = value; break;
            case "PRR1": prr1 = value; break;
            case "OSCCAL": osccal = value; break;
            case "GPIOR0": gpior[0] = value; break;
            case "GPIOR1": gpior[1] = value; break;
            case "GPIOR2": gpior[2] = value; break;
            case "GTCCR":                           // without TSM the reset bits clear themselves
                other[register] = (byte)((value & 0x80) != 0 ? value & 0x83 : 0);
                foreach(var timer in machine.GetPeripheralsOfType<AVR_Timer>())
                {
                    if((value & (timer.Asynchronous ? 2 : 1)) != 0)
                    {
                        timer.ResetPrescaler((value & 0x80) != 0);
                    }
                    else
                    {
                        timer.ReleasePrescaler();
                    }
                }
                break;
            case "ACSR": other[register] = (byte)(value & 0xCF); break;      // ACI is cleared by writing 1; ACO is read only
            default: other[register] = value; break;   // registers without behaviour (GTCCR, ACSR, XMCRA, ...)
            }
        }

        public void InterruptAcknowledged(int vector)
        {
            if(watchdogVector >= 0 && vector == watchdogVector)
            {
                wdtcsr &= 0x7F;     // WDIF
                if((wdtcsr & 0x08) != 0)
                {
                    wdtcsr &= unchecked((byte)~0x40);   // interrupt and reset mode: WDIE clears, the next timeout resets
                }
                IRQ.Set(false);
            }
        }

        private void ApplyMcucr()
        {
            var pud = (mcucr & 0x10) != 0;
            foreach(var name in portNames)
            {
                if(machine.TryGetByName("sysbus." + name, out AVR_Port port))
                {
                    port.PullUpsDisabled = pud;
                }
            }
            cpu.SetVectorBase((mcucr & 0x02) != 0 ? bootStart : 0);
        }

        private void WriteWatchdog(byte value)
        {
            if((value & 0x80) != 0)
            {
                wdtcsr &= 0x7F;     // WDIF: write 1 to clear
            }
            var protectedBits = (byte)0x2F;     // WDP3, WDE, WDP2:0
            if(wdce || watchdogCcp)
            {
                wdtcsr = (byte)((wdtcsr & 0x80) | (value & 0x6F));
                wdce = false;
            }
            else
            {
                // without the change sequence WDE can only be set and WDP cannot change
                wdtcsr = (byte)((wdtcsr & (0x80 | protectedBits)) | (value & 0x40) | (value & 0x08));
            }
            if((value & 0x18) == 0x18)
            {
                wdce = true;    // WDCE and WDE: the next write within four cycles may change everything
            }
            if((mcusr & 0x08) != 0)
            {
                wdtcsr |= 0x08;     // WDRF forces WDE
            }
            IRQ.Set((wdtcsr & 0xC0) == 0xC0);
            RestartWatchdog();
        }

        private bool WatchdogRunning => (wdtcsr & 0x48) != 0;

        private void RestartWatchdog()
        {
            if(!WatchdogRunning)
            {
                watchdog.Cancel();
                return;
            }
            var wdp = (wdtcsr & 0x07) | ((wdtcsr >> 2) & 0x08);
            var oscCycles = 2048UL << Math.Min(wdp, 9);
            var cycles = (ulong)(oscCycles / 128000.0 * frequency);
            watchdog.Schedule(cycles, OnTimeout);
        }

        private void OnTimeout()
        {
            if((wdtcsr & 0x40) != 0)
            {
                wdtcsr |= 0x80;     // WDIF
                IRQ.Set(true);
                RestartWatchdog();
                return;
            }
            if((wdtcsr & 0x08) != 0)
            {
                this.Log(LogLevel.Info, "watchdog reset");
                nextResetFlags = 0x08;  // WDRF
                machine.RequestReset();
            }
        }

        private readonly IMachine machine;
        private readonly CPU.AVR cpu;
        private readonly long frequency;
        private readonly string[] portNames;
        private readonly bool hasJtag;      // the larger parts: JTD in MCUCR
        private readonly int watchdogVector;
        private readonly uint bootStart;
        private readonly bool watchdogCcp;  // no WDCE: the CCP register unlocks WDTCSR (the key is not checked)
        private readonly AVR_CycleClock watchdog;
        private readonly byte[] gpior = new byte[3];
        private readonly System.Collections.Generic.Dictionary<string, byte> other = new System.Collections.Generic.Dictionary<string, byte>();
        private byte smcr, mcusr, mcucr, spmcsr, wdtcsr, clkpr, osccal, prr0, prr1, nextResetFlags;
        private bool wdce, clkprChange;
    }
}
