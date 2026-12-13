//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.TIC2000
{
    /// <summary>
    /// F2806x system control (0x7010, 0x30 words): clocks, PLL, peripheral clock gates, low-power
    /// modes and the watchdog.
    ///
    /// OSCCLK: INTOSC1 (10 MHz) or, per CLKCTL.OSCCLKSRC2SEL, the external clock
    /// (<c>externalFrequency</c>) or INTOSC2. SYSCLKOUT = OSCCLK x PLLCR.DIV (bypass when 0)
    /// / (4, 4, 2, 1 for PLLSTS.DIVSEL); the PLL locks at once (PLLLOCKS). LSPCLK = SYSCLKOUT
    /// / (2 LOSPCP), or SYSCLKOUT when 0. The CPU rate follows SYSCLKOUT.
    ///
    /// Watchdog: WDCNTR counts INTOSC1/512/prescaler (WDPS); WDKEY 0x55 then 0xAA clears it;
    /// at 256 it resets the device (WDCR.WDFLAG set after the reset) or, with SCSR.WDENINT,
    /// pulses WakeInterrupt (WAKEINT, PIE 1.8). Writing WDCR with WDCHK != 101 resets at once.
    /// WDDIS can change only while SCSR.WDOVERRIDE is 1 (write 1 to clear WDOVERRIDE).
    ///
    /// Low-power modes: IDLE executed by the CPU enters LPMCR0.LPM (IDLE, STANDBY, HALT);
    /// <see cref="PowerMode"/> returns to Run when the CPU wakes. In HALT the watchdog stops.
    /// Most registers are EALLOW-protected. <see cref="FailOscillator"/> simulates a missing
    /// clock (limp mode, NMI flag via the NMI block).
    /// </summary>
    public class C2000_SysCtrl : C2000_Peripheral, IC2000_System, IC2000_ClockFailSource
    {
        public C2000_SysCtrl(IMachine machine, CPU.C2000 cpu = null, ulong internalFrequency = 10000000,
            ulong externalFrequency = 20000000) : base(machine, 0x30)
        {
            this.cpu = cpu;
            intosc = internalFrequency;
            external = externalFrequency;
            WakeInterrupt = new GPIO();
            watchdog = new LimitTimer(machine.ClockSource, 1, this, "wd", limit: 256, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            watchdog.LimitReached += WatchdogExpired;
            if(cpu != null)
            {
                cpu.Idle += () => { var m = (lpmcr0 & 3) == 0 ? C2000_PowerMode.Idle : (lpmcr0 & 3) == 1 ? C2000_PowerMode.Standby : C2000_PowerMode.Halt; SetPower(m); };
                cpu.Woken += () => SetPower(C2000_PowerMode.Run);
            }
            Reset();
        }

        public GPIO WakeInterrupt { get; }

        public ulong SysClk { get; private set; }
        public ulong LspClk => lospcp == 0 ? SysClk : SysClk / (2UL * lospcp);
        public ulong OscClk { get; private set; }
        public event Action ClockChanged;
        public C2000_PowerMode PowerMode { get; private set; }
        public event Action<C2000_PowerMode> PowerChanged;
        public bool TimeBaseSync => Bit(pclkcr[0], 2);
        public event Action TimeBaseSyncChanged;

        /// <summary>Set by the NMI block for clock-fail detection.</summary>
        public event Action ClockFailed;

        public void NmiWatchdogReset()
        {
        }

        public bool ClockEnabled(int register, int bit)
        {
            return register < 0 || register > 3 || Bit(pclkcr[register], bit);
        }

        /// <summary>Simulate a missing oscillator: limp mode (SYSCLKOUT ~ 1-5 MHz), MCLKSTS set, NMI clock fail.</summary>
        public void FailOscillator()
        {
            if(Bit(pllsts, 6))
            {
                return;     // missing-clock detection off
            }
            pllsts |= 1 << 3;   // MCLKSTS
            limp = true;
            Recompute();
            ClockFailed?.Invoke();
        }

        public override void Reset()
        {
            xclk = 0x0001;
            pllsts = 0x0001;
            clkctl = 0x6400;
            plllockprd = 0xFFFF;
            intosc1trim = intosc2trim = 0;
            pclkcr[0] = pclkcr[1] = pclkcr[2] = 0;
            pclkcr[3] = 0x2700;     // GPIO input clock and CPU timers 0-2 on
            lospcp = 2;
            lpmcr0 = 0x00FC;
            pllcr = 0;
            scsr = 0x0001;
            wdcr = (ushort)(wdFlagNext ? 0x0080 : 0x0000);
            wdFlagNext = false;
            wdKeyArmed = false;
            jtagdebug = 0;
            pll2ctl = pll2mult = pll2sts = 0;
            epwmcfg = 0;
            limp = false;
            PowerMode = C2000_PowerMode.Run;
            Recompute();
            UpdateWatchdog();
        }

        protected override ushort Read(int word)
        {
            switch(word)
            {
            case 0x00: return xclk;
            case 0x01: return pllsts;
            case 0x02: return clkctl;
            case 0x03: return plllockprd;
            case 0x04: return intosc1trim;
            case 0x06: return intosc2trim;
            case 0x09: return pclkcr[2];
            case 0x0B: return lospcp;
            case 0x0C: return pclkcr[0];
            case 0x0D: return pclkcr[1];
            case 0x0E: return lpmcr0;
            case 0x10: return pclkcr[3];
            case 0x11: return pllcr;
            case 0x12: return scsr;
            case 0x13:
                SyncTime(machine);
                return (ushort)(watchdog.Value & 0xFF);
            case 0x15: return 0;
            case 0x19: return (ushort)(wdcr & 0x00C7);
            case 0x1A: return jtagdebug;
            case 0x20: return pll2ctl;
            case 0x22: return pll2mult;
            case 0x24: return pll2sts;
            case 0x26: return (ushort)(SysClk / 1000 & 0xFFFF);     // SYSCLK2CNTR (free-running stand-in)
            case 0x2A: return epwmcfg;
            default: return 0;
            }
        }

        protected override void Write(int word, ushort value)
        {
            if(word == 0x15)
            {
                // WDKEY: 0x55 arms, 0xAA clears the counter (not EALLOW protected)
                if(value == 0x55)
                {
                    wdKeyArmed = true;
                }
                else if(value == 0xAA && wdKeyArmed)
                {
                    watchdog.Value = 0;
                    wdKeyArmed = false;
                }
                else
                {
                    wdKeyArmed = false;
                }
                return;
            }
            if(word == 0x19)
            {
                // WDCR: WDCHK must be 101
                if(((value >> 3) & 7) != 5)
                {
                    this.Log(LogLevel.Info, "SysCtrl: WDCR written with WDCHK != 101 (0x{0:X4}): watchdog reset", value);
                    WatchdogReset();
                    return;
                }
                if(Bit(value, 7))
                {
                    wdcr &= 0xFF7F;     // WDFLAG: write 1 to clear
                }
                var dis = Bit(scsr, 0) ? (value & 0x40) : (wdcr & 0x40);
                wdcr = (ushort)((wdcr & 0x80) | dis | (value & 0x07));
                UpdateWatchdog();
                return;
            }
            if(word == 0x12)
            {
                // SCSR: WDOVERRIDE write-1-to-clear, WDENINT; not EALLOW-gated for WDOVERRIDE in practice
                if(!Eallow)
                {
                    return;
                }
                if(Bit(value, 0))
                {
                    scsr &= 0xFFFE;
                }
                scsr = (ushort)((scsr & ~0x0002) | (value & 0x0002));
                return;
            }
            if(!Eallow)
            {
                this.Log(LogLevel.Debug, "SysCtrl: write to 0x{0:X} without EALLOW ignored", 0x7010 + word);
                return;
            }
            switch(word)
            {
            case 0x00: xclk = (ushort)(value & 0x0043); break;
            case 0x01:
                // DIVSEL, MCLKOFF, OSCOFF; MCLKCLR (bit 4) clears limp mode
                if(Bit(value, 4))
                {
                    pllsts &= unchecked((ushort)~(1 << 3));
                    limp = false;
                }
                pllsts = (ushort)((pllsts & ~0x01E4) | (value & 0x01E4));
                Recompute();
                break;
            case 0x02: clkctl = value; Recompute(); UpdateWatchdog(); break;
            case 0x03: plllockprd = value; break;
            case 0x04: intosc1trim = value; break;
            case 0x06: intosc2trim = value; break;
            case 0x09: pclkcr[2] = value; break;
            case 0x0B: lospcp = (ushort)(value & 7); ClockChanged?.Invoke(); break;
            case 0x0C:
            {
                var old = pclkcr[0];
                pclkcr[0] = value;
                if(((old ^ value) & 4) != 0)
                {
                    TimeBaseSyncChanged?.Invoke();
                }
                break;
            }
            case 0x0D: pclkcr[1] = value; break;
            case 0x0E: lpmcr0 = (ushort)(value & 0x80FF); break;
            case 0x10: pclkcr[3] = value; break;
            case 0x11:
                // PLLCR: write only with DIVSEL = 0 (TRM); PLL relocks at once
                pllcr = (ushort)(value & 0x1F);
                pllsts |= 1;
                Recompute();
                break;
            case 0x1A: jtagdebug = value; break;
            case 0x20: pll2ctl = value; break;
            case 0x22: pll2mult = (ushort)(value & 0xF); pll2sts = (ushort)(pll2mult != 0 ? 1 : 0); break;
            case 0x2A: epwmcfg = (ushort)(value & 1); break;
            }
        }

        private void SetPower(C2000_PowerMode m)
        {
            if(PowerMode == m)
            {
                return;
            }
            PowerMode = m;
            UpdateWatchdog();
            PowerChanged?.Invoke(m);
        }

        private void Recompute()
        {
            var src2 = Bit(clkctl, 1) ? intosc : external;
            OscClk = Bit(clkctl, 0) ? src2 : intosc;
            ulong clk;
            if(limp)
            {
                clk = 2500000;
            }
            else
            {
                var div = pllcr == 0 ? 1UL : pllcr;
                var divsel = (pllsts >> 7) & 3;
                clk = OscClk * div / (divsel < 2 ? 4UL : divsel == 2 ? 2UL : 1UL);
            }
            if(clk != SysClk)
            {
                SysClk = clk;
                if(cpu != null)
                {
                    cpu.PerformanceInMips = (uint)Math.Max(1, clk / 1000000);
                }
                ClockChanged?.Invoke();
            }
        }

        private void UpdateWatchdog()
        {
            var ps = wdcr & 7;
            var prescale = ps <= 1 ? 1UL : 1UL << (ps - 1);
            watchdog.Frequency = Math.Max(1, intosc / 512 / prescale);
            var halted = PowerMode == C2000_PowerMode.Halt;
            watchdog.Enabled = !Bit(wdcr, 6) && !halted;
        }

        private void WatchdogExpired()
        {
            if(Bit(scsr, 1))
            {
                scsr |= 4;      // WDINTS
                WakeInterrupt.Blink();
                return;
            }
            WatchdogReset();
        }

        private void WatchdogReset()
        {
            this.Log(LogLevel.Info, "SysCtrl: watchdog reset");
            wdFlagNext = true;
            machine.RequestReset();
        }

        private ushort xclk, pllsts, clkctl, plllockprd, intosc1trim, intosc2trim, lospcp, lpmcr0, pllcr, scsr, wdcr;
        private ushort jtagdebug, pll2ctl, pll2mult, pll2sts, epwmcfg;
        private readonly ushort[] pclkcr = new ushort[4];
        private bool wdKeyArmed, wdFlagNext, limp;
        private readonly ulong intosc, external;
        private readonly CPU.C2000 cpu;
        private readonly LimitTimer watchdog;
    }
}
