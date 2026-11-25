//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>
    /// dsPIC33F system control at 0x0740: RCON, OSCCON, CLKDIV, PLLFBD, OSCTUN, ACLKCON (+0x0A),
    /// BSRAM/SSRAM (+0x10), NVMCON (+0x20), NVMKEY (+0x26), PMD1-PMD3 (+0x30), plus the watchdog,
    /// clock, power state and supply.
    ///
    /// Clock: the FOSCSEL.FNOSC source at reset (FRC 7.37 MHz, FRC+PLL, primary per FOSC.POSCMD at
    /// <c>oscillatorFrequency</c>, primary+PLL, secondary 32.768 kHz, LPRC 32 kHz, FRC/16, FRC/2^FRCDIV).
    /// PLL: Fosc = Fin x (PLLDIV + 2) / ((PLLPRE + 2) x 2 (PLLPOST + 1)) (PLLPOST 00/01/11 = 2/4/8).
    /// Fcy = Fosc / 2; with CLKDIV.DOZEN the CPU runs at Fcy / 2^DOZE (the peripherals at Fcy).
    /// OSCCON.NOSC + OSWEN switch the source when FOSC.FCKSM allows; LOCK reads 1. <c>cpuFrequency</c>
    /// > 0 fixes Fcy. Fail-safe clock monitor (FCKSM = 00): <see cref="FailOscillator"/> switches to
    /// FRC, sets CF and raises the oscillator-fail trap.
    ///
    /// Reset causes in RCON (POR/BOR, SWR, WDTO, EXTR, IOPUWR, TRAPR, SLEEP/IDLE). Watchdog: FWDT.FWDTEN
    /// or RCON.SWDTEN, period = WDTPRE (32/128) x WDTPOST (2^n) / 32 kHz; WINDIS = 0 (windowed): a
    /// CLRWDT in the first 75 % of the period resets. Power-up timer FPOR.FPWRT (0-128 ms).
    /// Brown-out: <see cref="SupplyVoltage"/> below <c>brownOutVoltage</c> (unverified default) holds
    /// the device in reset (BOR).
    ///
    /// NVM (CPU stalls, operations complete at once): the address is the one of the last table
    /// write; NVMOP 0010 with ERASE erases a page of 512 instructions, 0001 programs a row of 64,
    /// 0011 one instruction; the 0x55/0xAA NVMKEY sequence and WREN are required (else WRERR);
    /// CodeGuard GWRP/BWRP/SWRP make writes into protected segments fail. Completion raises IRQ.
    /// PMD1-PMD3 disable modules (bits 0-47 for <see cref="ModuleDisabled"/>).
    /// </summary>
    public class dsPIC33F_SystemControl : dsPIC30_Sfr, IdsPIC_System
    {
        public dsPIC33F_SystemControl(IMachine machine, dsPIC33 cpu, ulong cpuFrequency = 0, ulong oscillatorFrequency = 8000000,
            ulong secondaryFrequency = 32768, ulong configBase = 0xF80000, double supplyVoltage = 3.3,
            double brownOutVoltage = 2.55, uint deviceId = 0, uint revisionId = 0, string segmentSizes = "256,2048,4096")
            : base(machine, 0x36)
        {
            this.cpu = cpu;
            this.configBase = configBase;
            fixedFcy = cpuFrequency;
            primary = oscillatorFrequency;
            secondary = secondaryFrequency;
            supply = supplyVoltage;
            borLevel = brownOutVoltage;
            this.deviceId = deviceId;
            this.revisionId = revisionId;
            segments = Array.ConvertAll(segmentSizes.Split(','), x => ulong.Parse(x.Trim()));
            IRQ = new GPIO();
            watchdog = new LimitTimer(machine.ClockSource, 1000000, this, "watchdog", limit: 1000, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            watchdog.LimitReached += WatchdogTimeout;
            delay = new LimitTimer(machine.ClockSource, 1000000, this, "pwrt", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            delay.LimitReached += () => { var a = afterDelay; afterDelay = null; a?.Invoke(); };
            cpu.ResetRequested += reason =>
            {
                pendingResetFlags = reason == 0 ? RconSwr : reason == 1 ? RconIopuwr : RconTrapr;
                machine.RequestReset();
            };
            cpu.PowerSave += sleep =>
            {
                rcon |= (ushort)(sleep ? RconSleep : RconIdle);
                SetPower(sleep ? dsPIC30_PowerState.Sleep : dsPIC30_PowerState.Idle);
            };
            cpu.Woken += () => SetPower(dsPIC30_PowerState.Run);
            cpu.ClearWatchdog += ClearWatchdog;
            cpu.TableWrite += OnTableWrite;
            pendingResetFlags = RconPor | RconBor;
            SetFcy(cpuFrequency > 0 ? cpuFrequency : (ulong)(Frc / 2));
            machine.StateChanged += (m, args) =>
            {
                if(args.CurrentState == MachineStateChangedEventArgs.State.Started && !started)
                {
                    started = true;
                    WriteDeviceId();
                    ResetClock();
                    ConfigureWatchdog();
                    PowerUpDelay();
                }
            };
            Reset();
        }

        public GPIO IRQ { get; }

        /// <summary>Peripheral clock Fcy in Hz.</summary>
        public ulong CpuFrequency { get; private set; }

        /// <summary>Oscillator frequency Fosc in Hz.</summary>
        public ulong OscillatorFrequency { get; private set; }

        public dsPIC30_PowerState PowerState { get; private set; }

        /// <summary>OSCCON.IOLOCK: peripheral pin select registers are locked.</summary>
        public bool IoLocked => Bit(osccon, 6);

        public event Action<ulong> ClockChanged;
        public event Action<dsPIC30_PowerState> PowerChanged;

        public bool ModuleDisabled(int bit) => bit >= 0 && bit < 48 && (pmd[bit / 16] & (1 << (bit % 16))) != 0;

        public double SupplyVoltage
        {
            get => supply;
            set
            {
                supply = value;
                CheckSupply();
            }
        }

        /// <summary>MCLR: external reset (RCON.EXTR).</summary>
        public void ExternalReset()
        {
            pendingResetFlags = RconExtr;
            machine.RequestReset();
        }

        /// <summary>The primary/secondary oscillator stops (fail-safe clock monitor test).</summary>
        public void FailOscillator()
        {
            var source = (osccon >> 12) & 7;
            if(source == 0 || source == 1 || source == 5 || source >= 6)
            {
                return;                         // FRC/LPRC-based sources do not fail
            }
            if(((fosc >> 6) & 3) == 0)
            {
                osccon = (ushort)((osccon & ~0x7700) | 0x0008);   // COSC = NOSC = FRC, CF
                ApplyClock();
                cpu.RaiseTrap(1);
                this.Log(LogLevel.Info, "Oscillator failed: clock monitor switched to FRC");
            }
            else
            {
                cpu.IsHalted = true;
                failed = true;
                this.Log(LogLevel.Info, "Oscillator failed without the clock monitor: CPU stopped");
            }
        }

        public void RestoreOscillator()
        {
            if(failed && !brownOut)
            {
                cpu.IsHalted = false;
            }
            failed = false;
        }

        public override void Reset()
        {
            rcon = pendingResetFlags;
            pendingResetFlags = 0;
            clkdiv = 0x3040;           // PLLPOST = 01 (N2 = 4), FRCDIV = 0, DOZE = 1:8 (off)
            pllfbd = 0x0030;           // M = 50
            osctun = 0;
            aclkcon = 0;
            bsram = ssram = 0;
            nvmcon = 0;
            unlock = 0;
            Array.Clear(pmd, 0, pmd.Length);
            latches.Clear();
            lastTableAddress = 0;
            SetPower(dsPIC30_PowerState.Run);
            if(started)
            {
                ResetClock();
                ConfigureWatchdog();
            }
        }

        protected override ushort Read(long offset)
        {
            switch(offset)
            {
            case 0x00: return rcon;
            case 0x02: return (ushort)(osccon | 0x0020);       // LOCK
            case 0x04: return clkdiv;
            case 0x06: return pllfbd;
            case 0x08: return osctun;
            case 0x0A: return aclkcon;
            case 0x10: return bsram;
            case 0x12: return ssram;
            case 0x20: return nvmcon;
            case 0x26: return 0;
            case 0x30: case 0x32: case 0x34: return pmd[(offset - 0x30) / 2];
            default: return 0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0x00:
                rcon = Merge(rcon, value, mask);
                ConfigureWatchdog();
                break;
            case 0x02:
            {
                var v = Merge(osccon, value, mask);
                var cosc = (osccon >> 12) & 7;
                var nosc = (v >> 8) & 7;
                if((v & 1) != 0 && ((fosc >> 6) & 3) < 2 && !Bit(osccon, 7))
                {
                    cosc = nosc;                // OSWEN: switch completes at once (CLKLOCK not set)
                }
                osccon = (ushort)((v & 0x07CA & ~1) | (cosc << 12));
                ApplyClock();
                break;
            }
            case 0x04: clkdiv = (ushort)(Merge(clkdiv, value, mask) & 0xFFDF); ApplyClock(); break;
            case 0x06: pllfbd = (ushort)(Merge(pllfbd, value, mask) & 0x01FF); ApplyClock(); break;
            case 0x08: osctun = (ushort)(Merge(osctun, value, mask) & 0x003F); ApplyClock(); break;
            case 0x0A: aclkcon = Merge(aclkcon, value, mask); break;
            case 0x10: bsram = Merge(bsram, value, mask); break;
            case 0x12: ssram = Merge(ssram, value, mask); break;
            case 0x20:
            {
                var old = nvmcon;
                nvmcon = (ushort)((Merge(nvmcon, value, mask) & 0x604F) | (old & 0x8000));
                if((value & mask & 0x8000) != 0 && !Bit(old, 15))
                {
                    StartOperation();
                }
                break;
            }
            case 0x26:
            {
                var key = (byte)((value & mask) >> ((mask & 0xFF) != 0 ? 0 : 8));
                unlock = key == 0x55 ? 1 : (key == 0xAA && unlock == 1 ? 2 : 0);
                break;
            }
            case 0x30: case 0x32: case 0x34:
                pmd[(offset - 0x30) / 2] = Merge(pmd[(offset - 0x30) / 2], value, mask);
                break;
            }
        }

        // ------------------------------------------------------------------ clock

        private void ResetClock()
        {
            foscsel = ReadConfig(3);
            fosc = ReadConfig(4);
            var fnosc = foscsel & 7;
            osccon = (ushort)((fnosc << 12) | (fnosc << 8));
            ApplyClock();
        }

        private void ApplyClock()
        {
            if(fixedFcy > 0)
            {
                OscillatorFrequency = fixedFcy * 2;
                SetFcy(fixedFcy);
                return;
            }
            var frc = Frc * (1.0 + ((osctun & 0x20) != 0 ? (osctun & 0x3F) - 64 : (osctun & 0x3F)) * FrcTuneStep);
            var pllIn = 0.0;
            double f;
            switch((osccon >> 12) & 7)
            {
            case 0: f = frc; break;
            case 1: pllIn = frc; f = Pll(frc); break;
            case 2: f = primary; break;
            case 3: pllIn = primary; f = Pll(primary); break;
            case 4: f = secondary; break;
            case 5: f = Lprc; break;
            case 6: f = frc / 16; break;
            default: f = frc / (1 << ((clkdiv >> 8) & 7)); break;
            }
            OscillatorFrequency = (ulong)f;
            if(pllIn > 0)
            {
                // the PLL input must be 0.8-8 MHz and the VCO 100-200 MHz (data sheet limits)
                var fref = pllIn / ((clkdiv & 0x1F) + 2);
                if(fref < 0.8e6 || fref > 8e6)
                {
                    this.Log(LogLevel.Warning, "PLL input {0:0.###} MHz outside 0.8-8 MHz", fref / 1e6);
                }
            }
            var fcy = f / 2;
            SetFcy((ulong)fcy);
        }

        private double Pll(double fin)
        {
            var n1 = (clkdiv & 0x1F) + 2;
            var m = (pllfbd & 0x1FF) + 2;
            var n2 = new[] { 2, 4, 4, 8 }[(clkdiv >> 6) & 3];
            return fin * m / (n1 * n2);
        }

        private void SetFcy(ulong fcy)
        {
            fcy = Math.Max(1, fcy);
            var changed = fcy != CpuFrequency;
            CpuFrequency = fcy;
            var cpuClock = Bit(clkdiv, 11) ? fcy >> ((clkdiv >> 12) & 7) : fcy;      // DOZE
            var mips = (uint)Math.Max(1, Math.Round(cpuClock / 1e6));
            if(cpu.PerformanceInMips != mips)
            {
                cpu.PerformanceInMips = mips;
            }
            if(changed)
            {
                if(cpuClock % 1000000 != 0)
                {
                    this.Log(LogLevel.Info, "Fcy {0} Hz; the CPU runs at {1} MIPS (Renode rates are whole MIPS)", cpuClock, mips);
                }
                ClockChanged?.Invoke(fcy);
            }
        }

        private void SetPower(dsPIC30_PowerState state)
        {
            if(PowerState == state)
            {
                return;
            }
            PowerState = state;
            PowerChanged?.Invoke(state);
        }

        // ------------------------------------------------------------------ watchdog, supply, delays

        private void ConfigureWatchdog()
        {
            if(!started)
            {
                return;
            }
            var fwdt = ReadConfig(5);
            var enabled = Bit(fwdt, 7) || Bit(rcon, 5);
            var pre = Bit(fwdt, 4) ? 128 : 32;
            var post = 1 << (fwdt & 0xF);
            var periodUs = (ulong)Math.Max(1, pre * post * 1e6 / Lprc);
            watchdog.Enabled = false;
            watchdog.Limit = periodUs;
            watchdog.Value = 0;
            watchdog.Enabled = enabled;
            windowed = !Bit(fwdt, 6);
        }

        private void ClearWatchdog()
        {
            if(windowed && watchdog.Enabled && watchdog.Value < watchdog.Limit * 3 / 4)
            {
                this.Log(LogLevel.Info, "CLRWDT inside the watchdog window: reset");
                pendingResetFlags = RconWdto;
                machine.RequestReset();
                return;
            }
            watchdog.Value = 0;
        }

        private void WatchdogTimeout()
        {
            if(Bit(rcon, 3) || Bit(rcon, 2))
            {
                rcon |= RconWdto;
                cpu.WakeUp();
                return;
            }
            this.Log(LogLevel.Info, "Watchdog timeout: reset");
            pendingResetFlags = RconWdto;
            machine.RequestReset();
        }

        private void PowerUpDelay()
        {
            var ms = new[] { 0, 2, 4, 8, 16, 32, 64, 128 }[ReadConfig(6) & 7];
            if(ms == 0)
            {
                return;
            }
            cpu.IsHalted = true;
            After((ulong)ms * 1000UL, () => cpu.IsHalted = brownOut || failed);
        }

        private void After(ulong microseconds, Action action)
        {
            afterDelay = action;
            delay.Enabled = false;
            delay.Limit = Math.Max(1, microseconds);
            delay.Value = 0;
            delay.Enabled = true;
        }

        private void CheckSupply()
        {
            if(!started)
            {
                return;
            }
            if(supply < borLevel)
            {
                if(!brownOut)
                {
                    brownOut = true;
                    cpu.IsHalted = true;
                    this.Log(LogLevel.Info, "Brown-out: {0} V below {1} V, device held in reset", supply, borLevel);
                }
                return;
            }
            if(brownOut)
            {
                brownOut = false;
                var ms = new[] { 0, 2, 4, 8, 16, 32, 64, 128 }[ReadConfig(6) & 7];
                After(Math.Max(1, (ulong)ms * 1000UL), () =>
                {
                    pendingResetFlags = RconBor;
                    cpu.IsHalted = false;
                    machine.RequestReset();
                });
            }
        }

        private ushort ReadConfig(int index)
        {
            return (ushort)(machine.SystemBus.ReadDoubleWord(dsPIC33.ProgramAddress(configBase + 2 * (ulong)index)) & 0xFFFF);
        }

        private void WriteDeviceId()
        {
            try
            {
                machine.SystemBus.WriteDoubleWord(dsPIC33.ProgramAddress(0xFF0000), deviceId & 0xFFFF);
                machine.SystemBus.WriteDoubleWord(dsPIC33.ProgramAddress(0xFF0002), revisionId & 0xFFFF);
            }
            catch(Exception)
            {
            }
        }

        // ------------------------------------------------------------------ NVM

        private void OnTableWrite(uint address, uint value, int flags)
        {
            var high = (flags & 1) != 0;
            var isByte = (flags & 2) != 0;
            var word = address & ~1u;
            lastTableAddress = word;
            if(!latches.TryGetValue(word, out var latch))
            {
                latch = 0xFFFFFF;
            }
            if(high)
            {
                latch = (latch & 0x00FFFF) | ((value & 0xFF) << 16);
            }
            else if(isByte)
            {
                var shift = (address & 1) != 0 ? 8 : 0;
                latch = (latch & ~(0xFFu << shift)) | ((value & 0xFF) << shift);
            }
            else
            {
                latch = (latch & 0xFF0000) | (value & 0xFFFF);
            }
            latches[word] = latch;
        }

        private void StartOperation()
        {
            if(unlock != 2 || !Bit(nvmcon, 14))
            {
                this.Log(LogLevel.Warning, "NVM: WR without WREN or the unlock sequence");
                nvmcon = (ushort)((nvmcon & ~0x8000) | 0x2000);
                unlock = 0;
                return;
            }
            unlock = 0;
            var op = nvmcon & 0xF;
            var erase = Bit(nvmcon, 6);
            var address = (ulong)lastTableAddress;
            ulong start;
            int words;
            if(erase && op == 2)
            {
                start = address & ~0x3FFUL;      // page: 512 instructions = 0x400 ISA addresses
                words = 512;
            }
            else if(!erase && op == 1)
            {
                start = address & ~0x7FUL;       // row: 64 instructions
                words = 64;
            }
            else if(!erase && op == 3)
            {
                start = address & ~1UL;
                words = 1;
            }
            else
            {
                this.Log(LogLevel.Warning, "NVM: unsupported NVMCON 0x{0:X4}", nvmcon);
                nvmcon &= 0x7FFF;
                return;
            }
            if(WriteProtected(start))
            {
                this.Log(LogLevel.Info, "NVM: segment at 0x{0:X6} is write-protected", start);
                nvmcon = (ushort)((nvmcon & ~0x8000) | 0x2000);
                IRQ.Blink();
                return;
            }
            for(var i = 0; i < words; i++)
            {
                var a = start + 2 * (ulong)i;
                uint value;
                if(erase)
                {
                    value = 0xFFFFFF;
                }
                else if(!latches.TryGetValue((uint)a, out value))
                {
                    continue;
                }
                machine.SystemBus.WriteDoubleWord(dsPIC33.ProgramAddress(a), value & 0xFFFFFF);
            }
            var bus = dsPIC33.ProgramAddress(start);
            cpu.OrderTranslationBlocksInvalidation(new IntPtr((long)bus), new IntPtr((long)(bus + 4 * (ulong)words)));
            latches.Clear();
            nvmcon &= 0x7FFF;
            IRQ.Blink();
        }

        private bool WriteProtected(ulong address)
        {
            const ulong start = 0x200;               // after both vector tables
            var boot = SegmentEnd(ReadConfig(0), start);
            var secure = SegmentEnd(ReadConfig(1), boot);
            if(address < boot)
            {
                return !Bit(ReadConfig(0), 0);
            }
            if(address < secure)
            {
                return !Bit(ReadConfig(1), 0);
            }
            return !Bit(ReadConfig(2), 0);
        }

        private ulong SegmentEnd(ushort fuse, ulong from)
        {
            switch((fuse >> 1) & 7)
            {
            case 0: case 4: return from + 2 * segments[2];
            case 1: case 5: return from + 2 * segments[1];
            case 2: case 6: return from + 2 * segments[0];
            default: return from;
            }
        }

        private ushort rcon, osccon, clkdiv, pllfbd, osctun, aclkcon, bsram, ssram, nvmcon;
        private ushort foscsel = 0xFFFF, fosc = 0xFFFF;
        private ushort pendingResetFlags;
        private int unlock;
        private uint lastTableAddress;
        private bool started, brownOut, failed, windowed;
        private double supply;
        private Action afterDelay;
        private readonly ushort[] pmd = new ushort[3];
        private readonly Dictionary<uint, uint> latches = new Dictionary<uint, uint>();
        private readonly LimitTimer watchdog, delay;
        private readonly dsPIC33 cpu;
        private readonly ulong configBase, fixedFcy, primary, secondary;
        private readonly double borLevel;
        private readonly uint deviceId, revisionId;
        private readonly ulong[] segments;

        private const double Frc = 7370000, Lprc = 32768;
        private const double FrcTuneStep = 0.00375;     // OSCTUN step (nominal; unverified)
        private const ushort RconPor = 1 << 0, RconBor = 1 << 1, RconIdle = 1 << 2, RconSleep = 1 << 3, RconWdto = 1 << 4,
            RconSwr = 1 << 6, RconExtr = 1 << 7, RconIopuwr = 1 << 14, RconTrapr = 1 << 15;
    }
}
