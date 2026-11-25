//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    public enum dsPIC30_PowerState
    {
        Run,
        Idle,
        Sleep,
    }

    /// <summary>
    /// dsPIC30F system control at 0x0740: RCON, OSCCON, the NVM controller (NVMCON, NVMADR,
    /// NVMADRU, NVMKEY at +0x20) and PMD1/PMD2 (+0x30), plus the watchdog timer, the clock and the
    /// power state.
    ///
    /// Clock: Fcy = Fosc / POST / 4. Fosc follows the FOSC configuration word when the machine
    /// starts: FOS selects primary (FPR: XT/HS/EC/ERC from <c>oscillatorFrequency</c>, with PLL x4/x8/x16;
    /// FRC with PLL), FRC 7.37 MHz, LPRC 512 kHz or the 32.768 kHz secondary oscillator. OSCCON.NOSC +
    /// OSWEN switch the source when FCKSM allows it; POST divides. <c>cpuFrequency</c> > 0 fixes Fcy
    /// instead. Peripherals given <c>system</c> follow <see cref="ClockChanged"/>; the CPU runs at
    /// Fcy rounded to whole MIPS (Renode's CPU rate is an integer).
    ///
    /// Power: PWRSAV #1 enters Idle, #0 Sleep (<see cref="PowerState"/>, RCON.IDLE/SLEEP); the first
    /// instruction or interrupt after wake-up returns to Run.
    ///
    /// Supply (<see cref="SupplyVoltage"/>, volts): below the brown-out level (FBORPOR.BORV 4.5/4.2/2.7/2.0 V,
    /// with BOREN) the device is held in reset (RCON.BOR) and restarts when the supply recovers, after the
    /// power-up timer (FBORPOR.PWRT 0/4/16/64 ms, which also delays the start at power-on). The
    /// low-voltage detect (RCON.LVDEN, LVDL) raises LvdIRQ when the supply falls below the LVDL level
    /// (<c>lvdLevels</c>, LVDL 0000-1110) or, with LVDL = 1111, when LVDIN (AN2 of the <c>LvdInput</c> ADC, polled at 1 kHz) falls below
    /// the 1.24 V band gap; BGST reads 1 while LVDEN is set. MCLR (<see cref="ExternalReset"/>) is ignored
    /// when FBORPOR.MCLREN is clear.
    ///
    /// Fail-safe clock monitor (FCKSM = 00): <see cref="FailOscillator"/> switches to FRC, sets OSCCON.CF and
    /// raises the oscillator-fail trap; without the monitor the CPU clock stops until
    /// <see cref="RestoreOscillator"/>.
    ///
    /// CodeGuard write protection: FGS.GWRP, FBS.BWRP and FSS.SWRP = 0 make NVM writes into the general,
    /// boot or secure segment fail with WRERR (segment ends from BSS/SSS: small/medium/large =
    /// <c>segmentSizes</c> instructions after the vector tables). Read protection (GCP, BSS, SSS) has no
    /// effect on the running firmware and is not modelled.
    ///
    /// Device ID: DEVID (ISA 0xFF0000) = <c>deviceId</c> and DEVREV (0xFF0002) = <c>revisionId</c> are
    /// written into the memory mapped there when the machine starts.
    ///
    /// Reset causes: power-on (POR, BOR), RESET instruction (SWR), illegal opcode (IOPUWR),
    /// trap conflict (TRAPR), watchdog (WDTO); RCON.SLEEP/IDLE after PWRSAV. The watchdog follows
    /// the FWDT configuration word (FWDTEN, FWPSA, FWPSB) read from program space at reset, or
    /// RCON.SWDTEN; nominal period 2 ms times the prescalers.
    ///
    /// NVM: table writes fill the write latches; NVMCON operations 0x41/0x01 (erase/program a
    /// 32-instruction flash row), 0x44/0x45/0x46 (erase EEPROM word/row/all), 0x04/0x05 (write
    /// EEPROM word/row) and 0x08 (configuration word) run after the 0x55/0xAA unlock sequence.
    /// Flash operations complete at once (the CPU stalls on the device); EEPROM operations take
    /// <c>eepromWriteTime</c>. Completion clears WR and raises the NVM interrupt (IRQ).
    /// </summary>
    public class dsPIC30_SystemControl : dsPIC30_Sfr, IdsPIC_System
    {
        public dsPIC30_SystemControl(IMachine machine, dsPIC33 cpu, ulong cpuFrequency = 0, ulong oscillatorFrequency = 7372800,
            ulong secondaryFrequency = 32768, ulong eepromBase = 0x7FFC00, ulong configBase = 0xF80000, double eepromWriteTime = 0.002,
            double supplyVoltage = 5.0, string lvdLevels = "1.92,2.08,2.20,2.40,2.60,2.80,2.98,3.18,3.38,3.55,3.75,3.95,4.15,4.35,4.55",
            uint deviceId = 0x0080, uint revisionId = 0x1003, string segmentSizes = "256,2048,4096")
            : base(machine, 0x34)
        {
            this.deviceId = deviceId;
            this.revisionId = revisionId;
            supply = supplyVoltage;
            lvd = Array.ConvertAll(lvdLevels.Split(','), x => double.Parse(x, System.Globalization.CultureInfo.InvariantCulture));
            segments = Array.ConvertAll(segmentSizes.Split(','), x => ulong.Parse(x.Trim()));
            LvdIRQ = new GPIO();
            lvdPoll = new LimitTimer(machine.ClockSource, 1000, this, "lvdin", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            lvdPoll.LimitReached += CheckSupply;
            delay = new LimitTimer(machine.ClockSource, 1000000, this, "pwrt", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            delay.LimitReached += () =>
            {
                var a = afterDelay;
                afterDelay = null;
                a?.Invoke();
            };
            this.cpu = cpu;
            this.eepromBase = eepromBase;
            this.configBase = configBase;
            fixedFcy = cpuFrequency;
            primary = oscillatorFrequency;
            secondary = secondaryFrequency;
            SetFcy(cpuFrequency > 0 ? cpuFrequency : oscillatorFrequency / 4);
            IRQ = new GPIO();
            watchdog = new LimitTimer(machine.ClockSource, 1000, this, "watchdog", limit: 2, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            watchdog.LimitReached += WatchdogTimeout;
            eepromTimer = new LimitTimer(machine.ClockSource, 1000000, this, "eeprom", limit: (ulong)Math.Max(1, eepromWriteTime * 1e6),
                direction: Direction.Ascending, workMode: WorkMode.OneShot, eventEnabled: true);
            eepromTimer.LimitReached += CompleteOperation;
            cpu.ResetRequested += OnResetRequested;
            cpu.PowerSave += sleep =>
            {
                rcon |= (ushort)(sleep ? RconSleep : RconIdle);
                SetPower(sleep ? dsPIC30_PowerState.Sleep : dsPIC30_PowerState.Idle);
            };
            cpu.Woken += () => SetPower(dsPIC30_PowerState.Run);
            cpu.ClearWatchdog += () => watchdog.Value = 0;
            cpu.TableWrite += OnTableWrite;
            pendingResetFlags = RconPor | RconBor;
            // the configuration words are loaded with the firmware, after the platform is built
            machine.StateChanged += (m, args) =>
            {
                if(args.CurrentState == MachineStateChangedEventArgs.State.Started && !started)
                {
                    started = true;
                    WriteDeviceId();
                    ConfigureClock();
                    ConfigureWatchdog();
                    PowerUpDelay();
                }
            };
            Reset();
        }

        /// <summary>Instruction clock Fcy in Hz.</summary>
        public ulong CpuFrequency { get; private set; }

        /// <summary>Oscillator frequency Fosc (before POST and the /4) in Hz.</summary>
        public ulong OscillatorFrequency { get; private set; }

        public dsPIC30_PowerState PowerState { get; private set; }

        public event Action<ulong> ClockChanged;
        public event Action<dsPIC30_PowerState> PowerChanged;

        /// <summary>PMD bit `bit` (0-15 PMD1, 16-31 PMD2) is set: the module is disabled.</summary>
        public bool ModuleDisabled(int bit) => bit < 16 ? (pmd1 & (1 << bit)) != 0 : (pmd2 & (1 << (bit - 16))) != 0;

        /// <summary>MCLR: external reset (RCON.EXTR), unless FBORPOR.MCLREN is clear.</summary>
        public void ExternalReset()
        {
            if(started && !Bit(ReadConfig(2), 15))
            {
                this.Log(LogLevel.Info, "MCLR is disabled (FBORPOR.MCLREN = 0)");
                return;
            }
            pendingResetFlags = RconExtr;
            machine.RequestReset();
        }

        public GPIO IRQ { get; }
        public GPIO LvdIRQ { get; }

        /// <summary>The ADC whose AN2 is LVDIN (LVDL = 1111); a property because the ADC references this model.</summary>
        public dsPIC30_ADC12 LvdInput { get; set; }

        /// <summary>Supply voltage VDD in volts (brown-out and low-voltage detect).</summary>
        public double SupplyVoltage
        {
            get => supply;
            set
            {
                supply = value;
                CheckSupply();
            }
        }

        /// <summary>The primary oscillator stops (fail-safe clock monitor test).</summary>
        public void FailOscillator()
        {
            oscillatorFailed = true;
            var source = (osccon >> 12) & 3;
            if(source == 1 || source == 2)
            {
                return;                     // internal oscillators do not fail
            }
            if(((fosc >> 14) & 3) == 0)
            {
                // monitor on: switch to FRC, CF, oscillator-fail trap
                osccon = (ushort)((osccon & ~0x3300) | (1 << 12) | (1 << 8) | 0x0008);
                ConfigureClock();
                cpu.RaiseTrap(1);
                this.Log(LogLevel.Info, "Oscillator failed: clock monitor switched to FRC");
            }
            else
            {
                cpu.IsHalted = true;        // no clock: the device stops
                this.Log(LogLevel.Info, "Oscillator failed without the clock monitor: CPU stopped");
            }
        }

        public void RestoreOscillator()
        {
            oscillatorFailed = false;
            if(cpu.IsHalted && !brownOut)
            {
                cpu.IsHalted = false;
            }
        }

        public override void Reset()
        {
            rcon = pendingResetFlags;
            pendingResetFlags = 0;
            SetPower(dsPIC30_PowerState.Run);
            osccon = (ushort)(((fosc >> 8 & 3) << 12) | ((fosc >> 8 & 3) << 8) | 0x0020);
            if(started)
            {
                ConfigureClock();
            }
            nvmcon = 0; nvmadr = 0; nvmadru = 0; unlock = 0;
            pmd1 = 0; pmd2 = 0;
            latches.Clear();
            eepromTimer.Enabled = false;
            pendingOperation = null;
            IRQ.Unset();
            ConfigureWatchdog();
        }

        protected override ushort Read(long offset)
        {
            switch(offset)
            {
            case 0x00: return (ushort)(Bit(rcon, 12) ? rcon | 0x2000 : rcon & ~0x2000);   // BGST
            case 0x02: return osccon;
            case 0x20: return nvmcon;
            case 0x22: return nvmadr;
            case 0x24: return nvmadru;
            case 0x26: return 0;
            case 0x30: return pmd1;
            case 0x32: return pmd2;
            default: return 0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0x00:
                rcon = (ushort)(Merge(rcon, value, mask) & ~0x2000);
                ConfigureWatchdog();
                lvdBelow = false;
                CheckSupply();
                break;
            case 0x02:
            {
                // COSC read-only; OSWEN starts a switch to NOSC (if FCKSM allows), done at once; PLL locked
                var v = Merge(osccon, value, mask);
                var nosc = (v >> 8) & 3;
                var cosc = (osccon >> 12) & 3;
                if((v & 1) != 0 && ((fosc >> 14) & 3) < 2)
                {
                    cosc = nosc;
                }
                osccon = (ushort)((v & 0x0FCA & ~1) | (cosc << 12) | 0x0020);
                ConfigureClock();
                break;
            }
            case 0x20:
            {
                var old = nvmcon;
                nvmcon = (ushort)(Merge(nvmcon, value, mask) & 0xE17F | (old & 0x8000));
                if(Bit(value, 15) && (mask & 0x8000) != 0 && !Bit(old, 15))
                {
                    StartOperation();
                }
                break;
            }
            case 0x22: nvmadr = Merge(nvmadr, value, mask); break;
            case 0x24: nvmadru = (ushort)(Merge(nvmadru, value, mask) & 0xFF); break;
            case 0x26:
            {
                var key = (byte)((value & mask) >> ((mask & 0xFF) != 0 ? 0 : 8));
                unlock = key == 0x55 ? 1 : (key == 0xAA && unlock == 1 ? 2 : 0);
                break;
            }
            case 0x30: pmd1 = Merge(pmd1, value, mask); break;
            case 0x32: pmd2 = Merge(pmd2, value, mask); break;
            }
        }

        private void ConfigureClock()
        {
            if(started)
            {
                fosc = ReadConfig(0);
            }
            if(fixedFcy > 0)
            {
                OscillatorFrequency = fixedFcy * 4;
                SetFcy(fixedFcy);
                return;
            }
            var source = (osccon >> 12) & 3;
            ulong f;
            switch(source)
            {
            case 0: f = secondary; break;
            case 1: f = Frc; break;
            case 2: f = Lprc; break;
            default:
            {
                var fpr = fosc & 0xF;
                var pll = new ulong[] { 1, 4, 1, 16, 1, 4, 8, 16, 1, 1, 8, 1, 1, 4, 8, 16 }[fpr];
                var frc = fpr == 1 || fpr == 3 || fpr == 0xA;
                f = (frc ? Frc : primary) * pll;
                break;
            }
            }
            var post = new ulong[] { 1, 4, 16, 64 }[(osccon >> 6) & 3];
            OscillatorFrequency = f;
            SetFcy(f / post / 4);
        }

        private void SetFcy(ulong fcy)
        {
            fcy = Math.Max(1, fcy);
            var changed = fcy != CpuFrequency;
            CpuFrequency = fcy;
            var mips = (uint)Math.Max(1, Math.Round(fcy / 1e6));
            if(cpu.PerformanceInMips != mips)
            {
                cpu.PerformanceInMips = mips;
            }
            if(changed)
            {
                if(fcy % 1000000 != 0)
                {
                    this.Log(LogLevel.Info, "Fcy {0} Hz; the CPU runs at {1} MIPS (Renode rates are whole MIPS), peripherals at Fcy", fcy, mips);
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

        private void OnResetRequested(int reason)
        {
            pendingResetFlags = reason == 0 ? RconSwr : reason == 1 ? RconIopuwr : RconTrapr;
            machine.RequestReset();
        }

        private void ConfigureWatchdog()
        {
            if(!started)
            {
                return;
            }
            var fwdt = ReadConfig(1);      // FWDT at ISA 0xF80002
            var enabled = Bit(fwdt, 15) || Bit(rcon, 5);
            var psa = new[] { 1, 8, 64, 512 }[(fwdt >> 4) & 3];
            var psb = (fwdt & 0xF) + 1;
            var periodMs = 2.0 * psa * psb;
            watchdog.Enabled = false;
            watchdog.Frequency = 1000;
            watchdog.Limit = (ulong)Math.Max(1, periodMs);
            watchdog.Value = 0;
            watchdog.Enabled = enabled;
        }

        private void WatchdogTimeout()
        {
            if(Bit(rcon, 3) || Bit(rcon, 2))
            {
                // a watchdog timeout wakes the device from Sleep/Idle instead of resetting it
                rcon |= RconWdto;
                cpu.WakeUp();
                return;
            }
            this.Log(LogLevel.Info, "Watchdog timeout: reset");
            pendingResetFlags = RconWdto;
            machine.RequestReset();
        }

        private ushort ReadConfig(int index)
        {
            return (ushort)machine.SystemBus.ReadDoubleWord(dsPIC33.ProgramAddress(configBase + 2 * (ulong)index));
        }

        private void OnTableWrite(uint address, uint value, int flags)
        {
            var high = (flags & 1) != 0;
            var isByte = (flags & 2) != 0;
            var word = address & ~1u;
            latches.TryGetValue(word, out var latch);
            if(!latches.ContainsKey(word))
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

        // CodeGuard: is this ISA address in a write-protected segment?
        private bool WriteProtected(ulong address)
        {
            if(address >= eepromBase)
            {
                return false;
            }
            const ulong start = 0x100;               // after the vector tables
            var boot = SegmentEnd(ReadConfig(3), start);
            var secure = SegmentEnd(ReadConfig(4), boot);
            if(address < boot)
            {
                return !Bit(ReadConfig(3), 0);
            }
            if(address < secure)
            {
                return !Bit(ReadConfig(4), 0);
            }
            return !Bit(ReadConfig(5), 0);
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

        private void PowerUpDelay()
        {
            var ms = new[] { 0, 4, 16, 64 }[ReadConfig(2) & 3];
            if(ms == 0)
            {
                return;
            }
            cpu.IsHalted = true;
            After((ulong)ms * 1000UL, () => cpu.IsHalted = brownOut || oscillatorFailed && ((fosc >> 14) & 3) != 0);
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
            var fbor = ReadConfig(2);
            var borLevel = new[] { 4.5, 4.2, 2.7, 2.0 }[(fbor >> 4) & 3];
            if(Bit(fbor, 7) && supply < borLevel)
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
                var ms = new[] { 0, 4, 16, 64 }[fbor & 3];
                After(Math.Max(1UL, (ulong)ms * 1000UL), () =>
                {
                    pendingResetFlags = RconBor;
                    cpu.IsHalted = false;
                    machine.RequestReset();
                });
                return;
            }
            // low-voltage detect
            var level = (rcon >> 8) & 0xF;
            lvdPoll.Enabled = Bit(rcon, 12) && level == 0xF;       // the external input is polled at 1 kHz
            if(!Bit(rcon, 12))
            {
                lvdBelow = false;
                return;
            }
            bool below;
            if(level == 0xF)
            {
                below = LvdInput != null && LvdInput.ChannelVoltage(2) < 1.24;
            }
            else
            {
                below = supply < lvd[Math.Min(level, lvd.Length - 1)];
            }
            if(below && !lvdBelow)
            {
                LvdIRQ.Blink();
            }
            lvdBelow = below;
        }

        private void StartOperation()
        {
            if(unlock != 2 || !Bit(nvmcon, 14))
            {
                this.Log(LogLevel.Warning, "NVM: WR without WREN or unlock sequence");
                nvmcon = (ushort)((nvmcon & ~0x8000) | 0x2000);
                unlock = 0;
                return;
            }
            unlock = 0;
            nvmcon |= 0x8000;
            var address = ((ulong)nvmadru << 16) | nvmadr;
            var op = nvmcon & 0x7F;
            if((op == 0x41 || op == 0x01) && WriteProtected(address))
            {
                this.Log(LogLevel.Info, "NVM: segment at 0x{0:X6} is write-protected", address);
                nvmcon = (ushort)((nvmcon & ~0x8000) | 0x2000);
                IRQ.Blink();
                return;
            }
            Action action;
            var eeprom = false;
            switch(op)
            {
            case 0x41: action = () => Fill(address & ~0x3FUL, 32, 0xFFFFFF); break;
            case 0x01: action = () => ProgramLatches(address & ~0x3FUL, 32); break;
            case 0x44: action = () => Fill(address & ~1UL, 1, 0xFFFF); eeprom = true; break;
            case 0x45: action = () => Fill(address & ~0x1FUL, 16, 0xFFFF); eeprom = true; break;
            case 0x46: action = () => Fill(eepromBase, 512, 0xFFFF); eeprom = true; break;
            case 0x04: action = () => ProgramLatches(address & ~1UL, 1); eeprom = true; break;
            case 0x05: action = () => ProgramLatches(address & ~0x1FUL, 16); eeprom = true; break;
            case 0x08: action = () => ProgramLatches(address & ~1UL, 1); break;
            default:
                this.Log(LogLevel.Warning, "NVM: unsupported operation 0x{0:X2}", op);
                action = () => { };
                break;
            }
            if(eeprom)
            {
                pendingOperation = action;
                eepromTimer.Value = 0;
                eepromTimer.Enabled = true;
            }
            else
            {
                action();
                CompleteOperation();
            }
        }

        private void CompleteOperation()
        {
            pendingOperation?.Invoke();
            pendingOperation = null;
            latches.Clear();
            nvmcon &= 0x7FFF;
            IRQ.Blink();
        }

        private void Fill(ulong isaStart, int words, uint value)
        {
            for(var i = 0; i < words; i++)
            {
                WriteProgramWord(isaStart + 2 * (ulong)i, value);
            }
            Invalidate(isaStart, words);
        }

        private void ProgramLatches(ulong isaStart, int words)
        {
            for(var i = 0; i < words; i++)
            {
                var a = (uint)(isaStart + 2 * (ulong)i);
                if(latches.TryGetValue(a, out var v))
                {
                    WriteProgramWord(a, v);
                }
            }
            Invalidate(isaStart, words);
        }

        private void WriteProgramWord(ulong isa, uint value)
        {
            machine.SystemBus.WriteDoubleWord(dsPIC33.ProgramAddress(isa), value & 0xFFFFFF);
        }

        private void Invalidate(ulong isaStart, int words)
        {
            var start = dsPIC33.ProgramAddress(isaStart);
            cpu.OrderTranslationBlocksInvalidation(new IntPtr((long)start), new IntPtr((long)(start + 4 * (ulong)words)));
        }

        private ushort rcon, osccon, nvmcon, nvmadr, nvmadru, pmd1, pmd2;
        private int unlock;
        private ushort fosc = 0xC30F;
        private readonly ulong fixedFcy, primary, secondary;
        private const ulong Frc = 7370000, Lprc = 512000;
        private bool started, brownOut, oscillatorFailed, lvdBelow;
        private double supply;
        private Action afterDelay;
        private readonly LimitTimer delay;
        private readonly double[] lvd;
        private readonly ulong[] segments;
        private readonly LimitTimer lvdPoll;
        private readonly uint deviceId, revisionId;
        private ushort pendingResetFlags;
        private Action pendingOperation;
        private readonly Dictionary<uint, uint> latches = new Dictionary<uint, uint>();
        private readonly LimitTimer watchdog;
        private readonly LimitTimer eepromTimer;
        private readonly dsPIC33 cpu;
        private readonly ulong eepromBase, configBase;

        private const ushort RconPor = 1 << 0, RconBor = 1 << 1, RconIdle = 1 << 2, RconSleep = 1 << 3, RconWdto = 1 << 4,
            RconLvden = 1 << 12, RconSwr = 1 << 6, RconExtr = 1 << 7, RconIopuwr = 1 << 14, RconTrapr = 1 << 15;
    }
}
