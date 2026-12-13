//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.IO;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Memory;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;
using Antmicro.Renode.Utilities;

namespace Antmicro.Renode.Peripherals.TIC2000
{
    /// <summary>
    /// F28004x system control: the DEVCFG (0x5D000), CLKCFG (0x5D200) and CPUSYS (0x5D300) register blocks,
    /// registered as one block of 0x400 words at 0x5D000.
    ///
    /// Clock: CLKSRCCTL1.OSCCLKSRCSEL selects INTOSC2 (0, reset), XTAL (1, <c>externalFrequency</c>) or
    /// INTOSC1 (2). With SYSPLLCTL1.PLLEN and PLLCLKEN the PLL output
    /// OSCCLK x (IMULT + FMULT / 4) / (ODIV + 1) is used instead of OSCCLK; SYSCLK is that divided by
    /// 1 (PLLSYSCLKDIV = 0) or 2 x PLLSYSCLKDIV; LSPCLK = SYSCLK / (1 or 2 x LSPCLKDIV). The PLL locks at once.
    /// The CPU rate follows SYSCLK.
    ///
    /// PCLKCR0-21 gate the peripheral clocks (bit 18 of PCLKCR0 is TBCLKSYNC); setting a SOFTPRESn bit resets
    /// the module with the same register number and bit. RESC holds the reset causes. LPMCR selects what IDLE does
    /// (0 IDLE, 2 HALT); from HALT a low level on a pin selected in GPIOLPMSEL0/1 wakes the CPU
    /// (<see cref="WakeInterrupt"/>, WAKEINT 1.8). <see cref="FailOscillator"/> simulates a missing clock: MCDCR.MCLKSTS
    /// is set, the device runs from INTOSC1 and the NMI block is told. The LOCK registers are stored only.
    /// </summary>
    public class C2000_F28004x_SysCtrl : C2000_Peripheral, IC2000_System, IC2000_ClockFailSource, IC2000_SoftReset
    {
        public C2000_F28004x_SysCtrl(IMachine machine, CPU.C2000 cpu = null, ulong internalFrequency = 10000000,
            ulong externalFrequency = 20000000, uint partId = 0x01FF0500, uint partIdLow = 0x00060580, ushort revision = 2)
            : base(machine, 0x400)
        {
            this.cpu = cpu;
            intosc = internalFrequency;
            external = externalFrequency;
            this.partId = partId;
            this.partIdLow = partIdLow;
            this.revision = revision;
            WakeInterrupt = new GPIO();
            if(cpu != null)
            {
                cpu.Idle += () => SetPower((regs[LpmCr] & 3) == 0 ? C2000_PowerMode.Idle : (regs[LpmCr] & 3) == 1 ? C2000_PowerMode.Standby : C2000_PowerMode.Halt);
                cpu.Woken += () => SetPower(C2000_PowerMode.Run);
            }
            Reset();
        }

        public GPIO WakeInterrupt { get; }

        public ulong SysClk { get; private set; }
        public ulong LspClk
        {
            get
            {
                var div = regs[LosPcp] & 7;
                return div == 0 ? SysClk : SysClk / (2UL * (ulong)div);
            }
        }
        public ulong OscClk { get; private set; }
        /// <summary>PLL output before SYSCLKDIVSEL (0 when off).</summary>
        public ulong PllClk { get; private set; }
        public ulong InternalOscillator => intosc;
        public ulong ExternalOscillator => external;
        public event Action ClockChanged;
        public C2000_PowerMode PowerMode { get; private set; }
        public event Action<C2000_PowerMode> PowerChanged;
        public bool TimeBaseSync => Bit(Pclkcr(0), 18);
        public event Action TimeBaseSyncChanged;
        public event Action ClockFailed;
        public event Action<int, int> SoftReset;

        public bool ClockEnabled(int register, int bit)
        {
            return register < 0 || register > 21 || Bit(Pclkcr(register), bit);
        }

        /// <summary>Simulate a missing oscillator (missing-clock detection must be on).</summary>
        public void FailOscillator()
        {
            if(Bit(regs[McdCr], 2))
            {
                return;     // MCLKOFF
            }
            regs[McdCr] |= 1;
            Recompute();
            ClockFailed?.Invoke();
        }

        /// <summary>A pin changed (called by the GPIO block): wake from HALT or STANDBY.</summary>
        public void PinForWake(int pin, bool level)
        {
            if(pin >= 64 || level || PowerMode == C2000_PowerMode.Run || PowerMode == C2000_PowerMode.Idle)
            {
                return;
            }
            var mask = Long(pin < 32 ? GpioLpmSel0 : GpioLpmSel0 + 2);
            if(Bit(mask, pin % 32))
            {
                cpu?.WakeUp();
                WakeInterrupt.Blink();
            }
        }

        public void NmiWatchdogReset()
        {
            nextCause = 0xA;        // XRSn | NMIWDRSn
        }

        public void WatchdogReset()
        {
            nextCause = 0x6;        // XRSn | WDRSn
            machine.RequestReset();
        }

        public override void Reset()
        {
            var cause = nextCause;
            nextCause = 0x3;        // the next one without another cause: power-on
            Array.Clear(regs, 0, regs.Length);
            Set(0x08, partIdLow);
            Set(0x0A, partId);
            regs[0x0C] = revision;
            regs[0x3A] = 0x000F;            // DC21: CLB1-4 present
            regs[ClkCfg + 0x0C] = 0;
            regs[ClkCfg + 0x22] = 0;
            regs[ClkCfg + 0x28] = 3;        // XCLKOUTDIVSEL /8
            regs[LosPcp] = 2;
            regs[XtalCr] = 0x0001;          // OSCOFF
            Set(PieVerrAddr, 0x3FFFFF);
            regs[PclkCr] = 0x0038;          // CPU timers
            resetCauses = cause;
            PowerMode = C2000_PowerMode.Run;
            Recompute();
        }

        protected override ushort Read(int word)
        {
            switch(word)
            {
            case SysPllSts: return (ushort)(Bit(regs[SysPllCtl1], 0) ? 1 : 0);      // LOCKS
            case X1Cnt:
                // 10 bits, saturates after 51 us of a 20 MHz crystal: the read after a clear sees it still counting
                if(x1Cleared || Bit(regs[XtalCr], 0))
                {
                    x1Cleared = false;
                    return 0;
                }
                return 0x3FF;
            case ResC: return (ushort)resetCauses;
            case ResC + 1: return 0x4000;                                             // XRSN_PIN_STATUS
            case ResC - 1: case ResC - 2: return 0;                                  // RESCCLR
            default: return regs[word];
            }
        }

        protected override void Write(int word, ushort value)
        {
            if(!Eallow && word != X1Cnt && word != X1Cnt + 1)      // X1CNT is not protected
            {
                this.Log(LogLevel.Debug, "write to 0x{0:X} without EALLOW ignored", 0x5D000 + word);
                return;
            }
            switch(word)
            {
            case 0x08: case 0x09: case 0x0A: case 0x0B: case 0x0C: case 0x3A:
            case SysPllSts: case ResC: case ResC + 1:
            case X1Cnt:
                return;
            case X1Cnt + 1:
                x1Cleared |= Bit(value, 0);
                return;
            case ResC - 2:
                resetCauses &= (uint)~value;
                return;
            case McdCr:
                if(Bit(value, 1))
                {
                    regs[McdCr] &= 0xFFFE;      // MCLKCLR
                }
                regs[McdCr] = (ushort)((regs[McdCr] & 1) | (value & 0xC));
                Recompute();
                return;
            }
            if(word == SysPllMult || word == SysPllMult + 1)
            {
                regs[SysPllCtl1] |= 1;      // a write of the multiplier turns the PLL on
            }
            var old = regs[word];
            regs[word] = value;
            if(word >= ClkCfg && word < ClkCfg + 0x34)
            {
                Recompute();
                if(word == LosPcp)
                {
                    ClockChanged?.Invoke();
                }
            }
            else if(word == PclkCr + 1 && ((old ^ value) & 4) != 0)
            {
                TimeBaseSyncChanged?.Invoke();
            }
            else if(word >= SoftPres && word < SoftPres + 44)
            {
                var n = (word - SoftPres) / 2;
                for(var b = 0; b < 16; b++)
                {
                    if(Bit(value, b) && !Bit(old, b))
                    {
                        SoftReset?.Invoke(n, b + 16 * (word & 1));
                    }
                }
            }
        }

        private uint Pclkcr(int n) => Long(PclkCr + 2 * n);

        private uint Long(int word) => regs[word] | ((uint)regs[word + 1] << 16);

        private void Set(int word, uint value)
        {
            regs[word] = (ushort)value;
            regs[word + 1] = (ushort)(value >> 16);
        }

        private void SetPower(C2000_PowerMode m)
        {
            if(PowerMode != m)
            {
                PowerMode = m;
                PowerChanged?.Invoke(m);
            }
        }

        private void Recompute()
        {
            ulong clk;
            if(Bit(regs[McdCr], 0))
            {
                OscClk = intosc;
                PllClk = 0;
                clk = intosc;
            }
            else
            {
                OscClk = (regs[ClkSrcCtl1] & 3) == 1 ? external : intosc;
                var mult = Long(SysPllMult);
                var quarters = 4 * (mult & 0x7F) + ((mult >> 8) & 3);
                PllClk = Bit(regs[SysPllCtl1], 0) ? OscClk * quarters / (4 * (((mult >> 16) & 7) + 1)) : 0;
                clk = Bit(regs[SysPllCtl1], 0) && Bit(regs[SysPllCtl1], 1) && quarters != 0 ? PllClk : OscClk;
            }
            var div = regs[SysClkDivSel] & 0x3F;
            clk = div == 0 ? clk : clk / (2UL * (ulong)div);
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

        private uint resetCauses, nextCause = 0x3;
        private readonly ushort[] regs = new ushort[0x400];
        private readonly ulong intosc, external;
        private readonly uint partId, partIdLow;
        private readonly ushort revision;
        private readonly CPU.C2000 cpu;

        private bool x1Cleared;

        private const int SoftPres = 0x82, ClkCfg = 0x200, CpuSys = 0x300;
        private const int ClkSrcCtl1 = ClkCfg + 0x08, SysPllCtl1 = ClkCfg + 0x0E, SysPllMult = ClkCfg + 0x14, SysPllSts = ClkCfg + 0x16;
        private const int SysClkDivSel = ClkCfg + 0x22, LosPcp = ClkCfg + 0x2C, McdCr = ClkCfg + 0x2E, X1Cnt = ClkCfg + 0x30, XtalCr = ClkCfg + 0x32;
        private const int PieVerrAddr = CpuSys + 0x0A, PclkCr = CpuSys + 0x22, LpmCr = CpuSys + 0x76, GpioLpmSel0 = CpuSys + 0x78;
        private const int ResC = CpuSys + 0x80;
    }

    /// <summary>
    /// F28004x watchdog (0x7000): SCSR (0x22: WDOVERRIDE, WDENINT, WDINTS), WDCNTR (0x23), WDKEY (0x25), WDCR (0x29:
    /// WDPS, WDCHK, WDDIS, WDPRECLKDIV) and the window WDWCR (0x2A). The counter runs from INTOSC1 divided by the
    /// pre-divider (512 at reset) and WDPS; at 256, at a key before the window minimum or at a WDCR write with
    /// WDCHK other than 101 the device is reset, or WAKEINT pulses when WDENINT is set.
    /// </summary>
    public class C2000_Watchdog : C2000_Peripheral
    {
        public C2000_Watchdog(IMachine machine, C2000_F28004x_SysCtrl sysctrl) : base(machine, 0x30)
        {
            this.sysctrl = sysctrl;
            WakeInterrupt = new GPIO();
            counter = new LimitTimer(machine.ClockSource, 1, this, "wd", limit: 256, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            counter.LimitReached += Expired;
            sysctrl.PowerChanged += _ => Update();
            Reset();
        }

        public GPIO WakeInterrupt { get; }

        public override void Reset()
        {
            scsr = 0x0001;
            wdcr = 0;
            window = 0;
            keyArmed = false;
            counter.Value = 0;
            Update();
        }

        protected override ushort Read(int word)
        {
            switch(word)
            {
            case 0x22: return scsr;
            case 0x23: SyncTime(machine); return (ushort)(counter.Value & 0xFF);
            case 0x29: return wdcr;
            case 0x2A: return window;
            default: return 0;
            }
        }

        protected override void Write(int word, ushort value)
        {
            switch(word)
            {
            case 0x25:
                if(value == 0x55)
                {
                    keyArmed = true;
                }
                else
                {
                    if(value == 0xAA && keyArmed)
                    {
                        SyncTime(machine);
                        if(counter.Value < window)
                        {
                            this.Log(LogLevel.Info, "serviced before the window opened");
                            Expired();
                        }
                        counter.Value = 0;
                    }
                    keyArmed = false;
                }
                return;
            case 0x22:
                if(Eallow)
                {
                    scsr = (ushort)(((value & 1) != 0 ? 0 : scsr & 1) | (value & 2) | (scsr & 4));
                }
                return;
            case 0x29:
                if(!Eallow)
                {
                    return;
                }
                if(((value >> 3) & 7) != 5)
                {
                    this.Log(LogLevel.Info, "WDCR written with WDCHK != 101 (0x{0:X4}): reset", value);
                    Expired();
                    return;
                }
                wdcr = (ushort)((value & 0x0F07) | (Bit(scsr, 0) ? value & 0x40 : wdcr & 0x40));
                Update();
                return;
            case 0x2A:
                if(Eallow)
                {
                    window = (ushort)(value & 0xFF);
                }
                return;
            }
        }

        private void Update()
        {
            var pre = (wdcr >> 8) & 0xF;
            var predivide = pre >= 8 ? 2UL << (pre - 8) : 512UL << Math.Min(pre, 3);
            var ps = wdcr & 7;
            counter.Frequency = Math.Max(1, sysctrl.InternalOscillator / predivide / (ps <= 1 ? 1UL : 1UL << (ps - 1)));
            counter.Enabled = !Bit(wdcr, 6);      // the watchdog keeps running in HALT (INTOSC1 stays on)
        }

        private void Expired()
        {
            if(Bit(scsr, 1))
            {
                WakeInterrupt.Blink();
                return;
            }
            this.Log(LogLevel.Info, "watchdog reset");
            sysctrl.WatchdogReset();
        }

        private ushort scsr, wdcr, window;
        private bool keyArmed;
        private readonly C2000_F28004x_SysCtrl sysctrl;
        private readonly LimitTimer counter;
    }

    /// <summary>
    /// Dual clock comparator DCC0 (0x5E700; 32-bit registers): counter 0 (seed, valid window) runs from XTAL,
    /// INTOSC1 or INTOSC2 and counter 1 from the PLL output, INTOSC1 or INTOSC2, at their real ratio. Counter 1
    /// reaching zero inside the valid window sets DONE (single shot) or starts the next round (continuous);
    /// otherwise ERR is set and the counters keep the values they stopped at. INT (7.16) follows DONEENA and ERRENA.
    /// </summary>
    public class C2000_DCC : C2000_Peripheral
    {
        public C2000_DCC(IMachine machine, C2000_F28004x_SysCtrl sysctrl) : base(machine, 0x40)
        {
            this.sysctrl = sysctrl;
            INT = new GPIO();
            timer = new LimitTimer(machine.ClockSource, 1000000000, this, "dcc", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            timer.LimitReached += Finish;
            Reset();
        }

        public GPIO INT { get; }

        public override void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[0] = 0x5555;
            regs[4] = 0x0400;
            timer.Enabled = false;
        }

        protected override ushort Read(int word)
        {
            if(timer.Enabled && word >= 0x18 && word < 0x22)
            {
                SyncTime(machine);
                var t = timer.Value / 1e9;
                uint c0 = Long(0x08), v0 = regs[0x0C], c1 = Long(0x10);
                var n0 = (long)(t * Clock0);
                var left0 = Math.Max(0, (long)c0 - n0);
                var v = n0 <= c0 ? v0 : Math.Max(0, (long)v0 - (n0 - (long)c0));
                var left1 = Math.Max(0, (long)c1 - (long)(t * Clock1));
                Put(0x18, (uint)left0);
                Put(0x1C, (uint)v);
                Put(0x20, (uint)left1);
            }
            return word < regs.Length ? regs[word] : (ushort)0;
        }

        protected override void Write(int word, ushort value)
        {
            if(word >= regs.Length || !Eallow)
            {
                return;
            }
            if(word == 0x14)
            {
                regs[0x14] &= (ushort)~value;
                return;
            }
            if(word >= 0x15 && word < 0x24 || word == 4 || word == 5)
            {
                return;
            }
            var wasOn = On;
            regs[word] = value;
            if(word == 0 && On != wasOn)
            {
                if(On)
                {
                    Start();
                }
                else
                {
                    timer.Enabled = false;
                }
            }
        }

        private bool On => (regs[0] & 0xF) == 0xA;

        private double Clock0 => (regs[0x28] & 0xF) == 0 ? sysctrl.ExternalOscillator : sysctrl.InternalOscillator;

        private double Clock1
        {
            get
            {
                var source = regs[0x24] & 0xF;
                return source == 0 ? sysctrl.PllClk : source == 2 || source == 3 ? sysctrl.InternalOscillator : 0;
            }
        }

        private void Start()
        {
            double t0 = Long(0x08) / Clock0, t0end = (Long(0x08) + regs[0x0C]) / Clock0;
            var t1 = Clock1 > 0 ? Long(0x10) / Clock1 : double.PositiveInfinity;
            good = t1 >= t0 && t1 <= t0end;
            // stops when counter 1 is zero, or at the end of the window when it is not
            stop = Math.Min(t1, t0end);
            timer.Limit = (ulong)Math.Max(1, Math.Ceiling(stop * 1e9));
            timer.Value = 0;
            timer.Enabled = true;
        }

        private void Finish()
        {
            timer.Enabled = false;
            if(good)
            {
                Put(0x18, 0);
                Put(0x1C, 0);
                Put(0x20, 0);
                if((regs[0] >> 8 & 0xF) != 0xA)
                {
                    Start();        // continuous: next round
                    return;
                }
                regs[0x14] |= 2;
                if((regs[0] >> 12 & 0xF) == 0xA)
                {
                    INT.Blink();
                }
                return;
            }
            long n0 = (long)(stop * Clock0 + 1e-6), c0 = Long(0x08);
            Put(0x18, (uint)Math.Max(0, c0 - n0));
            Put(0x1C, (uint)(n0 <= c0 ? regs[0x0C] : Math.Max(0, regs[0x0C] - (n0 - c0))));
            Put(0x20, (uint)Math.Max(0, Long(0x10) - (long)(stop * Clock1 + 1e-6)));
            regs[0x14] |= 1;
            if((regs[0] >> 4 & 0xF) == 0xA)
            {
                INT.Blink();
            }
        }

        private uint Long(int word) => regs[word] | ((uint)regs[word + 1] << 16);

        private void Put(int word, uint value)
        {
            regs[word] = (ushort)value;
            regs[word + 1] = (ushort)(value >> 16);
        }

        private bool good;
        private double stop;
        private readonly ushort[] regs = new ushort[0x2C];
        private readonly C2000_F28004x_SysCtrl sysctrl;
        private readonly LimitTimer timer;
    }

    /// <summary>
    /// F28004x memory configuration (0x5F400, 0x180 words: MEMCFG, access protection and memory error registers).
    /// Writes to the INIT registers clear the RAM blocks at once and INITDONE reads set. Access protection,
    /// CLA program/data selection and the error flags are stored; they do not restrict accesses.
    /// </summary>
    public class C2000_F28004x_MemCfg : C2000_Peripheral
    {
        public C2000_F28004x_MemCfg(IMachine machine) : base(machine, 0x180)
        {
            Reset();
        }

        public override void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            done.Clear();
        }

        protected override ushort Read(int word)
        {
            switch(word)
            {
            case 0x14: case 0x34: case 0x54: case 0x74:
                return done.TryGetValue(word - 2, out var d) ? d : (ushort)0;
            default:
                return regs[word];
            }
        }

        protected override void Write(int word, ushort value)
        {
            if(!Eallow)
            {
                return;
            }
            switch(word)
            {
            case 0x12: Clear(word, value, 0x0, 0x400, 2); return;           // M0, M1
            case 0x32: Clear(word, value, 0x8000, 0x800, 8); return;        // LS0-7
            case 0x52: Clear(word, value, 0xC000, 0x2000, 4); return;       // GS0-3
            case 0x72: Clear(word, value, 0x1400, 0x80, 3); return;         // message RAMs (bits 1, 2)
            case 0x14: case 0x34: case 0x54: case 0x74:
                return;
            }
            regs[word] = value;
        }

        private void Clear(int word, ushort value, ulong first, ulong size, int blocks)
        {
            for(var n = 0; n < blocks; n++)
            {
                if(!Bit(value, n) || (word == 0x72 && n == 0))
                {
                    continue;
                }
                var start = word == 0x72 ? (n == 1 ? 0x1500UL : 0x1480UL) : first + (ulong)n * size;
                machine.SystemBus.WriteBytes(new byte[2 * size], 2 * start);
            }
            done.TryGetValue(word, out var old);
            done[word] = (ushort)(old | value);
        }

        private readonly global::System.Collections.Generic.Dictionary<int, ushort> done = new global::System.Collections.Generic.Dictionary<int, ushort>();
        private readonly ushort[] regs = new ushort[0x180];
    }

    /// <summary>
    /// Flash control (0x5F800, 0x200 words: FRDCNTL, bank and pump power, FMSTAT, the flash state machine) with the ECC registers at word
    /// 0x300, as TI's flash API uses them (registers in the API's own header files): clear status, program up to 128 bits with the write data buffer
    /// (bits only go from 1 to 0, else INVDAT), erase a sector (8 KB) or a bank, with typical times. The bank and pump are always
    /// ready; wait states, sector enables and ECC settings are stored, ECC values are not computed (the ECC memory area is not modelled).
    /// </summary>
    public class C2000_F28004x_Flash : C2000_Peripheral
    {
        public C2000_F28004x_Flash(IMachine machine) : base(machine, 0x340)
        {
            busy = new LimitTimer(machine.ClockSource, 1000000, this, "fsm", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            busy.LimitReached += () => { busy.Enabled = false; Finish(); };
            Reset();
        }

        /// <summary>Time of a sector or bank erase and of programming 128 bits, in microseconds.</summary>
        public uint EraseTime { get; set; } = 15000;
        public uint ProgramTime { get; set; } = 40;

        public override void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            busy.Enabled = false;
            command = 0;
            regs[0x00] = 0x0F00;        // FRDCNTL.RWAIT
            regs[0x1E] = 0x000F;
            regs[0x20] = 0x0000;
            regs[0x24] = 0x0000;
            regs[0x25] = 0x0860;
            regs[0x200] = 0x0900;       // FCFG_BNK_WIDTH: 16 data and 2 ECC bytes
            regs[0x201] = 0x0900;
            regs[0x300] = 0x000A;       // ECC on
            ClearBuffer();
        }

        protected override ushort Read(int word)
        {
            switch(word)
            {
            case 0x22: return (ushort)(((regs[0x20] & 3) != 0 ? 1 : 0) | ((regs[0x20] & 0xC) != 0 ? 2 : 0) | (Bit(regs[0x24], 0) ? 0x8000 : 0));
            case 0x2A:
                if(busy.Enabled)
                {
                    SyncTime(machine);
                }
                return (ushort)(status | (busy.Enabled ? 0x100 : 0));
            case 0x2B: return 0;
            default: return regs[word];
            }
        }

        protected override void Write(int word, ushort value)
        {
            if(!Eallow)
            {
                return;
            }
            if(word >= 0x100 && word < 0x180 && word != 0x144 && (regs[0x144] & 7) != 5)
            {
                return;         // the state machine registers need FSM_WR_ENA = 5
            }
            if(word >= 0x200 && word < 0x300)
            {
                return;         // configuration, read only
            }
            regs[word] = value;
            if(word == 0x15A && (value & 0x1F) == 0x15 && !busy.Enabled)
            {
                Execute(regs[0x106] & 0x3F);
            }
        }

        private void Execute(int code)
        {
            command = code;
            address = regs[0x88] | (uint)regs[0x89] << 16;      // the bus address: 2 x the word address
            switch(code)
            {
            case 0x10: case 0x18:       // clear status
                status = 0;
                return;
            case 0x02:
                status = 0x40;
                Start(ProgramTime);
                break;
            case 0x06: case 0x08:
                status = 0x80;
                Start(EraseTime);
                break;
            default:
                this.Log(LogLevel.Warning, "Flash command 0x{0:X} is not supported", code);
                break;
            }
        }

        private void Start(uint microseconds)
        {
            busy.Limit = Math.Max(1, microseconds);
            busy.Value = 0;
            busy.Enabled = true;
        }

        private void Finish()
        {
            var bus = machine.SystemBus;
            status = 0;
            var inFlash = address >= FlashStart && address < FlashStart + FlashSize;
            var inOtp = address >= OtpStart && address < OtpStart + 0x1000;
            if(command == 0x02)
            {
                if(!inFlash && !inOtp)
                {
                    status = 0x10;
                    return;
                }
                var at = address & ~0xFul;
                for(var i = 0; i < 8; i++)
                {
                    var old = bus.ReadWord(at + 2 * (ulong)i);
                    if((ushort)~old != 0 || regs[0x90 + i] != 0xFFFF)
                    {
                        if((regs[0x90 + i] & ~old) != 0 && regs[0x90 + i] != 0xFFFF)
                        {
                            status |= 0x30;     // a 1 over a programmed 0: INVDAT, CSTAT
                        }
                        bus.WriteWord(at + 2 * (ulong)i, (ushort)(old & regs[0x90 + i]));
                    }
                }
                ClearBuffer();
                return;
            }
            if(!inFlash)
            {
                status = 0x10;
                return;
            }
            var size = command == 0x08 ? FlashSize / 2 : 0x2000ul;
            var erased = new byte[size];
            for(var i = 0; i < erased.Length; i++)
            {
                erased[i] = 0xFF;
            }
            bus.WriteBytes(erased, FlashStart + (address - FlashStart) / size * size);
        }

        private void ClearBuffer()
        {
            for(var i = 0x90; i < 0x98; i++)
            {
                regs[i] = 0xFFFF;
            }
        }

        private const ulong FlashStart = 0x100000, FlashSize = 0x40000, OtpStart = 0xF0000;

        private int command;
        private ushort status;
        private ulong address;
        private readonly ushort[] regs = new ushort[0x340];
        private readonly LimitTimer busy;
    }

    /// <summary>
    /// Stand-in for TI's boot ROM (<c>kind</c> "bootrom": 0x3F0000, 64K words) and TI OTP ("tiotp": 0x70000, 0x800 words) of the F28004x;
    /// their contents are not distributed. Place it "@ none" and give it the memory.
    ///
    /// The reset vector leads to a stub that sets the C28x modes (OBJMODE, AMODE = 0, SP in M0) and jumps to the
    /// entry of <see cref="BootMode"/>: "flash" (0x080000, the default), "flash1" (bank 1, 0x090000), "ram" (M0, 0x000000) or "wait". Not present:
    /// the boot loaders (SCI, SPI, I2C, CAN, parallel), the secure copy routines, the software prioritised PIE
    /// vectors and the tables. <see cref="LoadImage"/> loads a ROM dump instead.
    /// The OTP holds Device_cal (0x70282, returns at once), the temperature sensor constants (0x705BD-0x705C0), and a unique ID
    /// (0x703C0), settings the flash API accepts (0x700A8, 0x704A8: not TI's values); the trim key at 0x70280 stays erased, so drivers keep zero trims.
    /// </summary>
    public class C2000_F28004x_BootROM : IPeripheral
    {
        public C2000_F28004x_BootROM(IMachine machine, MappedMemory memory, string kind = "bootrom", string bootMode = "flash")
        {
            this.memory = memory;
            this.kind = kind;
            this.bootMode = bootMode;
            if(kind != "bootrom" && kind != "tiotp")
            {
                throw new ConstructionException("kind must be \"bootrom\" or \"tiotp\"");
            }
            Generate();
        }

        public string BootMode
        {
            get => bootMode;
            set
            {
                bootMode = value;
                Generate();
            }
        }

        /// <summary>Replace the contents with a raw dump (little-endian 16-bit words from the region start).</summary>
        public void LoadImage(ReadFilePath path)
        {
            var bytes = File.ReadAllBytes(path);
            if(bytes.Length > memory.Size)
            {
                throw new RecoverableException(string.Format("image is {0} bytes, the region holds {1}", bytes.Length, memory.Size));
            }
            loaded = true;
            memory.WriteBytes(0, bytes, 0, bytes.Length);
        }

        public void Reset()
        {
            Generate();
        }

        // The flash API's settings of one bank: plausible set-up times and pulse widths, not a real chip's, with the checksum the API tests.
        private void FlashSettings(int at)
        {
            ushort[] values =
            {
                0x0505, 0x0505, 0x5005, 0x0505, 0x0505, 0x0505,     // EVSU/PVSU, ESU/PSU, CVSU/EXEZSU, PVAcc/RVSU, PVH2/PVH, RH/PH
                0x0100, 0x0500, 0x0001, 0x0010, 0x0032, 0xFFFF,     // highest state machine clock, EH, VHV_E step/start, MAX_PP
                0x0028, 0x0BB8, 0x1388, 0x0000, 0x0010, 0x0010,     // PROG_PW, MAX_EP, ERA_PW, VHV_E, VHV_P
                0x0505, 0x0010, 0x05FF, 0x0505,
            };
            uint sum1 = 0xFFFF, sum2 = 0xFFFF;
            for(var i = 0; i < values.Length; i++)
            {
                Put(at + 16 + i, values[i]);
                sum1 += values[i ^ 1];
                sum1 = (sum1 & 0xFFFF) + (sum1 >> 16);
                sum2 += sum1;
                sum2 = (sum2 & 0xFFFF) + (sum2 >> 16);
            }
            Put(at + 38, (ushort)sum1);
            Put(at + 39, (ushort)sum2);
        }

        private void Generate()
        {
            if(loaded)
            {
                return;
            }
            if(kind == "tiotp")
            {
                Put(0x282, 0x0006);                                     // Device_cal: LRETR
                for(var i = 0; i < 2; i++)                              // internal, external reference
                {
                    Put(0x5BD + 2 * i, (ushort)C2000_F28004x_Analog.TemperatureSlope);
                    Put(0x5BE + 2 * i, (ushort)C2000_F28004x_Analog.TemperatureOffset);
                }
                for(var i = 0; i < 8; i++)
                {
                    Put(0x3C0 + i, (ushort)(0x1234 + 0x1111 * i));      // unique ID
                }
                FlashSettings(0x0A8);
                FlashSettings(0x4A8);
                return;
            }
            uint entry;
            switch(bootMode)
            {
            case "flash": entry = 0x080000; break;
            case "flash1": entry = 0x090000; break;
            case "ram": entry = 0x000000; break;
            case "wait": entry = Trap + 1; break;
            default: throw new RecoverableException("boot mode must be flash, flash1, ram or wait");
            }
            ushort[] code =
            {
                0x561F,                 // SETC OBJMODE
                0x5616,                 // CLRC AMODE
                0x2940,                 // CLRC PAGE0
                0x561A,                 // SETC M0M1MAP
                0x761F, 0x0000,         // MOVW DP, #0
                0x2902,                 // CLRC OVM
                0xFF69,                 // SPM 0
                0x28AD, 0x0002,         // MOV SP, #0x0002
                (ushort)(0x0040 | (entry >> 16)), (ushort)entry,   // LB entry
            };
            for(var i = 0; i < code.Length; i++)
            {
                Put((int)(Start - Base) + i, code[i]);
            }
            Put((int)(Trap - Base), 0x7625);                // ESTOP0
            Put((int)(Trap - Base) + 1, 0x6FFF);            // SB $, UNC
            for(var v = 0; v < 32; v++)
            {
                var target = v == 0 ? Start : Trap;
                Put((int)(0x3FFFC0 - Base) + 2 * v, (ushort)target);
                Put((int)(0x3FFFC0 - Base) + 2 * v + 1, (ushort)(target >> 16));
            }
        }

        private void Put(int word, ushort value)
        {
            if(2L * word + 1 < memory.Size)
            {
                memory.WriteWord(2L * word, value);
            }
        }

        private readonly MappedMemory memory;
        private readonly string kind;
        private string bootMode;
        private bool loaded;

        private const uint Base = 0x3F0000, Start = 0x3F8000, Trap = 0x3F8020;
    }
}
