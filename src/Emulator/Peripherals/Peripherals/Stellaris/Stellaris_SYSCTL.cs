//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.CPU;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// <summary>
    /// System control of the TI Stellaris LM3S "Fury" class (LM3S2965 / LM3S2110 data sheets, "System Control"),
    /// including the flash user registers that sit in its address range.
    /// <list type="bullet">
    /// <item>Identity: DID0 (class Fury), DID1 (<c>partNumber</c>, 0x55 LM3S2965 / 0x51 LM3S2110), DC0 (memory
    /// sizes) and DC1-DC4 (<c>dc1</c> ... <c>dc4</c>: the peripherals the part has).</item>
    /// <item>Clocks: RCC / RCC2 (USERCC2): main oscillator (XTAL field, <c>crystal</c> on the board), internal 12 MHz,
    /// internal / 4, 30 kHz; the PLL (200 MHz after /2) and SYSDIV; BYPASS and PWRDN. RIS.PLLLRIS is set once the PLL
    /// runs. The system clock sets the SysTick frequency of <c>nvic</c> and the core speed of <c>cpu</c>, and
    /// <see cref="SystemClockChanged"/> tells the peripherals; PWMDIV gives <see cref="PwmClock"/>.</item>
    /// <item>RESC: POR at power-on, then the cause a model reported (<see cref="SetResetCause"/>: WDT) or SW for any
    /// other reset; writing clears it. SRCRn, RCGCn, SCGCn, DCGCn, LDOPCTL, PBORCTL keep what is written.</item>
    /// <item>Flash user registers: FMPRE / FMPPE (all open), USECRL (49 = 50 MHz), USER_DBG, USER_REG0/1.</item>
    /// </list>
    /// </summary>
    public class Stellaris_SYSCTL : BasicDoubleWordPeripheral, IKnownSize
    {
        public Stellaris_SYSCTL(IMachine machine, IHasFrequency nvic = null, TranslationCPU cpu = null, uint partNumber = 0x55,
            uint dc0 = 0x00FF007F, uint dc1 = 0x031133FF, uint dc2 = 0x070F5337, uint dc3 = 0xBF0FBFFF, uint dc4 = 0x000000FF,
            long crystal = 8000000) : base(machine)
        {
            this.nvic = nvic;
            this.cpu = cpu;
            this.crystal = crystal;
            IRQ = new GPIO();
            Registers.DID0.Define(this, 0x10010002, name: "DID0").WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => 0x10010002);
            Registers.DID1.Define(this).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => 0x10000000 | (partNumber << 16) | 0x00FF);
            Registers.DC0.Define(this).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => dc0);
            Registers.DC1.Define(this).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => dc1);
            Registers.DC2.Define(this).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => dc2);
            Registers.DC3.Define(this).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => dc3);
            Registers.DC4.Define(this).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => dc4);
            Registers.PBORCTL.Define(this, 0x7FFE).WithValueField(0, 32);
            Registers.LDOPCTL.Define(this).WithValueField(0, 32);
            Registers.SRCR0.Define(this).WithValueField(0, 32);
            Registers.SRCR1.Define(this).WithValueField(0, 32);
            Registers.SRCR2.Define(this).WithValueField(0, 32);
            Registers.RIS.Define(this).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => PllLocked ? PllLockFlag : 0);
            Registers.IMC.Define(this).WithValueField(0, 32, out interruptMask, writeCallback: (_, __) => UpdateInterrupt());
            Registers.MISC.Define(this).WithValueField(0, 32, valueProviderCallback: _ => PllLocked ? (interruptMask.Value & PllLockFlag) : 0,
                writeCallback: (_, __) => { });
            Registers.RESC.Define(this).WithValueField(0, 32, valueProviderCallback: _ => resetCause, writeCallback: (_, value) => resetCause = (uint)value);
            Registers.RCC.Define(this, 0x078E3AD1).WithValueField(0, 32, out rcc, writeCallback: (_, __) => ClockChanged());
            Registers.PLLCFG.Define(this).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => 0x3204);
            Registers.RCC2.Define(this, 0x07802810).WithValueField(0, 32, out rcc2, writeCallback: (_, __) => ClockChanged());
            foreach(var register in new[] { Registers.RCGC0, Registers.RCGC1, Registers.RCGC2, Registers.SCGC0, Registers.SCGC1,
                Registers.SCGC2, Registers.DCGC0, Registers.DCGC1, Registers.DCGC2, Registers.DSLPCLKCFG, Registers.CLKVCLR, Registers.LDOARST })
            {
                register.Define(this, register == Registers.RCGC0 ? 0x40u : 0u).WithValueField(0, 32);
            }
            Registers.RMCTL.Define(this).WithValueField(0, 32);
            Registers.FMPRE.Define(this, 0xFFFFFFFF).WithValueField(0, 32);
            Registers.FMPPE.Define(this, 0xFFFFFFFF).WithValueField(0, 32);
            Registers.USECRL.Define(this, 49).WithValueField(0, 32);
            Registers.USERDBG.Define(this, 0xFFFFFFFE).WithValueField(0, 32);
            Registers.USERREG0.Define(this, 0xFFFFFFFF).WithValueField(0, 32);
            Registers.USERREG1.Define(this, 0xFFFFFFFF).WithValueField(0, 32);
            resetCause = 1;   // POR
        }

        public override void Reset()
        {
            base.Reset();
            resetCause = pendingCause ?? SoftwareReset;
            pendingCause = null;
            ClockChanged();
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        /// <summary>The system clock in Hz.</summary>
        public long SystemClock
        {
            get
            {
                var useRcc2 = (rcc2.Value & (1u << 31)) != 0;
                var source = useRcc2 ? (rcc2.Value >> 4) & 7 : (rcc.Value >> 4) & 3;
                var bypass = useRcc2 ? (rcc2.Value & (1u << 11)) != 0 : (rcc.Value & (1u << 11)) != 0;
                long input;
                switch(source)
                {
                case 0:
                    var xtal = (int)((rcc.Value >> 6) & 0x1F); // XTAL is 10:6 (driverlib SYSCTL_RCC_XTAL_M)
                    input = xtal < Crystals.Length ? Crystals[xtal] : crystal;
                    break;
                case 1:
                    input = 12000000;
                    break;
                case 2:
                    input = 3000000;
                    break;
                default:
                    input = 30000;
                    break;
                }
                var clock = bypass ? input : PllOutput / 2;
                if((rcc.Value & (1u << 22)) != 0)
                {
                    var divider = useRcc2 ? ((rcc2.Value >> 23) & 0x3F) + 1 : ((rcc.Value >> 23) & 0xF) + 1;
                    clock /= (long)divider;
                }
                return clock;
            }
        }

        /// <summary>The PWM unit's clock: the system clock, or divided by 2^(PWMDIV+1) when USEPWMDIV.</summary>
        public long PwmClock => (rcc.Value & (1u << 20)) != 0 ? SystemClock >> (int)(((rcc.Value >> 17) & 7) + 1) : SystemClock;

        public event Action SystemClockChanged;

        /// <summary>The cause of the next reset (RESC bit: 1 EXT, 2 POR, 3 WDT, 4 SW).</summary>
        public void SetResetCause(int bit)
        {
            pendingCause = 1u << bit;
        }

        private bool PllLocked => !((rcc.Value & (1u << 13)) != 0 || ((rcc2.Value & (1u << 31)) != 0 && (rcc2.Value & (1u << 13)) != 0));

        private long PllOutput => 400000000;

        private void UpdateInterrupt()
        {
            IRQ.Set(PllLocked && (interruptMask.Value & PllLockFlag) != 0);
        }

        private void ClockChanged()
        {
            var clock = SystemClock;
            if(clock != lastClock)
            {
                lastClock = clock;
                if(nvic != null)
                {
                    nvic.Frequency = (ulong)clock;
                }
                if(cpu != null)
                {
                    cpu.PerformanceInMips = (uint)Math.Max(1, clock / 1000000);
                }
                this.Log(LogLevel.Debug, "System clock {0} Hz", clock);
                SystemClockChanged?.Invoke();
            }
            UpdateInterrupt();
        }

        private uint resetCause;
        private uint? pendingCause;
        private long lastClock;
        private readonly IValueRegisterField interruptMask;
        private readonly IValueRegisterField rcc;
        private readonly IValueRegisterField rcc2;
        private readonly IHasFrequency nvic;
        private readonly TranslationCPU cpu;
        private readonly long crystal;

        private const uint PllLockFlag = 1u << 6;
        private const uint SoftwareReset = 1u << 4;

        private static readonly long[] Crystals =
        {
            1000000, 1843200, 2000000, 2457600, 3579545, 3686400, 4000000, 4096000, 4915200, 5000000, 5120000, 6000000,
            6144000, 7372800, 8000000, 8192000, 10000000, 12000000, 12288000, 13560000, 14318180, 16000000, 16384000,
        };

        private enum Registers
        {
            DID0 = 0x000,
            DID1 = 0x004,
            DC0 = 0x008,
            DC1 = 0x010,
            DC2 = 0x014,
            DC3 = 0x018,
            DC4 = 0x01C,
            PBORCTL = 0x030,
            LDOPCTL = 0x034,
            SRCR0 = 0x040,
            SRCR1 = 0x044,
            SRCR2 = 0x048,
            RIS = 0x050,
            IMC = 0x054,
            MISC = 0x058,
            RESC = 0x05C,
            RCC = 0x060,
            PLLCFG = 0x064,
            RCC2 = 0x070,
            RMCTL = 0x0F0,
            RCGC0 = 0x100,
            RCGC1 = 0x104,
            RCGC2 = 0x108,
            SCGC0 = 0x110,
            SCGC1 = 0x114,
            SCGC2 = 0x118,
            DCGC0 = 0x120,
            DCGC1 = 0x124,
            DCGC2 = 0x128,
            FMPRE = 0x130,
            FMPPE = 0x134,
            USECRL = 0x140,
            DSLPCLKCFG = 0x144,
            CLKVCLR = 0x150,
            LDOARST = 0x160,
            USERDBG = 0x1D0,
            USERREG0 = 0x1E0,
            USERREG1 = 0x1E4,
        }
    }
}
