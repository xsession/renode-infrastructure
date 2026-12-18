//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Timers;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// <summary>
    /// Puya PY32F002A/F003/F030 reset and clock control (register map from the PY32F002A SVD: CR 0x00, ICSCR 0x04,
    /// CFGR 0x08, ECSCR 0x10, CIER/CIFR/CICR 0x18-0x20, IOPRSTR..APBRSTR2 0x24-0x30, IOPENR..APBENR2 0x34-0x40, CCIPR 0x54,
    /// BDCR 0x5C, CSR 0x60). HSI frequency from ICSCR.HSI_FS with the table of system_py32f0xx.c
    /// (4, 8, 16, 22.12, 24 MHz, 4 MHz for 5-7), divided by 2^CR.HSIDIV; SW 0 HSISYS, 1 HSE, 3 LSI, 4 LSE (SWS follows SW).
    /// HCLK (HPRE) and PCLK (PPRE) drive <c>systick</c> and <c>timers</c> (twice PCLK when the APB prescaler is not 1).
    /// Oscillators report ready as soon as they are switched on. The F002A has no PLL and no LSE (PLLCFGR and BDCR are kept as storage).
    /// </summary>
    public class PY32F0_RCC : BasicDoubleWordPeripheral, IKnownSize
    {
        public PY32F0_RCC(IMachine machine, IHasFrequency systick = null, ITimer[] timers = null, long hseFrequency = 8000000,
            long lseFrequency = 32768, long lsiFrequency = 32768) : base(machine)
        {
            this.systick = systick;
            this.timers = timers ?? new ITimer[0];
            HseFrequency = hseFrequency;
            LseFrequency = lseFrequency;
            LsiFrequency = lsiFrequency;
            DefineRegisters();
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            interruptFlags = 0;
            IRQ.Unset();
            UpdateClocks();
        }

        public long Size => 0x400;
        public GPIO IRQ { get; } = new GPIO();
        public long HseFrequency { get; set; }
        public long LseFrequency { get; set; }
        public long LsiFrequency { get; set; }

        public long HsiFrequency => HsiTable[hsiFs.Value & 7];

        public long SystemClock
        {
            get
            {
                switch(sw.Value)
                {
                case 1: return HseFrequency;
                case 3: return LsiFrequency;
                case 4: return LseFrequency;
                default: return HsiFrequency >> (int)hsiDiv.Value;
                }
            }
        }

        public long Hclk => SystemClock >> AhbShift((int)hpre.Value);
        public long Pclk => Hclk >> ApbShift((int)ppre.Value);

        private static int AhbShift(int value) => (value & 8) == 0 ? 0 : new[] { 1, 2, 3, 4, 6, 7, 8, 9 }[value & 7];
        private static int ApbShift(int value) => (value & 4) == 0 ? 0 : (value & 3) + 1;
        private static bool TurnedOn(uint oldValue, uint value, int bit) => ((value & ~oldValue) & (1u << bit)) != 0;

        private void UpdateClocks()
        {
            if(sw == null)
            {
                return;
            }
            if(systick != null)
            {
                systick.Frequency = (ulong)Hclk;
            }
            var timerClock = ApbShift((int)ppre.Value) == 0 ? Pclk : 2 * Pclk;
            foreach(var timer in timers)
            {
                timer.Frequency = (ulong)timerClock;
            }
            this.Log(LogLevel.Debug, "SYSCLK {0} Hz, HCLK {1} Hz, PCLK {2} Hz", SystemClock, Hclk, Pclk);
        }

        private void SetReadyFlag(int flag)
        {
            if(((interruptEnable.Value >> flag) & 1) == 0)
            {
                return;
            }
            interruptFlags |= 1u << flag;
            IRQ.Set(true);
        }

        private void DefineRegisters()
        {
            Registers.Control.Define(this, 0x100)
                .WithReservedBits(0, 8)
                .WithFlag(8, out var hsiOn, name: "HSION")
                .WithFlag(9, name: "HSIKERON")
                .WithFlag(10, FieldMode.Read, valueProviderCallback: _ => hsiOn.Value, name: "HSIRDY")
                .WithValueField(11, 3, out hsiDiv, name: "HSIDIV")
                .WithReservedBits(14, 2)
                .WithFlag(16, out var hseOn, name: "HSEON")
                .WithFlag(17, FieldMode.Read, valueProviderCallback: _ => hseOn.Value, name: "HSERDY")
                .WithFlag(18, name: "HSEBYP")
                .WithFlag(19, name: "CSSON")
                .WithReservedBits(20, 4)
                .WithReservedBits(24, 8)
                .WithWriteCallback((oldValue, value) =>
                {
                    foreach(var (bit, flag) in new[] { (8, 3), (16, 4) })   // CIER: HSIRDYIE 3, HSERDYIE 4 (SVD)
                    {
                        if(TurnedOn(oldValue, value, bit))
                        {
                            SetReadyFlag(flag);
                        }
                    }
                    UpdateClocks();
                });

            Registers.InternalClockSourcesCalibration.Define(this, 0x10000000)
                .WithValueField(0, 13, name: "HSI_TRIM")
                .WithValueField(13, 3, out hsiFs, name: "HSI_FS")
                .WithValueField(16, 9, name: "LSI_TRIM")
                .WithValueField(25, 1, name: "reserved")
                .WithValueField(26, 2, name: "LSI_STARTUP")
                .WithValueField(28, 4, name: "reserved")
                .WithWriteCallback((_, __) => UpdateClocks());

            Registers.Configuration.Define(this)
                .WithValueField(0, 3, out sw, name: "SW")
                .WithValueField(3, 3, FieldMode.Read, valueProviderCallback: _ => sw.Value, name: "SWS")
                .WithReservedBits(6, 2)
                .WithValueField(8, 4, out hpre, name: "HPRE")
                .WithValueField(12, 3, out ppre, name: "PPRE")
                .WithReservedBits(15, 9)
                .WithValueField(24, 3, name: "MCOSEL")
                .WithReservedBits(27, 1)
                .WithValueField(28, 3, name: "MCOPRE")
                .WithReservedBits(31, 1)
                .WithWriteCallback((_, __) => UpdateClocks());

            foreach(var register in new[] { Registers.PllConfiguration, Registers.ExternalClockSourceControl, Registers.IoPortReset,
                Registers.AhbReset, Registers.ApbReset1, Registers.ApbReset2, Registers.IoPortEnable, Registers.AhbEnable,
                Registers.ApbEnable1, Registers.ApbEnable2, Registers.IndependentClockConfiguration })
            {
                register.Define(this).WithValueField(0, 32, name: register.ToString());
            }

            Registers.ClockInterruptEnable.Define(this).WithValueField(0, 6, out interruptEnable, name: "CIER").WithReservedBits(6, 26);
            Registers.ClockInterruptFlag.Define(this).WithValueField(0, 10, FieldMode.Read, valueProviderCallback: _ => interruptFlags, name: "CIFR").WithReservedBits(10, 22);
            Registers.ClockInterruptClear.Define(this).WithValueField(0, 10, FieldMode.Write, writeCallback: (_, value) =>
            {
                interruptFlags &= ~(uint)value;
                IRQ.Set(interruptFlags != 0);
            }, name: "CICR").WithReservedBits(10, 22);

            // the F002A has no LSE: BDCR holds LSCOEN (bit 24) only
            Registers.BackupDomainControl.Define(this).WithValueField(0, 32, name: "BDCR");

            Registers.ControlStatus.Define(this)
                .WithFlag(0, out var lsiOn, name: "LSION")
                .WithFlag(1, FieldMode.Read, valueProviderCallback: _ => lsiOn.Value, name: "LSIRDY")
                .WithReservedBits(2, 21)
                .WithFlag(23, FieldMode.Write, name: "RMVF")
                .WithValueField(24, 8, name: "reset flags")
                .WithWriteCallback((oldValue, value) => { if(TurnedOn(oldValue, value, 0)) { SetReadyFlag(0); } });   // LSIRDYIE 0
        }

        private static readonly long[] HsiTable = { 4000000, 8000000, 16000000, 22120000, 24000000, 4000000, 4000000, 4000000 };
        private readonly IHasFrequency systick;
        private readonly ITimer[] timers;
        private uint interruptFlags;
        private IValueRegisterField sw, hpre, ppre, hsiDiv, hsiFs, interruptEnable;

        private enum Registers
        {
            Control = 0x00,
            InternalClockSourcesCalibration = 0x04,
            Configuration = 0x08,
            PllConfiguration = 0x0C,
            ExternalClockSourceControl = 0x10,
            ClockInterruptEnable = 0x18,
            ClockInterruptFlag = 0x1C,
            ClockInterruptClear = 0x20,
            IoPortReset = 0x24,
            AhbReset = 0x28,
            ApbReset1 = 0x2C,
            ApbReset2 = 0x30,
            IoPortEnable = 0x34,
            AhbEnable = 0x38,
            ApbEnable1 = 0x3C,
            ApbEnable2 = 0x40,
            IndependentClockConfiguration = 0x54,
            BackupDomainControl = 0x5C,
            ControlStatus = 0x60,
        }
    }
}
