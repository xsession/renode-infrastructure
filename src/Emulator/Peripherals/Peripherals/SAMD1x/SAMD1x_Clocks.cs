//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// <summary>
    /// SYSCTRL of the SAM D09/D10/D11 (DS40001707 chapter 17): the oscillators and their ready flags.
    /// <list type="bullet">
    /// <item>An enabled oscillator is ready at once: PCLKSR shows it, and INTFLAG latches the rising ready flags
    /// (write one to clear).</item>
    /// <item>Frequencies: OSC8M 8 MHz / 2^PRESC, OSC32K / XOSC32K / OSCULP32K 32.768 kHz, XOSC <c>xoscFrequency</c>,
    /// DFLL48M 48 MHz open loop or MUL x its reference (GCLK channel 0) closed loop, FDPLL96M (LDR + 1 + LDRFRAC/16)
    /// x its reference (XOSC32K, XOSC / (2 (DIV + 1)), or GCLK channel 1).</item>
    /// <item>BOD33 and VREF keep what is written; the DPLL reports lock and clock ready.</item>
    /// </list>
    /// </summary>
    public class SAMD1x_SYSCTRL : SAMD1x_Peripheral, IKnownSize
    {
        public SAMD1x_SYSCTRL(IMachine machine, long xoscFrequency = 0) : base(machine, 0x100)
        {
            this.xoscFrequency = xoscFrequency;
            IRQ = new GPIO();
            var enable = NewStore();
            DefineInterruptRegisters(0x00, 0x04, 0x08, 4, enable, () => flags, value => flags &= ~value);
            interruptEnable = enable;
            Define(0x0C, 4, () => Ready, (_, __) => { }, "PCLKSR");
            xosc = DefineStore(0x10, 2, 0xF7C6, 0x0080, (_, __) => Changed(), "XOSC");
            xosc32k = DefineStore(0x14, 2, 0x1FEE, 0x0080, (_, __) => Changed(), "XOSC32K");
            osc32k = DefineStore(0x18, 4, 0x007F_1FCE, 0x003F_0080, (_, __) => Changed(), "OSC32K");
            DefineStore(0x1C, 1, 0x9F, 0x1F, name: "OSCULP32K");
            osc8m = DefineStore(0x20, 4, 0xC0FF_03C2, 0x8000_0382, (_, __) => Changed(), "OSC8M");
            dfllControl = DefineStore(0x24, 2, 0x0FEE, 0x0080, (_, __) => Changed(), "DFLLCTRL");
            DefineStore(0x28, 4, 0x0000_FFFF, 0, name: "DFLLVAL");
            dfllMultiply = DefineStore(0x2C, 4, 0xFFFF_FFFF, 0, (_, __) => Changed(), "DFLLMUL");
            DefineStore(0x30, 1, 0x00, 0, name: "DFLLSYNC");
            DefineStore(0x34, 4, 0x0FFF_F05E, 0, name: "BOD33");
            DefineStore(0x40, 4, 0x07FF_0006, 0, name: "VREF");
            dpllControlA = DefineStore(0x44, 1, 0xC2, 0x80, (_, __) => Changed(), "DPLLCTRLA");
            dpllRatio = DefineStore(0x48, 4, 0x000F_0FFF, 0, (_, __) => Changed(), "DPLLRATIO");
            dpllControlB = DefineStore(0x4C, 4, 0x07FF_17FF, 0, (_, __) => Changed(), "DPLLCTRLB");
            Define(0x50, 1, () => DpllEnabled ? 0x7u : 0u, (_, __) => { }, "DPLLSTATUS");
        }

        public override void Reset()
        {
            base.Reset();
            flags = 0;
            lastReady = Ready;
            IRQ.Unset();
        }

        public GPIO IRQ { get; }

        /// <summary>The generic clock controller (for the DFLL and DPLL references).</summary>
        public SAMD1x_GCLK Gclk { get; set; }

        public event Action ClocksChanged;

        /// <summary>Frequency of a GCLK source (GENCTRL.SRC numbering).</summary>
        public long SourceFrequency(int source)
        {
            switch(source)
            {
            case 0: // XOSC
                return xosc.Bit(1) ? xoscFrequency : 0;
            case 3: // OSCULP32K
                return 32768;
            case 4: // OSC32K
                return osc32k.Bit(1) ? (osc32k.Bit(2) ? 32768 : 1024) : 0;
            case 5: // XOSC32K
                return xosc32k.Bit(1) ? (xosc32k.Bit(3) ? 32768 : 1024) : 0;
            case 6: // OSC8M
                return osc8m.Bit(1) ? 8000000L >> (int)osc8m.Field(8, 2) : 0;
            case 7: // DFLL48M
                if(!dfllControl.Bit(1))
                {
                    return 0;
                }
                if(dfllControl.Bit(2))
                {
                    var reference = Gclk?.ChannelFrequency(0) ?? 0;
                    return reference * (dfllMultiply.Value & 0xFFFF);
                }
                return 48000000;
            case 8: // FDPLL96M
            {
                if(!DpllEnabled)
                {
                    return 0;
                }
                long reference;
                switch(dpllControlB.Field(4, 2))
                {
                case 0:
                    reference = 32768;
                    break;
                case 1:
                    reference = xoscFrequency / (2 * (dpllControlB.Field(16, 11) + 1));
                    break;
                default:
                    reference = Gclk?.ChannelFrequency(1) ?? 0;
                    break;
                }
                return (long)(reference * (dpllRatio.Field(0, 12) + 1 + dpllRatio.Field(16, 4) / 16.0));
            }
            default:
                return 0;
            }
        }

        protected override void UpdateInterrupts()
        {
            IRQ.Set((flags & interruptEnable.Value) != 0);
        }

        private bool DpllEnabled => dpllControlA.Bit(1);

        private uint Ready
        {
            get
            {
                uint ready = 0;
                ready |= xosc.Bit(1) ? 1u << 0 : 0;
                ready |= xosc32k.Bit(1) ? 1u << 1 : 0;
                ready |= osc32k.Bit(1) ? 1u << 2 : 0;
                ready |= osc8m.Bit(1) ? 1u << 3 : 0;
                // DFLLRDY, and the locks in closed loop (DFLLLCKF, DFLLLCKC)
                ready |= 1u << 4;
                ready |= dfllControl.Bit(1) && dfllControl.Bit(2) ? (1u << 6) | (1u << 7) : 0;
                ready |= (1u << 9) | (1u << 11);   // BOD33RDY, B33SRDY
                ready |= DpllEnabled ? (1u << 15) | (1u << 16) : 0;   // DPLLLCKR, DPLLLCKF
                return ready;
            }
        }

        private void Changed()
        {
            var ready = Ready;
            flags |= ready & ~lastReady;
            lastReady = ready;
            UpdateInterrupts();
            ClocksChanged?.Invoke();
        }

        private uint flags;
        private uint lastReady;
        private readonly long xoscFrequency;
        private readonly Store interruptEnable;
        private readonly Store xosc;
        private readonly Store xosc32k;
        private readonly Store osc32k;
        private readonly Store osc8m;
        private readonly Store dfllControl;
        private readonly Store dfllMultiply;
        private readonly Store dpllControlA;
        private readonly Store dpllRatio;
        private readonly Store dpllControlB;
    }

    /// <summary>
    /// GCLK of the SAM D09/D10/D11 (DS40001707 chapter 15): six generators and the peripheral channels.
    /// <list type="bullet">
    /// <item>CLKCTRL, GENCTRL and GENDIV are indirect: an 8-bit write of the ID selects what reads show; a wider
    /// write configures the channel or generator its ID field names.</item>
    /// <item>A generator divides its source by DIV (DIVSEL: 2^(DIV+1)); generator 1 can feed the others (SRC 2).
    /// Generator 0 is the main clock: OSC8M at reset.</item>
    /// <item><see cref="ChannelFrequency"/> gives the clock of a peripheral channel; <c>ClocksChanged</c> fires
    /// on any change. The CPU clock (generator 0 / PM.CPUSEL) sets the SysTick frequency of <c>nvic</c> and the
    /// speed of <c>cpu</c> (one instruction per clock).</item>
    /// </list>
    /// </summary>
    public class SAMD1x_GCLK : SAMD1x_Peripheral, IKnownSize
    {
        public SAMD1x_GCLK(IMachine machine, SAMD1x_SYSCTRL sysctrl, IHasFrequency nvic = null, CPU.TranslationCPU cpu = null) : base(machine, 0x10)
        {
            this.cpu = cpu;
            this.sysctrl = sysctrl;
            this.nvic = nvic;
            sysctrl.Gclk = this;
            sysctrl.ClocksChanged += Changed;
            Define(0x0, 1, () => 0, (value, mask) =>
            {
                if((value & mask & 1) != 0)
                {
                    Reset();
                }
            }, "CTRL");
            Define(0x1, 1, () => 0, (_, __) => { }, "STATUS");
            Define(0x2, 2, () =>
            {
                var c = channelSelect;
                return (uint)c | ((uint)channelGenerator[c] << 8) | (channelEnabled[c] ? 1u << 14 : 0) | (channelLocked[c] ? 1u << 15 : 0);
            }, (value, mask) =>
            {
                var id = (int)(value & 0x3F);
                if(id >= Channels)
                {
                    return;
                }
                channelSelect = id;
                if((mask & 0xFF00) == 0 || channelLocked[id])
                {
                    return;
                }
                channelGenerator[id] = (int)((value >> 8) & 0xF);
                channelEnabled[id] = (value & (1u << 14)) != 0;
                channelLocked[id] = (value & (1u << 15)) != 0;
                Changed();
            }, "CLKCTRL");
            Define(0x4, 4, () =>
            {
                var g = generatorSelect;
                return (uint)g | generatorControl[g];
            }, (value, mask) =>
            {
                var id = (int)(value & 0xF);
                if(id >= Generators)
                {
                    return;
                }
                generatorSelect = id;
                if((mask & 0xFFFFFF00) == 0)
                {
                    return;
                }
                generatorControl[id] = value & 0x003F_1F00;
                Changed();
            }, "GENCTRL");
            Define(0x8, 4, () =>
            {
                var g = divisionSelect;
                return (uint)g | (generatorDivision[g] << 8);
            }, (value, mask) =>
            {
                var id = (int)(value & 0xF);
                if(id >= Generators)
                {
                    return;
                }
                divisionSelect = id;
                if((mask & 0xFFFFFF00) == 0)
                {
                    return;
                }
                generatorDivision[id] = (value >> 8) & (id == 1 ? 0xFFFFu : 0xFFu);
                Changed();
            }, "GENDIV");
            ResetState();
        }

        public override void Reset()
        {
            base.Reset();
            ResetState();
            Changed();
        }

        /// <summary>Clock of peripheral channel <paramref name="id"/> (0 when it is off).</summary>
        public long ChannelFrequency(int id)
        {
            if(id < 0 || id >= Channels || !channelEnabled[id])
            {
                return 0;
            }
            return GeneratorFrequency(channelGenerator[id]);
        }

        /// <summary>Clock of generator <paramref name="generator"/>, 0 when disabled.</summary>
        public long GeneratorFrequency(int generator, int depth = 0)
        {
            if(generator < 0 || generator >= Generators || depth > 2)
            {
                return 0;
            }
            var control = generatorControl[generator];
            if((control & (1u << 16)) == 0)
            {
                return 0;
            }
            var source = (int)((control >> 8) & 0x1F);
            var frequency = source == 2 ? GeneratorFrequency(1, depth + 1) : sysctrl.SourceFrequency(source);
            var divider = generatorDivision[generator];
            if((control & (1u << 20)) != 0)
            {
                return frequency >> (int)Math.Min(divider + 1, 31);
            }
            return frequency / Math.Max(divider, 1);
        }

        /// <summary>The power manager, for the CPU clock divider.</summary>
        public SAMD1x_PM PowerManager { get; set; }

        public long CpuFrequency => GeneratorFrequency(0) >> (PowerManager?.CpuDivider ?? 0);

        public event Action ClocksChanged;

        public void Changed()
        {
            var cpu = CpuFrequency;
            if(cpu > 0 && cpu != lastCpuFrequency)
            {
                if(nvic != null)
                {
                    nvic.Frequency = (ulong)cpu;
                }
                // a Cortex-M0+ runs about one instruction per clock
                if(this.cpu != null)
                {
                    this.cpu.PerformanceInMips = (uint)Math.Max(1, cpu / 1000000);
                }
                this.Log(LogLevel.Debug, "CPU clock {0} Hz", cpu);
            }
            lastCpuFrequency = cpu;
            ClocksChanged?.Invoke();
        }

        private void ResetState()
        {
            for(var i = 0; i < Channels; i++)
            {
                channelGenerator[i] = 0;
                channelEnabled[i] = false;
                channelLocked[i] = false;
            }
            for(var i = 0; i < Generators; i++)
            {
                generatorControl[i] = 0;
                generatorDivision[i] = 0;
            }
            // generator 0: OSC8M; generator 2: OSCULP32K; the WDT channel runs from generator 2
            generatorControl[0] = (6u << 8) | (1u << 16);
            generatorControl[2] = (3u << 8) | (1u << 16);
            channelGenerator[WdtChannel] = 2;
            channelEnabled[WdtChannel] = true;
            channelSelect = 0;
            generatorSelect = 0;
            divisionSelect = 0;
        }

        private int channelSelect;
        private int generatorSelect;
        private int divisionSelect;
        private long lastCpuFrequency;
        private readonly int[] channelGenerator = new int[Channels];
        private readonly bool[] channelEnabled = new bool[Channels];
        private readonly bool[] channelLocked = new bool[Channels];
        private readonly uint[] generatorControl = new uint[Generators];
        private readonly uint[] generatorDivision = new uint[Generators];
        private readonly SAMD1x_SYSCTRL sysctrl;
        private readonly IHasFrequency nvic;
        private readonly CPU.TranslationCPU cpu;

        private const int Channels = 0x18;
        private const int Generators = 6;
        private const int WdtChannel = 3;
    }

    /// <summary>
    /// PM of the SAM D09/D10/D11 (DS40001707 chapter 16): clock dividers and masks, sleep mode, reset cause.
    /// RCAUSE is POR at power-on, then the cause a model reported with <see cref="SetResetCause"/> (WDT, external)
    /// or SYST (system reset request, monitor reset). CKRDY is always set.
    /// </summary>
    public class SAMD1x_PM : SAMD1x_Peripheral, IKnownSize
    {
        public SAMD1x_PM(IMachine machine, SAMD1x_GCLK gclk = null) : base(machine, 0x40)
        {
            this.gclk = gclk;
            if(gclk != null)
            {
                gclk.PowerManager = this;
            }
            DefineStore(0x00, 1, 0x00, 0, name: "CTRL");
            DefineStore(0x01, 1, 0x03, 0, name: "SLEEP");
            DefineStore(0x02, 1, 0x01, 0, name: "EXTCTRL");
            cpuSelect = DefineStore(0x08, 1, 0x07, 0, (_, __) => gclk?.Changed(), "CPUSEL");
            DefineStore(0x09, 1, 0x07, 0, name: "APBASEL");
            DefineStore(0x0A, 1, 0x07, 0, name: "APBBSEL");
            DefineStore(0x0B, 1, 0x07, 0, name: "APBCSEL");
            DefineStore(0x14, 4, 0x7F, 0x7F, name: "AHBMASK");
            DefineStore(0x18, 4, 0x7F, 0x7F, name: "APBAMASK");
            DefineStore(0x1C, 4, 0x3F, 0x3F, name: "APBBMASK");
            DefineStore(0x20, 4, 0x3FFFF, 0x10000, name: "APBCMASK");
            var enable = NewStore();
            interruptEnable = enable;
            DefineInterruptRegisters(0x34, 0x35, 0x36, 1, enable, () => 1, _ => { });
            Define(0x38, 1, () => resetCause, (_, __) => { }, "RCAUSE");
            IRQ = new GPIO();
        }

        public override void Reset()
        {
            base.Reset();
            resetCause = pendingCause ?? Syst;
            pendingCause = null;
            IRQ.Unset();
        }

        public GPIO IRQ { get; }

        public int CpuDivider => (int)cpuSelect.Value;

        /// <summary>The cause of the next reset (RCAUSE bit: 4 EXT, 5 WDT, 6 SYST).</summary>
        public void SetResetCause(int bit)
        {
            pendingCause = 1u << bit;
        }

        protected override void UpdateInterrupts()
        {
            IRQ.Set((interruptEnable.Value & 1) != 0);
        }

        private uint resetCause = 1;   // POR
        private uint? pendingCause;
        private readonly Store cpuSelect;
        private readonly Store interruptEnable;
        private readonly SAMD1x_GCLK gclk;

        private const uint Syst = 1u << 6;
    }
}
