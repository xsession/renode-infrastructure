//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;
using System.Runtime.CompilerServices;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Memory;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// <summary>
    /// CRC engine of the NXP LPC8xx (UM10601 chapter 20): CRC-CCITT (0x1021), CRC-16 (0x8005) or CRC-32
    /// (0x04C11DB7). MODE selects bit reversal and complement of the written data and of the sum. SEED
    /// restarts the sum. WR_DATA takes 8-, 16- and 32-bit writes, whose bytes go in memory order.
    /// </summary>
    public class LPC8xx_CRC : IDoubleWordPeripheral, IWordPeripheral, IBytePeripheral, IKnownSize
    {
        public LPC8xx_CRC()
        {
            Reset();
        }

        public void Reset()
        {
            mode = 0;
            crc = 0xFFFF;
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x0:
                return mode;
            case 0x4:
                return seed;
            case 0x8:
                return Sum;
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x0:
                mode = value & 0x3F;
                break;
            case 0x4:
                seed = value;
                crc = value & Mask;
                break;
            case 0x8:
                Feed(value, 4);
                break;
            }
        }

        public ushort ReadWord(long offset) => (ushort)ReadDoubleWord(offset);

        public void WriteWord(long offset, ushort value)
        {
            if(offset == 0x8)
            {
                Feed(value, 2);
            }
            else
            {
                WriteDoubleWord(offset, value);
            }
        }

        public byte ReadByte(long offset) => (byte)ReadDoubleWord(offset);

        public void WriteByte(long offset, byte value)
        {
            if(offset == 0x8)
            {
                Feed(value, 1);
            }
            else
            {
                WriteDoubleWord(offset, value);
            }
        }

        public long Size => 0x1000;

        private int Width => (mode & 3) == 2 ? 32 : 16;

        private uint Polynomial => (mode & 3) == 0 ? 0x1021u : (mode & 3) == 1 ? 0x8005u : 0x04C11DB7u;

        private uint Mask => Width == 32 ? 0xFFFFFFFFu : 0xFFFFu;

        private uint Sum
        {
            get
            {
                var sum = crc;
                if((mode & 0x10) != 0)
                {
                    sum = Reverse(sum, Width);
                }
                if((mode & 0x20) != 0)
                {
                    sum = ~sum;
                }
                return sum & Mask;
            }
        }

        private static uint Reverse(uint value, int bits)
        {
            uint result = 0;
            for(var i = 0; i < bits; i++)
            {
                if((value & (1u << i)) != 0)
                {
                    result |= 1u << (bits - 1 - i);
                }
            }
            return result;
        }

        private void Feed(uint data, int bytes)
        {
            if((mode & 0x8) != 0)
            {
                data = ~data;
            }
            for(var i = 0; i < bytes; i++)
            {
                var b = (data >> (8 * i)) & 0xFF;
                if((mode & 0x4) != 0)
                {
                    b = Reverse(b, 8);
                }
                crc ^= b << (Width - 8);
                for(var bit = 0; bit < 8; bit++)
                {
                    var top = (crc & (1u << (Width - 1))) != 0;
                    crc = (crc << 1) & Mask;
                    if(top)
                    {
                        crc ^= Polynomial;
                    }
                }
            }
        }

        private uint mode;
        private uint seed;
        private uint crc;
    }

    /// <summary>
    /// Self wake-up timer of the NXP LPC81x (UM10601 chapter 17): a 32-bit down-counter on IRC/16 (750 kHz,
    /// CLKSEL = 0) or the 10 kHz low-power oscillator (CLKSEL = 1). A COUNT write starts it. At 0 it stops and sets
    /// ALARMFLAG, which raises <c>IRQ</c>. CLEARCTR stops and clears it.
    /// </summary>
    public class LPC8xx_WKT : BasicDoubleWordPeripheral, IKnownSize
    {
        public LPC8xx_WKT(IMachine machine) : base(machine)
        {
            IRQ = new GPIO();
            timer = new LimitTimer(machine.ClockSource, IrcDiv16, this, "wkt", limit: 0xFFFFFFFF, direction: Direction.Descending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            timer.LimitReached += () =>
            {
                alarm.Value = true;
                IRQ.Set(true);
            };
            DefineRegisters();
        }

        public override void Reset()
        {
            base.Reset();
            timer.Reset();
            IRQ.Unset();
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        private void DefineRegisters()
        {
            Registers.Control.Define(this)
                .WithFlag(0, out lowPowerClock, writeCallback: (_, val) => timer.Frequency = val ? LowPowerOscillator : IrcDiv16, name: "CLKSEL")
                .WithFlag(1, out alarm, FieldMode.Read | FieldMode.WriteOneToClear, writeCallback: (_, val) =>
                {
                    if(val)
                    {
                        IRQ.Set(false);
                    }
                }, name: "ALARMFLAG")
                .WithFlag(2, FieldMode.Write, writeCallback: (_, val) =>
                {
                    if(val)
                    {
                        timer.Enabled = false;
                        timer.Value = 0;
                    }
                }, name: "CLEARCTR")
                .WithReservedBits(3, 29);
            Registers.Count.Define(this)
                .WithValueField(0, 32, valueProviderCallback: _ => timer.Enabled ? timer.Value : 0, writeCallback: (_, val) =>
                {
                    if(val == 0)
                    {
                        return;
                    }
                    timer.Limit = val;
                    timer.Value = val;
                    timer.Enabled = true;
                }, name: "VALUE");
        }

        private IFlagRegisterField lowPowerClock;
        private IFlagRegisterField alarm;
        private readonly LimitTimer timer;

        private const ulong IrcDiv16 = 750000;
        private const ulong LowPowerOscillator = 10000;

        private enum Registers
        {
            Control = 0x0,
            Count = 0xC,
        }
    }

    /// <summary>
    /// Windowed watchdog of the NXP LPC8xx (UM10601 chapter 12). It counts down from TC on the watchdog
    /// oscillator divided by 4 (SYSCON WDTOSCCTRL).
    /// <list type="bullet">
    /// <item>MOD.WDEN arms it, and the first feed (0xAA, 0x55) starts it. WDEN, WDRESET and WDPROTECT can only be
    /// set.</item>
    /// <item>WARNINT sets WDINT (interrupt) as the counter passes it. A feed while the counter is above WINDOW
    /// is an error, handled like a time-out.</item>
    /// <item>At 0, WDTOF is set: with WDRESET the machine resets (SYSRSTSTAT.WDT, and WDTOF survives the reset),
    /// otherwise <c>IRQ</c>.</item>
    /// </list>
    /// </summary>
    public class LPC8xx_WWDT : BasicDoubleWordPeripheral, IKnownSize
    {
        public LPC8xx_WWDT(IMachine machine, LPC8xx_SYSCON syscon) : base(machine)
        {
            this.syscon = syscon;
            IRQ = new GPIO();
            timer = new LimitTimer(machine.ClockSource, 1, this, "wwdt", limit: 0xFFFFFF, direction: Direction.Descending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            timer.LimitReached += Timeout;
            warningTimer = new LimitTimer(machine.ClockSource, 1, this, "wwdt-warning", limit: 0xFFFFFF, direction: Direction.Descending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            warningTimer.LimitReached += () =>
            {
                warningFlag.Value = true;
                UpdateInterrupt();
            };
            DefineRegisters();
        }

        public override void Reset()
        {
            base.Reset();
            timer.Reset();
            warningTimer.Reset();
            feedSequence = 0;
            // the time-out flag survives the reset it caused
            timeoutFlag.Value = timedOut.TryGetValue(machine, out var _);
            timedOut.Remove(machine);
            IRQ.Unset();
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        private ulong Frequency => (ulong)Math.Max(1, syscon.WatchdogOscillatorClock / 4);

        private void Feed()
        {
            if(!enable.Value)
            {
                return;
            }
            if(timer.Enabled && timer.Value > window.Value)
            {
                this.Log(LogLevel.Warning, "Fed outside the window (counter 0x{0:X} > WINDOW 0x{1:X})", timer.Value, window.Value);
                Timeout();
                return;
            }
            timer.Frequency = Frequency;
            warningTimer.Frequency = Frequency;
            timer.Limit = Math.Max(0xFF, constant.Value);
            timer.Value = timer.Limit;
            timer.Enabled = true;
            var untilWarning = timer.Limit > warning.Value ? timer.Limit - warning.Value : 0;
            warningTimer.Enabled = false;
            if(untilWarning > 0)
            {
                warningTimer.Limit = untilWarning;
                warningTimer.Value = untilWarning;
                warningTimer.Enabled = true;
            }
        }

        private void Timeout()
        {
            timer.Enabled = false;
            warningTimer.Enabled = false;
            timeoutFlag.Value = true;
            if(resetEnable.Value)
            {
                this.Log(LogLevel.Warning, "Watchdog time-out: reset");
                timedOut.AddOrUpdate(machine, new object());
                STM32.STM32_ResetCause.Record(machine, STM32.STM32_ResetCause.Cause.IndependentWatchdog);
                machine.RequestReset();
                return;
            }
            UpdateInterrupt();
        }

        private void UpdateInterrupt()
        {
            IRQ.Set(warningFlag.Value || (timeoutFlag.Value && !resetEnable.Value));
        }

        private void DefineRegisters()
        {
            Registers.Mode.Define(this)
                .WithFlag(0, out enable, writeCallback: (previous, val) => { if(previous) { enable.Value = true; } }, name: "WDEN")
                .WithFlag(1, out resetEnable, writeCallback: (previous, val) => { if(previous && protect.Value) { resetEnable.Value = true; } }, name: "WDRESET")
                // WDTOF is cleared by writing 0
                .WithFlag(2, out timeoutFlag, writeCallback: (previous, val) => { if(val && !previous) { timeoutFlag.Value = false; } }, name: "WDTOF")
                .WithFlag(3, out warningFlag, FieldMode.Read | FieldMode.WriteOneToClear, name: "WDINT")
                .WithFlag(4, out protect, writeCallback: (previous, val) => { if(previous) { protect.Value = true; } }, name: "WDPROTECT")
                .WithFlag(5, name: "LOCK")
                .WithReservedBits(6, 26)
                .WithWriteCallback((_, __) => UpdateInterrupt());
            Registers.TimerConstant.Define(this, 0xFF)
                .WithValueField(0, 24, out constant, name: "COUNT")
                .WithReservedBits(24, 8);
            Registers.Feed.Define(this)
                .WithValueField(0, 8, FieldMode.Write, writeCallback: (_, val) =>
                {
                    if(val == 0xAA)
                    {
                        feedSequence = 1;
                    }
                    else if(val == 0x55 && feedSequence == 1)
                    {
                        feedSequence = 0;
                        Feed();
                    }
                    else
                    {
                        feedSequence = 0;
                    }
                }, name: "FEED")
                .WithReservedBits(8, 24);
            Registers.TimerValue.Define(this, 0xFF)
                .WithValueField(0, 24, FieldMode.Read, valueProviderCallback: _ => timer.Enabled ? timer.Value : constant.Value, name: "COUNT")
                .WithReservedBits(24, 8);
            Registers.WarningInterrupt.Define(this)
                .WithValueField(0, 10, out warning, name: "WARNINT")
                .WithReservedBits(10, 22);
            Registers.Window.Define(this, 0xFFFFFF)
                .WithValueField(0, 24, out window, name: "WINDOW")
                .WithReservedBits(24, 8);
        }

        private int feedSequence;

        private IFlagRegisterField enable;
        private IFlagRegisterField resetEnable;
        private IFlagRegisterField timeoutFlag;
        private IFlagRegisterField warningFlag;
        private IFlagRegisterField protect;
        private IValueRegisterField constant;
        private IValueRegisterField warning;
        private IValueRegisterField window;

        private readonly LimitTimer timer;
        private readonly LimitTimer warningTimer;
        private readonly LPC8xx_SYSCON syscon;

        private static readonly ConditionalWeakTable<IMachine, object> timedOut = new ConditionalWeakTable<IMachine, object>();

        private enum Registers
        {
            Mode = 0x00,
            TimerConstant = 0x04,
            Feed = 0x08,
            TimerValue = 0x0C,
            WarningInterrupt = 0x14,
            Window = 0x18,
        }
    }

    /// <summary>
    /// Analog comparator of the NXP LPC81x (UM10601 chapter 19).
    /// <list type="bullet">
    /// <item>COMP_VP_SEL/COMP_VM_SEL pick the plus and minus inputs: 0 is the voltage ladder (LAD: Vref × LADSEL /
    /// 31, Vref = VDD or VDDCMP), 1 is ACMP_I1 (PIO0_0), 2 is ACMP_I2 (PIO0_1), 6 is the 0.9 V bandgap. The pin
    /// voltages come from <see cref="SetInputVoltage"/>.</item>
    /// <item>COMPSTAT is the result. EDGESEL picks which edges set COMPEDGE (cleared by EDGECLR), which raises
    /// <c>IRQ</c>.</item>
    /// <item><c>Output</c> is ACMP_O (connect it to the switch matrix input 33).</item>
    /// </list>
    /// </summary>
    public class LPC8xx_ACMP : BasicDoubleWordPeripheral, IKnownSize
    {
        public LPC8xx_ACMP(IMachine machine, double supplyVoltage = 3.3, double vddcmpVoltage = 3.3) : base(machine)
        {
            this.supplyVoltage = supplyVoltage;
            this.vddcmpVoltage = vddcmpVoltage;
            IRQ = new GPIO();
            Output = new GPIO();
            DefineRegisters();
        }

        public override void Reset()
        {
            base.Reset();
            output = false;
            edge = false;
            IRQ.Unset();
        }

        /// <summary>Sets the voltage of comparator input 1 (ACMP_I1) or 2 (ACMP_I2).</summary>
        public void SetInputVoltage(int input, double voltage)
        {
            if(input < 1 || input > 2)
            {
                throw new ArgumentOutOfRangeException(nameof(input));
            }
            inputs[input] = voltage;
            Evaluate();
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        public GPIO Output { get; }

        private double Ladder => ladderEnable.Value ? (ladderReference.Value ? vddcmpVoltage : supplyVoltage) * ladderSelect.Value / 31.0 : 0;

        private double Input(ulong select)
        {
            switch(select)
            {
            case 0:
                return Ladder;
            case 1:
            case 2:
                return inputs[select];
            case 6:
                return 0.9;
            default:
                return 0;
            }
        }

        private void Evaluate()
        {
            var level = Input(plusSelect.Value) > Input(minusSelect.Value);
            if(level != output)
            {
                output = level;
                // EDGESEL: 0 falling, 1 rising, 2/3 both
                var mode = edgeSelect.Value;
                if(mode >= 2 || (mode == 1 && level) || (mode == 0 && !level))
                {
                    if(!edgeClear.Value)
                    {
                        edge = true;
                    }
                }
                Output.Set(level);
            }
            IRQ.Set(edge);
        }

        private void DefineRegisters()
        {
            Registers.Control.Define(this)
                .WithReservedBits(0, 3)
                .WithValueField(3, 2, out edgeSelect, name: "EDGESEL")
                .WithReservedBits(5, 1)
                .WithFlag(6, name: "COMPSA")
                .WithReservedBits(7, 1)
                .WithValueField(8, 3, out plusSelect, name: "COMP_VP_SEL")
                .WithValueField(11, 3, out minusSelect, name: "COMP_VM_SEL")
                .WithReservedBits(14, 6)
                .WithFlag(20, out edgeClear, writeCallback: (_, val) =>
                {
                    if(val)
                    {
                        edge = false;
                    }
                }, name: "EDGECLR")
                .WithFlag(21, FieldMode.Read, valueProviderCallback: _ => output, name: "COMPSTAT")
                .WithReservedBits(22, 1)
                .WithFlag(23, FieldMode.Read, valueProviderCallback: _ => edge, name: "COMPEDGE")
                .WithFlag(24, name: "INTENA")
                .WithValueField(25, 2, name: "HYS")
                .WithReservedBits(27, 5)
                .WithWriteCallback((_, __) => Evaluate());
            Registers.Ladder.Define(this)
                .WithFlag(0, out ladderEnable, name: "LADEN")
                .WithValueField(1, 5, out ladderSelect, name: "LADSEL")
                .WithFlag(6, out ladderReference, name: "LADREF")
                .WithReservedBits(7, 25)
                .WithWriteCallback((_, __) => Evaluate());
        }

        private bool output;
        private bool edge;
        private readonly double[] inputs = new double[3];

        private IValueRegisterField edgeSelect;
        private IValueRegisterField plusSelect;
        private IValueRegisterField minusSelect;
        private IFlagRegisterField edgeClear;
        private IFlagRegisterField ladderEnable;
        private IValueRegisterField ladderSelect;
        private IFlagRegisterField ladderReference;

        private readonly double supplyVoltage;
        private readonly double vddcmpVoltage;

        private enum Registers
        {
            Control = 0x0,
            Ladder = 0x4,
        }
    }

    /// <summary>
    /// Power management unit of the NXP LPC81x (UM10601 chapter 6).
    /// <list type="bullet">
    /// <item>PCON.PM selects what WFI with SLEEPDEEP means (deep-sleep, power-down, deep power-down). SLEEPFLAG
    /// records that the core slept and DPDFLAG a deep power-down (both write one to clear).</item>
    /// <item>GPREG0-3 and DPDCTRL survive a deep power-down.</item>
    /// <item>A WFI with SLEEPDEEP and PM = 3 enters deep power-down (with the core given as <c>cpu</c>). The next
    /// wake-up resets the machine with DPDFLAG set and GPREG/DPDCTRL kept. Wake-ups are an interrupt (the
    /// self-wake-up timer on the low-power oscillator) or a falling edge on input 0, the WAKEUP pin PIO0_4
    /// (unless DPDCTRL.WAKEPAD_DISABLE).</item>
    /// <item>Deep-sleep and power-down (PM = 1/2) set SLEEPFLAG.</item>
    /// </list>
    /// </summary>
    public class LPC8xx_PMU : BasicDoubleWordPeripheral, IKnownSize, IGPIOReceiver
    {
        public LPC8xx_PMU(IMachine machine, Antmicro.Renode.Peripherals.CPU.ICPUWithHooks cpu = null) : base(machine)
        {
            DefineRegisters();
            cpu?.AddHookAtWfiStateChange(OnWfi);
        }

        public void OnGPIO(int number, bool value)
        {
            // the WAKEUP pin: a falling edge ends a deep power-down
            if(number == 0 && !value && wakeupPinLevel && inDeepPowerDown && (deepPowerDownControl.Value & 0x2) == 0)
            {
                WakeFromDeepPowerDown();
            }
            if(number == 0)
            {
                wakeupPinLevel = value;
            }
        }

        private void OnWfi(bool entering)
        {
            if(entering)
            {
                var sleepDeep = (sysbus.ReadDoubleWord(0xE000ED10) & 0x4) != 0;
                if(!sleepDeep)
                {
                    return;
                }
                if(powerMode.Value == 3)
                {
                    this.Log(LogLevel.Info, "Deep power-down");
                    inDeepPowerDown = true;
                }
                else if(powerMode.Value == 1 || powerMode.Value == 2)
                {
                    sleepFlag.Value = true;
                }
                return;
            }
            if(inDeepPowerDown)
            {
                // an interrupt woke the chip: a deep power-down ends in a reset
                WakeFromDeepPowerDown();
            }
        }

        private void WakeFromDeepPowerDown()
        {
            inDeepPowerDown = false;
            this.Log(LogLevel.Info, "Wake-up from deep power-down: reset");
            EnterDeepPowerDown();
        }

        private bool inDeepPowerDown;
        private bool wakeupPinLevel = true;

        public override void Reset()
        {
            // the general purpose registers and the deep power-down flag survive a deep power-down
            var keep = new uint[5];
            for(var i = 0; i < 5; i++)
            {
                keep[i] = RegistersCollection.Read(4 + 4 * i);
            }
            base.Reset();
            if(deepPowerDown)
            {
                for(var i = 0; i < 5; i++)
                {
                    RegistersCollection.Write(4 + 4 * i, keep[i]);
                }
                deepPowerDownFlag.Value = true;
                deepPowerDown = false;
            }
        }

        public void EnterDeepPowerDown()
        {
            deepPowerDown = true;
            machine.RequestReset();
        }

        public long Size => 0x1000;

        private void DefineRegisters()
        {
            Registers.PowerControl.Define(this)
                .WithValueField(0, 3, out powerMode, name: "PM")
                .WithFlag(3, name: "NODPD")
                .WithReservedBits(4, 4)
                .WithFlag(8, out sleepFlag, FieldMode.Read | FieldMode.WriteOneToClear, name: "SLEEPFLAG")
                .WithReservedBits(9, 2)
                .WithFlag(11, out deepPowerDownFlag, FieldMode.Read | FieldMode.WriteOneToClear, name: "DPDFLAG")
                .WithReservedBits(12, 20);
            for(var i = 0; i < 4; i++)
            {
                RegistersCollection.DefineRegister(4 + 4 * i).WithValueField(0, 32, name: "GPDATA" + i);
            }
            Registers.DeepPowerDownControl.Define(this)
                .WithValueField(0, 32, out deepPowerDownControl, name: "DPDCTRL");
        }

        private bool deepPowerDown;
        private IFlagRegisterField deepPowerDownFlag;
        private IFlagRegisterField sleepFlag;
        private IValueRegisterField powerMode;
        private IValueRegisterField deepPowerDownControl;

        private enum Registers
        {
            PowerControl = 0x00,
            DeepPowerDownControl = 0x14,
        }
    }

    /// <summary>
    /// Flash controller of the NXP LPC81x (UM10601 chapter 21): FLASHCFG (wait states), and the signature
    /// generator. FMSSTART/FMSSTOP give the flash word range (4-byte words), and STRTBIST computes the 32-bit
    /// signature into FMSW0 at once. Also used by the IAP model's Read Signature command.
    /// </summary>
    public class LPC8xx_FlashController : BasicDoubleWordPeripheral, IKnownSize
    {
        public LPC8xx_FlashController(IMachine machine, MappedMemory flash) : base(machine)
        {
            this.flash = flash;
            DefineRegisters();
        }

        /// <summary>The signature of flash words <paramref name="first"/> to <paramref name="last"/> (UM10601 21.5.2).</summary>
        public uint Signature(long first, long last)
        {
            uint sign = 0;
            for(var word = first; word <= last && 4 * word < flash.Size; word++)
            {
                var data = flash.ReadDoubleWord(4 * word);
                uint next = 0;
                for(var i = 0; i < 31; i++)
                {
                    next |= (((data >> i) ^ (sign >> (i + 1))) & 1) << i;
                }
                var top = ((data >> 31) ^ sign ^ (sign >> 10) ^ (sign >> 30) ^ (sign >> 31)) & 1;
                sign = next | (top << 31);
            }
            return sign;
        }

        public long Size => 0x1000;

        private void DefineRegisters()
        {
            Registers.FlashConfiguration.Define(this, 0x2)
                .WithValueField(0, 2, name: "FLASHTIM")
                .WithValueField(2, 30, name: "reserved");
            Registers.SignatureStart.Define(this)
                .WithValueField(0, 17, out start, name: "START")
                .WithReservedBits(17, 15);
            Registers.SignatureStop.Define(this)
                .WithValueField(0, 17, out stop, name: "STOPA")
                .WithReservedBits(17, 14)
                .WithFlag(31, valueProviderCallback: _ => false, writeCallback: (_, val) =>
                {
                    if(val)
                    {
                        signature = Signature((long)start.Value, (long)stop.Value);
                    }
                }, name: "STRTBIST");
            Registers.SignatureResult.Define(this)
                .WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => signature, name: "SIG");
        }

        private uint signature;
        private IValueRegisterField start;
        private IValueRegisterField stop;
        private readonly MappedMemory flash;

        private enum Registers
        {
            FlashConfiguration = 0x10,
            SignatureStart = 0x20,
            SignatureStop = 0x24,
            SignatureResult = 0x2C,
        }
    }
}
