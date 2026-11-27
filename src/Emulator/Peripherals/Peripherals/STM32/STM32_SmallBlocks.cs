//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.STM32
{
    /// <summary>
    /// STM32 window watchdog (WWDG): CR (T[6:0], WDGA), CFR (W[6:0], WDGTB at <c>timerBaseBit</c>, EWI), SR (EWIF). The 7-bit down-counter
    /// runs at PCLK / 4096 / 2^WDGTB (<see cref="PclkHz"/>); the early-wakeup interrupt fires at 0x40, a reset is
    /// requested when it passes 0x3F or when CR is written while the counter is above the window W.
    /// </summary>
    public class STM32_WWDG : IDoubleWordPeripheral, IKnownSize, ITimer
    {
        public STM32_WWDG(IMachine machine, long pclkHz = 32000000, int prescalerShift = 0, int timerBaseBit = 7)
        {
            this.timerBaseBit = timerBaseBit; // WDGTB position in CFR: 7 (L0/L4/F4, 2 bits used), 11 (U5/H5, 3 bits)
            this.machine = machine;
            PclkHz = pclkHz;
            this.prescalerShift = prescalerShift;
            IRQ = new GPIO();
            Reset();
        }

        public void Reset()
        {
            token++;
            counter = 0x7F;
            cfr = 0x7F;
            enabled = false;
            ewif = false;
            IRQ.Unset();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x0: return Counter() | (enabled ? 0x80u : 0u);
            case 0x4: return cfr;
            case 0x8: return ewif ? 1u : 0u;
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x0:
                if(enabled && Counter() > (cfr & 0x7F))
                {
                    this.Log(LogLevel.Info, "Refresh outside the window: reset");
                    STM32_ResetCause.Record(machine, STM32_ResetCause.Cause.WindowWatchdog);
                    machine.RequestReset();
                    return;
                }
                counter = value & 0x7F;
                start = machine.ElapsedVirtualTime.TimeElapsed;
                if((value & 0x80) != 0)
                {
                    enabled = true; // WDGA can only be set; it clears on reset
                }
                Schedule();
                return;
            case 0x4:
                cfr = value & 0x3FFF;
                start = machine.ElapsedVirtualTime.TimeElapsed;
                counter = Counter();
                Schedule();
                return;
            case 0x8:
                if((value & 1) == 0)
                {
                    ewif = false;
                    IRQ.Unset();
                }
                return;
            }
        }

        public long PclkHz { get; set; }

        /// <summary>The APB clock (ITimer, so that an RCC that drives its timers' clocks can drive this one too;
        /// with an APB prescaler that RCC gives twice PCLK).</summary>
        public ulong Frequency
        {
            get => (ulong)PclkHz;
            set
            {
                if((long)value == PclkHz)
                {
                    return;
                }
                counter = Counter();
                start = machine.ElapsedVirtualTime.TimeElapsed;
                PclkHz = (long)value;
                Schedule();
            }
        }

        public ulong Value
        {
            get => Counter();
            set { }
        }

        public bool Enabled
        {
            get => enabled;
            set { }
        }

        public GPIO IRQ { get; }

        public long Size => 0x400;

        private double TickSeconds() => 4096.0 * (1 << (int)(((cfr >> timerBaseBit) & (timerBaseBit == 7 ? 0x3u : 0x7u)) + prescalerShift)) / PclkHz;

        private uint Counter()
        {
            if(!enabled)
            {
                return counter;
            }
            var ticks = (long)((machine.ElapsedVirtualTime.TimeElapsed - start).TotalSeconds / TickSeconds());
            return (uint)Math.Max(0, (long)counter - ticks) & 0x7F;
        }

        private void Schedule()
        {
            token++;
            if(!enabled)
            {
                return;
            }
            var t = token;
            var now = Counter();
            if(now > 0x40)
            {
                machine.ScheduleAction(TimeInterval.FromSeconds((now - 0x40) * TickSeconds()), _ =>
                {
                    if(t != token)
                    {
                        return;
                    }
                    if((cfr & 0x200) != 0)
                    {
                        ewif = true;
                        IRQ.Set();
                    }
                    Schedule();
                });
            }
            else
            {
                machine.ScheduleAction(TimeInterval.FromSeconds((now - 0x3F) * TickSeconds() + TickSeconds()), _ =>
                {
                    if(t == token)
                    {
                        this.Log(LogLevel.Info, "Counter passed 0x3F: reset");
                        STM32_ResetCause.Record(machine, STM32_ResetCause.Cause.WindowWatchdog);
                        machine.RequestReset();
                    }
                });
            }
        }

        private readonly IMachine machine;
        private readonly int prescalerShift;
        private readonly int timerBaseBit;
        private uint counter;
        private uint cfr;
        private bool enabled;
        private bool ewif;
        private TimeInterval start;
        private int token;
    }

    /// <summary>
    /// STM32 DBGMCU: IDCODE (DEV_ID and REV_ID given per device), CR (DBG_SLEEP/STOP/STANDBY) and the APB freeze
    /// registers, kept as plain storage.
    /// </summary>
    public class STM32_DBGMCU : IDoubleWordPeripheral, IKnownSize
    {
        public STM32_DBGMCU(IMachine machine, uint idCode = 0x10086417)
        {
            this.idCode = idCode;
        }

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
        }

        public uint ReadDoubleWord(long offset) => offset == 0 ? idCode : regs[(offset / 4) & 0xFF];

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset != 0)
            {
                regs[(offset / 4) & 0xFF] = value;
            }
        }

        public long Size => 0x400;

        private readonly uint idCode;
        private readonly uint[] regs = new uint[0x100];
    }

    /// <summary>
    /// STM32 RNG (L0/L4/U5 register map): CR (RNGEN, IE, CED), SR (DRDY, CECS, SECS, CEIS, SEIS), DR. A new 32-bit
    /// value is ready 46 RNG clocks (about 1 µs) after the previous read; IRQ follows DRDY with IE.
    /// <see cref="InjectSeedError"/> sets SECS/SEIS as the health check would.
    /// </summary>
    public class STM32_RNG : IDoubleWordPeripheral, IKnownSize
    {
        public STM32_RNG(IMachine machine)
        {
            this.machine = machine;
            IRQ = new GPIO();
            Reset();
        }

        public void Reset()
        {
            cr = 0;
            sr = 0;
            IRQ.Unset();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x0: return cr;
            case 0x4: return sr;
            case 0x8:
                if((sr & 1) == 0)
                {
                    return 0;
                }
                sr &= ~1u;
                Update();
                Refill();
                return (uint)random.Next() ^ ((uint)random.Next() << 16);
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x0:
                var was = (cr & 4) != 0;
                cr = value;
                if((cr & 4) != 0 && !was)
                {
                    Refill();
                }
                Update();
                return;
            case 0x4:
                sr &= ~(~value & 0x60); // CEIS/SEIS are cleared by writing 0
                Update();
                return;
            }
        }

        public void InjectSeedError()
        {
            sr |= 0x44;
            sr &= ~1u;
            Update();
        }

        public GPIO IRQ { get; }

        public long Size => 0x400;

        private void Refill()
        {
            machine.ScheduleAction(TimeInterval.FromMicroseconds(1), _ =>
            {
                if((cr & 4) != 0 && (sr & 0x44) == 0)
                {
                    sr |= 1;
                    Update();
                }
            });
        }

        private void Update()
        {
            IRQ.Set((cr & 8) != 0 && (sr & 0x61) != 0);
        }

        private readonly IMachine machine;
        private readonly Random random = new Random(0x5EED);
        private uint cr;
        private uint sr;
    }
}
