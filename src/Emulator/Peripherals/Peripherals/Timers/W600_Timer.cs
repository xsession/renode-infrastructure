//
// Copyright (c) 2010-2026 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System.Collections.Generic;
using System.Collections.ObjectModel;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Timers
{
    // WinnerMicro W600/W601 timer block at 0x40010E00 (W601 register manual ch. 18.4, wm_regs.h, wm_timer.c): six 32-bit
    // timers (TIMER0..5 in the SDK, Timer1..6 in the manual). 0x00 TMR_CONFIG (b6:0 prescale = APB MHz - 1, reset 0x27),
    // 0x04 TMR_CSR (5 bits per timer n at 5n: MS_UNIT b0 (1 = ms, 0 = us), ONE_TIME b1 (1 = single, the timer switches
    // itself off), EN b2, INT_EN b3, INT b4 (status, write 1 clears); reset 0x06318C63), 0x08 + 4n TMRn_PRD (period in
    // units). The unit clock is APB / (prescale + 1) for microseconds and a thousandth of that for milliseconds. The status
    // bit is set at every expiry; the interrupt output n is status AND INT_EN (NVIC 26 + n). Not modelled: reading the
    // running count (the block has no count register).
    public class W600_Timer : IDoubleWordPeripheral, IKnownSize, INumberedGPIOOutput
    {
        public W600_Timer(IMachine machine, ulong apbFrequency = 40000000)
        {
            this.apbFrequency = apbFrequency;
            var connections = new Dictionary<int, IGPIO>();
            for(var i = 0; i < NumberOfTimers; i++)
            {
                var n = i;
                irqs[i] = new GPIO();
                connections[i] = irqs[i];
                timers[i] = new LimitTimer(machine.ClockSource, 1000000, this, $"timer{i}", 1, Direction.Ascending,
                    enabled: false, workMode: WorkMode.Periodic, eventEnabled: true);
                timers[i].LimitReached += () => Expired(n);
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(connections);
            Reset();
        }

        public void Reset()
        {
            config = 0x27;
            csr = 0x06318C63;
            for(var i = 0; i < NumberOfTimers; i++)
            {
                period[i] = 0;
                timers[i].Reset();
                irqs[i].Unset();
            }
        }

        public long Size => 0x20;

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public uint ReadDoubleWord(long offset)
        {
            if(offset == 0x00)
            {
                return config;
            }
            if(offset == 0x04)
            {
                return csr;
            }
            if(offset >= 0x08 && offset < 0x08 + 4 * NumberOfTimers)
            {
                return period[(offset - 0x08) / 4];
            }
            this.Log(LogLevel.Warning, "Read from unhandled offset 0x{0:X}", offset);
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset == 0x00)
            {
                config = value & 0x7F;
                for(var i = 0; i < NumberOfTimers; i++)
                {
                    Configure(i, false);
                }
                return;
            }
            if(offset == 0x04)
            {
                var old = csr;
                // INT bits: write 1 clears, writing 0 keeps them
                var status = old & StatusMask & ~value;
                csr = (value & ~StatusMask & 0x3FFFFFFF) | status;
                for(var i = 0; i < NumberOfTimers; i++)
                {
                    var changed = ((old ^ csr) >> (5 * i)) & 0xF;
                    var started = ((csr >> (5 * i + 2)) & 1) != 0 && ((old >> (5 * i + 2)) & 1) == 0;
                    if(changed != 0)
                    {
                        Configure(i, started);
                    }
                    UpdateIRQ(i);
                }
                return;
            }
            if(offset >= 0x08 && offset < 0x08 + 4 * NumberOfTimers)
            {
                var i = (int)(offset - 0x08) / 4;
                period[i] = value;
                Configure(i, true);
                return;
            }
            this.Log(LogLevel.Warning, "Write 0x{0:X} to unhandled offset 0x{1:X}", value, offset);
        }

        private uint Field(int i) => (csr >> (5 * i)) & 0x1F;

        private void Configure(int i, bool restart)
        {
            var f = Field(i);
            var t = timers[i];
            var enabled = (f & 0x4) != 0 && period[i] != 0;
            var unitHz = apbFrequency / (config + 1UL);
            var divider = (f & 0x1) != 0 ? 1000UL : 1UL;
            t.Enabled = false;
            t.Frequency = unitHz;
            t.Divider = divider;
            t.Mode = (f & 0x2) != 0 ? WorkMode.OneShot : WorkMode.Periodic;
            if(period[i] != 0)
            {
                t.Limit = period[i];
            }
            if(restart || !enabled)
            {
                t.Value = 0;
            }
            t.Enabled = enabled;
        }

        private void Expired(int i)
        {
            csr |= 1u << (5 * i + 4);
            if((Field(i) & 0x2) != 0)
            {
                csr &= ~(1u << (5 * i + 2)); // one-shot: the timer switches itself off
            }
            UpdateIRQ(i);
        }

        private void UpdateIRQ(int i)
        {
            var f = Field(i);
            irqs[i].Set((f & 0x10) != 0 && (f & 0x8) != 0);
        }

        private readonly ulong apbFrequency;
        private readonly LimitTimer[] timers = new LimitTimer[NumberOfTimers];
        private readonly GPIO[] irqs = new GPIO[NumberOfTimers];
        private readonly uint[] period = new uint[NumberOfTimers];
        private uint config, csr;

        private const int NumberOfTimers = 6;
        private const uint StatusMask = (1u << 4) | (1u << 9) | (1u << 14) | (1u << 19) | (1u << 24) | (1u << 29);
    }
}
