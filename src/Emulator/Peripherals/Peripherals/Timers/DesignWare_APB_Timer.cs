//
// Copyright (c) 2010-2026 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Timers
{
    // Synopsys DesignWare APB timers (DW_apb_timers, "snps,dw-apb-timer"), as in the Intel SoC FPGA HPS
    // (Cyclone V, Arria 10). Each of `numberOfTimers` timers has a 0x14 register window at n * 0x14:
    //   0x00 TimerNLoadCount, 0x04 TimerNCurrentValue, 0x08 TimerNControlReg (enable, user-defined mode,
    //   interrupt mask), 0x0C TimerNEOI (read clears), 0x10 TimerNIntStatus.
    // The counter counts down from the load count; at zero it raises its interrupt and reloads the load
    // count (user-defined mode) or 0xFFFFFFFF (free-running mode). The common registers sit at 0xA0
    // (TimersIntStatus), 0xA4 (TimersEOI), 0xA8 (TimersRawIntStatus) and 0xAC (TimersCompVersion).
    // Connections[n] is the interrupt of timer n; IRQ is timer 0.
    public sealed class DesignWare_APB_Timer : IDoubleWordPeripheral, IKnownSize, INumberedGPIOOutput
    {
        public DesignWare_APB_Timer(IMachine machine, ulong frequency, int numberOfTimers = 1, uint componentVersion = 0x3230352A)
        {
            this.componentVersion = componentVersion;
            timers = new Channel[numberOfTimers];
            var connections = new System.Collections.Generic.Dictionary<int, IGPIO>();
            for(var i = 0; i < numberOfTimers; i++)
            {
                timers[i] = new Channel(machine, this, frequency, i);
                connections[i] = timers[i].IRQ;
            }
            Connections = connections;
            Reset();
        }

        public void Reset()
        {
            foreach(var t in timers)
            {
                t.Reset();
            }
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset < timers.Length * ChannelSize)
            {
                return timers[offset / ChannelSize].Read(offset % ChannelSize);
            }
            switch(offset)
            {
            case 0xA0: return Collect(t => t.InterruptStatus);
            case 0xA4:
                foreach(var t in timers)
                {
                    t.ClearInterrupt();
                }
                return 0;
            case 0xA8: return Collect(t => t.RawInterrupt);
            case 0xAC: return componentVersion;
            default:
                this.LogUnhandledRead(offset);
                return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset < timers.Length * ChannelSize)
            {
                timers[offset / ChannelSize].Write(offset % ChannelSize, value);
                return;
            }
            this.LogUnhandledWrite(offset, value);
        }

        public System.Collections.Generic.IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public GPIO IRQ => timers[0].IRQ;

        public ulong Frequency
        {
            get => timers[0].Frequency;
            set
            {
                foreach(var t in timers)
                {
                    t.Frequency = value;
                }
            }
        }

        public long Size => 0x100;

        private uint Collect(System.Func<Channel, bool> bit)
        {
            var result = 0u;
            for(var i = 0; i < timers.Length; i++)
            {
                if(bit(timers[i]))
                {
                    result |= 1u << i;
                }
            }
            return result;
        }

        private readonly Channel[] timers;
        private readonly uint componentVersion;

        private const long ChannelSize = 0x14;

        private sealed class Channel
        {
            public Channel(IMachine machine, IPeripheral owner, ulong frequency, int index)
            {
                this.owner = owner;
                IRQ = new GPIO();
                timer = new LimitTimer(machine.ClockSource, frequency, owner, $"timer{index}", uint.MaxValue, Direction.Descending, false, WorkMode.Periodic, true);
                timer.LimitReached += OnZero;
            }

            public void Reset()
            {
                timer.Reset();
                loadCount = 0;
                control = 0;
                RawInterrupt = false;
                IRQ.Unset();
            }

            public uint Read(long offset)
            {
                switch(offset)
                {
                case 0x00: return loadCount;
                case 0x04: return Enabled ? (uint)timer.Value : 0u;
                case 0x08: return control;
                case 0x0C:
                    ClearInterrupt();
                    return 0;
                case 0x10: return InterruptStatus ? 1u : 0u;
                default:
                    owner.LogUnhandledRead(offset);
                    return 0;
                }
            }

            public void Write(long offset, uint value)
            {
                switch(offset)
                {
                case 0x00:
                    // A new load count of a running timer takes effect at its next reload
                    loadCount = value;
                    break;
                case 0x08:
                    var wasEnabled = Enabled;
                    control = value & 0x7;
                    if(Enabled && !wasEnabled)
                    {
                        Start();
                    }
                    else if(!Enabled)
                    {
                        timer.Enabled = false;
                    }
                    UpdateIRQ();
                    break;
                default:
                    owner.LogUnhandledWrite(offset, value);
                    break;
                }
            }

            public void ClearInterrupt()
            {
                RawInterrupt = false;
                UpdateIRQ();
            }

            public GPIO IRQ { get; }

            public bool RawInterrupt { get; private set; }

            public bool InterruptStatus => RawInterrupt && (control & InterruptMask) == 0;

            public ulong Frequency
            {
                get => timer.Frequency;
                set => timer.Frequency = value;
            }

            private void Start()
            {
                var start = ReloadValue;
                timer.Enabled = false;
                timer.Limit = start == 0 ? 1 : start;
                timer.Value = timer.Limit;
                timer.Enabled = true;
            }

            private void OnZero()
            {
                RawInterrupt = true;
                UpdateIRQ();
                var next = ReloadValue;
                if(next == 0)
                {
                    next = 1;
                }
                if(timer.Limit != next)
                {
                    timer.Limit = next;
                    timer.Value = next;
                }
            }

            private void UpdateIRQ()
            {
                IRQ.Set(Enabled && InterruptStatus);
            }

            private bool Enabled => (control & EnableBit) != 0;

            private uint ReloadValue => (control & UserDefinedMode) != 0 ? loadCount : uint.MaxValue;

            private uint loadCount;
            private uint control;
            private readonly LimitTimer timer;
            private readonly IPeripheral owner;

            private const uint EnableBit = 0x1;
            private const uint UserDefinedMode = 0x2;
            private const uint InterruptMask = 0x4;
        }
    }
}
