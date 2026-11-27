//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Miscellaneous;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Timers
{
    /// <summary>
    /// Multi-Rate Timer of the NXP LPC81x/LPC82x (UM10601 chapter 18): four 31-bit down-counters on the system
    /// clock.
    /// <list type="bullet">
    /// <item>Writing INTVAL starts an idle channel at once. A running channel takes the new value at its next
    /// reload, or at once with LOAD. INTVAL = 0 with LOAD stops it.</item>
    /// <item>Modes: repeat, one-shot, and one-shot bus stall (here a plain one-shot).</item>
    /// <item>INTFLAG/RUN per channel, IRQ_FLAG for all of them, IDLE_CH and MODCFG.</item>
    /// <item>One <c>IRQ</c> for the four channels' INTEN.</item>
    /// </list>
    /// </summary>
    public class LPC8xx_MRT : BasicDoubleWordPeripheral, IKnownSize
    {
        public LPC8xx_MRT(IMachine machine, LPC8xx_SYSCON syscon = null, long frequency = 12000000) : base(machine)
        {
            this.syscon = syscon;
            this.frequency = frequency;
            IRQ = new GPIO();
            for(var i = 0; i < Channels; i++)
            {
                var channel = i;
                timers[i] = new LimitTimer(machine.ClockSource, (ulong)Frequency, this, "mrt" + i, limit: 0x7FFFFFFF, direction: Direction.Descending,
                    workMode: WorkMode.Periodic, eventEnabled: true);
                timers[i].LimitReached += () => OnExpired(channel);
            }
            if(syscon != null)
            {
                syscon.ClocksChanged += () =>
                {
                    foreach(var timer in timers)
                    {
                        if(Frequency > 0)
                        {
                            timer.Frequency = (ulong)Frequency;
                        }
                    }
                };
            }
            DefineRegisters();
        }

        public override void Reset()
        {
            base.Reset();
            for(var i = 0; i < Channels; i++)
            {
                timers[i].Reset();
                flags[i] = false;
                pendingValue[i] = 0;
            }
            IRQ.Unset();
        }

        public long Size => 0x100;

        public GPIO IRQ { get; }

        private long Frequency => syscon?.SystemClock ?? frequency;

        private void Start(int channel, ulong value)
        {
            if(value == 0)
            {
                timers[channel].Enabled = false;
                return;
            }
            timers[channel].Limit = value;
            timers[channel].Value = value;
            timers[channel].Enabled = true;
            pendingValue[channel] = 0;
        }

        private void OnExpired(int channel)
        {
            flags[channel] = true;
            if(mode[channel].Value != 0)
            {
                // one-shot: the channel goes idle
                timers[channel].Enabled = false;
            }
            else if(pendingValue[channel] != 0)
            {
                Start(channel, pendingValue[channel]);
            }
            UpdateInterrupt();
        }

        private void UpdateInterrupt()
        {
            var irq = false;
            for(var i = 0; i < Channels; i++)
            {
                irq |= flags[i] && interruptEnable[i].Value;
            }
            IRQ.Set(irq);
        }

        private void DefineRegisters()
        {
            for(var i = 0; i < Channels; i++)
            {
                var channel = i;
                var offset = 0x10 * channel;
                RegistersCollection.DefineRegister(offset)
                    .WithValueField(0, 31, out interval[channel], writeCallback: (_, val) => { }, name: "IVALUE")
                    .WithFlag(31, FieldMode.Write, name: "LOAD")
                    .WithWriteCallback((_, val) =>
                    {
                        var value = val & 0x7FFFFFFF;
                        var load = (val & 0x80000000) != 0;
                        if(!timers[channel].Enabled || load)
                        {
                            Start(channel, value);
                        }
                        else
                        {
                            // a running repeat channel takes the value at its next reload
                            pendingValue[channel] = value;
                        }
                    });
                RegistersCollection.DefineRegister(offset + 4)
                    .WithValueField(0, 31, FieldMode.Read, valueProviderCallback: _ => timers[channel].Enabled ? timers[channel].Value : 0x7FFFFFFF, name: "VALUE")
                    .WithReservedBits(31, 1);
                RegistersCollection.DefineRegister(offset + 8)
                    .WithFlag(0, out interruptEnable[channel], writeCallback: (_, __) => UpdateInterrupt(), name: "INTEN")
                    .WithValueField(1, 2, out mode[channel], name: "MODE")
                    .WithReservedBits(3, 29);
                RegistersCollection.DefineRegister(offset + 12)
                    .WithFlag(0, FieldMode.Read | FieldMode.WriteOneToClear, valueProviderCallback: _ => flags[channel], writeCallback: (_, val) =>
                    {
                        if(val)
                        {
                            flags[channel] = false;
                            UpdateInterrupt();
                        }
                    }, name: "INTFLAG")
                    .WithFlag(1, FieldMode.Read, valueProviderCallback: _ => timers[channel].Enabled, name: "RUN")
                    .WithReservedBits(2, 30);
            }
            Registers.ModuleConfiguration.Define(this)
                .WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => (31u << 4) | Channels, name: "MODCFG");
            Registers.IdleChannel.Define(this)
                .WithReservedBits(0, 4)
                .WithValueField(4, 4, FieldMode.Read, valueProviderCallback: _ =>
                {
                    for(var i = 0; i < Channels; i++)
                    {
                        if(!timers[i].Enabled)
                        {
                            return (ulong)i;
                        }
                    }
                    return 0;
                }, name: "CHAN")
                .WithReservedBits(8, 24);
            Registers.InterruptFlag.Define(this)
                .WithValueField(0, Channels, valueProviderCallback: _ =>
                {
                    ulong value = 0;
                    for(var i = 0; i < Channels; i++)
                    {
                        value |= flags[i] ? 1UL << i : 0;
                    }
                    return value;
                }, writeCallback: (_, val) =>
                {
                    for(var i = 0; i < Channels; i++)
                    {
                        if((val & (1UL << i)) != 0)
                        {
                            flags[i] = false;
                        }
                    }
                    UpdateInterrupt();
                }, name: "GFLAG")
                .WithReservedBits(Channels, 32 - Channels);
        }

        private readonly LimitTimer[] timers = new LimitTimer[Channels];
        private readonly bool[] flags = new bool[Channels];
        private readonly ulong[] pendingValue = new ulong[Channels];
        private readonly IValueRegisterField[] interval = new IValueRegisterField[Channels];
        private readonly IValueRegisterField[] mode = new IValueRegisterField[Channels];
        private readonly IFlagRegisterField[] interruptEnable = new IFlagRegisterField[Channels];

        private readonly LPC8xx_SYSCON syscon;
        private readonly long frequency;

        private const int Channels = 4;

        private enum Registers
        {
            ModuleConfiguration = 0xF0,
            IdleChannel = 0xF4,
            InterruptFlag = 0xF8,
        }
    }
}
