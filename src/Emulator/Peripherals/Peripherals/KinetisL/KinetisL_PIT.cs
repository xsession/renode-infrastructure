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
using Antmicro.Renode.Peripherals.Miscellaneous;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Timers
{
    /// <summary>
    /// Periodic Interrupt Timer of the Kinetis L family (KL05 RM chapter 32): two 32-bit down-counters on the bus
    /// clock, channel 1 optionally chained to channel 0 (it then counts channel 0 expirations), the 64-bit lifetime
    /// timer (LTMR64H/L) over the chained pair, and one interrupt for both channels. Counting is derived from the
    /// virtual time, so a chained 1 MHz tick costs no events; only enabled interrupts schedule one.
    /// </summary>
    public class KinetisL_PIT : BasicDoubleWordPeripheral, IKnownSize
    {
        public KinetisL_PIT(IMachine machine, KinetisL_SIM sim = null, long frequency = 24000000) : base(machine)
        {
            this.sim = sim;
            this.frequency = frequency;
            IRQ = new GPIO();
            channels = new Channel[] { new Channel(this, 0), new Channel(this, 1) };
            if(sim != null)
            {
                sim.ClocksChanged += OnClocksChanged;
            }
            DefineRegisters();
        }

        public override void Reset()
        {
            base.Reset();
            foreach(var channel in channels)
            {
                channel.Reset();
            }
            IRQ.Unset();
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        public long Frequency => sim?.BusClock ?? frequency;

        private void OnClocksChanged()
        {
            foreach(var channel in channels)
            {
                channel.Rebase();
            }
        }

        private void UpdateInterrupt()
        {
            var irq = false;
            foreach(var channel in channels)
            {
                irq |= channel.Flag && channel.InterruptEnable;
            }
            IRQ.Set(irq);
        }

        private bool Running => !moduleDisable.Value;

        private void DefineRegisters()
        {
            Registers.ModuleControl.Define(this, 0x00000002)
                .WithFlag(0, name: "FRZ")
                .WithFlag(1, out moduleDisable, writeCallback: (_, __) =>
                {
                    foreach(var channel in channels)
                    {
                        channel.Rebase();
                    }
                }, name: "MDIS")
                .WithReservedBits(2, 30);
            Registers.LifetimeHigh.Define(this)
                .WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ =>
                {
                    // reading the high half latches the low half
                    lifetimeLowLatch = channels[0].CurrentValue;
                    return channels[1].CurrentValue;
                }, name: "LTH");
            Registers.LifetimeLow.Define(this)
                .WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => lifetimeLowLatch, name: "LTL");
            for(var i = 0; i < channels.Length; i++)
            {
                var channel = channels[i];
                var offset = 0x100 + 0x10 * i;
                RegistersCollection.DefineRegister(offset)
                    .WithValueField(0, 32, valueProviderCallback: _ => channel.LoadValue, writeCallback: (_, val) => channel.SetLoadValue((uint)val), name: "LDVAL" + i);
                RegistersCollection.DefineRegister(offset + 4)
                    .WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => channel.CurrentValue, name: "CVAL" + i);
                RegistersCollection.DefineRegister(offset + 8)
                    .WithValueField(0, 32, valueProviderCallback: _ => channel.Control, writeCallback: (_, val) =>
                    {
                        channel.SetControl((uint)val);
                        UpdateInterrupt();
                    }, name: "TCTRL" + i);
                RegistersCollection.DefineRegister(offset + 12)
                    .WithFlag(0, FieldMode.Read | FieldMode.WriteOneToClear, valueProviderCallback: _ => channel.Flag, writeCallback: (_, val) =>
                    {
                        if(val)
                        {
                            channel.Flag = false;
                            UpdateInterrupt();
                        }
                    }, name: "TIF")
                    .WithReservedBits(1, 31);
            }
        }

        private uint lifetimeLowLatch;
        private IFlagRegisterField moduleDisable;

        private readonly Channel[] channels;
        private readonly KinetisL_SIM sim;
        private readonly long frequency;

        private class Channel
        {
            public Channel(KinetisL_PIT parent, int index)
            {
                this.parent = parent;
                this.index = index;
            }

            public void Reset()
            {
                LoadValue = 0;
                Control = 0;
                flagLatched = false;
                clearedAt = 0;
                expirationsBase = 0;
                stoppedValue = 0;
                startTicks = 0;
                startValue = 0;
                running = false;
                token++;
            }

            public uint LoadValue { get; private set; }

            public uint Control { get; private set; }

            public bool InterruptEnable => (Control & 0x2) != 0;

            public bool Enabled => (Control & 0x1) != 0;

            public bool Chained => index > 0 && (Control & 0x4) != 0;

            /// <summary>Ticks of this channel's clock since the counter started: bus clock cycles, or for a chained
            /// channel, expirations of the channel below.</summary>
            public ulong Ticks
            {
                get
                {
                    if(!running)
                    {
                        return 0;
                    }
                    if(Chained)
                    {
                        return parent.channels[index - 1].Expirations - startTicks;
                    }
                    return parent.BusTicks - startTicks;
                }
            }

            /// <summary>Times the counter has reached 0 and reloaded since the PIT started.</summary>
            public ulong Expirations
            {
                get
                {
                    if(!running)
                    {
                        return expirationsBase;
                    }
                    var consumed = Ticks;
                    if(consumed <= startValue)
                    {
                        return expirationsBase;
                    }
                    return expirationsBase + 1 + (consumed - startValue - 1) / ((ulong)LoadValue + 1);
                }
            }

            public uint CurrentValue
            {
                get
                {
                    if(!running)
                    {
                        return stoppedValue;
                    }
                    // the counter starts at startValue, counts down to 0 and reloads LDVAL
                    var consumed = Ticks;
                    if(consumed <= startValue)
                    {
                        return (uint)(startValue - consumed);
                    }
                    var after = (consumed - startValue - 1) % ((ulong)LoadValue + 1);
                    return (uint)(LoadValue - after);
                }
            }

            public bool Flag
            {
                get => flagLatched || Expirations > clearedAt;
                set
                {
                    flagLatched = value;
                    if(!value)
                    {
                        clearedAt = Expirations;
                    }
                }
            }

            public void SetLoadValue(uint value)
            {
                // a new LDVAL takes effect at the next reload, unless the timer is stopped
                LoadValue = value;
                if(!running)
                {
                    stoppedValue = value;
                }
                Schedule();
            }

            public void SetControl(uint value)
            {
                var wasEnabled = Enabled && running;
                Control = value & 0x7;
                if(Enabled && !wasEnabled && parent.Running)
                {
                    StartAt(LoadValue);
                }
                else if(!Enabled && wasEnabled)
                {
                    Freeze();
                    token++;
                }
                else
                {
                    Schedule();
                }
            }

            /// <summary>Restarts the count from the current value after a clock or MDIS change.</summary>
            public void Rebase()
            {
                if(!running)
                {
                    if(Enabled && parent.Running)
                    {
                        StartAt(stoppedValue);
                    }
                    return;
                }
                if(!parent.Running)
                {
                    Freeze();
                    return;
                }
                StartAt(CurrentValue);
            }

            private void Freeze()
            {
                stoppedValue = CurrentValue;
                expirationsBase = Expirations;
                running = false;
                token++;
            }

            private void StartAt(uint value)
            {
                if(running)
                {
                    expirationsBase = Expirations;
                }
                running = true;
                startValue = value;
                startTicks = Chained ? parent.channels[index - 1].Expirations : parent.BusTicks;
                Schedule();
            }

            private void Schedule()
            {
                token++;
                if(!running || !InterruptEnable)
                {
                    return;
                }
                // the time to the next expiration, in seconds of virtual time
                var ticksToExpiry = (ulong)CurrentValue + 1;
                double seconds;
                if(Chained)
                {
                    var below = parent.channels[index - 1];
                    seconds = (((double)ticksToExpiry - 1) * ((double)below.LoadValue + 1) + (double)below.CurrentValue + 1) / parent.Frequency;
                }
                else
                {
                    seconds = (double)ticksToExpiry / parent.Frequency;
                }
                var myToken = token;
                parent.machine.ScheduleAction(TimeInterval.FromSeconds(Math.Max(seconds, 1e-9)), _ =>
                {
                    if(myToken != token)
                    {
                        return;
                    }
                    flagLatched = true;
                    parent.UpdateInterrupt();
                    Schedule();
                });
            }

            private ulong startTicks;
            private uint startValue;
            private uint stoppedValue;
            private ulong expirationsBase;
            private bool flagLatched;
            private ulong clearedAt;
            private bool running;
            private ulong token;

            private readonly KinetisL_PIT parent;
            private readonly int index;
        }

        /// <summary>Bus clock cycles since the machine started, from the virtual time.</summary>
        private ulong BusTicks
        {
            get
            {
                var elapsed = machine.ElapsedVirtualTime.TimeElapsed;
                // rebase on frequency changes: ticks accumulated at the previous frequency are kept
                if(Frequency != ticksFrequency)
                {
                    ticksBase += (ulong)((elapsed - ticksBaseTime).TotalSeconds * ticksFrequency);
                    ticksBaseTime = elapsed;
                    ticksFrequency = Frequency;
                }
                return ticksBase + (ulong)((elapsed - ticksBaseTime).TotalSeconds * ticksFrequency);
            }
        }

        private ulong ticksBase;
        private TimeInterval ticksBaseTime;
        private long ticksFrequency;

        private enum Registers
        {
            ModuleControl = 0x0,
            LifetimeHigh = 0xE0,
            LifetimeLow = 0xE4,
        }
    }
}
