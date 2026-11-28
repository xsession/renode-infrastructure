//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;
using System.Collections.Generic;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// <summary>
    /// EVSYS of the SAM D09/D10/D11 (DS40001707 chapter 24): six channels from 44 generators to 18 users.
    /// <list type="bullet">
    /// <item>CHANNEL and USER are indirect (an 8-bit write of the channel / user number selects what reads
    /// show). A channel carries the events of its EVGEN; a user takes the channel USER.CHANNEL - 1.</item>
    /// <item>Models report events with <see cref="Generate"/> (generator numbers as EVSYS_ID_GEN_*) and take them
    /// with <see cref="RegisterUser"/> (EVSYS_ID_USER_*). CHANNEL.SWEVT fires a channel from software.</item>
    /// <item>Level generators (EIC lines): an asynchronous channel (PATH 2) passes the level to its users, the other
    /// paths turn the edges EDGSEL selects into pulses. Users that need the level (TCC faults, capture) see it.</item>
    /// <item>All paths deliver at once; EVD flags the event of a channel (it can interrupt), OVR is never set.
    /// CHSTATUS shows every user ready and no channel busy.</item>
    /// </list>
    /// </summary>
    public class SAMD1x_EVSYS : SAMD1x_Peripheral, IKnownSize
    {
        public SAMD1x_EVSYS(IMachine machine) : base(machine, 0x20)
        {
            IRQ = new GPIO();
            Define(0x00, 1, () => 0, (value, mask) =>
            {
                if((value & mask & 1) != 0)
                {
                    Reset();
                }
            }, "CTRL");
            Define(0x04, 4, () => (uint)channelSelect | channelConfiguration[channelSelect], (value, mask) =>
            {
                var channel = (int)(value & 0xF);
                if(channel >= Channels)
                {
                    return;
                }
                channelSelect = channel;
                if((mask & 0xFFFFFF00) == 0)
                {
                    return;
                }
                channelConfiguration[channel] = value & 0x0F7F_0000;
                if((value & (1u << 8)) != 0)
                {
                    Fire(channel);
                }
            }, "CHANNEL");
            Define(0x08, 2, () => (uint)userSelect | ((uint)userChannel[userSelect] << 8), (value, mask) =>
            {
                var user = (int)(value & 0x1F);
                if(user >= Users)
                {
                    return;
                }
                userSelect = user;
                if((mask & 0xFF00) != 0)
                {
                    userChannel[user] = (int)((value >> 8) & 0x1F);
                }
            }, "USER");
            Define(0x0C, 4, () => (1u << Channels) - 1, (_, __) => { }, "CHSTATUS");
            interruptEnable = NewStore();
            DefineInterruptRegisters(0x10, 0x14, 0x18, 4, interruptEnable, () => flags, value => flags &= ~value);
        }

        public override void Reset()
        {
            base.Reset();
            Array.Clear(channelConfiguration, 0, channelConfiguration.Length);
            Array.Clear(userChannel, 0, userChannel.Length);
            Array.Clear(channelLevel, 0, channelLevel.Length);
            channelSelect = 0;
            userSelect = 0;
            flags = 0;
            IRQ.Unset();
        }

        public GPIO IRQ { get; }

        /// <summary>Generator <paramref name="generator"/> (EVSYS_ID_GEN_*) has an event: a pulse, or (for a
        /// generator whose output is a level, e.g. an EIC line with level sensing) the new <paramref name="level"/>.</summary>
        public void Generate(int generator, bool? level = null)
        {
            for(var channel = 0; channel < Channels; channel++)
            {
                if((int)((channelConfiguration[channel] >> 16) & 0x7F) == generator)
                {
                    Fire(channel, level);
                }
            }
        }

        /// <summary>User <paramref name="user"/> (EVSYS_ID_USER_*) takes event pulses with <paramref name="handler"/>.</summary>
        public void RegisterUser(int user, Action handler)
        {
            RegisterLevelUser(user, level =>
            {
                if(level)
                {
                    handler();
                }
            });
        }

        /// <summary>User <paramref name="user"/> sees the event signal itself: a pulse is true then false; an
        /// asynchronous channel passes a level generator's level, a synchronous or resynchronized one pulses on the
        /// edges CHANNEL.EDGSEL selects.</summary>
        public void RegisterLevelUser(int user, Action<bool> handler)
        {
            if(!users.TryGetValue(user, out var list))
            {
                users[user] = list = new List<Action<bool>>();
            }
            list.Add(handler);
        }

        protected override void UpdateInterrupts()
        {
            IRQ.Set((flags & interruptEnable.Value) != 0);
        }

        private void Fire(int channel, bool? level = null)
        {
            if(level.HasValue)
            {
                var previous = channelLevel[channel];
                channelLevel[channel] = level.Value;
                var path = (channelConfiguration[channel] >> 24) & 3;
                if(path == 2)
                {
                    // asynchronous: the level goes straight through (no EVD flag on this path)
                    if(previous != level.Value)
                    {
                        Deliver(channel, level.Value);
                    }
                    return;
                }
                var edge = (channelConfiguration[channel] >> 26) & 3;
                var rising = level.Value && !previous;
                var falling = !level.Value && previous;
                if(!((rising && (edge & 1) != 0) || (falling && (edge & 2) != 0)))
                {
                    return;
                }
            }
            flags |= 1u << (8 + channel);
            UpdateInterrupts();
            Deliver(channel, true);
            Deliver(channel, false);
        }

        private void Deliver(int channel, bool level)
        {
            for(var user = 0; user < Users; user++)
            {
                if(userChannel[user] == channel + 1 && users.TryGetValue(user, out var handlers))
                {
                    foreach(var handler in handlers)
                    {
                        handler(level);
                    }
                }
            }
        }

        private int channelSelect;
        private int userSelect;
        private uint flags;
        private readonly uint[] channelConfiguration = new uint[Channels];
        private readonly int[] userChannel = new int[Users];
        private readonly bool[] channelLevel = new bool[Channels];
        private readonly Dictionary<int, List<Action<bool>>> users = new Dictionary<int, List<Action<bool>>>();
        private readonly Store interruptEnable;

        private const int Channels = 6;
        private const int Users = 18;
    }

    /// <summary>
    /// EIC of the SAM D09/D10/D11 (DS40001707 chapter 20): EXTINT0-7 and NMI from the pins (function A).
    /// <list type="bullet">
    /// <item>CONFIG0 SENSEn: rise, fall, both, high, low (levels stay pending while they hold). The pin's
    /// EXTINT number comes from the pin map; the pin must select function A (PINCFG.PMUXEN, PMUX A).</item>
    /// <item>INTFLAG (write one to clear), INTENSET/INTENCLR; EVCTRL.EXTINTEOn makes EXTINTn an event
    /// (EVSYS_ID_GEN_EIC_EXTINT_n = 12 + n). NMICTRL / NMIFLAG for PA14; <c>NMI</c> is its output.</item>
    /// </list>
    /// </summary>
    public class SAMD1x_EIC : SAMD1x_Peripheral, IKnownSize
    {
        public SAMD1x_EIC(IMachine machine, SAMD1x_PORT port, SAMD1x_EVSYS evsys = null) : base(machine, 0x20)
        {
            this.port = port;
            this.evsys = evsys;
            IRQ = new GPIO();
            NMI = new GPIO();
            control = DefineStore(0x00, 1, 0x03, 0, (_, value) =>
            {
                if((value & 1) != 0)
                {
                    Reset();
                }
                Update(-1, false);
            }, "CTRL");
            Define(0x01, 1, () => 0, (_, __) => { }, "STATUS");
            nmiControl = DefineStore(0x02, 1, 0x0F, 0, (_, __) => Update(-1, false), "NMICTRL");
            Define(0x03, 1, () => nmiFlag ? 1u : 0u, (value, mask) =>
            {
                if((value & mask & 1) != 0)
                {
                    nmiFlag = false;
                    Update(-1, false);
                }
            }, "NMIFLAG");
            eventControl = DefineStore(0x04, 4, 0xFF, name: "EVCTRL");
            interruptEnable = NewStore();
            DefineInterruptRegisters(0x08, 0x0C, 0x10, 4, interruptEnable, () => flags, value =>
            {
                flags &= ~value;
                // a level that still holds is pending again
                Update(-1, false);
            });
            DefineStore(0x14, 4, 0xFF, name: "WAKEUP");
            configuration = DefineStore(0x18, 4, 0xFFFFFFFF, 0, (_, __) => Update(-1, false), "CONFIG0");
            port.PinChanged += (pin, level) => Update(pin, level);
        }

        public override void Reset()
        {
            base.Reset();
            flags = 0;
            nmiFlag = false;
            IRQ.Unset();
            NMI.Unset();
        }

        public GPIO IRQ { get; }

        public GPIO NMI { get; }

        protected override void UpdateInterrupts()
        {
            IRQ.Set((flags & interruptEnable.Value) != 0);
            NMI.Set(nmiFlag);
        }

        private bool Enabled => control.Bit(1);

        private static bool Detect(uint sense, bool edge, bool level)
        {
            switch(sense)
            {
            case 1:
                return edge && level;
            case 2:
                return edge && !level;
            case 3:
                return edge;
            case 4:
                return level;
            case 5:
                return !level;
            default:
                return false;
            }
        }

        private void Update(int changedPin, bool changedLevel)
        {
            for(var pin = 0; pin < PinMap.Length; pin++)
            {
                var line = PinMap[pin];
                if(line < 0 || port.SelectedFunction(pin) != 0)
                {
                    continue;
                }
                var edge = pin == changedPin;
                var level = edge ? changedLevel : port.GetPinLevel(pin);
                if(line == NmiLine)
                {
                    if(Detect(nmiControl.Field(0, 3), edge, level) && !nmiFlag)
                    {
                        nmiFlag = true;
                    }
                    continue;
                }
                if(!Enabled)
                {
                    continue;
                }
                var sense = configuration.Field(4 * line, 3);
                var detected = Detect(sense, edge, level);
                if(detected)
                {
                    flags |= 1u << line;
                }
                if(eventControl.Bit(line))
                {
                    if(sense >= 4)
                    {
                        // level sensing: the event output is the detection level
                        if(detected != lineLevel[line])
                        {
                            lineLevel[line] = detected;
                            evsys?.Generate(12 + line, detected);
                        }
                    }
                    else if(detected)
                    {
                        evsys?.Generate(12 + line);
                    }
                }
            }
            UpdateInterrupts();
        }

        private uint flags;
        private bool nmiFlag;
        private readonly bool[] lineLevel = new bool[8];
        private readonly Store control;
        private readonly Store nmiControl;
        private readonly Store eventControl;
        private readonly Store interruptEnable;
        private readonly Store configuration;
        private readonly SAMD1x_PORT port;
        private readonly SAMD1x_EVSYS evsys;

        private const int NmiLine = 8;

        // EXTINT of each PA pin with function A (SAM D10 / D11 pinout); 8 = NMI, -1 = none
        private static readonly int[] PinMap =
        {
            -1, -1, 2, 3, 4, 5, 6, 7, 6, 7, 2, 3, -1, -1, NmiLine, 1,
            0, 1, -1, -1, -1, -1, 6, 7, 4, 5, -1, 7, -1, -1, 2, 3,
        };
    }
}
