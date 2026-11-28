//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// <summary>
    /// TC of the SAM D09/D10/D11 (DS40001707 chapter 29), clocked by its GCLK channel / PRESCALER.
    /// <list type="bullet">
    /// <item>8-bit (top PER), 16-bit or 32-bit counter, up or down (CTRLB.DIR), one-shot (STATUS.STOP when it
    /// stops), CTRLBSET.CMD retrigger / stop.</item>
    /// <item>WAVEGEN: NFRQ and MFRQ toggle WOn on a CCn match (MFRQ: top = CC0), NPWM and MPWM give WOn high
    /// while the count is below CCn (MPWM: top = CC0, CC1 the duty); CTRLC.INVEN inverts. Outputs 0/1 are
    /// WO0/WO1 (connect them to the PORT inputs of the pins' function).</item>
    /// <item>Events in (EVCTRL.TCEI, EVACT): retrigger, count, start, and capture into CCn when CTRLC.CPTENn
    /// (PPW / PWP: period in one, the time since the previous event in the other). Events out: OVF, MC0, MC1.
    /// DMA triggers: OVF, MC0, MC1 (the flags).</item>
    /// <item>INTFLAG OVF / ERR / MC0 / MC1 (write one to clear). READREQ, STATUS.SYNCBUSY: reads are current.</item>
    /// </list>
    /// </summary>
    public class SAMD1x_TC : SAMD1x_Peripheral, INumberedGPIOOutput, IKnownSize
    {
        public SAMD1x_TC(IMachine machine, SAMD1x_GCLK gclk, int clockChannel, SAMD1x_EVSYS evsys = null, int eventGenerator = -1,
            int eventUser = -1, SAMD1x_DMAC dmac = null, int dmaTrigger = -1) : base(machine, 0x20)
        {
            this.gclk = gclk;
            this.clockChannel = clockChannel;
            this.evsys = evsys;
            this.eventGenerator = eventGenerator;
            this.dmac = dmac;
            this.dmaTrigger = dmaTrigger;
            IRQ = new GPIO();
            Connections = new ReadOnlyDictionary<int, IGPIO>(new Dictionary<int, IGPIO> { { 0, new GPIO() }, { 1, new GPIO() } });
            core = new SAMD1x_CounterCore(machine, this, "tc", 2);
            core.Match += OnMatch;
            core.Overflow += OnOverflow;
            control = DefineStore(0x00, 2, 0x3F6F, 0, (old, value) =>
            {
                if((value & 1) != 0)
                {
                    Reset();
                    return;
                }
                Configure();
                if((value & 2) != 0 && (old & 2) == 0)
                {
                    core.Retrigger();
                    UpdateOutputs();
                }
                else if((value & 2) == 0)
                {
                    core.Stop();
                }
            }, "CTRLA");
            DefineStore(0x02, 2, 0xC01F, name: "READREQ");
            Define(0x04, 1, () => controlB, (value, mask) => { controlB &= ~(value & mask & 0x05); Configure(); }, "CTRLBCLR");
            Define(0x05, 1, () => controlB, (value, mask) =>
            {
                controlB |= value & mask & 0x05;
                Configure();
                switch((value & mask) >> 6)
                {
                case 1:
                    core.Retrigger();
                    UpdateOutputs();
                    break;
                case 2:
                    core.Stop();
                    break;
                }
            }, "CTRLBSET");
            controlC = DefineStore(0x06, 1, 0x33, 0, (_, __) => UpdateOutputs(), "CTRLC");
            DefineStore(0x08, 1, 0x01, name: "DBGCTRL");
            eventControl = DefineStore(0x0A, 2, 0x3137, name: "EVCTRL");
            interruptEnable = NewStore();
            DefineInterruptRegisters(0x0C, 0x0D, 0x0E, 1, interruptEnable, () => flags, value => { flags &= ~value; UpdateDma(); });
            Define(0x0F, 1, () => (core.Running ? 0u : 1u << 3), (_, __) => { }, "STATUS");
            Define(0x10, 4, () => (uint)(core.Count & CounterMask), (value, mask) => core.Count = ((uint)core.Count & ~mask | value & mask) & CounterMask, "COUNT");
            Define(0x14, 1, () => period, (value, mask) => { period = value & 0xFF; Configure(); }, "PER");
            Define(0x18, 4, ReadCompare, WriteCompare, "CC0");
            Define(0x1C, 4, () => Mode == Mode32 ? (uint)compare[1] : 0, (value, mask) =>
            {
                if(Mode == Mode32)
                {
                    compare[1] = ((uint)compare[1] & ~mask) | (value & mask);
                    Configure();
                }
            }, "CC1(32)");
            if(evsys != null && eventUser >= 0)
            {
                evsys.RegisterUser(eventUser, OnEvent);
            }
            dmac?.RegisterTrigger(dmaTrigger, () => (flags & 1) != 0);
            dmac?.RegisterTrigger(dmaTrigger + 1, () => (flags & 0x10) != 0);
            dmac?.RegisterTrigger(dmaTrigger + 2, () => (flags & 0x20) != 0);
            gclk.ClocksChanged += Configure;
        }

        public override void Reset()
        {
            base.Reset();
            core.Reset();
            controlB = 0;
            period = 0;
            compare[0] = compare[1] = 0;
            flags = 0;
            toggles[0] = toggles[1] = false;
            lastEventCount = 0;
            IRQ.Unset();
            UpdateOutputs();
        }

        public GPIO IRQ { get; }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        protected override void UpdateInterrupts()
        {
            IRQ.Set((flags & interruptEnable.Value) != 0);
        }

        private int Mode => (int)control.Field(2, 2);

        private int WaveGeneration => (int)control.Field(5, 2);

        private uint CounterMask => Mode == Mode8 ? 0xFFu : Mode == Mode16 ? 0xFFFFu : 0xFFFFFFFFu;

        private uint ReadCompare()
        {
            switch(Mode)
            {
            case Mode8:
                return (uint)(compare[0] & 0xFF) | (uint)((compare[1] & 0xFF) << 8);
            case Mode16:
                return (uint)(compare[0] & 0xFFFF) | (uint)((compare[1] & 0xFFFF) << 16);
            default:
                return (uint)compare[0];
            }
        }

        private void WriteCompare(uint value, uint mask)
        {
            switch(Mode)
            {
            case Mode8:
                if((mask & 0xFF) != 0)
                {
                    compare[0] = value & 0xFF;
                }
                if((mask & 0xFF00) != 0)
                {
                    compare[1] = (value >> 8) & 0xFF;
                }
                break;
            case Mode16:
                if((mask & 0xFFFF) != 0)
                {
                    compare[0] = value & 0xFFFF;
                }
                if((mask & 0xFFFF0000) != 0)
                {
                    compare[1] = value >> 16;
                }
                break;
            default:
                compare[0] = ((uint)compare[0] & ~mask) | (value & mask);
                break;
            }
            Configure();
        }

        private void Configure()
        {
            var prescaler = Prescalers[control.Field(8, 3)];
            core.Frequency = gclk.ChannelFrequency(clockChannel) / prescaler;
            var top = Mode == Mode8 ? period : CounterMask;
            if(WaveGeneration == 1 || WaveGeneration == 3)
            {
                top = (uint)compare[0];
            }
            core.Top = top;
            core.Down = (controlB & 1) != 0;
            core.OneShot = (controlB & 4) != 0;
            // in capture mode the compare registers are not matched
            core.Compare[0] = (controlC.Value & 0x10) != 0 ? ulong.MaxValue : compare[0];
            core.Compare[1] = (controlC.Value & 0x20) != 0 ? ulong.MaxValue : compare[1];
            core.Reschedule();
            UpdateOutputs();
        }

        private void OnMatch(int channel, bool down)
        {
            flags |= 0x10u << channel;
            if(eventControl.Bit(12 + channel))
            {
                evsys?.Generate(eventGenerator + 1 + channel);
            }
            if(WaveGeneration <= 1)
            {
                toggles[channel] = !toggles[channel];
            }
            UpdateOutputs();
            UpdateInterrupts();
            UpdateDma();
        }

        private void OnOverflow(bool up)
        {
            flags |= 1;
            if(eventControl.Bit(8))
            {
                evsys?.Generate(eventGenerator);
            }
            if(!core.Running)
            {
                this.Log(LogLevel.Debug, "One-shot done");
            }
            UpdateOutputs();
            UpdateInterrupts();
            UpdateDma();
        }

        private void OnEvent()
        {
            if(!eventControl.Bit(5) || !control.Bit(1))
            {
                return;
            }
            var count = core.Count;
            switch(eventControl.Field(0, 3))
            {
            case 1: // RETRIGGER
                core.Retrigger();
                break;
            case 2: // COUNT
                core.Count = (core.Count + (core.Down ? CounterMask : 1)) & CounterMask;
                break;
            case 3: // START
                core.Start();
                break;
            case 5: // PPW: period in CC0, pulse in CC1
            case 6: // PWP: period in CC1, pulse in CC0
            {
                var periodChannel = eventControl.Field(0, 3) == 5 ? 0 : 1;
                Capture(periodChannel, count);
                Capture(1 - periodChannel, count - lastEventCount);
                core.Retrigger();
                break;
            }
            default:
                for(var i = 0; i < 2; i++)
                {
                    if((controlC.Value & (0x10u << i)) != 0)
                    {
                        Capture(i, count);
                    }
                }
                break;
            }
            lastEventCount = count;
            UpdateOutputs();
        }

        private void Capture(int channel, ulong value)
        {
            // a capture that is not read before the next one is an error
            if((flags & (0x10u << channel)) != 0)
            {
                flags |= 2;
            }
            compare[channel] = value & CounterMask;
            flags |= 0x10u << channel;
            UpdateInterrupts();
            UpdateDma();
        }

        private void UpdateOutputs()
        {
            var count = core.Count;
            for(var i = 0; i < 2; i++)
            {
                bool level;
                switch(WaveGeneration)
                {
                case 2: // NPWM
                    level = count < compare[i];
                    break;
                case 3: // MPWM: WO0 toggles at the top, WO1 is the PWM
                    level = i == 0 ? toggles[0] : count < compare[1];
                    break;
                default:
                    level = toggles[i];
                    break;
                }
                level &= control.Bit(1);
                level ^= (controlC.Value & (1u << i)) != 0;
                Connections[i].Set(level);
            }
        }

        private void UpdateDma()
        {
            dmac?.TriggerChanged(dmaTrigger);
            dmac?.TriggerChanged(dmaTrigger + 1);
            dmac?.TriggerChanged(dmaTrigger + 2);
        }

        private uint controlB;
        private uint period;
        private uint flags;
        private ulong lastEventCount;
        private readonly ulong[] compare = new ulong[2];
        private readonly bool[] toggles = new bool[2];
        private readonly SAMD1x_CounterCore core;
        private readonly Store control;
        private readonly Store controlC;
        private readonly Store eventControl;
        private readonly Store interruptEnable;
        private readonly SAMD1x_GCLK gclk;
        private readonly int clockChannel;
        private readonly SAMD1x_EVSYS evsys;
        private readonly int eventGenerator;
        private readonly SAMD1x_DMAC dmac;
        private readonly int dmaTrigger;

        private const int Mode16 = 0;
        private const int Mode8 = 1;
        private const int Mode32 = 2;

        private static readonly long[] Prescalers = { 1, 2, 4, 8, 16, 64, 256, 1024 };
    }
}
