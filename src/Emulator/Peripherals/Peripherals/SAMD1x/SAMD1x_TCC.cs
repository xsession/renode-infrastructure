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
    /// TCC of the SAM D09/D10/D11 (DS40001707 chapter 30): a 24-bit counter, four compare/capture channels and
    /// eight waveform outputs, clocked by its GCLK channel / PRESCALER.
    /// <list type="bullet">
    /// <item>WAVE.WAVEGEN: NFRQ and MFRQ toggle channel n on a CCn match (MFRQ: top = CC0); NPWM single slope
    /// (channel n high below CCn); DSCRITICAL / DSBOTTOM / DSTOP / DSBOTH dual slope (OVF at the bottom, the top
    /// or both). WAVE.RAMP: RAMP2 alternates cycles A and B (CC0 drives channel 0 in A, CC1 channel 1 in B),
    /// RAMP2A uses CC0 for channel 0 in A and channel 1 in B; STATUS.IDX is the cycle.</item>
    /// <item>Outputs: WEXCTRL.OTMX maps channels to WO0-7 (CC0-3 twice; CC0/CC1 alternating; all CC0; CC0 then
    /// CC1), DTIENn makes WO[n] the low side (inverted) and WO[n+4] the high side of pair n with the dead times
    /// DTLS / DTHS before their rising edges (single-slope counting up), WAVE.SWAPn swaps a pair, WAVE.POLn inverts a channel, PATT.PGE/PGV override,
    /// DRVCTRL.INVENn inverts. Outputs 0-7 are WO0-7.</item>
    /// <item>Buffers PERB, CCBn, PATTB, WAVEB load at the update (overflow) unless CTRLB.LUPD; STATUS shows them
    /// (PERBV, WAVEBV, PATTBV, CCBVn; write one to clear). Circular buffers (WAVE.CIPEREN, CICCENn) swap value and
    /// buffer at each update. CTRLB.CMD retrigger, stop, update, read-sync; DIR and ONESHOT.</item>
    /// <item>Dithering (CTRLA.RESOLUTION DITH4/5/6): the low 4/5/6 bits of PER and CCn are DITHERCY; over a frame
    /// of 16/32/64 cycles, cycle k is one clock longer (PER) or later (CCn) when
    /// ((k x DITHERCY) mod 2^n) + DITHERCY > 2^n - 1. COUNT reads and writes with the dither bits.</item>
    /// <item>Events: EV0 retrigger / count / start / increment, EV1 retrigger / direction / stop / decrement /
    /// PPW / PWP (period and pulse width: CC0 and CC1, either way round), EVACT 7 a non-recoverable fault;
    /// MCEIn capture into CCn (CTRLA.CPTENn). Out OVF, CNT, MC0-3. DMA triggers OVF, MC0-3.</item>
    /// <item>Recoverable faults A and B (FCTRLA/FCTRLB, from the MC0 / MC1 event inputs; SRC enable or invert):
    /// STATUS.FAULTxIN follows the input, FAULTx and INTFLAG.FAULTx latch it; the outputs are clamped to zero
    /// while it is active (KEEP: to the end of that cycle); RESTART restarts the cycle; HALT HW stops the counter
    /// while the input is active, HALT SW until STATUS.FAULTx is cleared, HALT NR makes it non-recoverable;
    /// CAPTURE CAPT / CAPTMIN / CAPTMAX copy COUNT into CC[CHSEL]. Non-recoverable faults (EV0/EV1 action FAULT):
    /// STATUS.FAULT0/1 and their flags, every output with DRVCTRL.NREn driven to NRVn (the others held low) until
    /// STATUS.FAULTn is cleared with the input inactive. Fault blanking, qualification and filters are not
    /// modelled.</item>
    /// </list>
    /// </summary>
    public class SAMD1x_TCC : SAMD1x_Peripheral, INumberedGPIOOutput, IKnownSize
    {
        public SAMD1x_TCC(IMachine machine, SAMD1x_GCLK gclk, int clockChannel, SAMD1x_EVSYS evsys = null, int eventGenerator = -1,
            int eventUser = -1, SAMD1x_DMAC dmac = null, int dmaTrigger = -1) : base(machine, 0x80)
        {
            this.gclk = gclk;
            this.clockChannel = clockChannel;
            this.evsys = evsys;
            this.eventGenerator = eventGenerator;
            this.dmac = dmac;
            this.dmaTrigger = dmaTrigger;
            IRQ = new GPIO();
            var outputs = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 8; i++)
            {
                outputs[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(outputs);
            // four compare channels, then two dead-time edges per pair (no flags, only output changes)
            core = new SAMD1x_CounterCore(machine, this, "tcc", Channels + 8);
            core.Match += OnMatch;
            core.Overflow += OnOverflow;
            control = DefineStore(0x00, 4, 0x0F00_7F63, 0, (old, value) =>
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
                }
                else if((value & 2) == 0)
                {
                    core.Stop();
                }
                UpdateOutputs();
            }, "CTRLA");
            Define(0x04, 1, () => controlB, (value, mask) => { controlB &= ~(value & mask & 0x1F); Configure(); }, "CTRLBCLR");
            Define(0x05, 1, () => controlB, (value, mask) =>
            {
                controlB |= value & mask & 0x1F;
                Command((value & mask) >> 5);
                Configure();
            }, "CTRLBSET");
            Define(0x08, 4, () => 0, (_, __) => { }, "SYNCBUSY");
            faultControl[0] = DefineStore(0x0C, 4, 0x0FFF_FFFB, name: "FCTRLA");
            faultControl[1] = DefineStore(0x10, 4, 0x0FFF_FFFB, name: "FCTRLB");
            waveExtension = DefineStore(0x14, 4, 0xFFFF_0F03, 0, (_, __) => UpdateOutputs(), "WEXCTRL");
            driveControl = DefineStore(0x18, 4, 0xFFFF_FFFF, 0, (_, __) => UpdateOutputs(), "DRVCTRL");
            DefineStore(0x1E, 1, 0x05, name: "DBGCTRL");
            eventControl = DefineStore(0x20, 4, 0x0F0F_F7FF, name: "EVCTRL");
            interruptEnable = NewStore();
            DefineInterruptRegisters(0x24, 0x28, 0x2C, 4, interruptEnable, () => flags, value => { flags &= ~value; UpdateDma(); });
            Define(0x30, 4, () => Status, (value, mask) => WriteStatus(value & mask), "STATUS");
            Define(0x34, 4, () => (uint)((core.Count << Dither) & CounterMask), (value, mask) =>
            {
                var current = (uint)((core.Count << Dither) & CounterMask);
                core.Count = (((current & ~mask) | (value & mask)) & CounterMask) >> Dither;
            }, "COUNT");
            Define(0x38, 2, () => pattern, (value, mask) => { pattern = (pattern & ~mask) | (value & mask); UpdateOutputs(); }, "PATT");
            Define(0x3C, 4, () => wave, (value, mask) => { wave = ((wave & ~mask) | (value & mask)) & WaveMask; Configure(); }, "WAVE");
            Define(0x40, 4, () => period, (value, mask) => { period = ((period & ~mask) | (value & mask)) & CounterMask; Configure(); }, "PER");
            for(var i = 0; i < Channels; i++)
            {
                var channel = i;
                Define(0x44 + 4 * i, 4, () => compare[channel], (value, mask) =>
                {
                    compare[channel] = ((compare[channel] & ~mask) | (value & mask)) & CounterMask;
                    Configure();
                }, "CC" + i);
                Define(0x70 + 4 * i, 4, () => compareBuffer[channel], (value, mask) =>
                {
                    compareBuffer[channel] = ((compareBuffer[channel] & ~mask) | (value & mask)) & CounterMask;
                    bufferValid |= 1u << (16 + channel);
                }, "CCB" + i);
            }
            Define(0x64, 2, () => patternBuffer, (value, mask) => { patternBuffer = (patternBuffer & ~mask) | (value & mask); bufferValid |= PattBufferValid; }, "PATTB");
            Define(0x68, 4, () => waveBuffer, (value, mask) => { waveBuffer = ((waveBuffer & ~mask) | (value & mask)) & WaveMask; bufferValid |= WaveBufferValid; }, "WAVEB");
            Define(0x6C, 4, () => periodBuffer, (value, mask) => { periodBuffer = ((periodBuffer & ~mask) | (value & mask)) & CounterMask; bufferValid |= PerBufferValid; }, "PERB");
            if(evsys != null && eventUser >= 0)
            {
                evsys.RegisterLevelUser(eventUser, level => OnEventInput(0, level));
                evsys.RegisterLevelUser(eventUser + 1, level => OnEventInput(1, level));
                for(var i = 0; i < Channels; i++)
                {
                    var channel = i;
                    evsys.RegisterLevelUser(eventUser + 2 + i, level => OnChannelEvent(channel, level));
                }
            }
            for(var i = 0; i <= Channels; i++)
            {
                var bit = i == 0 ? 1u : 1u << (15 + i);
                dmac?.RegisterTrigger(dmaTrigger + i, () => (flags & bit) != 0);
            }
            gclk.ClocksChanged += Configure;
        }

        public override void Reset()
        {
            base.Reset();
            core.Reset();
            controlB = 0;
            flags = 0;
            pattern = patternBuffer = 0;
            wave = waveBuffer = 0;
            period = periodBuffer = CounterMask;
            Array.Clear(compare, 0, Channels);
            Array.Clear(compareBuffer, 0, Channels);
            Array.Clear(toggles, 0, Channels);
            Array.Clear(eventLevel, 0, 2);
            Array.Clear(faultInput, 0, 2);
            Array.Clear(faultLatched, 0, 2);
            Array.Clear(clampToCycleEnd, 0, 2);
            Array.Clear(nonRecoverableInput, 0, 2);
            Array.Clear(nonRecoverable, 0, 2);
            bufferValid = 0;
            cycleIndex = 0;
            rampB = false;
            softwareHalt = false;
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

        private uint CounterMask => 0xFFFFFF;

        private int WaveGeneration => (int)(wave & 7);

        private int Ramp => (int)((wave >> 4) & 3);

        private bool IsDualSlope => WaveGeneration >= 4;

        private int Dither
        {
            get
            {
                var resolution = control.Field(5, 2);
                return resolution == 0 ? 0 : (int)resolution + 3;
            }
        }

        private uint Status => (core.Running ? 0u : 1u) | (rampB ? 2u : 0) | bufferValid
            | (faultInput[0] ? 1u << 8 : 0) | (faultInput[1] ? 1u << 9 : 0)
            | (nonRecoverableInput[0] ? 1u << 10 : 0) | (nonRecoverableInput[1] ? 1u << 11 : 0)
            | (faultLatched[0] ? 1u << 12 : 0) | (faultLatched[1] ? 1u << 13 : 0)
            | (nonRecoverable[0] ? 1u << 14 : 0) | (nonRecoverable[1] ? 1u << 15 : 0)
            | CompareOutputs;

        private uint CompareOutputs
        {
            get
            {
                uint result = 0;
                var levels = ChannelLevels(core.Count);
                for(var i = 0; i < Channels; i++)
                {
                    result |= levels[i] ? 1u << (24 + i) : 0;
                }
                return result;
            }
        }

        private void WriteStatus(uint value)
        {
            // buffer valid flags clear by writing one
            bufferValid &= ~(value & (PattBufferValid | WaveBufferValid | PerBufferValid | 0xF0000));
            for(var i = 0; i < 2; i++)
            {
                if((value & (1u << (12 + i))) != 0 && !faultInput[i])
                {
                    faultLatched[i] = false;
                    if(softwareHalt && !faultLatched[0] && !faultLatched[1])
                    {
                        softwareHalt = false;
                        if(Field(faultControl[i], 7, 1) != 0)
                        {
                            core.Retrigger();
                        }
                        else
                        {
                            core.Start();
                        }
                    }
                }
                if((value & (1u << (14 + i))) != 0 && !nonRecoverableInput[i])
                {
                    nonRecoverable[i] = false;
                }
            }
            UpdateOutputs();
        }

        private static uint Field(Store store, int shift, int bits) => store.Field(shift, bits);

        private void Command(uint command)
        {
            switch(command)
            {
            case 1: // RETRIGGER
                core.Retrigger();
                break;
            case 2: // STOP
                core.Stop();
                break;
            case 3: // UPDATE
                LoadBuffers(true);
                break;
            }
            UpdateOutputs();
        }

        /// <summary>One extra clock in cycle k of the dither frame for DITHERCY <paramref name="cycles"/>.</summary>
        private bool DitherExtra(uint cycles)
        {
            var mask = (1u << Dither) - 1;
            var value = (uint)cycleIndex * cycles;
            return (mask & value) + cycles > mask;
        }

        private ulong Effective(uint value)
        {
            if(Dither == 0)
            {
                return value;
            }
            var mask = (1u << Dither) - 1;
            return (value >> Dither) + (DitherExtra(value & mask) ? 1u : 0u);
        }

        private void Configure()
        {
            var prescaler = Prescalers[control.Field(8, 3)];
            core.Frequency = gclk.ChannelFrequency(clockChannel) / prescaler;
            core.Top = WaveGeneration == 1 ? Effective(compare[0]) : Effective(period);
            core.DualSlope = IsDualSlope;
            if(!IsDualSlope)
            {
                core.Down = (controlB & 1) != 0;
            }
            core.OneShot = (controlB & 4) != 0;
            for(var i = 0; i < Channels; i++)
            {
                core.Compare[i] = control.Bit(24 + i) ? ulong.MaxValue : Effective(compare[i]);
            }
            for(var pair = 0; pair < 4; pair++)
            {
                var dti = (waveExtension.Value & (1u << (8 + pair))) != 0;
                core.Compare[Channels + 2 * pair] = dti ? DeadTimeHigh : ulong.MaxValue;
                core.Compare[Channels + 2 * pair + 1] = dti ? PairCompare(pair) + DeadTimeLow : ulong.MaxValue;
            }
            core.Reschedule();
            UpdateOutputs();
        }

        private void LoadBuffers(bool force)
        {
            if((controlB & 2) != 0 && !force)
            {
                return;
            }
            if((wave & (1u << 7)) != 0)
            {
                var swap = period;
                period = periodBuffer;
                periodBuffer = swap;
            }
            else if((bufferValid & PerBufferValid) != 0)
            {
                period = periodBuffer;
            }
            for(var i = 0; i < Channels; i++)
            {
                if((wave & (1u << (8 + i))) != 0)
                {
                    var swap = compare[i];
                    compare[i] = compareBuffer[i];
                    compareBuffer[i] = swap;
                }
                else if((bufferValid & (1u << (16 + i))) != 0)
                {
                    compare[i] = compareBuffer[i];
                }
            }
            if((bufferValid & PattBufferValid) != 0)
            {
                pattern = patternBuffer;
            }
            if((bufferValid & WaveBufferValid) != 0)
            {
                wave = waveBuffer;
            }
            bufferValid &= ~(PattBufferValid | WaveBufferValid | PerBufferValid | 0xF0000u);
            Configure();
        }

        private ulong DeadTimeLow => waveExtension.Field(16, 8);

        private ulong DeadTimeHigh => waveExtension.Field(24, 8);

        /// <summary>The compare value of the channel that feeds dead-time pair <paramref name="pair"/>.</summary>
        private ulong PairCompare(int pair)
        {
            var otmx = waveExtension.Value & 3;
            var channel = otmx == 1 ? pair % 2 : otmx == 2 ? 0 : otmx == 3 ? (pair == 0 ? 0 : 1) : pair;
            return Effective(compare[channel]);
        }

        private void OnMatch(int channel, bool down)
        {
            if(channel >= Channels)
            {
                // a dead-time edge
                UpdateOutputs();
                return;
            }
            flags |= 1u << (16 + channel);
            if(eventControl.Bit(24 + channel))
            {
                evsys?.Generate(eventGenerator + 3 + channel);
            }
            if(WaveGeneration <= 1)
            {
                toggles[channel] = !toggles[channel];
            }
            UpdateOutputs();
            UpdateInterrupts();
            UpdateDma();
        }

        private void OnOverflow(bool atTop)
        {
            // dual slope: DSCRITICAL / DSBOTTOM flag at the bottom, DSTOP at the top, DSBOTH at both
            var counts = !IsDualSlope || WaveGeneration == 7 || (WaveGeneration == 6 && atTop) || (WaveGeneration <= 5 && !atTop);
            if(counts)
            {
                flags |= 1;
                if(eventControl.Bit(8))
                {
                    evsys?.Generate(eventGenerator);
                }
                // a new cycle: the next dither step, the other RAMP2 cycle, the end of KEEP clamps
                cycleIndex = (cycleIndex + 1) & 63;
                if(Ramp != 0)
                {
                    rampB = !rampB;
                }
                for(var i = 0; i < 2; i++)
                {
                    clampToCycleEnd[i] = false;
                }
                LoadBuffers(false);
                if(Dither != 0)
                {
                    Configure();
                }
            }
            if(eventControl.Bit(10))
            {
                evsys?.Generate(eventGenerator + 2);
            }
            flags |= 4;   // CNT
            UpdateOutputs();
            UpdateInterrupts();
            UpdateDma();
        }

        private void OnEventInput(int input, bool level)
        {
            // TCINVn inverts the input
            if(eventControl.Bit(12 + input))
            {
                level = !level;
            }
            var previous = eventLevel[input];
            eventLevel[input] = level;
            if(!eventControl.Bit(14 + input) || !control.Bit(1))
            {
                return;
            }
            var action = eventControl.Field(3 * input, 3);
            if(action == 7)
            {
                NonRecoverableInput(input, level);
                return;
            }
            if(input == 1 && (action == 5 || action == 6))
            {
                // PPW (period in CC0, pulse width in CC1) / PWP (the other way round): the period at the rising
                // edge (the counter restarts there), the pulse width at the falling edge
                var periodChannel = action == 5 ? 0 : 1;
                var count = (uint)(core.Count & CounterMask);
                if(level && !previous)
                {
                    Capture(periodChannel, count);
                    core.Retrigger();
                }
                else if(!level && previous)
                {
                    Capture(1 - periodChannel, count);
                }
                UpdateOutputs();
                return;
            }
            if(!level || previous)
            {
                return;
            }
            switch(action)
            {
            case 1: // RETRIGGER
                core.Retrigger();
                break;
            case 2: // COUNTEV (EV0) / DIR (EV1)
                if(input == 0)
                {
                    core.Count = (core.Count + 1) & CounterMask;
                }
                else
                {
                    core.Down = !core.Down;
                    core.Reschedule();
                }
                break;
            case 3: // START / STOP
                if(input == 0)
                {
                    core.Start();
                }
                else
                {
                    core.Stop();
                }
                break;
            case 4: // INC / DEC
                core.Count = (core.Count + (input == 0 ? 1 : CounterMask)) & CounterMask;
                break;
            }
            UpdateOutputs();
        }

        private void OnChannelEvent(int channel, bool level)
        {
            // MC0 / MC1 are also the recoverable fault inputs A / B
            if(channel < 2 && Field(faultControl[channel], 0, 2) != 0)
            {
                RecoverableFaultInput(channel, level);
                return;
            }
            if(!level || !eventControl.Bit(16 + channel) || !control.Bit(24 + channel))
            {
                return;
            }
            Capture(channel, (uint)(core.Count & CounterMask));
        }

        private void Capture(int channel, uint value)
        {
            if((flags & (1u << (16 + channel))) != 0)
            {
                flags |= 8;   // ERR: an unread capture
            }
            compare[channel] = value;
            flags |= 1u << (16 + channel);
            UpdateInterrupts();
            UpdateDma();
        }

        private void RecoverableFaultInput(int fault, bool level)
        {
            var control = faultControl[fault];
            if(Field(control, 0, 2) == 2)
            {
                level = !level;
            }
            if(level == faultInput[fault])
            {
                return;
            }
            faultInput[fault] = level;
            var halt = Field(control, 8, 2);
            if(halt == 3)
            {
                NonRecoverableInput(fault, level);
                return;
            }
            if(level)
            {
                faultLatched[fault] = true;
                flags |= 1u << (12 + fault);
                if(control.Bit(3))
                {
                    clampToCycleEnd[fault] = true;
                }
                // CAPTURE: CAPT, CAPTMIN, CAPTMAX copy COUNT into CC[CHSEL]
                var capture = Field(control, 12, 3);
                var target = (int)Field(control, 10, 2);
                var count = (uint)(core.Count & CounterMask);
                if(capture == 1 || (capture == 2 && count < compare[target]) || (capture == 3 && count > compare[target]))
                {
                    compare[target] = count;
                    flags |= 1u << (16 + target);
                }
                if(control.Bit(7) && halt == 0)
                {
                    core.Retrigger();
                }
                if(halt == 1 || halt == 2)
                {
                    core.Stop();
                    softwareHalt = halt == 2;
                }
            }
            else if(halt == 1)
            {
                // hardware halt: counting goes on (or restarts) when the fault is gone
                if(control.Bit(7))
                {
                    core.Retrigger();
                }
                else
                {
                    core.Start();
                }
            }
            this.Log(LogLevel.Info, "Recoverable fault {0} {1}", fault == 0 ? "A" : "B", level ? "active" : "released");
            UpdateOutputs();
            UpdateInterrupts();
        }

        private void NonRecoverableInput(int fault, bool level)
        {
            nonRecoverableInput[fault] = level;
            if(level && !nonRecoverable[fault])
            {
                nonRecoverable[fault] = true;
                flags |= 1u << (14 + fault);
                this.Log(LogLevel.Info, "Non-recoverable fault {0}", fault);
            }
            UpdateOutputs();
            UpdateInterrupts();
        }

        private bool[] ChannelLevels(ulong count)
        {
            var levels = new bool[Channels];
            var enabled = control.Bit(1);
            for(var i = 0; i < Channels; i++)
            {
                bool level;
                if(WaveGeneration <= 1)
                {
                    level = toggles[i];
                }
                else
                {
                    var compareValue = core.Compare[i] == ulong.MaxValue ? Effective(compare[i]) : core.Compare[i];
                    // dual slope: the output rises again where the count, going down, reaches CCn
                    level = core.Down && IsDualSlope ? count <= compareValue : count < compareValue;
                    // RAMP2: CC0 drives channel 0 in cycle A, CC1 channel 1 in cycle B; RAMP2A: CC0 for both
                    if(Ramp == 2 && i < 2)
                    {
                        level &= (i == 0) != rampB;
                    }
                    else if(Ramp == 1 && i < 2)
                    {
                        level = count < Effective(compare[0]) && ((i == 0) != rampB);
                    }
                }
                level &= enabled;
                if((wave & (1u << (16 + i))) != 0)
                {
                    level = !level;
                }
                levels[i] = level;
            }
            return levels;
        }

        private void UpdateOutputs()
        {
            var channelLevels = ChannelLevels(core.Count);
            var matrix = new bool[8];
            var otmx = waveExtension.Value & 3;
            for(var output = 0; output < 8; output++)
            {
                int channel;
                switch(otmx)
                {
                case 1:
                    channel = output % 2;
                    break;
                case 2:
                    channel = 0;
                    break;
                case 3:
                    channel = output == 0 ? 0 : 1;
                    break;
                default:
                    channel = output % Channels;
                    break;
                }
                matrix[output] = channelLevels[channel];
            }
            // dead-time insertion: pair n drives WO[n] as the low side and WO[n+4] as the high side; each side's
            // rising edge comes DTLS / DTHS clocks late (single-slope counting up: high side from DTHS to CC, low
            // side from CC + DTLS to the top)
            var count = core.Count;
            var singleSlopeUp = !IsDualSlope && !core.Down && WaveGeneration >= 2;
            for(var pair = 0; pair < 4; pair++)
            {
                if((waveExtension.Value & (1u << (8 + pair))) != 0)
                {
                    var signal = matrix[pair];
                    var high = signal;
                    var low = !signal;
                    if(singleSlopeUp && control.Bit(1))
                    {
                        high &= count >= DeadTimeHigh;
                        low &= count >= PairCompare(pair) + DeadTimeLow;
                    }
                    matrix[pair] = low;
                    matrix[pair + 4] = high;
                }
                if((wave & (1u << (24 + pair))) != 0)
                {
                    var swap = matrix[pair];
                    matrix[pair] = matrix[pair + 4];
                    matrix[pair + 4] = swap;
                }
            }
            var clamped = faultInput[0] || faultInput[1] || clampToCycleEnd[0] || clampToCycleEnd[1];
            var nonRecoverableState = nonRecoverable[0] || nonRecoverable[1];
            for(var output = 0; output < 8; output++)
            {
                var level = matrix[output];
                if((pattern & (1u << output)) != 0)
                {
                    level = (pattern & (1u << (8 + output))) != 0;
                }
                if(clamped)
                {
                    level = false;
                }
                if((driveControl.Value & (1u << (16 + output))) != 0)
                {
                    level = !level;
                }
                if(nonRecoverableState)
                {
                    level = (driveControl.Value & (1u << output)) != 0 && (driveControl.Value & (1u << (8 + output))) != 0;
                }
                Connections[output].Set(level);
            }
        }

        private void UpdateDma()
        {
            for(var i = 0; i <= Channels; i++)
            {
                dmac?.TriggerChanged(dmaTrigger + i);
            }
        }

        private uint controlB;
        private uint flags;
        private uint pattern;
        private uint patternBuffer;
        private uint wave;
        private uint waveBuffer;
        private uint period = 0xFFFFFF;
        private uint periodBuffer = 0xFFFFFF;
        private uint bufferValid;
        private int cycleIndex;
        private bool rampB;
        private bool softwareHalt;
        private ulong lastEventCount;
        private readonly uint[] compare = new uint[Channels];
        private readonly uint[] compareBuffer = new uint[Channels];
        private readonly bool[] toggles = new bool[Channels];
        private readonly bool[] eventLevel = new bool[2];
        private readonly bool[] faultInput = new bool[2];
        private readonly bool[] faultLatched = new bool[2];
        private readonly bool[] clampToCycleEnd = new bool[2];
        private readonly bool[] nonRecoverableInput = new bool[2];
        private readonly bool[] nonRecoverable = new bool[2];
        private readonly Store[] faultControl = new Store[2];
        private readonly SAMD1x_CounterCore core;
        private readonly Store control;
        private readonly Store waveExtension;
        private readonly Store driveControl;
        private readonly Store eventControl;
        private readonly Store interruptEnable;
        private readonly SAMD1x_GCLK gclk;
        private readonly int clockChannel;
        private readonly SAMD1x_EVSYS evsys;
        private readonly int eventGenerator;
        private readonly SAMD1x_DMAC dmac;
        private readonly int dmaTrigger;

        private const int Channels = 4;
        private const uint PattBufferValid = 1u << 5;
        private const uint WaveBufferValid = 1u << 6;
        private const uint PerBufferValid = 1u << 7;
        private const uint WaveMask = 0x0F0F_0FB7;

        private static readonly long[] Prescalers = { 1, 2, 4, 8, 16, 64, 256, 1024 };
    }
}
