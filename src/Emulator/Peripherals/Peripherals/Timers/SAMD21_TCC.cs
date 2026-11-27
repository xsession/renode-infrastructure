//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Timers
{
    /// <summary>
    /// SAMD21 TCC (timer/counter for control, DS40001882 chapter 31) as Arduino's analogWrite, Tone and Servo use it:
    /// CTRLA (SWRST, ENABLE, PRESCALER), CTRLBSET/CLR (DIR ignored, LUPD, CMD RETRIGGER/STOP/UPDATE), SYNCBUSY
    /// (never busy), DRVCTRL (INVEN), INTENSET/CLR, INTFLAG (OVF, MC0-3), STATUS, COUNT, WAVE (WAVEGEN NFRQ, MFRQ,
    /// NPWM; POL), PER, CC0-3 and the buffered PERB/CCB0-3 (copied at the period end unless LUPD is set). The counter
    /// runs at <c>clockFrequency</c> / prescaler and counts up exactly in virtual time. GPIO outputs 0-7 are the
    /// waveform outputs WO[n] (channel n mod <c>channels</c>): connect them to the port's peripheral inputs (32 + pin
    /// on SAMD21_GPIO). Output <c>IRQ</c>: the interrupt. Faults, patterns, dithering, dual-slope PWM, captures and
    /// events are not modelled (their registers are storage).
    /// </summary>
    public class SAMD21_TCC : IDoubleWordPeripheral, IWordPeripheral, IBytePeripheral, IKnownSize, INumberedGPIOOutput
    {
        public SAMD21_TCC(IMachine machine, int channels = 4, int outputs = 8, int counterBits = 24, long clockFrequency = 48000000)
        {
            this.channels = channels;
            this.outputs = outputs;
            this.maxCount = (1UL << counterBits) - 1;
            this.clockFrequency = clockFrequency;
            IRQ = new GPIO();
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < outputs; i++)
            {
                c[i] = new GPIO();
            }
            Connections = c;
            counter = new PwmCounter(machine, channels);
            counter.PeriodStart += OnPeriodStart;
            counter.Match += OnMatch;
            Reset();
        }

        public long Size => 0x100;

        public GPIO IRQ { get; }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public void Reset()
        {
            counter.Stop();
            counter.Value = 0;
            Array.Clear(regs, 0, regs.Length);
            Array.Clear(cc, 0, cc.Length);
            Array.Clear(ccb, 0, ccb.Length);
            Array.Clear(ccbValid, 0, ccbValid.Length);
            per = perb = maxCount;
            perbValid = false;
            lupd = false;
            intflag = 0;
            Array.Clear(wo, 0, wo.Length);
            UpdateOutputs();
            IRQ.Unset();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case CTRLBCLR:
                return (uint)(lupd ? 2 : 0);
            case SYNCBUSY:
                return 0;
            case INTENCLR:
            case INTENSET:
                return regs[INTENSET / 4];
            case INTFLAG:
                return intflag;
            case STATUS:
                return (uint)((perbValid ? 1u << 7 : 0) | (uint)Enumerable.Range(0, channels).Where(i => ccbValid[i]).Sum(i => 1 << (16 + i)));
            case COUNT:
                return (uint)counter.Value;
            case PER:
                return (uint)per;
            case PERB:
                return (uint)perb;
            }
            if(offset >= CC0 && offset < CC0 + 4 * channels)
            {
                return (uint)cc[(offset - CC0) / 4];
            }
            if(offset >= CCB0 && offset < CCB0 + 4 * channels)
            {
                return (uint)ccb[(offset - CCB0) / 4];
            }
            return offset < Size ? regs[offset / 4] : 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case CTRLA:
                if((value & 1) != 0)
                {
                    Reset();
                    return;
                }
                regs[0] = value;
                UpdateClock();
                if((value & 2) != 0)
                {
                    counter.Start();
                }
                else
                {
                    counter.Stop();
                }
                return;
            case CTRLBCLR:
                if((value & 2) != 0)
                {
                    lupd = false;
                }
                Command(value >> 5 & 7);
                return;
            case CTRLBSET:
                if((value & 2) != 0)
                {
                    lupd = true;
                }
                Command(value >> 5 & 7);
                return;
            case INTENCLR:
                regs[INTENSET / 4] &= ~value;
                Update();
                return;
            case INTENSET:
                regs[INTENSET / 4] |= value;
                Update();
                return;
            case INTFLAG:
                intflag &= ~value;
                Update();
                return;
            case COUNT:
                counter.Value = Math.Min(value & maxCount, per);
                return;
            case PER:
                per = value & maxCount;
                perb = per;
                Apply();
                return;
            case PERB:
                perb = value & maxCount;
                perbValid = true;
                return;
            case WAVE:
            case DRVCTRL:
                regs[offset / 4] = value;
                Apply();
                return;
            }
            if(offset >= CC0 && offset < CC0 + 4 * channels)
            {
                var i = (int)(offset - CC0) / 4;
                cc[i] = value & maxCount;
                ccb[i] = cc[i];
                Apply();
                return;
            }
            if(offset >= CCB0 && offset < CCB0 + 4 * channels)
            {
                var i = (int)(offset - CCB0) / 4;
                ccb[i] = value & maxCount;
                ccbValid[i] = true;
                return;
            }
            if(offset >= 0 && offset < Size)
            {
                regs[offset / 4] = value;
            }
        }

        // 8- and 16-bit accesses go to the containing 32-bit register (CTRLBCLR/CTRLBSET are byte registers)
        public ushort ReadWord(long offset) => (ushort)(ReadDoubleWord(offset & ~3) >> (int)(8 * (offset & 2)));

        public void WriteWord(long offset, ushort value)
        {
            var shift = (int)(8 * (offset & 2));
            var old = ReadDoubleWord(offset & ~3);
            WriteDoubleWord(offset & ~3, (old & ~(0xFFFFu << shift)) | (uint)value << shift);
        }

        public byte ReadByte(long offset)
        {
            if(offset == CTRLBSET)
            {
                return (byte)(lupd ? 2 : 0);
            }
            return (byte)(ReadDoubleWord(offset & ~3) >> (int)(8 * (offset & 3)));
        }

        public void WriteByte(long offset, byte value)
        {
            if(offset == CTRLBCLR || offset == CTRLBSET || offset == INTENCLR || offset == INTENSET || offset == INTFLAG)
            {
                WriteDoubleWord(offset, value);
                return;
            }
            var shift = (int)(8 * (offset & 3));
            var old = ReadDoubleWord(offset & ~3);
            WriteDoubleWord(offset & ~3, (old & ~(0xFFu << shift)) | (uint)value << shift);
        }

        private int WaveGen => (int)(regs[WAVE / 4] & 7);

        private void Command(uint cmd)
        {
            switch(cmd)
            {
            case 1:     // RETRIGGER
                counter.Start();
                counter.Restart();
                break;
            case 2:     // STOP
                counter.Stop();
                break;
            case 3:     // UPDATE: copy the buffers now
                CopyBuffers(true);
                Apply();
                break;
            }
        }

        private void UpdateClock()
        {
            var div = new[] { 1, 2, 4, 8, 16, 64, 256, 1024 }[(regs[0] >> 8) & 7];
            counter.Frequency = clockFrequency / (double)div;
        }

        private void CopyBuffers(bool force)
        {
            if(lupd && !force)
            {
                return;
            }
            for(var i = 0; i < channels; i++)
            {
                if(ccbValid[i])
                {
                    cc[i] = ccb[i];
                    ccbValid[i] = false;
                }
            }
            if(perbValid)
            {
                per = perb;
                perbValid = false;
            }
        }

        // TOP: CC0 in MFRQ, PER otherwise
        private void Apply()
        {
            counter.Top = WaveGen == 1 ? Math.Max(1, cc[0]) : Math.Max(1, per);
            for(var i = 0; i < channels; i++)
            {
                counter.Compare[i] = cc[i];
            }
            if(IsPwm)
            {
                // the outputs follow the new values at once (the next period would show them anyway)
                var count = counter.Running ? counter.Value : 0;
                for(var i = 0; i < channels; i++)
                {
                    wo[i] = count < cc[i];
                }
                UpdateOutputs();
            }
            counter.Reschedule();
        }

        private bool IsPwm => WaveGen == 2;

        private void OnPeriodStart()
        {
            CopyBuffers(false);
            counter.Top = WaveGen == 1 ? Math.Max(1, cc[0]) : Math.Max(1, per);
            for(var i = 0; i < channels; i++)
            {
                counter.Compare[i] = cc[i];
            }
            intflag |= 1;     // OVF
            switch(WaveGen)
            {
            case 0:     // NFRQ: toggle on update
                for(var i = 0; i < channels; i++)
                {
                    wo[i] = !wo[i];
                }
                break;
            case 1:     // MFRQ: WO[0] toggles when the count wraps at CC0
                wo[0] = !wo[0];
                break;
            case 2:     // NPWM: set at BOTTOM (unless the compare value is 0)
                for(var i = 0; i < channels; i++)
                {
                    wo[i] = cc[i] > 0;
                }
                break;
            }
            UpdateOutputs();
            Update();
        }

        private void OnMatch(int channel)
        {
            intflag |= 1u << (16 + channel);   // MCn
            if(IsPwm && cc[channel] <= counter.Top)
            {
                wo[channel] = false;
                UpdateOutputs();
            }
            Update();
        }

        private void UpdateOutputs()
        {
            var pol = regs[WAVE / 4] >> 16;
            var inven = regs[DRVCTRL / 4] >> 16;
            for(var n = 0; n < outputs; n++)
            {
                var ch = n % channels;
                var level = wo[ch] ^ ((pol >> ch & 1) != 0) ^ ((inven >> n & 1) != 0);
                if(Connections[n].IsSet != level)
                {
                    Connections[n].Set(level);
                }
            }
        }

        private void Update()
        {
            IRQ.Set((intflag & regs[INTENSET / 4]) != 0);
        }

        private const long CTRLA = 0x00;
        private const long CTRLBCLR = 0x04;
        private const long CTRLBSET = 0x05;
        private const long SYNCBUSY = 0x08;
        private const long DRVCTRL = 0x18;
        private const long INTENCLR = 0x24;
        private const long INTENSET = 0x28;
        private const long INTFLAG = 0x2C;
        private const long STATUS = 0x30;
        private const long COUNT = 0x34;
        private const long WAVE = 0x3C;
        private const long PER = 0x40;
        private const long CC0 = 0x44;
        private const long PERB = 0x6C;
        private const long CCB0 = 0x70;

        private readonly int channels;
        private readonly int outputs;
        private readonly ulong maxCount;
        private readonly long clockFrequency;
        private readonly PwmCounter counter;
        private readonly uint[] regs = new uint[0x40];
        private readonly ulong[] cc = new ulong[4];
        private readonly ulong[] ccb = new ulong[4];
        private readonly bool[] ccbValid = new bool[4];
        private readonly bool[] wo = new bool[4];
        private ulong per, perb;
        private bool perbValid, lupd;
        private uint intflag;
    }

    /// <summary>
    /// SAMD21 TC3-TC7 (basic timer/counter, DS40001882 chapter 30) in 8-, 16- and 32-bit mode: CTRLA (SWRST, ENABLE,
    /// MODE, WAVEGEN NFRQ/MFRQ/NPWM/MPWM, PRESCALER), READREQ, CTRLBSET/CLR (CMD RETRIGGER/STOP, ONESHOT), CTRLC (INVEN),
    /// INTENSET/CLR, INTFLAG (OVF, MC0, MC1), STATUS (STOP; SYNCBUSY never set), COUNT, PER (8-bit), CC0/CC1. The
    /// counter counts up exactly in virtual time at <c>clockFrequency</c> / prescaler. GPIO outputs 0-1 are WO[0..1]
    /// (connect them to the port, 32 + pin on SAMD21_GPIO); output <c>IRQ</c>. Captures and events are not modelled.
    /// </summary>
    public class SAMD21_TC : IDoubleWordPeripheral, IWordPeripheral, IBytePeripheral, IKnownSize, INumberedGPIOOutput
    {
        public SAMD21_TC(IMachine machine, long clockFrequency = 48000000)
        {
            this.clockFrequency = clockFrequency;
            IRQ = new GPIO();
            Connections = new Dictionary<int, IGPIO> { [0] = new GPIO(), [1] = new GPIO() };
            counter = new PwmCounter(machine, 2);
            counter.PeriodStart += OnPeriodStart;
            counter.Match += OnMatch;
            Reset();
        }

        public long Size => 0x20;

        public GPIO IRQ { get; }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public void Reset()
        {
            counter.Stop();
            counter.Value = 0;
            ctrla = 0;
            ctrlc = 0;
            inten = 0;
            intflag = 0;
            per = 0xFF;
            cc[0] = cc[1] = 0;
            oneShot = false;
            wo[0] = wo[1] = false;
            UpdateOutputs();
            IRQ.Unset();
        }

        public byte ReadByte(long offset)
        {
            switch(offset)
            {
            case 0x04:
            case 0x05:
                return (byte)(oneShot ? 4 : 0);
            case 0x06:
                return ctrlc;
            case 0x0C:
            case 0x0D:
                return inten;
            case 0x0E:
                return intflag;
            case 0x0F:
                return (byte)(counter.Running ? 0 : 0x08);     // STOP
            }
            return (byte)(ReadWord(offset & ~1) >> (int)(8 * (offset & 1)));
        }

        public void WriteByte(long offset, byte value)
        {
            switch(offset)
            {
            case 0x04:      // CTRLBCLR
                if((value & 4) != 0)
                {
                    oneShot = false;
                }
                Command(value >> 6);
                return;
            case 0x05:      // CTRLBSET
                if((value & 4) != 0)
                {
                    oneShot = true;
                }
                Command(value >> 6);
                return;
            case 0x06:
                ctrlc = value;
                UpdateOutputs();
                return;
            case 0x0C:
                inten &= (byte)~value;
                Update();
                return;
            case 0x0D:
                inten |= value;
                Update();
                return;
            case 0x0E:
                intflag &= (byte)~value;
                Update();
                return;
            }
            if(Mode == 1 && offset >= 0x10)
            {
                switch(offset)
                {
                case 0x10:
                    counter.Value = value;
                    return;
                case 0x14:
                    per = value;
                    Apply();
                    return;
                case 0x18:
                case 0x19:
                    cc[offset - 0x18] = value;
                    Apply();
                    return;
                }
                return;
            }
            var shift = (int)(8 * (offset & 1));
            var old = ReadWord(offset & ~1);
            WriteWord(offset & ~1, (ushort)((old & ~(0xFF << shift)) | value << shift));
        }

        public ushort ReadWord(long offset)
        {
            switch(offset)
            {
            case 0x00:
                return ctrla;
            case 0x04:
            case 0x06:
            case 0x0C:
            case 0x0E:
                return (ushort)(ReadByte(offset) | ReadByte(offset + 1) << 8);
            }
            return (ushort)(ReadDoubleWord(offset & ~3) >> (int)(8 * (offset & 2)));
        }

        public void WriteWord(long offset, ushort value)
        {
            if(offset == 0x00)
            {
                if((value & 1) != 0)
                {
                    Reset();
                    return;
                }
                ctrla = value;
                var div = new[] { 1, 2, 4, 8, 16, 64, 256, 1024 }[(value >> 8) & 7];
                counter.Frequency = clockFrequency / (double)div;
                Apply();
                if((value & 2) != 0)
                {
                    counter.Start();
                }
                else
                {
                    counter.Stop();
                }
                return;
            }
            if(offset < 0x10)
            {
                if(offset == 0x02)
                {
                    return;     // READREQ: reads are always synchronised
                }
                WriteByte(offset, (byte)value);
                WriteByte(offset + 1, (byte)(value >> 8));
                return;
            }
            if(Mode == 0)
            {
                switch(offset)
                {
                case 0x10:
                    counter.Value = value;
                    return;
                case 0x18:
                case 0x1A:
                    cc[(offset - 0x18) / 2] = value;
                    Apply();
                    return;
                }
                return;
            }
            if(Mode == 2)
            {
                var old = ReadDoubleWord(offset & ~3);
                var shift = (int)(8 * (offset & 2));
                WriteDoubleWord(offset & ~3, (old & ~(0xFFFFu << shift)) | (uint)value << shift);
                return;
            }
            WriteByte(offset, (byte)value);
            WriteByte(offset + 1, (byte)(value >> 8));
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset < 0x10)
            {
                return (uint)(ReadWord(offset) | ReadWord(offset + 2) << 16);
            }
            switch(Mode)
            {
            case 0:
                switch(offset)
                {
                case 0x10:
                    return (uint)counter.Value;
                case 0x18:
                    return (uint)(cc[0] | cc[1] << 16);
                }
                return 0;
            case 1:
                switch(offset)
                {
                case 0x10:
                    return (uint)counter.Value;
                case 0x14:
                    return (uint)per;
                case 0x18:
                    return (uint)(cc[0] | cc[1] << 8);
                }
                return 0;
            default:
                switch(offset)
                {
                case 0x10:
                    return (uint)counter.Value;
                case 0x18:
                    return (uint)cc[0];
                case 0x1C:
                    return (uint)cc[1];
                }
                return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset < 0x10 || Mode != 2)
            {
                WriteWord(offset, (ushort)value);
                WriteWord(offset + 2, (ushort)(value >> 16));
                return;
            }
            switch(offset)
            {
            case 0x10:
                counter.Value = value;
                return;
            case 0x18:
                cc[0] = value;
                Apply();
                return;
            case 0x1C:
                cc[1] = value;
                Apply();
                return;
            }
        }

        // CTRLA.MODE: 0 = COUNT16, 1 = COUNT8, 2 = COUNT32
        private int Mode => (ctrla >> 2) & 3;

        private int WaveGen => (ctrla >> 5) & 3;

        private ulong Max => Mode == 1 ? 0xFFUL : Mode == 0 ? 0xFFFFUL : 0xFFFFFFFFUL;

        private void Command(int cmd)
        {
            if(cmd == 1)
            {
                counter.Start();
                counter.Restart();
            }
            else if(cmd == 2)
            {
                counter.Stop();
            }
        }

        // TOP: CC0 in MFRQ/MPWM, PER in 8-bit NFRQ/NPWM, the maximum otherwise
        private ulong Top => WaveGen == 1 || WaveGen == 3 ? Math.Max(1, cc[0]) : Mode == 1 ? Math.Max(1, per) : Max;

        private void Apply()
        {
            counter.Top = Top;
            counter.Compare[0] = cc[0];
            counter.Compare[1] = cc[1];
            if(WaveGen == 2 || WaveGen == 3)
            {
                var count = counter.Running ? counter.Value : 0;
                wo[1] = count < cc[1];
                if(WaveGen == 2)
                {
                    wo[0] = count < cc[0];
                }
                UpdateOutputs();
            }
            counter.Reschedule();
        }

        private void OnPeriodStart()
        {
            intflag |= 1;     // OVF
            switch(WaveGen)
            {
            case 0:     // NFRQ
                wo[0] = !wo[0];
                break;
            case 1:     // MFRQ: WO[0] toggles at each CC0 wrap
                wo[0] = !wo[0];
                break;
            case 2:     // NPWM
                wo[0] = cc[0] > 0;
                wo[1] = cc[1] > 0;
                break;
            case 3:     // MPWM: WO[1] is the PWM, WO[0] toggles at CC0
                wo[0] = !wo[0];
                wo[1] = cc[1] > 0;
                break;
            }
            UpdateOutputs();
            if(oneShot)
            {
                counter.Stop();
                counter.Value = 0;
            }
            Update();
        }

        private void OnMatch(int channel)
        {
            intflag |= (byte)(0x10 << channel);    // MC0 / MC1
            if(WaveGen == 2 || (WaveGen == 3 && channel == 1))
            {
                if(cc[channel] <= counter.Top)
                {
                    wo[channel] = false;
                    UpdateOutputs();
                }
            }
            Update();
        }

        private void UpdateOutputs()
        {
            for(var n = 0; n < 2; n++)
            {
                var level = wo[n] ^ ((ctrlc >> n & 1) != 0);
                if(Connections[n].IsSet != level)
                {
                    Connections[n].Set(level);
                }
            }
        }

        private void Update()
        {
            IRQ.Set((intflag & inten) != 0);
        }

        private readonly long clockFrequency;
        private readonly PwmCounter counter;
        private readonly ulong[] cc = new ulong[2];
        private readonly bool[] wo = new bool[2];
        private ushort ctrla;
        private byte ctrlc, inten, intflag;
        private ulong per;
        private bool oneShot;
    }
}
