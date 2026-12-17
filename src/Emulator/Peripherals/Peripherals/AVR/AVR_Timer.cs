//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;

namespace Antmicro.Renode.Peripherals.AVR
{
    /// <summary>
    /// Classic megaAVR Timer/Counter, 8-bit (Timer0/Timer2: TCCRnA, TCCRnB, TCNTn, OCRnA, OCRnB) or 16-bit
    /// (Timer1/3/4/5: TCCRnA, TCCRnB, TCCRnC, -, TCNTn, ICRn, OCRnA, OCRnB[, OCRnC] with the TEMP register for
    /// 16-bit access). TIMSKn, TIFRn (and ASSR for the asynchronous Timer2) through <see cref="AVR_RegisterAlias"/>.
    /// <list type="bullet">
    /// <item>All waveform generation modes (normal, CTC, fast PWM, phase correct, phase and frequency correct),
    /// double-buffered OCRnx in PWM modes, prescalers 1/8/64/256/1024 (Timer2: 1/8/32/64/128/256/1024),
    /// external clock on the Tn pin (<paramref name="clockPin"/>).</item>
    /// <item>Counting follows virtual time in CPU cycles on the shared prescaler grid; events are scheduled
    /// only while an interrupt is enabled or an OCnx output is active, and computed when registers are read.</item>
    /// <item>OCnx outputs drive the port pins given as "portd.6" (the pin must be an output).</item>
    /// <item>Input capture on <paramref name="capturePin"/> (ICESn edge).</item>
    /// <item>GPIO outputs: 0 overflow, 1 compare A, 2 compare B, 3 compare C, 4 capture; flags are cleared
    /// when the CPU enters the matching vector.</item>
    /// </list>
    /// </summary>
    public class AVR_Timer : IBytePeripheral, IKnownSize, IAVRRegisterAliasOwner, INumberedGPIOOutput, IAVRInterruptAcknowledge
    {
        public AVR_Timer(IMachine machine, long frequency = 16000000, int bits = 8, bool asynchronous = false, int channels = 2,
                         int overflowVector = -1, int compareAVector = -1, int compareBVector = -1, int compareCVector = -1, int captureVector = -1,
                         string outputA = null, string outputB = null, string outputC = null, string clockPin = null, string capturePin = null)
        {
            this.machine = machine;
            this.bits = bits;
            this.asynchronous = asynchronous;
            this.channels = channels;
            vectors = new[] { overflowVector, compareAVector, compareBVector, compareCVector, captureVector };
            outputNames = new[] { outputA, outputB, outputC };
            this.clockPinName = clockPin;
            this.capturePinName = capturePin;
            max = bits == 8 ? 0xFFu : 0xFFFFu;
            clock = new AVR_CycleClock(machine, this, frequency, "timer");
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 5; i++)
            {
                c[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            Reset();
        }

        public long Size => bits == 8 ? 5 : 14;

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public uint Count
        {
            get
            {
                Advance();
                UpdateInterrupts();
                return count;
            }
        }

        public void Reset()
        {
            clock.Reset();
            prescalerHeld = prescalerWaits = false;
            tccra = tccrb = tccrc = timsk = tifr = assr = 0;
            count = 0;
            down = false;
            ocr[0] = ocr[1] = ocr[2] = 0;
            ocrBuffer[0] = ocrBuffer[1] = ocrBuffer[2] = 0;
            icr = 0;
            temp = 0;
            ocLevel[0] = ocLevel[1] = ocLevel[2] = false;
            baseCycle = clock.Now;
            UpdateOutputs();
            UpdateInterrupts();
        }

        public byte ReadByte(long offset)
        {
            Resolve();
            if(bits == 8)
            {
                switch(offset)
                {
                case 0: return tccra;
                case 1: return tccrb;
                case 2: return (byte)Count;
                case 3: return (byte)ocrBuffer[0];
                case 4: return (byte)ocrBuffer[1];
                default: return 0;
                }
            }
            switch(offset)
            {
            case 0: return tccra;
            case 1: return tccrb;
            case 2: return 0;   // TCCRnC: FOC bits read 0
            case 4: { var v = Count; temp = (byte)(v >> 8); return (byte)v; }
            case 6: temp = (byte)(icr >> 8); return (byte)icr;
            case 8: return (byte)ocrBuffer[0];
            case 10: return (byte)ocrBuffer[1];
            case 12: return (byte)ocrBuffer[2];
            case 5: case 7: return temp;
            case 9: return (byte)(ocrBuffer[0] >> 8);
            case 11: return (byte)(ocrBuffer[1] >> 8);
            case 13: return (byte)(ocrBuffer[2] >> 8);
            default: return 0;
            }
        }

        public void WriteByte(long offset, byte value)
        {
            Resolve();
            Advance();
            var stopped = ClockSelect == 0;
            if(bits == 8)
            {
                switch(offset)
                {
                case 0: tccra = (byte)(value & 0xF3); break;
                case 1:
                    tccrb = (byte)(value & 0x0F);
                    if((value & 0xC0) != 0)
                    {
                        Force(value >> 6);
                    }
                    break;
                case 2: SetCount(value); break;
                case 3: WriteOcr(0, value); break;
                case 4: WriteOcr(1, value); break;
                default: break;
                }
            }
            else
            {
                switch(offset)
                {
                case 0: tccra = (byte)(value & (channels > 2 ? 0xFF : 0xF3)); break;
                case 1: tccrb = (byte)(value & 0xDF); break;
                case 2:
                    if((value & 0xE0) != 0)
                    {
                        Force(((value >> 7) & 1) | ((value >> 5) & 2) | ((value >> 3) & 4));
                    }
                    break;
                case 4: SetCount((uint)(temp << 8) | value); break;
                case 6: icr = (uint)(temp << 8) | value; break;
                case 8: WriteOcr(0, (uint)(temp << 8) | value); break;
                case 10: WriteOcr(1, (uint)(temp << 8) | value); break;
                case 12: WriteOcr(2, (uint)(temp << 8) | value); break;
                case 5: case 7: case 9: case 11: case 13: temp = value; break;
                default: break;
                }
            }
            if(stopped && ClockSelect != 0)
            {
                baseCycle = clock.Now + 1;
                if(prescalerWaits)
                {
                    foreach(var timer in Peers())
                    {
                        timer.prescalerWaits = false;
                        timer.prescalerStart = baseCycle;
                    }
                }
            }
            Reconfigure();
        }

        public byte ReadAlias(string register)
        {
            Resolve();
            switch(register)
            {
            case "TIMSK": return timsk;
            case "TIFR": Advance(); UpdateInterrupts(); return tifr;
            case "ASSR": return (byte)(assr & 0x60);   // the update-busy flags are always clear
            default: return 0;
            }
        }

        public void WriteAlias(string register, byte value)
        {
            Resolve();
            Advance();
            switch(register)
            {
            case "TIMSK": timsk = (byte)(value & (bits == 16 ? 0x20 : 0) | value & (2 << channels) - 1); break;
            case "TIFR": tifr &= (byte)~value; break;
            case "ASSR": assr = (byte)(value & 0x60); break;
            default: break;
            }
            Reconfigure();
        }

        public void InterruptAcknowledged(int vector)
        {
            for(var i = 0; i < vectors.Length; i++)
            {
                if(vectors[i] >= 0 && vectors[i] == vector)
                {
                    Advance();
                    tifr &= (byte)~FlagBit(i);
                    UpdateInterrupts();
                    ScheduleNext();
                }
            }
        }

        // ---- configuration ----

        private int Wgm => bits == 8
            ? (tccra & 3) | ((tccrb >> 1) & 4)
            : (tccra & 3) | ((tccrb >> 1) & 0xC);

        private int ClockSelect => tccrb & 7;

        private enum Kind { Normal, Ctc, Fast, Phase, PhaseFrequency }

        private Kind Mode
        {
            get
            {
                var w = Wgm;
                if(bits == 8)
                {
                    switch(w)
                    {
                    case 1: case 5: return Kind.Phase;
                    case 2: return Kind.Ctc;
                    case 3: case 7: return Kind.Fast;
                    default: return Kind.Normal;
                    }
                }
                switch(w)
                {
                case 1: case 2: case 3: case 10: case 11: return Kind.Phase;
                case 4: case 12: return Kind.Ctc;
                case 5: case 6: case 7: case 14: case 15: return Kind.Fast;
                case 8: case 9: return Kind.PhaseFrequency;
                default: return Kind.Normal;
                }
            }
        }

        private uint Top
        {
            get
            {
                var w = Wgm;
                if(bits == 8)
                {
                    return (w == 2 || w == 5 || w == 7) ? ocr[0] : 0xFF;
                }
                switch(w)
                {
                case 1: case 5: return 0xFF;
                case 2: case 6: return 0x1FF;
                case 3: case 7: return 0x3FF;
                case 4: case 9: case 11: case 15: return ocr[0];
                case 8: case 10: case 12: case 14: return icr;
                default: return 0xFFFF;
                }
            }
        }

        private bool TopIsIcr => bits == 16 && (Wgm == 8 || Wgm == 10 || Wgm == 12 || Wgm == 14);

        // OCRnA used as TOP: COMnA = 1 toggles OCnA in PWM modes
        private bool TopIsOcrA => bits == 8 ? (Wgm == 5 || Wgm == 7) : (Wgm == 9 || Wgm == 11 || Wgm == 15);

        private bool Buffered => Mode != Kind.Normal && Mode != Kind.Ctc;

        private ulong Prescale
        {
            get
            {
                var cs = ClockSelect;
                if(asynchronous)
                {
                    switch(cs)
                    {
                    case 1: return 1;
                    case 2: return 8;
                    case 3: return 32;
                    case 4: return 64;
                    case 5: return 128;
                    case 6: return 256;
                    case 7: return 1024;
                    default: return 0;
                    }
                }
                switch(cs)
                {
                case 1: return 1;
                case 2: return 8;
                case 3: return 64;
                case 4: return 256;
                case 5: return 1024;
                default: return 0;  // stopped or external clock
                }
            }
        }

        private bool ExternalClock => !asynchronous && ClockSelect >= 6;

        private int Com(int channel) => (tccra >> (6 - 2 * channel)) & 3;

        private static byte FlagBit(int i) => (byte)(i == 4 ? 0x20 : 1 << i);   // TOV, OCFA, OCFB, OCFC, ICF

        // ---- counting ----

        private void SetCount(uint value)
        {
            count = value & max;
            baseCycle = clock.Now + 1;              // the count goes on one clock after the write
        }

        private void WriteOcr(int channel, uint value)
        {
            value &= max;
            ocrBuffer[channel] = value;
            if(!Buffered)
            {
                ocr[channel] = value;
            }
        }

        /// <summary>
        /// GTCCR: the prescaler starts again from zero, or stands still while TSM is set. When no timer on it runs it
        /// also waits for the first one to start (so an ATmega328P does).
        /// </summary>
        public void ResetPrescaler(bool hold)
        {
            Advance();
            prescalerStart = clock.Now + 1;
            prescalerHeld = hold;
            prescalerWaits = !hold && Peers().All(t => t.ClockSelect == 0);
            ScheduleNext();
        }

        // the timers on the same prescaler, this one included
        private IEnumerable<AVR_Timer> Peers() => machine.GetPeripheralsOfType<AVR_Timer>().Where(t => t.asynchronous == asynchronous);

        public void ReleasePrescaler()
        {
            if(prescalerHeld)
            {
                ResetPrescaler(false);
            }
        }

        public bool Asynchronous => asynchronous;

        // bring the counter up to the present
        private void Advance()
        {
            var now = clock.Now;
            var p = Prescale;
            if(p == 0 || prescalerHeld)
            {
                baseCycle = now;
                return;
            }
            baseCycle = Math.Max(baseCycle, prescalerStart);
            if(now <= baseCycle)
            {
                return;
            }
            var ticks = (now - prescalerStart) / p - (baseCycle - prescalerStart) / p;
            baseCycle = now;
            if(ticks > 0)
            {
                Step(ticks);
            }
        }

        private void Step(ulong ticks)
        {
            var top = Top;
            if(top == 0)
            {
                top = 1;
            }
            var mode = Mode;
            var dual = mode == Kind.Phase || mode == Kind.PhaseFrequency;
            var period = dual ? 2UL * top : top + 1UL;
            // whole periods without outputs: the flags they would set are set by the last two periods
            if(ticks > 4 * period && !AnyOutputActive())
            {
                var skip = (ticks - 2 * period) / period * period;
                ticks -= skip;
            }
            while(ticks > 0)
            {
                top = Math.Max(1u, Top);
                if(count > top && mode != Kind.Normal && !dual)
                {
                    // above TOP (TOP lowered): count up to MAX and wrap
                    var toMax = max - count + 1;
                    if(ticks < toMax)
                    {
                        count += (uint)ticks;
                        return;
                    }
                    ticks -= toMax;
                    count = 0;
                    if(mode != Kind.Ctc)
                    {
                        tifr |= 1;
                    }
                    continue;
                }
                var d = NextDistance(top, dual);
                if(ticks < d)
                {
                    if(dual && count == 0)
                    {
                        tifr |= 1;
                        if(mode == Kind.PhaseFrequency)
                        {
                            LoadBuffers();
                        }
                    }
                    count = down ? count - (uint)ticks : count + (uint)ticks;
                    return;
                }
                ticks -= d;
                Arrive(top, dual, d);
            }
        }

        // ticks to the next position where something happens
        private ulong NextDistance(uint top, bool dual)
        {
            ulong d;
            var fast = Mode == Kind.Fast;
            if(dual && count == 0)
            {
                down = false;                       // at BOTTOM the count always turns up
            }
            if(dual)
            {
                d = down ? count : (count >= top ? 1UL : top - count);
                if(d == 0)
                {
                    d = 1;
                }
            }
            else
            {
                d = (ulong)(count >= top ? 1 : top - count + 1);   // the wrap to BOTTOM after TOP
            }
            for(var i = 0; i < channels; i++)
            {
                var v = ocr[i];
                if(!down && v > count && v <= top)
                {
                    d = Math.Min(d, v - count);
                }
                else if(down && v < count)
                {
                    d = Math.Min(d, count - v);
                }
                if(fast && v + 1 > count && v + 1 <= top)
                {
                    d = Math.Min(d, v + 1 - count);   // the output follows a match one timer clock later
                }
            }
            if(!dual && TopIsIcr && count < top)
            {
                d = Math.Min(d, top - count);       // the capture flag is set there
            }
            return Math.Max(1UL, d);
        }

        private void Arrive(uint top, bool dual, ulong d)
        {
            var mode = Mode;
            if(dual)
            {
                if(!down && count == 0)
                {
                    tifr |= 1;                      // leaving BOTTOM, also when the count was written there
                    if(mode == Kind.PhaseFrequency)
                    {
                        LoadBuffers();
                    }
                }
                count = down ? count - (uint)d : count + (uint)d;
                // a compare match at a turning point acts as the direction the count leaves it in (data sheet,
                // phase correct PWM: OCRnx = BOTTOM gives a continuously low, OCRnx = TOP a continuously high
                // non-inverted output; "when the OCR0A value is MAX the OCn pin value is the same as the result of a
                // down-counting compare match")
                if(!down && count >= top)
                {
                    count = top;
                    down = true;
                    Compare(top);
                    if(mode == Kind.Phase)
                    {
                        LoadBuffers();
                    }
                    if(TopIsIcr)
                    {
                        tifr |= 0x20;
                    }
                    return;
                }
                if(down && count == 0)
                {
                    down = false;
                    Compare(0);
                    tifr |= 1;
                    if(mode == Kind.PhaseFrequency)
                    {
                        LoadBuffers();
                    }
                    return;
                }
                Compare(count);
                return;
            }
            var next = count + (uint)d;
            if(next > top)
            {
                // TOP -> BOTTOM
                count = 0;
                if(mode == Kind.Normal || mode == Kind.Fast || (mode == Kind.Ctc && top == max))
                {
                    tifr |= 1;
                }
                if(mode == Kind.Fast)
                {
                    FastOutputs(top + 1);           // a match at TOP acts here, before the set at BOTTOM
                    LoadBuffers();
                    for(var i = 0; i < channels; i++)
                    {
                        var com = Com(i);
                        if(com == 2 || com == 3)
                        {
                            ocLevel[i] = com == 2;
                        }
                    }
                    UpdateOutputs();
                }
                Compare(0);
                return;
            }
            count = next;
            Compare(count);
            if(mode == Kind.Fast)
            {
                FastOutputs(count);
            }
            if(count == top && TopIsIcr)
            {
                tifr |= 0x20;
            }
        }

        private void LoadBuffers()
        {
            // the modes with a fixed TOP of 8, 9 or 10 bits take only as many bits of the compare values
            var width = !Buffered || TopIsIcr || TopIsOcrA || bits == 8 ? max : Top;
            for(var i = 0; i < 3; i++)
            {
                ocr[i] = ocrBuffer[i] & width;
            }
        }

        // compare match at counter value v
        private void Compare(uint v)
        {
            var changed = false;
            for(var i = 0; i < channels; i++)
            {
                if(ocr[i] != v)
                {
                    continue;
                }
                tifr |= FlagBit(i + 1);
                if(Mode != Kind.Fast)
                {
                    changed |= OutputAction(i);
                }
            }
            if(changed)
            {
                UpdateOutputs();
            }
        }

        // fast PWM: OCnx changes in the timer clock after the match (data sheet, fast PWM mode: OCRnx = BOTTOM gives "a
        // narrow spike for each MAX+1 timer clock cycle", OCRnx = TOP "a constantly high or low output"), so the duty of
        // the non-inverted output is (OCRnx + 1) / (TOP + 1)
        private void FastOutputs(uint at)
        {
            var changed = false;
            for(var i = 0; i < channels; i++)
            {
                if(ocr[i] + 1 == at)
                {
                    changed |= OutputAction(i);
                }
            }
            if(changed)
            {
                UpdateOutputs();
            }
        }

        private bool OutputAction(int i)
        {
            var com = Com(i);
            if(com == 0)
            {
                return false;
            }
            var before = ocLevel[i];
            switch(Mode)
            {
            case Kind.Normal:
            case Kind.Ctc:
                ocLevel[i] = com == 1 ? !ocLevel[i] : com == 3;
                break;
            case Kind.Fast:
                if(com == 1)
                {
                    if(i == 0 && TopIsOcrA)
                    {
                        ocLevel[i] = !ocLevel[i];
                    }
                }
                else
                {
                    ocLevel[i] = com == 3;
                }
                break;
            default:
                if(com == 1)
                {
                    if(i == 0 && TopIsOcrA)
                    {
                        ocLevel[i] = !ocLevel[i];
                    }
                }
                else
                {
                    // non-inverting: clear when up-counting, set when down-counting
                    ocLevel[i] = (com == 2) == down;
                }
                break;
            }
            return before != ocLevel[i];
        }

        private void Force(int mask)
        {
            if(Buffered)
            {
                return;
            }
            var changed = false;
            for(var i = 0; i < channels; i++)
            {
                if((mask & (1 << i)) != 0)
                {
                    changed |= OutputAction(i);
                }
            }
            if(changed)
            {
                UpdateOutputs();
            }
        }

        private bool AnyOutputActive()
        {
            for(var i = 0; i < channels; i++)
            {
                if(Com(i) != 0 && outputs[i].Item1 != null)
                {
                    return true;
                }
            }
            return false;
        }

        private void UpdateOutputs()
        {
            for(var i = 0; i < 3; i++)
            {
                var (port, pin) = outputs[i];
                port?.SetOverride(pin, Com(i) != 0, ocLevel[i], this);
            }
        }

        private void UpdateInterrupts()
        {
            for(var i = 0; i < 5; i++)
            {
                var bit = FlagBit(i);
                Connections[i].Set((tifr & timsk & bit) != 0);
            }
        }

        // after any register change: outputs, interrupts and the next event
        private void Reconfigure()
        {
            if(Mode != Kind.Phase && Mode != Kind.PhaseFrequency)
            {
                down = false;   // single-slope modes count up only
            }
            if(!Buffered)
            {
                LoadBuffers();
            }
            UpdateOutputs();
            UpdateInterrupts();
            ScheduleNext();
        }

        private void ScheduleNext()
        {
            var p = Prescale;
            var needed = (timsk & ~tifr & 0x2F) != 0 || AnyOutputActive();
            if(p == 0 || prescalerHeld || !needed)
            {
                clock.Cancel();
                return;
            }
            var d = NextDistance(Math.Max(1u, Top), Mode == Kind.Phase || Mode == Kind.PhaseFrequency);
            if(count > Top && Mode != Kind.Normal && Mode != Kind.Phase && Mode != Kind.PhaseFrequency)
            {
                d = max - count + 1;
            }
            // the cycle of the d-th prescaled tick from baseCycle
            var target = prescalerStart + ((baseCycle - prescalerStart) / p + d) * p;
            clock.ScheduleAt(target + InterruptDelay, OnAlarm);
        }

        private void OnAlarm()
        {
            Advance();
            UpdateInterrupts();
            ScheduleNext();
        }

        // ---- pins ----

        private (AVR_Port, int) Lookup(string name)
        {
            if(string.IsNullOrEmpty(name))
            {
                return (null, 0);
            }
            var dot = name.LastIndexOf('.');
            var portName = name.Substring(0, dot);
            if(!machine.TryGetByName(portName.Contains(".") ? portName : "sysbus." + portName, out AVR_Port port))
            {
                this.Log(LogLevel.Error, "no AVR port named {0}", portName);
                return (null, 0);
            }
            return (port, int.Parse(name.Substring(dot + 1)));
        }

        private void Resolve()
        {
            if(resolved)
            {
                return;
            }
            resolved = true;
            for(var i = 0; i < 3; i++)
            {
                outputs[i] = Lookup(outputNames[i]);
            }
            var (cp, cpin) = Lookup(clockPinName);
            if(cp != null)
            {
                cp.PinChanged += (p, level) =>
                {
                    if(p == cpin && ExternalClock && level == (ClockSelect == 7))
                    {
                        Advance();
                        Step(1);
                        UpdateInterrupts();
                    }
                };
            }
            var (ip, ipin) = Lookup(capturePinName);
            if(ip != null)
            {
                ip.PinChanged += (p, level) =>
                {
                    if(p == ipin && bits == 16 && level == ((tccrb & 0x40) != 0) && !TopIsIcr)
                    {
                        Advance();
                        icr = count;
                        tifr |= 0x20;
                        UpdateInterrupts();
                    }
                };
            }
        }

        private const ulong InterruptDelay = 2;     // from the match to the core seeing the request, measured on an ATmega328P

        private readonly IMachine machine;
        private readonly int bits, channels;
        private readonly bool asynchronous;
        private readonly int[] vectors;
        private readonly string[] outputNames;
        private readonly string clockPinName, capturePinName;
        private readonly uint max;
        private readonly AVR_CycleClock clock;
        private readonly uint[] ocr = new uint[3];
        private readonly uint[] ocrBuffer = new uint[3];
        private readonly bool[] ocLevel = new bool[3];
        private readonly (AVR_Port, int)[] outputs = new (AVR_Port, int)[3];
        private byte tccra, tccrb, tccrc, timsk, tifr, assr, temp;
        private uint count, icr;
        private bool down, resolved;
        private ulong baseCycle, prescalerStart;
        private bool prescalerHeld, prescalerWaits;
    }
}
