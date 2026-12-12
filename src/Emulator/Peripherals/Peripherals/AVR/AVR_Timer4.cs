//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;

namespace Antmicro.Renode.Peripherals.AVR
{
    /// <summary>
    /// ATmega16U4/32U4 Timer/Counter4, the 10-bit high-speed timer. Main block TCNT4 (+0), TC4H (+1, the shared
    /// high byte), TCCR4A-E (+2..+6); "OCR4A", "OCR4B", "OCR4C", "OCR4D", "DT4", "TIMSK4", "TIFR4" through
    /// <see cref="AVR_RegisterAlias"/>. OCR4C is TOP. Modes: normal/CTC (no PWM4x bit set: the counter clears at
    /// OCR4C), fast PWM (WGM41:40 = 00) and phase and frequency correct PWM (01) on the channels whose PWM4x
    /// bit is set; prescaler CS43:0 = clk/2^(n-1) (clocked by the system clock: PLLTM = 0 as Arduino sets it).
    /// Outputs OC4A, OC4B, OC4D (non-inverted; COM4x = 2 clears on match when up-counting) drive the given
    /// port pins.
    /// Also Timer/Counter1 of the ATtiny261/461/861 (the same registers) and, with <paramref name="tiny25"/>, of the
    /// ATtiny25/45/85: 8 bits, TOP is 0xFF unless a PWM1x bit or CTC1 (here bit 7 of TCCR4E) is set, and CTC mode
    /// does not set the overflow flag. With <paramref name="pllClock"/> PLLCSR (alias "PLLCSR": PCKE, PLLE, PLOCK, LSM)
    /// clocks the timer with 64 MHz (32 MHz in low-speed mode). GPIO outputs: 0 overflow, 1 compare A, 2 compare B, 3 compare D.
    /// </summary>
    public class AVR_Timer4 : IBytePeripheral, IKnownSize, IAVRRegisterAliasOwner, INumberedGPIOOutput, IAVRInterruptAcknowledge
    {
        public AVR_Timer4(IMachine machine, long frequency = 16000000, int overflowVector = 41, int compareAVector = 38,
                          int compareBVector = 39, int compareDVector = 40, string outputA = null, string outputB = null, string outputD = null,
                          bool tiny25 = false, bool pllClock = false)
        {
            this.frequency = (ulong)frequency;
            this.tiny25 = tiny25;
            this.pllClock = pllClock;
            this.machine = machine;
            vectors = new[] { overflowVector, compareAVector, compareBVector, compareDVector };
            outputNames = new[] { outputA, outputB, outputD };
            clock = new AVR_CycleClock(machine, this, frequency, "timer4");
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 4; i++)
            {
                c[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            Reset();
        }

        public long Size => 7;

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public void Reset()
        {
            clock.Reset();
            tccr = new byte[5];
            tc4h = 0;
            count = 0;
            down = false;
            ocr[0] = ocr[1] = ocr[3] = 0;
            ocr[2] = 0xFF;      // OCR4C (TOP) resets to 0xFF
            buffer[0] = buffer[1] = buffer[3] = 0;
            buffer[2] = 0xFF;
            timsk = tifr = dt = pllcsr = 0;
            level[0] = level[1] = level[2] = false;
            baseCycle = clock.Now;
            UpdateOutputs();
            UpdateInterrupts();
        }

        public byte ReadByte(long offset)
        {
            Resolve();
            switch(offset)
            {
            case 0:
                Advance();
                tc4h = (byte)(count >> 8);
                return (byte)count;
            case 1: return tc4h;
            default: return offset >= 2 && offset <= 6 ? tccr[offset - 2] : (byte)0;
            }
        }

        public void WriteByte(long offset, byte value)
        {
            Resolve();
            Advance();
            switch(offset)
            {
            case 0:
                count = (uint)((tc4h & 3) << 8 | value);
                baseCycle = clock.Now;
                break;
            case 1: tc4h = (byte)(value & 7); break;
            default:
                if(offset >= 2 && offset <= 6)
                {
                    tccr[offset - 2] = value;
                }
                break;
            }
            Reconfigure();
        }

        public byte ReadAlias(string register)
        {
            Resolve();
            switch(register)
            {
            case "OCR4A": tc4h = (byte)(buffer[0] >> 8); return (byte)buffer[0];
            case "OCR4B": tc4h = (byte)(buffer[1] >> 8); return (byte)buffer[1];
            case "OCR4C": tc4h = (byte)(buffer[2] >> 8); return (byte)buffer[2];
            case "OCR4D": tc4h = (byte)(buffer[3] >> 8); return (byte)buffer[3];
            case "DT4": return dt;
            case "PLLCSR": return (byte)((pllcsr & 0xFE) | ((pllcsr >> 1) & 1));     // PLOCK follows PLLE at once
            case "TIMSK4": return timsk;
            case "TIFR4": Advance(); UpdateInterrupts(); return tifr;
            default: return 0;
            }
        }

        public void WriteAlias(string register, byte value)
        {
            Resolve();
            Advance();
            var v = (uint)((tc4h & 3) << 8 | value);
            switch(register)
            {
            case "OCR4A": buffer[0] = v; break;
            case "OCR4B": buffer[1] = v; break;
            case "OCR4C": buffer[2] = v; break;
            case "OCR4D": buffer[3] = v; break;
            case "DT4": dt = value; break;
            case "PLLCSR": pllcsr = value; break;
            case "TIMSK4": timsk = value; break;
            case "TIFR4": tifr &= (byte)~value; break;
            default: break;
            }
            if(!Pwm || Prescale == 0)
            {
                Load();
            }
            Reconfigure();
        }

        public void InterruptAcknowledged(int vector)
        {
            for(var i = 0; i < 4; i++)
            {
                if(vectors[i] >= 0 && vectors[i] == vector)
                {
                    Advance();
                    tifr &= (byte)~Flag(i);
                    UpdateInterrupts();
                    ScheduleNext();
                }
            }
        }

        // ---- configuration ----

        private static byte Flag(int i) => (byte)(i == 0 ? 0x04 : i == 1 ? 0x40 : i == 2 ? 0x20 : 0x80);

        private bool PwmA => (tccr[0] & 0x02) != 0;
        private bool PwmB => (tccr[0] & 0x01) != 0;
        private bool PwmD => (tccr[2] & 0x01) != 0;
        private bool Pwm => PwmA || PwmB || PwmD;
        private bool Dual => Pwm && (tccr[3] & 3) == 1;

        // channel order in the arrays: A, B, C (TOP), D
        private int Com(int ch)
        {
            switch(ch)
            {
            case 0: return (tccr[0] >> 6) & 3;
            case 1: return (tccr[0] >> 4) & 3;
            case 3: return (tccr[2] >> 2) & 3;
            default: return 0;
            }
        }

        private ulong Prescale
        {
            get
            {
                var cs = tccr[1] & 0x0F;
                return cs == 0 ? 0UL : 1UL << (cs - 1);
            }
        }

        private bool ClearOnTop => !tiny25 || Pwm || (tccr[4] & 0x80) != 0;

        private uint Max => tiny25 ? 0xFFu : 0x3FFu;

        private uint Top => ClearOnTop ? Math.Max(1u, ocr[2] & Max) : Max;

        // timer clock ticks up to a CPU cycle: cycle * pll / (frequency * prescaler)
        private ulong Ticks(ulong cycle, ulong prescale)
        {
            return PllOn ? (ulong)((UInt128)cycle * PllFrequency / (frequency * prescale)) : cycle / prescale;
        }

        // first CPU cycle at which the timer has counted `ticks`
        private ulong CycleOf(ulong ticks, ulong prescale)
        {
            return PllOn ? (ulong)(((UInt128)ticks * (frequency * prescale) + PllFrequency - 1) / PllFrequency) : ticks * prescale;
        }

        private bool PllOn => pllClock && (pllcsr & 0x04) != 0;

        private ulong PllFrequency => (pllcsr & 0x80) != 0 ? 32000000UL : 64000000UL;

        private void Load()
        {
            for(var i = 0; i < 4; i++)
            {
                ocr[i] = buffer[i];
            }
        }

        // ---- counting (as AVR_Timer, specialised) ----

        private void Advance()
        {
            var now = clock.Now;
            var p = Prescale;
            if(p == 0)
            {
                baseCycle = now;
                return;
            }
            var ticks = Ticks(now, p) - Ticks(baseCycle, p);
            baseCycle = now;
            var top = Top;
            var period = Dual ? 2UL * top : top + 1UL;
            if(ticks > 4 * period && !AnyOutput())
            {
                ticks -= (ticks - 2 * period) / period * period;
            }
            while(ticks > 0)
            {
                var d = NextDistance();
                if(ticks < d)
                {
                    count = down ? count - (uint)ticks : count + (uint)ticks;
                    return;
                }
                ticks -= d;
                Arrive(d);
            }
        }

        private ulong NextDistance()
        {
            var top = Top;
            ulong d;
            if(Dual)
            {
                d = down ? count : (count >= top ? 1UL : top - count);
            }
            else
            {
                d = count > top ? Max - count + 1UL : top - count + 1;
            }
            foreach(var ch in new[] { 0, 1, 3 })
            {
                var v = ocr[ch];
                if(!down && v > count && v <= top)
                {
                    d = Math.Min(d, v - count);
                }
                else if(down && v < count)
                {
                    d = Math.Min(d, count - v);
                }
            }
            return Math.Max(1UL, d);
        }

        private void Arrive(ulong d)
        {
            var top = Top;
            if(Dual)
            {
                count = down ? count - (uint)d : count + (uint)d;
                if(!down && count >= top)
                {
                    count = top;
                    Compare(top);
                    down = true;
                    return;
                }
                if(down && count == 0)
                {
                    Compare(0);
                    down = false;
                    tifr |= 0x04;
                    Load();
                    return;
                }
                Compare(count);
                return;
            }
            var next = count + (uint)d;
            if(next > top || next > Max)
            {
                count = 0;
                if(!tiny25 || Pwm || !ClearOnTop)
                {
                    tifr |= 0x04;
                }
                if(Pwm)
                {
                    Load();
                    foreach(var ch in new[] { 0, 1, 3 })
                    {
                        if(ChannelPwm(ch) && Com(ch) != 0)
                        {
                            level[Out(ch)] = Com(ch) != 3;     // COM = 1: as 2, with the complementary output
                        }
                    }
                    UpdateOutputs();
                }
                Compare(0);
                return;
            }
            count = next;
            Compare(count);
        }

        private bool ChannelPwm(int ch) => ch == 0 ? PwmA : ch == 1 ? PwmB : ch == 3 && PwmD;

        private static int Out(int ch) => ch == 3 ? 2 : ch;

        private void Compare(uint v)
        {
            var changed = false;
            foreach(var ch in new[] { 0, 1, 3 })
            {
                if(ocr[ch] != v)
                {
                    continue;
                }
                tifr |= Flag(ch == 3 ? 3 : ch + 1);
                var com = Com(ch);
                if(com == 0)
                {
                    continue;
                }
                var o = Out(ch);
                var before = level[o];
                if(!ChannelPwm(ch))
                {
                    level[o] = com == 1 ? !level[o] : com == 3;
                }
                else if(Dual)
                {
                    level[o] = (com != 3) == down;
                }
                else
                {
                    level[o] = com == 3;
                }
                changed |= before != level[o];
            }
            if(changed)
            {
                UpdateOutputs();
            }
        }

        private bool AnyOutput()
        {
            foreach(var ch in new[] { 0, 1, 3 })
            {
                if(Com(ch) != 0 && outputs[Out(ch)].Item1 != null)
                {
                    return true;
                }
            }
            return false;
        }

        private void UpdateOutputs()
        {
            foreach(var ch in new[] { 0, 1, 3 })
            {
                var (port, pin) = outputs[Out(ch)];
                port?.SetOverride(pin, Com(ch) != 0, level[Out(ch)], this);
            }
        }

        private void UpdateInterrupts()
        {
            for(var i = 0; i < 4; i++)
            {
                var f = Flag(i);
                Connections[i].Set((tifr & timsk & f) != 0);
            }
        }

        private void Reconfigure()
        {
            if(!Dual)
            {
                down = false;
            }
            UpdateOutputs();
            UpdateInterrupts();
            ScheduleNext();
        }

        private void ScheduleNext()
        {
            var p = Prescale;
            if(p == 0 || ((timsk & ~tifr & 0xE4) == 0 && !AnyOutput()))
            {
                clock.Cancel();
                return;
            }
            var target = Math.Max(clock.Now + 1, CycleOf(Ticks(baseCycle, p) + NextDistance(), p));
            clock.ScheduleAt(target, () =>
            {
                Advance();
                UpdateInterrupts();
                ScheduleNext();
            });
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
                var name = outputNames[i];
                if(string.IsNullOrEmpty(name))
                {
                    continue;
                }
                var dot = name.LastIndexOf('.');
                if(machine.TryGetByName("sysbus." + name.Substring(0, dot), out AVR_Port port))
                {
                    outputs[i] = (port, int.Parse(name.Substring(dot + 1)));
                }
            }
        }

        private readonly IMachine machine;
        private readonly int[] vectors;
        private readonly string[] outputNames;
        private readonly AVR_CycleClock clock;
        private readonly uint[] ocr = new uint[4];
        private readonly uint[] buffer = new uint[4];
        private readonly bool[] level = new bool[3];
        private readonly (AVR_Port, int)[] outputs = new (AVR_Port, int)[3];
        private byte[] tccr;
        private readonly ulong frequency;
        private readonly bool tiny25, pllClock;
        private byte tc4h, timsk, tifr, dt, pllcsr;
        private uint count;
        private bool down, resolved;
        private ulong baseCycle;
    }
}
