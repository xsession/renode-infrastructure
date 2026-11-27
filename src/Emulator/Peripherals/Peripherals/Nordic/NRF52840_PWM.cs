//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.GPIOPort;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Nordic
{
    /// <summary>
    /// nRF52840 PWM: 4 channels, a 15-bit counter clocked at 16 MHz / 2^PRESCALER counting up (MODE = 0) or
    /// up and down (MODE = 1) to COUNTERTOP, sequences 0 and 1 read from RAM through EasyDMA, the four DECODER.LOAD
    /// layouts (common, grouped, individual, waveform with the period in the fourth word), REFRESH, ENDDELAY,
    /// LOOP, NEXTSTEP stepping (DECODER.MODE = 1) and the SHORTS.
    /// Each value is bit 15 = polarity, bits 14-0 = compare: the output is the polarity while COUNTER &lt; COMPARE
    /// and its inverse after it. Connected outputs (PSEL.OUT[n], bit 31 clear) drive the GPIO pin. While the
    /// PWM frequency is at most <see cref="MaxEdgeRateHz"/> every edge is generated; faster PWM keeps the pin at
    /// the level it has for the larger part of the period. <see cref="Duty"/> and <see cref="FrequencyHz"/> give
    /// the exact values in both cases (the board visualisation uses them for LED brightness).
    /// </summary>
    public class NRF52840_PWM : NRF52_Base
    {
        public NRF52840_PWM(IMachine machine, NRF52840_GPIO port0 = null, NRF52840_GPIO port1 = null) : base(machine)
        {
            ports = new[] { port0, port1 };
            Reset();
        }

        public override void Reset()
        {
            token++;
            running = false;
            for(var i = 0; i < 4; i++)
            {
                compare[i] = 0;
                level[i] = false;
            }
            base.Reset();
        }

        /// <summary>Fraction (0-1) of the period channel <paramref name="channel"/> is high; -1 when stopped.</summary>
        public double Duty(int channel)
        {
            if(!running || channel < 0 || channel > 3)
            {
                return -1;
            }
            var top = Top();
            if(top == 0)
            {
                return -1;
            }
            var pol = (compare[channel] & 0x8000) != 0;
            var below = (double)Math.Min(compare[channel] & 0x7FFF, top) / top;
            return pol ? below : 1 - below;
        }

        public double FrequencyHz => running && Top() > 0 ? 1e6 / PeriodMicroseconds() : 0;

        public double MaxEdgeRateHz { get; set; } = 20000;

        public ulong Periods { get; private set; }

        protected override void ResetValues()
        {
            W(0x508, 0x3FF);
            for(var i = 0; i < 4; i++)
            {
                W(0x560 + 4 * i, 0xFFFFFFFF);
            }
        }

        protected override void OnTask(long offset)
        {
            if((R(Enable) & 1) == 0)
            {
                return;
            }
            switch(offset)
            {
            case 0x4: // STOP
                Stop();
                break;
            case 0x8:
            case 0xC:
                StartSequence((int)((offset - 0x8) / 4));
                break;
            case 0x10: // NEXTSTEP
                if(running && (R(0x510) & 0x100) != 0 && phase == Phase.Playing)
                {
                    Step();
                }
                break;
            }
        }

        protected override void OnWrite(long offset, uint oldValue, uint value)
        {
            if(offset >= 0x560 && offset < 0x570 && oldValue != value)
            {
                DrivePin(value, level[(offset - 0x560) / 4]);
            }
        }

        private void StartSequence(int seq)
        {
            token++;
            running = true;
            loopsLeft = R(0x514) & 0xFFFF;
            BeginSequence(seq);
            if((R(0x510) & 0x100) == 0 && running)
            {
                SchedulePeriod(token);
            }
        }

        private void BeginSequence(int seq)
        {
            sequence = seq;
            index = 0;
            refreshLeft = 0;
            phase = Phase.Playing;
            RaiseEvent(0x108 + 4 * seq); // SEQSTARTED
            if(!LoadValue())
            {
                EndOfSequence();
            }
            else if((R(0x510) & 0x100) != 0)
            {
                ApplyLevels(true);
            }
        }

        private void Stop()
        {
            token++;
            running = false;
            RaiseEvent(0x104); // STOPPED; outputs keep their last level
        }

        private int WordsPerStep()
        {
            switch(R(0x510) & 3)
            {
            case 0: return 1;
            case 1: return 2;
            default: return 4;
            }
        }

        private bool LoadValue()
        {
            var count = R(0x524 + 0x20 * sequence) & 0x7FFF;
            var words = WordsPerStep();
            if(count == 0 || (index + 1) * words > count)
            {
                return false;
            }
            var ptr = (ulong)R(0x520 + 0x20 * sequence) + (ulong)(2 * index * words);
            var v = new ushort[4];
            for(var i = 0; i < words; i++)
            {
                v[i] = sysbus.ReadWord(ptr + (ulong)(2 * i));
            }
            switch(R(0x510) & 3)
            {
            case 0:
                compare[0] = compare[1] = compare[2] = compare[3] = v[0];
                break;
            case 1:
                compare[0] = compare[1] = v[0];
                compare[2] = compare[3] = v[1];
                break;
            case 2:
                for(var i = 0; i < 4; i++)
                {
                    compare[i] = v[i];
                }
                break;
            case 3:
                compare[0] = v[0];
                compare[1] = v[1];
                compare[2] = v[2];
                compare[3] = 0;
                waveTop = (uint)(v[3] & 0x7FFF);
                break;
            }
            return true;
        }

        private uint Top() => (R(0x510) & 3) == 3 ? waveTop : R(0x508) & 0x7FFF;

        private double TickMicroseconds() => (double)(1 << (int)(R(0x50C) & 7)) / 16.0;

        private double PeriodMicroseconds() => TickMicroseconds() * Math.Max(3u, Top()) * ((R(0x504) & 1) != 0 ? 2 : 1);

        private void SchedulePeriod(int t)
        {
            var top = Math.Max(3u, Top());
            var tick = TickMicroseconds();
            var updown = (R(0x504) & 1) != 0;
            var periodUs = PeriodMicroseconds();
            var edges = 1e6 / periodUs <= MaxEdgeRateHz;
            ApplyLevels(edges);
            if(edges)
            {
                for(var ch = 0; ch < 4; ch++)
                {
                    var c = (uint)(compare[ch] & 0x7FFF);
                    if(c == 0 || c >= top)
                    {
                        continue;
                    }
                    var chan = ch;
                    var at = updown ? tick * (top - c) : tick * c;
                    machine.ScheduleAction(TimeInterval.FromMicroseconds(1) * at, _ =>
                    {
                        if(t != token)
                        {
                            return;
                        }
                        Toggle(chan);
                        if(updown)
                        {
                            machine.ScheduleAction(TimeInterval.FromMicroseconds(1) * (2 * tick * c), __ =>
                            {
                                if(t == token)
                                {
                                    Toggle(chan);
                                }
                            });
                        }
                    });
                }
            }
            machine.ScheduleAction(TimeInterval.FromMicroseconds(1) * periodUs, _ =>
            {
                if(t != token)
                {
                    return;
                }
                Periods++;
                RaiseEvent(0x118); // PWMPERIODEND
                if(t != token)
                {
                    return;
                }
                PeriodEnd();
                if(t == token && running)
                {
                    SchedulePeriod(t);
                }
            });
        }

        private void ApplyLevels(bool edges)
        {
            var top = Top();
            var updown = (R(0x504) & 1) != 0;
            for(var ch = 0; ch < 4; ch++)
            {
                var pol = (compare[ch] & 0x8000) != 0;
                var c = (uint)(compare[ch] & 0x7FFF);
                bool start;
                if(edges)
                {
                    // up: COUNTER starts at 0, below COMPARE unless COMPARE is 0; up-down starts at COUNTERTOP
                    start = updown ? (c >= top ? pol : !pol) : (c > 0 ? pol : !pol);
                }
                else
                {
                    var frac = top == 0 ? 0 : Math.Min(c, top) / (double)top;
                    start = frac >= 0.5 ? pol : !pol;
                }
                level[ch] = start;
                DrivePin(R(0x560 + 4 * ch), start);
            }
        }

        private void Toggle(int ch)
        {
            level[ch] = !level[ch];
            DrivePin(R(0x560 + 4 * ch), level[ch]);
        }

        private void PeriodEnd()
        {
            switch(phase)
            {
            case Phase.Playing:
                if((R(0x510) & 0x100) != 0)
                {
                    return; // NEXTSTEP mode: values change only on NEXTSTEP
                }
                if(refreshLeft < (R(0x528 + 0x20 * sequence) & 0xFFFFFF))
                {
                    refreshLeft++;
                    return;
                }
                refreshLeft = 0;
                Step();
                return;
            case Phase.EndDelay:
                if(--delayLeft == 0)
                {
                    FinishSequence();
                }
                return;
            }
        }

        private void Step()
        {
            index++;
            if(LoadValue())
            {
                if((R(0x510) & 0x100) != 0)
                {
                    ApplyLevels(true);
                }
                return;
            }
            index--;
            LoadValue(); // the last value is kept through ENDDELAY and any hold
            EndOfSequence();
        }

        private void EndOfSequence()
        {
            delayLeft = R(0x52C + 0x20 * sequence) & 0xFFFFFF;
            if(delayLeft > 0 && (R(0x510) & 0x100) == 0)
            {
                phase = Phase.EndDelay;
                return;
            }
            FinishSequence();
        }

        private void FinishSequence()
        {
            var seq = sequence;
            var t = token;
            phase = Phase.Holding;
            RaiseEvent(0x110 + 4 * seq); // SEQEND
            if(t != token)
            {
                return;
            }
            if(Short(seq)) // SEQENDn_STOP
            {
                Stop();
                return;
            }
            if((R(0x514) & 0xFFFF) == 0)
            {
                return; // no LOOP: the last value is held
            }
            if(seq == 1)
            {
                loopsLeft--;
                if(loopsLeft == 0)
                {
                    RaiseEvent(0x11C); // LOOPSDONE
                    if(t != token)
                    {
                        return;
                    }
                    if(Short(4))
                    {
                        Stop();
                        return;
                    }
                    if(Short(2) || Short(3))
                    {
                        loopsLeft = R(0x514) & 0xFFFF;
                        BeginSequence(Short(2) ? 0 : 1);
                    }
                    return;
                }
            }
            BeginSequence(seq == 0 ? 1 : 0);
        }

        private void DrivePin(uint psel, bool value)
        {
            if((psel & 0x80000000) != 0)
            {
                return;
            }
            var port = ports[(psel >> 5) & 1];
            port?.Connections[(int)(psel & 0x1F)].Set(value);
        }

        private bool running;
        private Phase phase;
        private uint delayLeft;
        private int token;
        private int sequence;
        private int index;
        private uint refreshLeft;
        private uint loopsLeft;
        private uint waveTop;

        private readonly ushort[] compare = new ushort[4];
        private readonly bool[] level = new bool[4];
        private readonly NRF52840_GPIO[] ports;

        private enum Phase
        {
            Playing,
            EndDelay,
            Holding
        }
    }
}
