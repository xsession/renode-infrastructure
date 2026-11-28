//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// <summary>
    /// RTC of the SAM D09/D10/D11 (DS40001707 chapter 19), clocked by GCLK channel 4 / 2^PRESCALER.
    /// <list type="bullet">
    /// <item>Mode 0: 32-bit COUNT, COMP0 (CMP0 flag; CTRL.MATCHCLR clears the count on the match), overflow.</item>
    /// <item>Mode 1: 16-bit COUNT up to PER (then OVF and 0), COMP0 and COMP1.</item>
    /// <item>Mode 2: calendar CLOCK (second, minute, hour (CLKREP: 12-hour with PM bit), day, month, year from
    /// 2000 with leap years), ALARM0 with MASK.SEL, MATCHCLR; each counter tick is one second.</item>
    /// <item>INTFLAG (write one to clear), EVCTRL: CMP/ALARM, OVF and PER0-7 events to EVSYS (generators 1-11).
    /// READREQ, STATUS.SYNCBUSY and FREQCORR are accepted; reads are always current.</item>
    /// </list>
    /// </summary>
    public class SAMD1x_RTC : SAMD1x_Peripheral, IKnownSize
    {
        public SAMD1x_RTC(IMachine machine, SAMD1x_GCLK gclk, SAMD1x_EVSYS evsys = null) : base(machine, 0x20)
        {
            this.gclk = gclk;
            this.evsys = evsys;
            IRQ = new GPIO();
            timer = new LimitTimer(machine.ClockSource, 1, this, "rtc", limit: uint.MaxValue, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            timer.LimitReached += OnTick;
            control = DefineStore(0x00, 2, 0x0FCF, 0, (old, value) =>
            {
                if((value & 1) != 0)
                {
                    Reset();
                    return;
                }
                Reschedule();
            }, "CTRL");
            DefineStore(0x02, 2, 0xC03F, 0x0010, name: "READREQ");
            eventControl = DefineStore(0x04, 2, 0x83FF, name: "EVCTRL");
            interruptEnable = NewStore();
            DefineInterruptRegisters(0x06, 0x07, 0x08, 1, interruptEnable, () => flags, value => flags &= ~value);
            Define(0x0A, 1, () => 0, (_, __) => { }, "STATUS");
            DefineStore(0x0B, 1, 0x01, name: "DBGCTRL");
            DefineStore(0x0C, 1, 0xFF, name: "FREQCORR");
            Define(0x10, 4, () => Mode == 1 ? Count & 0xFFFF : Count, (value, mask) => { SetCount((Count & ~mask) | (value & mask)); }, "COUNT");
            Define(0x14, 2, () => period, (value, mask) => { period = (ushort)((period & ~mask) | (value & mask)); Reschedule(); }, "PER");
            Define(0x18, 4, () => Mode == 1 ? (compare[0] & 0xFFFF) | (compare[1] << 16) : compare[0], (value, mask) =>
            {
                if(Mode == 1)
                {
                    compare[0] = (compare[0] & ~(mask & 0xFFFF)) | (value & mask & 0xFFFF);
                    compare[1] = (compare[1] & ~(mask >> 16)) | ((value & mask) >> 16);
                }
                else
                {
                    compare[0] = (compare[0] & ~mask) | (value & mask);
                }
                Reschedule();
            }, "COMP0/ALARM0");
            alarmMask = DefineStore(0x1C, 1, 0x07, name: "MASK");
            gclk.ClocksChanged += Reschedule;
        }

        public override void Reset()
        {
            base.Reset();
            timer.Reset();
            count = 0;
            period = 0;
            compare[0] = compare[1] = 0;
            flags = 0;
            IRQ.Unset();
        }

        public GPIO IRQ { get; }

        protected override void UpdateInterrupts()
        {
            IRQ.Set((flags & interruptEnable.Value) != 0);
        }

        private bool Enabled => control.Bit(1);

        private int Mode => (int)control.Field(2, 2);

        private long Frequency => gclk.ChannelFrequency(4) >> (int)control.Field(8, 4);

        private uint Count
        {
            get
            {
                Synchronize();
                return count;
            }
        }

        private void SetCount(uint value)
        {
            Synchronize();
            count = value;
            Reschedule();
        }

        /// <summary>Takes the ticks the timer counted into the count, one step at a time where events may happen.</summary>
        private void Synchronize()
        {
            if(!timer.Enabled)
            {
                return;
            }
            var ticks = timer.Value;
            if(ticks == 0)
            {
                return;
            }
            timer.Value = 0;
            Advance(ticks, false);
        }

        private void OnTick()
        {
            var ticks = timer.Limit;
            timer.Value = 0;
            Advance(ticks, true);
            Reschedule();
        }

        /// <summary>Moves the count on by <paramref name="ticks"/>; the timer limit makes sure no event is skipped.</summary>
        private void Advance(ulong ticks, bool atEvent)
        {
            switch(Mode)
            {
            case 0:
            {
                var next = (ulong)count + ticks;
                count = (uint)next;
                if(atEvent || next > uint.MaxValue)
                {
                    if(next > uint.MaxValue)
                    {
                        Flag(Overflow, 3, eventControl.Bit(15));
                    }
                    if(count == compare[0])
                    {
                        Flag(1, 1, eventControl.Bit(8));
                        if(control.Bit(7))
                        {
                            count = 0;
                        }
                    }
                }
                break;
            }
            case 1:
            {
                var next = (count & 0xFFFF) + ticks;
                var top = (ulong)period + 1;
                if(next >= top)
                {
                    next %= top;
                    Flag(Overflow, 3, eventControl.Bit(15));
                }
                count = (uint)next;
                for(var i = 0; i < 2; i++)
                {
                    if(atEvent && (count & 0xFFFF) == (compare[i] & 0xFFFF))
                    {
                        Flag(1u << i, 1 + i, eventControl.Bit(8 + i));
                    }
                }
                break;
            }
            case 2:
                for(ulong i = 0; i < ticks; i++)
                {
                    count = NextSecond(count);
                    if(AlarmMatches())
                    {
                        Flag(1, 1, eventControl.Bit(8));
                        if(control.Bit(7))
                        {
                            count = 0;
                        }
                    }
                }
                break;
            }
            UpdateInterrupts();
        }

        private void Flag(uint flag, int generator, bool generateEvent)
        {
            flags |= flag;
            if(generateEvent)
            {
                evsys?.Generate(generator);
            }
        }

        private bool AlarmMatches()
        {
            // SEL: 1 SS, 2 MMSS, 3 HHMMSS, 4 DDHHMMSS, 5 MMDDHHMMSS, 6 YYMMDDHHMMSS
            var select = alarmMask.Value & 7;
            if(select == 0 || select == 7)
            {
                return false;
            }
            int[] widths = { 6, 12, 17, 22, 26, 32 };
            var bits = widths[select - 1];
            var mask = bits == 32 ? 0xFFFFFFFF : (1u << bits) - 1;
            return (count & mask) == (compare[0] & mask);
        }

        private uint NextSecond(uint clock)
        {
            var second = clock & 0x3F;
            var minute = (clock >> 6) & 0x3F;
            var hour = (clock >> 12) & 0x1F;
            var day = (clock >> 17) & 0x1F;
            var month = (clock >> 22) & 0xF;
            var year = (clock >> 26) & 0x3F;
            var twelveHour = control.Bit(6);
            if(++second < 60)
            {
                return (clock & ~0x3Fu) | second;
            }
            second = 0;
            if(++minute >= 60)
            {
                minute = 0;
                if(twelveHour)
                {
                    var pm = (hour & 0x10) != 0;
                    var h = hour & 0xF;
                    h++;
                    if(h == 12)
                    {
                        pm = !pm;
                        if(!pm)
                        {
                            NextDay(ref day, ref month, ref year);
                        }
                    }
                    else if(h == 13)
                    {
                        h = 1;
                    }
                    hour = h | (pm ? 0x10u : 0);
                }
                else if(++hour >= 24)
                {
                    hour = 0;
                    NextDay(ref day, ref month, ref year);
                }
            }
            return second | (minute << 6) | (hour << 12) | (day << 17) | (month << 22) | (year << 26);
        }

        private static void NextDay(ref uint day, ref uint month, ref uint year)
        {
            int[] days = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };
            var length = month >= 1 && month <= 12 ? days[month - 1] : 31;
            if(month == 2 && (year % 4) == 0)
            {
                length = 29;
            }
            if(++day > length)
            {
                day = 1;
                if(++month > 12)
                {
                    month = 1;
                    year = (year + 1) & 0x3F;
                }
            }
        }

        private void Reschedule()
        {
            Synchronize();
            timer.Enabled = false;
            timer.Value = 0;
            var frequency = Frequency;
            if(!Enabled || frequency <= 0)
            {
                return;
            }
            ulong limit;
            switch(Mode)
            {
            case 0:
            {
                var toCompare = (ulong)(uint)(compare[0] - count);
                var toOverflow = (ulong)uint.MaxValue - count + 1;
                limit = toCompare == 0 ? toOverflow : Math.Min(toCompare, toOverflow);
                break;
            }
            case 1:
            {
                var current = count & 0xFFFF;
                var top = (ulong)period + 1;
                limit = top - current;
                for(var i = 0; i < 2; i++)
                {
                    var target = compare[i] & 0xFFFF;
                    if(target > current && target <= period)
                    {
                        limit = Math.Min(limit, target - current);
                    }
                }
                break;
            }
            default:
                limit = 1;
                break;
            }
            timer.Frequency = (ulong)frequency;
            timer.Limit = Math.Max(limit, 1);
            timer.Enabled = true;
        }

        private uint count;
        private ushort period;
        private uint flags;
        private readonly uint[] compare = new uint[2];
        private readonly LimitTimer timer;
        private readonly Store control;
        private readonly Store eventControl;
        private readonly Store interruptEnable;
        private readonly Store alarmMask;
        private readonly SAMD1x_GCLK gclk;
        private readonly SAMD1x_EVSYS evsys;

        private const uint Overflow = 0x80;
    }
}
