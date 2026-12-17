//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Globalization;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// A calendar that counts hundredths of seconds up to years; <see cref="Tick"/> is called after every hundredth.
    /// Leap years are those the chip takes for them.
    /// </summary>
    public class Calendar
    {
        public Calendar(Func<int, bool> leap, int firstWeekday)
        {
            this.leap = leap;
            this.firstWeekday = firstWeekday;
            Set(new DateTime(2000, 1, 1));
        }

        public int Hundredths, Seconds, Minutes, Hours, Date, Month, Year, Weekday;
        public Action Tick;

        public void Set(DateTime time)
        {
            Year = time.Year;
            Month = time.Month;
            Date = time.Day;
            Hours = time.Hour;
            Minutes = time.Minute;
            Seconds = time.Second;
            Hundredths = time.Millisecond / 10;
            Weekday = (int)time.DayOfWeek + firstWeekday;
        }

        public override string ToString()
        {
            return $"{Year:D4}-{Month:D2}-{Date:D2} {Hours:D2}:{Minutes:D2}:{Seconds:D2}.{Hundredths:D2}";
        }

        /// <summary>Count <paramref name="count"/> hundredths. After more than two days only the last two are looked at.</summary>
        public void Count(long count)
        {
            const long Day = 8640000;
            if(count > 2 * Day)
            {
                for(var days = (count - 2 * Day) / Day; days > 0; days--)
                {
                    NextDay();
                }
                count = 2 * Day + (count - 2 * Day) % Day;
            }
            for(; count > 0; count--)
            {
                Step();
                Tick?.Invoke();
            }
        }

        public int DaysIn(int month) => month == 2 ? leap(Year) ? 29 : 28 : month == 4 || month == 6 || month == 9 || month == 11 ? 30 : 31;

        private void Step()
        {
            if(++Hundredths < 100)
            {
                return;
            }
            Hundredths = 0;
            if(++Seconds < 60)
            {
                return;
            }
            Seconds = 0;
            if(++Minutes < 60)
            {
                return;
            }
            Minutes = 0;
            if(++Hours < 24)
            {
                return;
            }
            Hours = 0;
            NextDay();
        }

        private void NextDay()
        {
            Weekday = Weekday - firstWeekday == 6 ? firstWeekday : Weekday + 1;
            if(++Date <= DaysIn(Month))
            {
                return;
            }
            Date = 1;
            if(++Month <= 12)
            {
                return;
            }
            Month = 1;
            Year++;
        }

        private readonly Func<int, bool> leap;
        private readonly int firstWeekday;
    }

    /// <summary>What the clock chips share: the calendar that runs in virtual time and the values a test sets.</summary>
    public abstract class ClockChip : RegisterChip
    {
        protected ClockChip(IMachine machine, Func<int, bool> leap, int firstWeekday) : base(machine)
        {
            Clock = new Calendar(leap, firstWeekday);
        }

        /// <summary>Date and time as yyyy-MM-dd HH:mm:ss; the weekday follows from the date.</summary>
        public string Time
        {
            get
            {
                Run();
                return Clock.ToString();
            }
            set
            {
                Run();
                Clock.Set(DateTime.Parse(value, CultureInfo.InvariantCulture));
                carry = 0;
                Changed();
            }
        }

        [Measures("", 2000, 2099)] public int Year { get => Get(() => Clock.Year); set => Put(() => Clock.Year = value); }
        [Measures("", 1, 12)] public int Month { get => Get(() => Clock.Month); set => Put(() => Clock.Month = Math.Max(1, Math.Min(12, value))); }
        [Measures("", 1, 28)] public int Day { get => Get(() => Clock.Date); set => Put(() => Clock.Date = Math.Max(1, Math.Min(31, value))); }
        [Measures("", 0, 23)] public int Hours { get => Get(() => Clock.Hours); set => Put(() => Clock.Hours = Math.Max(0, Math.Min(23, value))); }
        [Measures("", 0, 59)] public int Minutes { get => Get(() => Clock.Minutes); set => Put(() => Clock.Minutes = Math.Max(0, Math.Min(59, value))); }
        [Measures("", 0, 59)] public int Seconds { get => Get(() => Clock.Seconds); set => Put(() => Clock.Seconds = Math.Max(0, Math.Min(59, value))); }

        protected override bool InterruptUsed => true;

        /// <summary>Count the hundredths that went by, unless the clock stands.</summary>
        protected void Run()
        {
            var now = Now;
            if(Stopped)
            {
                last = now;
                return;
            }
            carry += (now - last) * 100;
            last = now;
            var count = (long)Math.Floor(carry + 1e-6);
            carry = Math.Max(0, carry - count);
            if(count > 0)
            {
                Clock.Count(count);
            }
        }

        /// <summary>The count of hundredths starts again (a written second, a started clock).</summary>
        protected void Restart()
        {
            carry = 0;
            last = Now;
        }

        /// <summary>Seconds until the clock shows the next multiple of <paramref name="hundredths"/> hundredths after <paramref name="at"/>.</summary>
        protected double Until(int at, int hundredths)
        {
            var into = (Clock.Hundredths + carry - at) % hundredths;
            if(into < 0)
            {
                into += hundredths;
            }
            return (hundredths - into) / 100.0 + 1e-6;
        }

        protected virtual bool Stopped => false;

        /// <summary>The time was set from outside.</summary>
        protected virtual void Changed()
        {
        }

        protected static int Bcd(int value) => value / 10 << 4 | value % 10;
        protected static int Binary(int bcd) => (bcd >> 4) * 10 + (bcd & 15);

        private int Get(Func<int> value)
        {
            Run();
            return value();
        }

        private void Put(Action change)
        {
            Run();
            change();
            if(Clock.Date > Clock.DaysIn(Clock.Month))
            {
                Clock.Date = Clock.DaysIn(Clock.Month);
            }
            Changed();
        }

        protected readonly Calendar Clock;
        private double last, carry;
    }

    /// <summary>
    /// Maxim (Analog Devices) DS3231 and DS3232M clocks with a thermometer (I2C 0x68).
    /// <list type="bullet">
    /// <item>00 to 06: seconds, minutes, hours (bit 6: 12 hours, bit 5 PM), weekday 1 to 7, date, month (bit 7: the next century),
    /// year, all in BCD. Writing the seconds starts the second again.</item>
    /// <item>Alarm 1 at 07 to 0A, alarm 2 at 0B to 0D: bit 7 of each byte leaves that part out, bit 6 of the last one means the weekday.</item>
    /// <item>0E control (1C after power-up): bit 5 starts a temperature reading, bit 2 makes INT/SQW the alarms' pin, bits 1 and 0 enable
    /// them. 0F status: bit 7 the oscillator stopped (set at power-up; only 0 can be written), bit 2 busy, bits 1 and 0 the alarms.</item>
    /// <item>10 aging; 11 and 12 the temperature in 1/4 degC, measured every 64 s (DS3232M: every second) and when asked.</item>
    /// <item>DS3232M: 236 bytes of memory at 14 to FF.</item>
    /// </list>
    /// <c>time</c> (or <see cref="Time"/>) sets the clock as a battery would have kept it; without it the clock starts at 2000-01-01 with the
    /// stop flag set. INT/SQW: low while an enabled alarm's flag is set, or a 1 Hz square wave with control bits 4 to 2 at 0 (low in the second
    /// half of a second: not confirmed). Not modelled: the faster square waves, the 32 kHz output, the effect of aging and temperature on
    /// the rate, the battery.
    /// </summary>
    [Chip("DS3231", 0x68)]
    [Chip("DS3232M", 0x68, "variant=DS3232M")]
    public class DS3231 : ClockChip
    {
        public DS3231(IMachine machine, string variant = "DS3231", string time = "") : base(machine, year => year % 4 == 0, 1)
        {
            if(variant != "DS3231" && variant != "DS3232M")
            {
                throw new Antmicro.Renode.Exceptions.ConstructionException($"No such variant: {variant}");
            }
            memory = variant == "DS3232M";
            start = time;
            Clock.Tick = Ticked;
            Reset();
        }

        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override void PowerOn()
        {
            Registers[0x0E] = 0x1C;
            Registers[0x0F] = (byte)(start == "" ? 0x88 : 0x08);
            Clock.Set(start == "" ? new DateTime(2000, 1, 1) : DateTime.Parse(start, CultureInfo.InvariantCulture));
            Restart();
            Measure();
            convertedAt = double.MaxValue;
            sinceReading = 0;
            Plan();
        }

        protected override int Next(int register) => register >= (memory ? 0xFF : 0x12) ? 0 : register + 1;

        protected override void Sample()
        {
            Run();
            Plan();
        }

        protected override void Changed()
        {
            Plan();
        }

        protected override byte ReadRegister(int register)
        {
            Run();
            Converted();
            switch(register)
            {
            case 0x00: return (byte)Bcd(Clock.Seconds);
            case 0x01: return (byte)Bcd(Clock.Minutes);
            case 0x02:
                if(!twelve)
                {
                    return (byte)Bcd(Clock.Hours);
                }
                var hour = Clock.Hours % 12 == 0 ? 12 : Clock.Hours % 12;
                return (byte)(0x40 | (Clock.Hours >= 12 ? 0x20 : 0) | Bcd(hour));
            case 0x03: return (byte)Clock.Weekday;
            case 0x04: return (byte)Bcd(Clock.Date);
            case 0x05: return (byte)(Bcd(Clock.Month) | (Clock.Year >= 2100 ? 0x80 : 0));
            case 0x06: return (byte)Bcd(Clock.Year % 100);
            case 0x0F: return (byte)(Registers[0x0F] & 0xFB | (convertedAt != double.MaxValue ? 0x04 : 0));
            default: return register > 0x12 && !memory ? (byte)0 : Registers[register];
            }
        }

        protected override void WriteRegister(int register, byte value)
        {
            Run();
            Converted();
            switch(register)
            {
            case 0x00:
                Clock.Seconds = Math.Min(59, Binary(value & 0x7F));
                Clock.Hundredths = 0;
                Restart();
                break;
            case 0x01: Clock.Minutes = Math.Min(59, Binary(value & 0x7F)); break;
            case 0x02:
                twelve = (value & 0x40) != 0;
                Clock.Hours = twelve ? Binary(value & 0x1F) % 12 + ((value & 0x20) != 0 ? 12 : 0) : Math.Min(23, Binary(value & 0x3F));
                break;
            case 0x03: Clock.Weekday = Math.Max(1, value & 7); break;
            case 0x04: Clock.Date = Math.Max(1, Binary(value & 0x3F)); break;
            case 0x05:
                Clock.Month = Math.Max(1, Math.Min(12, Binary(value & 0x1F)));
                Clock.Year = 2000 + Clock.Year % 100 + ((value & 0x80) != 0 ? 100 : 0);
                break;
            case 0x06: Clock.Year = Clock.Year / 100 * 100 + Binary(value); break;
            case 0x0E:
                Registers[0x0E] = (byte)(value | Registers[0x0E] & 0x20);
                if((value & 0x20) != 0 && convertedAt == double.MaxValue)
                {
                    Registers[0x0E] |= 0x20;
                    convertedAt = Now + 0.125;
                }
                break;
            case 0x0F:
                var keep = memory ? 0x78 : 0x08;
                Registers[0x0F] = (byte)(Registers[0x0F] & value & 0x83 | value & keep);
                break;
            case 0x11:
            case 0x12:
                break;
            default:
                if(register <= 0x12 || memory)
                {
                    Registers[register] = value;
                }
                break;
            }
            Plan();
        }

        /// <summary>After each hundredth: the alarms at a whole second, the regular temperature reading.</summary>
        private void Ticked()
        {
            if(Clock.Hundredths != 0)
            {
                return;
            }
            if(Matches(0x07, true))
            {
                Registers[0x0F] |= 0x01;
            }
            if(Clock.Seconds == 0 && Matches(0x0B, false))
            {
                Registers[0x0F] |= 0x02;
            }
            if(++sinceReading >= (memory ? 1 : 64))
            {
                sinceReading = 0;
                Measure();
            }
        }

        private bool Matches(int at, bool seconds)
        {
            if(seconds)
            {
                if((Registers[at] & 0x80) == 0 && Binary(Registers[at] & 0x7F) != Clock.Seconds)
                {
                    return false;
                }
                at++;
            }
            if((Registers[at] & 0x80) == 0 && Binary(Registers[at] & 0x7F) != Clock.Minutes)
            {
                return false;
            }
            var hours = Registers[at + 1];
            var hour = (hours & 0x40) != 0 ? Binary(hours & 0x1F) % 12 + ((hours & 0x20) != 0 ? 12 : 0) : Binary(hours & 0x3F);
            if((hours & 0x80) == 0 && hour != Clock.Hours)
            {
                return false;
            }
            var day = Registers[at + 2];
            return (day & 0x80) != 0 || ((day & 0x40) != 0 ? (day & 0x0F) == Clock.Weekday : Binary(day & 0x3F) == Clock.Date);
        }

        private void Converted()
        {
            if(Now < convertedAt)
            {
                return;
            }
            convertedAt = double.MaxValue;
            Registers[0x0E] &= 0xDF;
            Measure();
        }

        private void Measure()
        {
            var quarters = Clamp(Temperature * 4, -512, 511);
            Registers[0x11] = (byte)(quarters >> 2);
            Registers[0x12] = (byte)((quarters & 3) << 6);
        }

        /// <summary>The pin, and when to look at it again.</summary>
        private void Plan()
        {
            var control = Registers[0x0E];
            if((control & 0x04) != 0)
            {
                Interrupt.Set((Registers[0x0F] & control & 3) == 0);
                if((control & 3) != 0)
                {
                    Single(Until(0, 100));
                    return;
                }
            }
            else if((control & 0x18) == 0)
            {
                Interrupt.Set(Clock.Hundredths < 50);
                Single(Until(0, 50));
                return;
            }
            else
            {
                Interrupt.Set(true);
            }
            StopSampling();
        }

        private readonly bool memory;
        private readonly string start;
        private bool twelve;
        private int sinceReading;
        private double convertedAt;
    }

    /// <summary>
    /// Cymbet CBC921 (CBC92141) clock with power manager (I2C 0x55), its clock and timers.
    /// <list type="bullet">
    /// <item>00 to 07: hundredths, seconds, minutes, hours, date, month, year (BCD) and weekday 0 to 6, as copies: 22 bit 0 copies the
    /// counters into them (23 bit 0 tells it is done), 22 bit 1 stops the counters and copies them back (23 bit 1), 0 there lets them run.
    /// Writing them needs 10 bit 0.</item>
    /// <item>Alarm at 08 to 0E; 18 bits 5 to 2 choose what has to match (yearly to 10 times a second). 0F flags, cleared by reading:
    /// alarm (bit 2), countdown (bit 3).</item>
    /// <item>Countdown: 18 bit 7 runs it, bit 6 reloads it from 1A, bits 1 and 0 its rate (256 Hz to once an hour); 22 bit 2 copies it to 19.</item>
    /// <item>1C: bit 6 12-hour mode, bit 5 the century 20xx. 1E and 1F: the temperature in 10 bits, read when 22 bit 7 goes to 1 (23 bit 7).</item>
    /// <item>The nPGD/nIRQ pin (Interrupt) by 11 bits 1 and 0: low for power good, high (square wave), nIRQ or nAIRQ; their length by 12 bits 6, 5.</item>
    /// </list>
    /// The temperature is taken as kelvin with one per step of the 10 bits; the data sheet is not clear about the scale. A copy takes 1/256
    /// to 2/256 s, a temperature reading 10 ms (not given). Not modelled: the power manager, the battery and its charger, the sleep state,
    /// the oscillators and their calibration, the second pin and the square waves.
    /// </summary>
    [Chip("CBC921", 0x55)]
    public class CBC921 : ClockChip
    {
        public CBC921(IMachine machine, string time = "") : base(machine, year => year % 4 == 0 && year != 2100, 0)
        {
            start = time;
            Clock.Tick = Ticked;
            Reset();
        }

        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override void PowerOn()
        {
            Registers[0x12] = 0xEC;
            Registers[0x13] = 0x0B;
            Registers[0x1B] = 0x09;
            Registers[0x1D] = 0x01;
            Registers[0x24] = 0x05;
            Clock.Set(start == "" ? new DateTime(2000, 1, 1) : DateTime.Parse(start, CultureInfo.InvariantCulture));
            Registers[0x1C] = (byte)(Clock.Year < 2100 ? 0x20 : 0);
            Restart();
            Copy();
            latchAt = loadAt = countAt = temperatureAt = double.MaxValue;
            countdown = 0;
            alarmEnd = timerEnd = double.MaxValue;
            alarmActive = timerActive = false;
            Plan();
        }

        protected override bool Stopped => (Registers[0x10] & 0x80) != 0 || (Registers[0x22] & 0x02) != 0;

        protected override void Changed()
        {
            Registers[0x1C] = (byte)(Registers[0x1C] & ~0x20 | (Clock.Year < 2100 ? 0x20 : 0));
            Plan();
        }

        protected override void Sample()
        {
            Catch();
            Plan();
        }

        protected override byte ReadRegister(int register)
        {
            Catch();
            var value = Registers[register];
            switch(register)
            {
            case 0x0F:
                Registers[0x0F] &= 0x80;
                Pins();
                break;
            case 0x23:
                Registers[0x23] &= 0x80;
                break;
            case 0x1D:
                value = (byte)(0x01 | (Registers[0x1C] & 0x80) >> 3 | (alarmActive || timerActive ? 0x04 : 0) | (Pin ? 0 : 0x02));
                break;
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            Catch();
            var writable = (Registers[0x10] & 1) != 0;
            switch(register)
            {
            case 0x00: case 0x01: case 0x02: case 0x03: case 0x04: case 0x05: case 0x06: case 0x07:
                if(writable)
                {
                    Registers[register] = value;
                }
                break;
            case 0x10:
                var stop = writable || (value & 1) != 0 ? value & 0x80 : Registers[0x10] & 0x80;
                var was = Stopped;
                Registers[0x10] = (byte)(stop | value & 0x03);
                if(was && !Stopped)
                {
                    Restart();
                }
                break;
            case 0x18:
                var reload = (value & 0x40) != 0 && (Registers[0x18] & 0x40) == 0 && countdown == 0;
                Registers[0x18] = value;
                if(reload)
                {
                    countdown = Registers[0x1A];
                }
                countAt = double.MaxValue;
                break;
            case 0x1B:
            case 0x24:
                if((Registers[0x10] & 2) != 0)
                {
                    Registers[register] = value;
                }
                break;
            case 0x1C:
                var century = writable ? value & 0x20 : Registers[0x1C] & 0x20;
                Registers[0x1C] = (byte)(value & 0xD0 | century);
                if(writable)
                {
                    Clock.Year = (century != 0 ? 2000 : 2100) + Clock.Year % 100;
                }
                break;
            case 0x22:
                Transfer(value);
                break;
            case 0x0F: case 0x19: case 0x1D: case 0x1E: case 0x1F: case 0x23:
                break;
            default:
                if(register <= 0x24)
                {
                    Registers[register] = value;
                }
                break;
            }
            Plan();
        }

        private void Transfer(byte value)
        {
            var before = Registers[0x22];
            var edge = Now + (2 - (Now * 256 - Math.Floor(Now * 256))) / 256;
            if((value & 0x80) != 0 && (before & 0x80) == 0)
            {
                Registers[0x23] &= 0x7F;
                temperatureAt = Now + 0.01;
            }
            if((value & 0x01) != 0)
            {
                Registers[0x23] &= 0xFE;
                latchAt = edge;
            }
            if((value & 0x04) != 0)
            {
                Registers[0x23] &= 0xFB;
                countAt = edge;
            }
            var stopped = Stopped;
            Registers[0x22] = (byte)(value & 0x82 | before & 0x05 | value & 0x05);
            if((value & 0x02) != 0 && (before & 0x02) == 0)
            {
                Registers[0x23] &= 0xFD;
                loadAt = Now + 1.0 / 256;
            }
            if(stopped && !Stopped)
            {
                Restart();
            }
        }

        /// <summary>Bring the clock, the countdown and the transfers up to now.</summary>
        private void Catch()
        {
            var now = Now;
            if(now >= loadAt)
            {
                loadAt = double.MaxValue;
                Load();
                Registers[0x23] |= 0x02;
            }
            Run();
            Count(now);
            if(now >= latchAt)
            {
                latchAt = double.MaxValue;
                Copy();
                Registers[0x22] &= 0xFE;
                Registers[0x23] |= 0x01;
            }
            if(now >= countAt)
            {
                countAt = double.MaxValue;
                Registers[0x19] = (byte)countdown;
                Registers[0x22] &= 0xFB;
                Registers[0x23] |= 0x04;
            }
            if(now >= temperatureAt)
            {
                temperatureAt = double.MaxValue;
                var kelvin = Clamp(Temperature + 273.15, 0, 1023);
                Registers[0x1E] = (byte)(kelvin >> 2);
                Registers[0x1F] = (byte)((kelvin & 3) << 6);
                Registers[0x23] |= 0x80;
            }
            if(now >= alarmEnd)
            {
                alarmEnd = double.MaxValue;
                alarmActive = false;
            }
            if(now >= timerEnd)
            {
                timerEnd = double.MaxValue;
                timerActive = false;
            }
            Pins();
        }

        /// <summary>The counters into the copies.</summary>
        private void Copy()
        {
            Registers[0x00] = (byte)Bcd(Clock.Hundredths);
            Registers[0x01] = (byte)Bcd(Clock.Seconds);
            Registers[0x02] = (byte)Bcd(Clock.Minutes);
            Registers[0x03] = Hour();
            Registers[0x04] = (byte)Bcd(Clock.Date);
            Registers[0x05] = (byte)Bcd(Clock.Month);
            Registers[0x06] = (byte)Bcd(Clock.Year % 100);
            Registers[0x07] = (byte)Clock.Weekday;
        }

        private void Load()
        {
            Clock.Hundredths = Math.Min(99, Binary(Registers[0x00]));
            Clock.Seconds = Math.Min(59, Binary(Registers[0x01] & 0x7F));
            Clock.Minutes = Math.Min(59, Binary(Registers[0x02] & 0x7F));
            var hours = Registers[0x03];
            Clock.Hours = Twelve ? Binary(hours & 0x1F) % 12 + ((hours & 0x20) != 0 ? 12 : 0) : Math.Min(23, Binary(hours & 0x3F));
            Clock.Date = Math.Max(1, Binary(Registers[0x04] & 0x3F));
            Clock.Month = Math.Max(1, Math.Min(12, Binary(Registers[0x05] & 0x1F)));
            Clock.Year = ((Registers[0x1C] & 0x20) != 0 ? 2000 : 2100) + Binary(Registers[0x06]);
            Clock.Weekday = Registers[0x07] & 7;
        }

        private byte Hour()
        {
            if(!Twelve)
            {
                return (byte)Bcd(Clock.Hours);
            }
            var hour = Clock.Hours % 12 == 0 ? 12 : Clock.Hours % 12;
            return (byte)((Clock.Hours >= 12 ? 0x20 : 0) | Bcd(hour));
        }

        private bool Twelve => (Registers[0x1C] & 0x40) != 0;

        /// <summary>After each hundredth: the alarm.</summary>
        private void Ticked()
        {
            var mode = Registers[0x18] >> 2 & 15;
            if(mode == 0 || mode > 8)
            {
                return;
            }
            var now = new[] { Bcd(Clock.Hundredths), Bcd(Clock.Seconds), Bcd(Clock.Minutes), Hour(), Bcd(Clock.Date), Bcd(Clock.Month), 0, Clock.Weekday };
            var masks = new[] { 0xFF, 0x7F, 0x7F, 0x3F, 0x3F, 0x1F, 0, 0x07 };
            var parts = Parts[mode];
            foreach(var part in parts)
            {
                var mask = mode == 8 ? 0x0F : masks[part];
                if(((now[part] ^ Registers[0x08 + part]) & mask) != 0)
                {
                    return;
                }
            }
            if((Registers[0x0F] & 0x04) != 0)
            {
                return;                                                 // the flag has to be read first
            }
            Registers[0x0F] |= 0x04;
            if((Registers[0x12] & 0x04) != 0)
            {
                alarmActive = true;
                alarmEnd = Pulse(Now);
            }
        }

        /// <summary>The countdown up to <paramref name="now"/>.</summary>
        private void Count(double now)
        {
            if((Registers[0x18] & 0x80) == 0)
            {
                countFrom = now;
                return;
            }
            var rate = Rates[Registers[0x18] & 3];
            var ticks = (long)Math.Floor((now - countFrom) * rate + 1e-9);
            if(ticks <= 0)
            {
                return;
            }
            countFrom += ticks / rate;
            for(; ticks > 0 && countdown > 0; ticks--)
            {
                if(--countdown != 0)
                {
                    continue;
                }
                if((Registers[0x12] & 0x08) != 0 && (Registers[0x0F] & 0x08) == 0)
                {
                    Registers[0x0F] |= 0x08;
                    timerActive = true;
                    timerEnd = Pulse(countFrom - (ticks - 1) / rate);
                }
                if((Registers[0x18] & 0x40) != 0 && Registers[0x1A] != 0)
                {
                    countdown = Registers[0x1A];
                    ticks %= (long)countdown * 64 + 1;                 // after a long silence only the last turns
                }
            }
        }

        /// <summary>The end of an interrupt signal that began at <paramref name="at"/>; until the flag is read with 12 bits 6, 5 at 0.</summary>
        private double Pulse(double at)
        {
            var length = (Registers[0x12] >> 5 & 3) switch { 1 => 1.0 / 256, 2 => 1.0 / 64, 3 => 0.25, _ => double.MaxValue };
            return length == double.MaxValue ? double.MaxValue : at + length;
        }

        private bool Pin
        {
            get
            {
                var control = Registers[0x11];
                var any = (Registers[0x12] & 0x8C) != 0;
                switch(control & 3)
                {
                case 0: return false;                                   // nPGOOD: the power is good
                case 1: return true;
                case 2: return any ? !(Active(0x04, alarmActive) || Active(0x08, timerActive)) : (control & 0x40) != 0;
                default: return (Registers[0x12] & 0x04) != 0 ? !Active(0x04, alarmActive) : (control & 0x40) != 0;
                }
            }
        }

        private bool Active(int flag, bool active) => (Registers[0x12] & 0x60) == 0 ? (Registers[0x0F] & flag) != 0 : active;

        private void Pins()
        {
            Interrupt.Set(Pin);
        }

        /// <summary>When something can change the pin next.</summary>
        private void Plan()
        {
            Pins();
            var next = Math.Min(alarmEnd, timerEnd) - Now;
            var mode = Registers[0x18] >> 2 & 15;
            if((Registers[0x12] & 0x04) != 0 && mode >= 1 && mode <= 8 && !Stopped)
            {
                next = Math.Min(next, mode == 8 ? Until(Registers[0x08] & 15, 10) : Until(Binary(Registers[0x08]), 100));
            }
            if((Registers[0x18] & 0x80) != 0 && countdown > 0)
            {
                var rate = Rates[Registers[0x18] & 3];
                next = Math.Min(next, countFrom + countdown / rate - Now + 1e-6);
            }
            if(next > 1e8)
            {
                StopSampling();
            }
            else
            {
                Single(Math.Max(1e-6, next));
            }
        }

        private readonly string start;
        private double latchAt, loadAt, countAt, temperatureAt, countFrom, alarmEnd, timerEnd;
        private int countdown;
        private bool alarmActive, timerActive;

        private static readonly double[] Rates = { 256, 1, 1.0 / 60, 1.0 / 3600 };
        private static readonly int[][] Parts =
        {
            new int[0], new[] { 5, 4, 3, 2, 1, 0 }, new[] { 4, 3, 2, 1, 0 }, new[] { 7, 3, 2, 1, 0 }, new[] { 3, 2, 1, 0 },
            new[] { 2, 1, 0 }, new[] { 1, 0 }, new[] { 0 }, new[] { 0 },
        };
    }
}
