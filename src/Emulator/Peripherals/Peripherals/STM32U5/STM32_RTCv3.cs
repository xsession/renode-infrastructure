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
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.STM32
{
    /// <summary>
    /// The RTC of the newer STM32 families (U5, L5, G4, WB, WL, H5; RM0456 §63): calendar TR/DR in BCD with the
    /// sub-second counter SSR (from PRER at the 32.768 kHz <see cref="ClockFrequency"/>), ICSR (INIT/INITF, RSF,
    /// INITS, WUTWF ready at once), the wake-up timer (WUTR, WUCKSEL: RTCCLK/16..2 or the 1 Hz ck_spre),
    /// alarms A and B (ALRMxR with masks, matched every calendar second; the calendar runs at ck_spre = RTCCLK / ((PREDIV_A + 1)(PREDIV_S + 1))), SR/MISR/SCR flags and the RTC interrupt
    /// (<c>IRQ</c>, the RTC global line; alarm and wake-up also on <c>AlarmIRQ</c>/<c>WakeupIRQ</c> for EXTI).
    /// The calendar runs from the virtual time; WPR, CALR, SHIFTR, the time stamp registers and the
    /// security/privilege configuration are kept.
    /// </summary>
    public class STM32_RTCv3 : BasicDoubleWordPeripheral, IKnownSize, IGPIOReceiver
    {
        public STM32_RTCv3(IMachine machine, long clockFrequency = 32768) : base(machine)
        {
            ClockFrequency = clockFrequency;
            IRQ = new GPIO();
            AlarmIRQ = new GPIO();
            WakeupIRQ = new GPIO();
            DefineRegisters();
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            weekdayOffset = 0;
            token++;
            wakeupToken++;
            calendar = new DateTime(2000, 1, 1);
            epoch = machine.ElapsedVirtualTime.TimeElapsed;
            initMode = false;
            Update();
            ScheduleSecond();
        }

        public long Size => 0x400;

        /// <summary>Input 0 is the RTC_TS pin: an edge of the TSEDGE polarity with TSE set latches the calendar into
        /// TSTR/TSDR/TSSSR and sets TSF (TSOVF when TSF was still set).</summary>
        public void OnGPIO(int number, bool value)
        {
            if(number != 0 || value == timestampLevel)
            {
                return;
            }
            timestampLevel = value;
            if(!timestampEnable.Value || value == timestampFallingEdge.Value)
            {
                return;
            }
            if((status.Value & 8) != 0)
            {
                status.Value |= 0x10;
            }
            timestampTime = TimeRegister();
            timestampDate = DateRegister() & 0xFFFF; // TSDR has no year
            timestampSubSecond = SubSeconds();
            status.Value |= 8;
            Update();
        }

        public long ClockFrequency { get; set; }

        public GPIO IRQ { get; }

        public GPIO AlarmIRQ { get; }

        public GPIO WakeupIRQ { get; }

        /// <summary>The current calendar time.</summary>
        public DateTime Now => initMode ? calendar
            : calendar + TimeSpan.FromSeconds((machine.ElapsedVirtualTime.TimeElapsed - epoch).TotalSeconds / SecondScale);

        // virtual seconds per calendar second: the ck_spre period (1 s with the usual prescalers)
        private double SecondScale => Math.Max(1e-6, PredivA * PredivS / (double)ClockFrequency);

        private long PredivS => (long)predivS.Value + 1;

        private long PredivA => (long)predivA.Value + 1;

        private static uint ToBcd(int v) => (uint)(((v / 10) << 4) | (v % 10));

        private static int FromBcd(uint v) => (int)(((v >> 4) & 0xF) * 10 + (v & 0xF));

        private int weekdayOffset;

        private void SetCalendar(DateTime t)
        {
            calendar = t;
            epoch = machine.ElapsedVirtualTime.TimeElapsed;
        }

        private uint TimeRegister()
        {
            var n = Now;
            var hours = n.Hour;
            var pm = false;
            if(format12h.Value)
            {
                pm = hours >= 12;
                hours = hours % 12 == 0 ? 12 : hours % 12;
            }
            return (pm ? 1u << 22 : 0) | ToBcd(hours) << 16 | ToBcd(n.Minute) << 8 | ToBcd(n.Second);
        }

        private static int IsoWeekday(DateTime t) => t.DayOfWeek == DayOfWeek.Sunday ? 7 : (int)t.DayOfWeek;

        // WDU as the software wrote it (the RTC counts it on without checking it against the date)
        private int Weekday(DateTime t) => ((IsoWeekday(t) - 1 + weekdayOffset) % 7 + 7) % 7 + 1;

        private uint DateRegister()
        {
            var n = Now;
            var weekday = Weekday(n);
            return ToBcd(n.Year % 100) << 16 | (uint)weekday << 13 | ToBcd(n.Month) << 8 | ToBcd(n.Day);
        }

        private uint SubSeconds()
        {
            var fraction = Now.TimeOfDay.TotalSeconds % 1;
            return (uint)(PredivS - 1 - (long)(fraction * PredivS)) & 0xFFFF;
        }

        private void WriteTime(uint value)
        {
            if(!initMode)
            {
                this.Log(LogLevel.Warning, "TR written outside initialization mode");
                return;
            }
            var hours = FromBcd((value >> 16) & 0x3F);
            if(format12h.Value)
            {
                hours = hours % 12 + ((value & (1u << 22)) != 0 ? 12 : 0);
            }
            var c = calendar;
            calendar = new DateTime(c.Year, c.Month, c.Day, Math.Min(hours, 23), Math.Min(FromBcd((value >> 8) & 0x7F), 59),
                Math.Min(FromBcd(value & 0x7F), 59));
        }

        private void WriteDate(uint value)
        {
            if(!initMode)
            {
                this.Log(LogLevel.Warning, "DR written outside initialization mode");
                return;
            }
            var year = 2000 + FromBcd((value >> 16) & 0xFF);
            var month = Math.Max(1, Math.Min(12, FromBcd((value >> 8) & 0x1F)));
            var day = Math.Max(1, Math.Min(DateTime.DaysInMonth(year, month), FromBcd(value & 0x3F)));
            var c = calendar;
            calendar = new DateTime(year, month, day, c.Hour, c.Minute, c.Second);
            var written = (int)((value >> 13) & 0x7);
            weekdayOffset = written == 0 ? 0 : written - IsoWeekday(calendar);
        }

        private bool AlarmMatches(uint alarm)
        {
            var n = Now;
            if((alarm & 0x80) == 0 && FromBcd(alarm & 0x7F) != n.Second)
            {
                return false;
            }
            if((alarm & 0x8000) == 0 && FromBcd((alarm >> 8) & 0x7F) != n.Minute)
            {
                return false;
            }
            if((alarm & 0x800000) == 0)
            {
                var hours = FromBcd((alarm >> 16) & 0x3F);
                if(format12h.Value)
                {
                    hours = hours % 12 + ((alarm & (1u << 22)) != 0 ? 12 : 0);
                }
                if(hours != n.Hour)
                {
                    return false;
                }
            }
            if((alarm & 0x80000000) == 0)
            {
                var value = FromBcd((alarm >> 24) & 0x3F);
                if((alarm & (1u << 30)) != 0)
                {
                    if((alarm >> 24 & 0xF) != Weekday(n))
                    {
                        return false;
                    }
                }
                else if(value != n.Day)
                {
                    return false;
                }
            }
            return true;
        }

        // the calendar is checked on every second boundary for the alarms
        private void ScheduleSecond()
        {
            var t = ++token;
            var fraction = Now.TimeOfDay.TotalSeconds % 1;
            machine.ScheduleAction(TimeInterval.FromSeconds(Math.Max(1e-6, (1 - fraction) * SecondScale)), _ =>
            {
                if(t != token)
                {
                    return;
                }
                if(!initMode)
                {
                    if(alarmAEnable.Value && AlarmMatches((uint)alarmA.Value))
                    {
                        status.Value |= 1;
                    }
                    if(alarmBEnable.Value && AlarmMatches((uint)alarmB.Value))
                    {
                        status.Value |= 2;
                    }
                    Update();
                }
                ScheduleSecond();
            });
        }

        private void ScheduleWakeup()
        {
            var t = ++wakeupToken;
            if(!wakeupEnable.Value)
            {
                return;
            }
            var sel = (int)wakeupClock.Value;
            double period;
            if(sel < 4)
            {
                period = (wakeupReload.Value + 1) * (double)(16 >> sel) / ClockFrequency;
            }
            else
            {
                // ck_spre = RTCCLK / ((PREDIV_A + 1) (PREDIV_S + 1)), 1 Hz with the usual prescalers
                period = (wakeupReload.Value + 1 + (sel >= 6 ? 0x10000UL : 0UL)) * (double)(PredivA * PredivS) / ClockFrequency;
            }
            machine.ScheduleAction(TimeInterval.FromSeconds(Math.Max(1e-6, period)), _ =>
            {
                if(t != wakeupToken)
                {
                    return;
                }
                status.Value |= 4;
                Update();
                ScheduleWakeup();
            });
        }

        private void Update()
        {
            var masked = status.Value & ((alarmAInterrupt.Value ? 1u : 0) | (alarmBInterrupt.Value ? 2u : 0)
                | (wakeupInterrupt.Value ? 4u : 0) | (timestampInterrupt.Value ? 8u : 0));
            IRQ.Set(masked != 0);
            AlarmIRQ.Set((masked & 3) != 0);
            WakeupIRQ.Set((masked & 4) != 0);
        }

        private void DefineRegisters()
        {
            Registers.Time.Define(this)
                .WithValueField(0, 23, valueProviderCallback: _ => TimeRegister(), writeCallback: (_, val) => WriteTime((uint)val), name: "TR")
                .WithReservedBits(23, 9);
            Registers.Date.Define(this, 0x2101)
                .WithValueField(0, 24, valueProviderCallback: _ => DateRegister(), writeCallback: (_, val) => WriteDate((uint)val), name: "DR")
                .WithReservedBits(24, 8);
            Registers.SubSecond.Define(this)
                .WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => SubSeconds(), name: "SS");
            Registers.InitializationControlStatus.Define(this, 0x7)
                .WithFlag(0, FieldMode.Read, valueProviderCallback: _ => true, name: "ALRAWF")
                .WithFlag(1, FieldMode.Read, valueProviderCallback: _ => true, name: "ALRBWF")
                .WithFlag(2, FieldMode.Read, valueProviderCallback: _ => true, name: "WUTWF")
                .WithFlag(3, FieldMode.Read, valueProviderCallback: _ => false, name: "SHPF")
                .WithFlag(4, FieldMode.Read, valueProviderCallback: _ => calendar.Year != 2000, name: "INITS")
                .WithFlag(5, FieldMode.Read | FieldMode.WriteZeroToClear, valueProviderCallback: _ => true, name: "RSF")
                .WithFlag(6, FieldMode.Read, valueProviderCallback: _ => initMode, name: "INITF")
                .WithFlag(7, writeCallback: (_, val) =>
                {
                    if(val && !initMode)
                    {
                        calendar = Now; // freeze
                        initMode = true;
                    }
                    else if(!val && initMode)
                    {
                        initMode = false;
                        SetCalendar(calendar);
                        ScheduleSecond();
                    }
                }, valueProviderCallback: _ => initMode, name: "INIT")
                .WithFlag(8, name: "BIN0")
                .WithFlag(9, name: "BIN1")
                .WithValueField(10, 3, name: "BCDU")
                .WithReservedBits(13, 3)
                .WithFlag(16, FieldMode.Read, valueProviderCallback: _ => false, name: "RECALPF")
                .WithReservedBits(17, 15);
            Registers.Prescaler.Define(this, 0x007F00FF)
                .WithValueField(0, 15, out predivS, name: "PREDIV_S")
                .WithReservedBits(15, 1)
                .WithValueField(16, 7, out predivA, name: "PREDIV_A")
                .WithReservedBits(23, 9);
            Registers.WakeupTimer.Define(this, 0xFFFF)
                .WithValueField(0, 16, out wakeupReload, name: "WUT")
                .WithValueField(16, 16, name: "WUTOCLR");
            Registers.Control.Define(this)
                .WithValueField(0, 3, out wakeupClock, name: "WUCKSEL")
                .WithFlag(3, out timestampFallingEdge, name: "TSEDGE")
                .WithFlag(4, name: "REFCKON")
                .WithFlag(5, name: "BYPSHAD")
                .WithFlag(6, out format12h, name: "FMT")
                .WithFlag(7, name: "SSRUIE")
                .WithFlag(8, out alarmAEnable, name: "ALRAE")
                .WithFlag(9, out alarmBEnable, name: "ALRBE")
                .WithFlag(10, out wakeupEnable, writeCallback: (_, __) => ScheduleWakeup(), name: "WUTE")
                .WithFlag(11, out timestampEnable, name: "TSE")
                .WithFlag(12, out alarmAInterrupt, name: "ALRAIE")
                .WithFlag(13, out alarmBInterrupt, name: "ALRBIE")
                .WithFlag(14, out wakeupInterrupt, name: "WUTIE")
                .WithFlag(15, out timestampInterrupt, name: "TSIE")
                .WithValueField(16, 16, name: "ADD1H/SUB1H/BKP/COSEL/POL/OSEL/COE/ITSE/TAMPTS/TAMPOE/ALRxFCLR/TAMPALRM")
                .WithWriteCallback((_, __) => Update());
            Registers.PrivilegeConfiguration.Define(this).WithValueField(0, 32, name: "PRIVCFGR");
            Registers.SecureConfiguration.Define(this).WithValueField(0, 32, name: "SECCFGR");
            Registers.WriteProtection.Define(this).WithValueField(0, 8, FieldMode.Write, name: "KEY").WithReservedBits(8, 24);
            Registers.Calibration.Define(this).WithValueField(0, 32, name: "CALR");
            Registers.Shift.Define(this).WithValueField(0, 32, FieldMode.Write, name: "SHIFTR");
            Registers.TimestampTime.Define(this).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => timestampTime, name: "TSTR");
            Registers.TimestampDate.Define(this).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => timestampDate, name: "TSDR");
            Registers.TimestampSubSecond.Define(this).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => timestampSubSecond, name: "TSSSR");
            Registers.AlarmA.Define(this).WithValueField(0, 32, out alarmA, name: "ALRMAR");
            Registers.AlarmASubSecond.Define(this).WithValueField(0, 32, name: "ALRMASSR");
            Registers.AlarmB.Define(this).WithValueField(0, 32, out alarmB, name: "ALRMBR");
            Registers.AlarmBSubSecond.Define(this).WithValueField(0, 32, name: "ALRMBSSR");
            Registers.Status.Define(this)
                .WithValueField(0, 7, out status, FieldMode.Read, name: "SR")
                .WithReservedBits(7, 25);
            Registers.MaskedInterruptStatus.Define(this)
                .WithValueField(0, 7, FieldMode.Read, valueProviderCallback: _ => status.Value & ((alarmAInterrupt.Value ? 1u : 0)
                    | (alarmBInterrupt.Value ? 2u : 0) | (wakeupInterrupt.Value ? 4u : 0) | (timestampInterrupt.Value ? 8u : 0)), name: "MISR")
                .WithReservedBits(7, 25);
            Registers.SecureMaskedInterruptStatus.Define(this).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => 0, name: "SMISR");
            Registers.StatusClear.Define(this)
                .WithValueField(0, 7, FieldMode.Write, writeCallback: (_, val) =>
                {
                    status.Value &= ~val;
                    Update();
                }, name: "SCR")
                .WithReservedBits(7, 25);
            Registers.AlarmABinary.Define(this).WithValueField(0, 32, name: "ALRABINR");
            Registers.AlarmBBinary.Define(this).WithValueField(0, 32, name: "ALRBBINR");
        }

        private uint timestampTime, timestampDate, timestampSubSecond;
        private bool timestampLevel;
        private IFlagRegisterField timestampEnable, timestampFallingEdge;
        private DateTime calendar;
        private TimeInterval epoch;
        private bool initMode;
        private int token;
        private int wakeupToken;
        private IValueRegisterField predivS, predivA, wakeupReload, wakeupClock, alarmA, alarmB, status;
        private IFlagRegisterField format12h, alarmAEnable, alarmBEnable, wakeupEnable, alarmAInterrupt, alarmBInterrupt,
            wakeupInterrupt, timestampInterrupt;

        private enum Registers
        {
            Time = 0x00,
            Date = 0x04,
            SubSecond = 0x08,
            InitializationControlStatus = 0x0C,
            Prescaler = 0x10,
            WakeupTimer = 0x14,
            Control = 0x18,
            PrivilegeConfiguration = 0x1C,
            SecureConfiguration = 0x20,
            WriteProtection = 0x24,
            Calibration = 0x28,
            Shift = 0x2C,
            TimestampTime = 0x30,
            TimestampDate = 0x34,
            TimestampSubSecond = 0x38,
            AlarmA = 0x40,
            AlarmASubSecond = 0x44,
            AlarmB = 0x48,
            AlarmBSubSecond = 0x4C,
            Status = 0x50,
            MaskedInterruptStatus = 0x54,
            SecureMaskedInterruptStatus = 0x58,
            StatusClear = 0x5C,
            AlarmABinary = 0x70,
            AlarmBBinary = 0x74,
        }
    }
}
