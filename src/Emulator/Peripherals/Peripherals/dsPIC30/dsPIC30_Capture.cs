//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>
    /// dsPIC30F output compare: OCxRS, OCxR, OCxCON (OC1 at 0x0180, 6 bytes apart). Time base
    /// Timer2 or Timer3 of <c>timer</c> (OCTSEL). Modes: 001/010 single compare (pin high/low),
    /// 011 toggle, 100 single pulse, 101 continuous pulses, 110/111 PWM (OCxR reloaded from
    /// OCxRS each period; 111 with the fault input: GPIO input 0 low = fault, OCFLT, pin low).
    /// The pin is output "Pin". In PWM mode edges are generated only with <c>pwmEdges</c>
    /// (high-frequency PWM would cost two events per period); otherwise Pin is high while the
    /// duty cycle is above zero, <see cref="DutyCycle"/> / <see cref="PwmFrequency"/> give the waveform
    /// and OCxRS reaches OCxR at the next period boundary, computed from the timer's count (no
    /// per-period events). OCSIDL stops the module in Idle.
    /// </summary>
    public class dsPIC30_OutputCompare : dsPIC30_Sfr, IGPIOReceiver
    {
        public dsPIC30_OutputCompare(IMachine machine, dsPIC30_TimerPair timer, bool pwmEdges = false, string name = "oc") : base(machine, 6)
        {
            this.timer = timer;
            this.pwmEdges = pwmEdges;
            IRQ = new GPIO();
            Pin = new GPIO();
            compare = new LimitTimer(machine.ClockSource, 1000000, this, name, limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            compare.LimitReached += OnCompare;
            timer.PeriodMatch += source => { if(source == TimerIndex) { OnPeriod(); } };
            timer.Configured += () => { if(Mode >= 1 && Mode <= 5) { SyncTime(machine); Plan(timer.Counter(TimerIndex)); } };
            Reset();
        }

        public GPIO IRQ { get; }
        public GPIO Pin { get; }

        /// <summary>PWM duty cycle 0..1 (OCxR over the period), 0 when not in PWM mode.</summary>
        public double DutyCycle
        {
            get
            {
                Sync();
                if(Mode < 6 || !timer.Running(TimerIndex) || faulted)
                {
                    return 0;
                }
                var period = timer.Period(TimerIndex) + 1.0;
                return Math.Min(1.0, ocr / period);
            }
        }

        /// <summary>PWM frequency in Hz (the time base's period rate).</summary>
        public double PwmFrequency => timer.TickFrequency(TimerIndex) / (timer.Period(TimerIndex) + 1.0);

        public override void Reset()
        {
            ocrs = ocr = con = 0;
            fired = false;
            latchPending = false;
            timer.RequireEvents(0, this, false);
            timer.RequireEvents(1, this, false);
            faulted = false;
            pending.Clear();
            compare.Enabled = false;
            SetPin(false);
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0 && Mode == 7 && !value)
            {
                faulted = true;
                con |= 0x10;
                SetPin(false);
                compare.Enabled = false;
                IRQ.Blink();
            }
        }

        protected override ushort Read(long offset)
        {
            Sync();
            switch(offset)
            {
            case 0: return ocrs;
            case 2: return ocr;
            case 4: return con;
            default: return 0;
            }
        }

        // PWM without edge events: OCxRS is copied to OCxR at the first period boundary after it was written
        private void Sync()
        {
            if(Mode >= 6 && !pwmEdges && latchPending)
            {
                SyncTime(machine);
            }
            if(Mode >= 6 && !pwmEdges && latchPending && timer.Matches(TimerIndex) != latchMatches && !faulted)
            {
                ocr = ocrs;
                latchPending = false;
            }
        }

        private void UpdateEvents()
        {
            var need = (Mode >= 1 && Mode <= 5) || (Mode >= 6 && pwmEdges);
            timer.RequireEvents(TimerIndex, this, need);
            timer.RequireEvents(1 - TimerIndex, this, false);
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0:
                Sync();
                ocrs = Merge(ocrs, value, mask);
                latchPending = true;
                latchMatches = timer.Matches(TimerIndex);
                break;
            case 2: ocr = Merge(ocr, value, mask); break;
            case 4:
            {
                var oldMode = Mode;
                con = (ushort)((Merge(con, value, mask) & 0x200F) | (con & 0x10));
                if(Mode != oldMode)
                {
                    fired = false;
                    faulted = false;
                    con &= unchecked((ushort)~0x10);
                    compare.Enabled = false;
                    pending.Clear();
                    switch(Mode)
                    {
                    case 1: case 4: case 5: SetPin(false); break;
                    case 2: SetPin(true); break;
                    case 0: SetPin(false); break;
                    }
                }
                UpdateEvents();
                break;
            }
            }
            if(Mode >= 1 && Mode <= 5)
            {
                SyncTime(machine);
                Plan(timer.Counter(TimerIndex));
            }
            else if(Mode >= 6 && !pwmEdges)
            {
                SetPin(DutyCycle > 0);
            }
        }

        private int Mode => con & 7;
        private int TimerIndex => (con & 8) != 0 ? 1 : 0;

        private void OnPeriod()
        {
            switch(Mode)
            {
            case 6:
            case 7:
                if(faulted)
                {
                    return;
                }
                ocr = ocrs;
                if(!pwmEdges)
                {
                    SetPin(DutyCycle > 0);
                    return;
                }
                pending.Clear();
                if(ocr == 0)
                {
                    SetPin(false);
                }
                else if(ocr > timer.Period(TimerIndex))
                {
                    SetPin(true);
                }
                else
                {
                    SetPin(true);
                    Schedule(0, ocr, () => SetPin(false), false);
                }
                break;
            case 3:
            case 5:
                Plan(0);
                break;
            case 1:
            case 2:
            case 4:
                if(!fired)
                {
                    Plan(0);
                }
                break;
            }
        }

        // Plan the compare events still ahead in the current period, the counter being at `now`.
        private void Plan(ulong now)
        {
            pending.Clear();
            compare.Enabled = false;
            switch(Mode)
            {
            case 1:
                if(!fired) { Schedule(now, ocr, () => { SetPin(true); fired = true; }, true); }
                break;
            case 2:
                if(!fired) { Schedule(now, ocr, () => { SetPin(false); fired = true; }, true); }
                break;
            case 3:
                Schedule(now, ocr, () => SetPin(!Pin.IsSet), true);
                break;
            case 4:
                if(!fired)
                {
                    Schedule(now, ocr, () => SetPin(true), false);
                    Schedule(now, ocrs, () => { SetPin(false); fired = true; }, true);
                }
                break;
            case 5:
                Schedule(now, ocr, () => SetPin(true), false);
                Schedule(now, ocrs, () => SetPin(false), true);
                break;
            }
            Arm(now);
        }

        private void Schedule(ulong now, ulong at, Action action, bool interrupt)
        {
            if(at < now || at > timer.Period(TimerIndex))
            {
                return;
            }
            pending.Add(new Tuple<ulong, Action, bool>(at, action, interrupt));
            pending.Sort((a, b) => a.Item1.CompareTo(b.Item1));
            if(pending.Count == 1 && Mode >= 6)
            {
                Arm(now);
            }
        }

        private void Arm(ulong now)
        {
            compare.Enabled = false;
            if(pending.Count == 0 || !timer.Running(TimerIndex))
            {
                return;                    // a stopped time base never reaches the compare
            }
            var ticks = pending[0].Item1 - now;
            if(ticks == 0)
            {
                Fire();
                return;
            }
            armedAt = pending[0].Item1;
            compare.Frequency = Math.Max(1UL, (ulong)Math.Round(timer.TickFrequency(TimerIndex)));
            compare.Limit = ticks;
            compare.Value = 0;
            compare.Enabled = true;
        }

        private void OnCompare()
        {
            Fire();
        }

        private void Fire()
        {
            if(pending.Count == 0)
            {
                return;
            }
            var e = pending[0];
            pending.RemoveAt(0);
            e.Item2();
            if(e.Item3)
            {
                IRQ.Blink();
            }
            Arm(e.Item1);
        }

        private void SetPin(bool value)
        {
            if(Pin.IsSet != value)
            {
                Pin.Set(value);
            }
        }

        private ushort ocrs, ocr, con;
        private bool fired, faulted, latchPending;
        private ulong latchMatches;
        private ulong armedAt;
        private readonly bool pwmEdges;
        private readonly List<Tuple<ulong, Action, bool>> pending = new List<Tuple<ulong, Action, bool>>();
        private readonly LimitTimer compare;
        private readonly dsPIC30_TimerPair timer;
    }

    /// <summary>
    /// dsPIC30F input capture: ICxBUF, ICxCON (IC1 at 0x0140, 4 bytes apart). GPIO input 0 is the
    /// ICx pin. ICM: 001 every edge, 010 falling, 011 rising, 100 every 4th rising, 101 every
    /// 16th rising, 111 interrupt on a rising edge only. The captured value is TMR2 (ICTMR = 1)
    /// or TMR3 of <c>timer</c>; 4-deep FIFO (ICBNE, ICOV); interrupt after ICI+1 captures.
    /// </summary>
    public class dsPIC30_InputCapture : dsPIC30_Sfr, IGPIOReceiver
    {
        public dsPIC30_InputCapture(IMachine machine, dsPIC30_TimerPair timer) : base(machine, 4)
        {
            this.timer = timer;
            IRQ = new GPIO();
            Reset();
        }

        public GPIO IRQ { get; }

        public override void Reset()
        {
            con = 0;
            fifo.Clear();
            level = false;
            prescale = 0;
            sinceInterrupt = 0;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0 || value == level)
            {
                return;
            }
            level = value;
            var rising = value;
            switch(con & 7)
            {
            case 1: Capture(); break;
            case 2: if(!rising) { Capture(); } break;
            case 3: if(rising) { Capture(); } break;
            case 4: if(rising && ++prescale >= 4) { prescale = 0; Capture(); } break;
            case 5: if(rising && ++prescale >= 16) { prescale = 0; Capture(); } break;
            case 7: if(rising) { IRQ.Blink(); } break;
            }
        }

        protected override ushort Read(long offset)
        {
            switch(offset)
            {
            case 0:
                if(fifo.Count == 0)
                {
                    return 0;
                }
                var v = fifo.Dequeue();
                return v;
            case 2:
                return (ushort)((con & ~0x18) | (fifo.Count > 0 ? 0x08 : 0) | (overflow ? 0x10 : 0));
            default:
                return 0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            if(offset == 2)
            {
                con = (ushort)(Merge(con, value, mask) & 0x20E7);
                if((con & 7) == 0)
                {
                    fifo.Clear();
                    overflow = false;
                    prescale = 0;
                    sinceInterrupt = 0;
                }
            }
        }

        private void Capture()
        {
            if(fifo.Count >= 4)
            {
                overflow = true;
                return;
            }
            var which = (con & 0x80) != 0 ? 0 : 1;
            SyncTime(machine);
            fifo.Enqueue((ushort)timer.Counter(which));
            if(++sinceInterrupt >= ((con >> 5) & 3) + 1)
            {
                sinceInterrupt = 0;
                IRQ.Blink();
            }
        }

        private ushort con;
        private bool level, overflow;
        private int prescale, sinceInterrupt;
        private readonly Queue<ushort> fifo = new Queue<ushort>();
        private readonly dsPIC30_TimerPair timer;
    }
}
