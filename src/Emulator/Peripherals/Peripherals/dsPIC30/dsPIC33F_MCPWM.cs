//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>
    /// dsPIC33F motor-control PWM (PWM1 at 0x01C0 with 3 output pairs, PWM2 at 0x05C0 with 1):
    /// PxTCON, PxTMR, PxTPER, PxSECMP, PWMxCON1, PWMxCON2, DTCON1/2, FLTACON, OVDCON, PxDCn.
    ///
    /// Time base at Fcy / PTCKPS (1/4/16/64): PTMOD 00 free-running (period PTPER + 1), 01 single-shot,
    /// 10/11 up/down (period 2 PTPER; 11 also interrupts at PTPER). The interrupt (IRQ) comes every
    /// PTOPS + 1 periods; it is computed lazily while disabled (like the timers). Duty PxDCn is in Tcy/2
    /// units: duty = PDC / (2 (PTPER + 1)) free-running, PDC / (4 PTPER) up/down. Outputs 0..5 =
    /// PWMxH1, L1, H2, L2, H3, L3 (pins: connect to the port's peripheral inputs): enabled pins (PENxH/L)
    /// follow the duty (high while duty > 0; L the complement in complementary mode, PMOD = 0),
    /// OVDCON overrides with POUT, fault A (GPIO input 0 low, FAENn) forces FAOV and raises FaultIRQ,
    /// latched (FLTAM = 0) until the pin returns high and software writes FLTACON, or cycle by cycle.
    /// The special event (SEVTCMP, SEVOPS + 1 postscale) triggers <c>adc</c> (SSRC = 011).
    /// <see cref="DutyCycle"/> and <see cref="Frequency"/> give the waveform; dead time is in
    /// <see cref="DeadTime"/> (not applied to the static pin levels).
    /// </summary>
    public class dsPIC33F_MCPWM : dsPIC30_Sfr, INumberedGPIOOutput, IGPIOReceiver
    {
        public dsPIC33F_MCPWM(IMachine machine, IdsPIC_System system = null, ulong frequency = 40000000, int pairs = 3,
            dsPIC30_InterruptController intc = null, int source = 57, dsPIC33F_ADC1 adc = null) : base(machine, pairs == 3 ? 0x1C : 0x18)
        {
            this.system = system;
            this.frequency = frequency;
            this.pairs = pairs;
            this.intc = intc;
            this.source = source;
            this.adc = adc;
            IRQ = new GPIO();
            FaultIRQ = new GPIO();
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 2 * pairs; i++)
            {
                c[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            timer = new LimitTimer(machine.ClockSource, 1000000, this, "pwm", limit: 0x10000, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            timer.LimitReached += OnPeriod;
            if(system != null)
            {
                system.ClockChanged += _ => Apply();
            }
            if(intc != null)
            {
                intc.RegisterLazySource(source, PollFlag, en => { irqEnabled = en; Apply(); });
            }
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }
        public GPIO IRQ { get; }
        public GPIO FaultIRQ { get; }

        /// <summary>Duty cycle 0..1 of pair <paramref name="pair"/> (1-based), 0 when off.</summary>
        public double DutyCycle(int pair)
        {
            if(!Bit(tcon, 15) || pair < 1 || pair > pairs)
            {
                return 0;
            }
            var span = UpDown ? 4.0 * Math.Max(1, (int)tper) : 2.0 * (tper + 1);
            return Math.Max(0, Math.Min(1, dc[pair - 1] / span));
        }

        /// <summary>PWM frequency in Hz.</summary>
        public double Frequency => Bit(tcon, 15) ? Tick / (UpDown ? 2.0 * Math.Max(1, (int)tper) : tper + 1.0) : 0;

        /// <summary>Dead time A in seconds.</summary>
        public double DeadTime => (dtcon1 & 0x3F) * (1 << (2 * ((dtcon1 >> 6) & 3))) / (double)Fcy;

        public override void Reset()
        {
            tcon = tper = secmp = con2 = dtcon1 = dtcon2 = ovdcon = 0;
            con1 = (ushort)(pairs == 3 ? 0x0077 : 0x0011);
            fltacon = 0;
            ovdcon = 0x3F00;
            Array.Clear(dc, 0, dc.Length);
            faulted = false;
            faultPin = true;
            matches = 0;
            Apply();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0)
            {
                return;
            }
            faultPin = value;
            if(!value && (fltacon & ((1 << pairs) - 1)) != 0)
            {
                if(!faulted)
                {
                    faulted = true;
                    FaultIRQ.Blink();
                }
            }
            else if(value && Bit(fltacon, 7))
            {
                faulted = false;          // cycle-by-cycle: clears with the pin
            }
            UpdateOutputs();
        }

        protected override ushort Read(long offset)
        {
            switch(offset)
            {
            case 0x00: return tcon;
            case 0x02:
                SyncTime(machine);
                return Counter();
            case 0x04: return tper;
            case 0x06: return secmp;
            case 0x08: return con1;
            case 0x0A: return con2;
            case 0x0C: return dtcon1;
            case 0x0E: return dtcon2;
            case 0x10: return fltacon;
            case 0x14: return ovdcon;
            default:
                if(offset >= 0x16 && offset < 0x16 + 2 * pairs)
                {
                    return dc[(offset - 0x16) / 2];
                }
                return 0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0x00: tcon = (ushort)(Merge(tcon, value, mask) & 0xA0FF); Apply(); break;
            case 0x02: timer.Value = (ulong)(Merge(0, value, mask) & 0x7FFF); break;
            case 0x04: tper = (ushort)(Merge(tper, value, mask) & 0x7FFF); Apply(); break;
            case 0x06: secmp = Merge(secmp, value, mask); break;
            case 0x08: con1 = (ushort)(Merge(con1, value, mask) & 0x0777); break;
            case 0x0A: con2 = (ushort)(Merge(con2, value, mask) & 0x0F07); break;
            case 0x0C: dtcon1 = Merge(dtcon1, value, mask); break;
            case 0x0E: dtcon2 = (ushort)(Merge(dtcon2, value, mask) & 0x3F); break;
            case 0x10:
                fltacon = (ushort)(Merge(fltacon, value, mask) & 0x3F87);
                if(faultPin)
                {
                    faulted = false;      // latched mode: cleared by software once the pin is high
                }
                break;
            case 0x14: ovdcon = (ushort)(Merge(ovdcon, value, mask) & 0x3F3F); break;
            default:
                if(offset >= 0x16 && offset < 0x16 + 2 * pairs)
                {
                    dc[(offset - 0x16) / 2] = Merge(dc[(offset - 0x16) / 2], value, mask);
                }
                break;
            }
            UpdateOutputs();
        }

        private bool UpDown => (tcon & 2) != 0;
        private ulong Fcy => system?.CpuFrequency ?? frequency;
        private double Tick => (double)Fcy / new[] { 1, 4, 16, 64 }[(tcon >> 2) & 3];
        private int Postscale => ((tcon >> 4) & 0xF) + 1;

        private ushort Counter()
        {
            var v = timer.Value;
            if(!UpDown)
            {
                return (ushort)(v & 0x7FFF);
            }
            return v <= tper ? (ushort)v : (ushort)(0x8000 | (2 * (ulong)tper - v));
        }

        private bool NeedEvents => irqEnabled || (adc != null && secmp != 0) || (tcon & 3) == 1;

        private void Apply()
        {
            var on = Bit(tcon, 15);
            timer.Enabled = false;
            timer.Frequency = (ulong)Math.Max(1, Tick);
            var period = UpDown ? 2UL * Math.Max(1UL, tper) : tper + 1UL;
            // events every period while someone needs them, otherwise one per many periods
            lap = NeedEvents ? 1UL : (ulong)Math.Max(1, Math.Min(1 << 20, Tick * 0.25 / period));
            timer.Limit = period * lap;
            if(timer.Value >= timer.Limit)
            {
                timer.Value = 0;
            }
            timer.Enabled = on;
            UpdateOutputs();
        }

        private void OnPeriod()
        {
            matches += lap;
            if((tcon & 3) == 1)
            {
                tcon &= 0x7FFF;           // single-shot: the time base stops
                timer.Enabled = false;
            }
            if(lap == 1)
            {
                if(matches % (ulong)Postscale == 0)
                {
                    IRQ.Blink();
                }
                if(adc != null && secmp != 0)
                {
                    sevCount++;
                    if(sevCount % (ulong)(((con2 >> 8) & 0xF) + 1) == 0)
                    {
                        adc.SpecialEventTrigger();
                    }
                }
            }
            if(faulted && Bit(fltacon, 7) && faultPin)
            {
                faulted = false;
                UpdateOutputs();
            }
        }

        private ulong lastPolled;

        private void PollFlag()
        {
            if(lap == 1)
            {
                lastPolled = matches / (ulong)Postscale;   // events are on: they set the flag themselves
                return;
            }
            SyncTime(machine);
            var now = (matches + timer.Value / Math.Max(1UL, timer.Limit / lap)) / (ulong)Postscale;
            if(now != lastPolled)
            {
                lastPolled = now;
                intc.SetFlag(source);
            }
        }

        private void UpdateOutputs()
        {
            for(var p = 0; p < pairs; p++)
            {
                var duty = DutyCycle(p + 1);
                var independent = Bit(con1, 8 + p);
                bool high = duty > 0, low = independent ? duty > 0 : duty < 1;
                if(!Bit(ovdcon, 8 + 2 * p + 1)) { high = Bit(ovdcon, 2 * p + 1); }
                if(!Bit(ovdcon, 8 + 2 * p)) { low = Bit(ovdcon, 2 * p); }
                if(faulted && Bit(fltacon, p))
                {
                    high = Bit(fltacon, 8 + 2 * p + 1);
                    low = Bit(fltacon, 8 + 2 * p);
                }
                Drive(2 * p, Bit(con1, 4 + p), high);
                Drive(2 * p + 1, Bit(con1, p), low);
            }
        }

        private void Drive(int output, bool enabled, bool level)
        {
            if(!enabled)
            {
                return;
            }
            if(Connections[output].IsSet != level)
            {
                Connections[output].Set(level);
            }
        }

        private ushort tcon, tper, secmp, con1, con2, dtcon1, dtcon2, fltacon, ovdcon;
        private readonly ushort[] dc = new ushort[3];
        private bool faulted, faultPin = true, irqEnabled;
        private ulong matches, lap = 1, sevCount;
        private readonly int pairs, source;
        private readonly ulong frequency;
        private readonly IdsPIC_System system;
        private readonly dsPIC30_InterruptController intc;
        private readonly dsPIC33F_ADC1 adc;
        private readonly LimitTimer timer;
    }
}
