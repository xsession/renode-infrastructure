//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.AVR;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.PIC
{
    /// <summary>Timer 0: 8 bits, 16 bits on the PIC18; counts instructions or edges of the T0CKI pin through a prescaler.</summary>
    public class PIC_Timer0 : IPeripheral
    {
        public PIC_Timer0(IMachine machine, PIC_DataSpace dataspace, string pin = "")
        {
            sfr = dataspace;
            low = sfr.Register("TMR0", "TMR0L");
            high = sfr.Register("TMR0H");
            onField = sfr.Field("T0CON.TMR0ON");
            eight = sfr.Field("T0CON.T08BIT");
            external = sfr.Field("T0CS", "TMR0CS");
            falling = sfr.Field("T0SE", "TMR0SE");
            noPrescaler = sfr.Field("PSA");
            prescaler = sfr.Field("T0CON.T0PS", "PS");
            flag = sfr.Field("TMR0IF", "T0IF");
            counter = new CycleCounter(sfr.Clock, "timer0", 256, () =>
            {
                if(flag.Exists)
                {
                    sfr.Raise(flag);
                }
                Overflowed?.Invoke();
            });
            low.Reading = () =>
            {
                var v = counter.Value;
                if(Wide)
                {
                    high.Value = (byte)(v >> 8);
                }
                return (byte)v;
            };
            low.Written = (o, v) =>
            {
                edges = 0;
                // the count starts two instructions later
                counter.Set(Wide ? (ulong)(high.Value << 8 | v) : v, external.IsSet ? 0UL : 8);
            };
            var control = prescaler.Register;
            control.Written += (o, v) => Configure();
            sfr.WasReset += OnReset;
            sfr.WithPin(pin, (port, bit) => port.PinChanged += (p, level) =>
            {
                if(p == bit && external.IsSet && On && level != falling.IsSet && ++edges >= Prescale)
                {
                    edges = 0;
                    counter.Count();
                }
            });
            OnReset();
        }

        public event Action Overflowed;

        public ulong Value => counter.Value;

        public void Reset()
        {
        }

        private void OnReset()
        {
            edges = 0;
            counter.Configure(false, 4);
            counter.Set(0);
            Configure();
        }

        private void Configure()
        {
            counter.Modulo = Wide ? 65536UL : 256;
            counter.Configure(On && !external.IsSet, 4 * Prescale);
        }

        private bool On => !onField.Exists || onField.IsSet;
        private bool Wide => high != null && !eight.IsSet;
        private ulong Prescale => noPrescaler.IsSet ? 1UL : 2UL << prescaler.Value;

        private readonly PIC_DataSpace sfr;
        private readonly PICRegister low, high;
        private readonly PICField onField, eight, external, falling, noPrescaler, prescaler, flag;
        private readonly CycleCounter counter;
        private ulong edges;
    }

    /// <summary>
    /// Timer 1 (also 3 and 5): 16 bits, counting instructions, the oscillator, edges of TxCKI, or the 32.768 kHz crystal (which
    /// goes on during SLEEP). The gate input works with TMRxGE; its toggle and single-pulse modes are not modelled.
    /// </summary>
    public class PIC_Timer1 : IPeripheral
    {
        public PIC_Timer1(IMachine machine, PIC_DataSpace dataspace, int number = 1, string pin = "", string gatePin = "", double crystal = 32768)
        {
            sfr = dataspace;
            var n = number.ToString();
            low = sfr.Register("TMR" + n + "L");
            high = sfr.Register("TMR" + n + "H");
            var control = sfr.Register("T" + n + "CON");
            on = sfr.Field("T" + n + "CON.TMR" + n + "ON");
            source = sfr.Field("T" + n + "CON.TMR" + n + "CS");
            oscillator = sfr.Field("T" + n + "CON.T" + n + "OSCEN", "T1CON.T1OSCEN", "T" + n + "CON.T" + n + "SOSCEN");
            prescaler = sfr.Field("T" + n + "CON.T" + n + "CKPS");
            wide = sfr.Field("T" + n + "CON.RD16");
            gated = sfr.Field("TMR" + n + "GE");
            gateHigh = sfr.Field("T" + n + "GPOL");
            flag = sfr.Field("TMR" + n + "IF");
            twoBits = sfr.Register("T" + n + "GCON") != null;
            Crystal = new CycleClock(machine, this, crystal, "crystal");
            Counter = new CycleCounter(sfr.Clock, "timer" + n, 65536, () =>
            {
                sfr.Raise(flag);
                Overflowed?.Invoke();
            });
            low.Reading = () =>
            {
                var v = Counter.Value;
                if(wide.IsSet)
                {
                    buffer = (byte)(v >> 8);
                }
                return (byte)v;
            };
            high.Reading = () => wide.IsSet ? buffer : (byte)(Counter.Value >> 8);
            low.Written = (o, v) =>
            {
                edges = 0;
                Counter.Set((wide.IsSet ? (ulong)buffer << 8 : Counter.Value & 0xFF00) | v);
            };
            high.Written = (o, v) =>
            {
                if(wide.IsSet)
                {
                    buffer = v;
                    return;
                }
                edges = 0;
                Counter.Set((ulong)v << 8 | (Counter.Value & 0xFF));
            };
            control.Written += (o, v) => Configure();
            if(gated.Exists)
            {
                gated.Register.Written += (o, v) => Configure();
            }
            if(oscillator.Exists)
            {
                oscillator.Register.Written += (o, v) => Configure();
            }
            sfr.WasReset += OnReset;
            sfr.WithPin(pin, (port, bit) => port.PinChanged += (p, level) =>
            {
                if(p == bit && level && on.IsSet && GateOpen && External && !oscillator.IsSet && ++edges >= Prescale)
                {
                    edges = 0;
                    Counter.Count();
                }
            });
            sfr.WithPin(gatePin, (port, bit) =>
            {
                gate = () => port.GetPinLevel(bit);
                port.PinChanged += (p, level) =>
                {
                    if(p == bit)
                    {
                        Configure();
                    }
                };
            });
            OnReset();
        }

        public CycleCounter Counter { get; }

        /// <summary>The 32.768 kHz crystal at T1OSI and T1OSO.</summary>
        public CycleClock Crystal { get; }

        public event Action Overflowed;

        public void Reset()
        {
        }

        private void OnReset()
        {
            edges = 0;
            buffer = 0;
            Counter.Configure(false, 4);
            Counter.Set(0);
            Configure();
        }

        private void Configure()
        {
            var crystalRuns = External && oscillator.IsSet;
            Counter.Clock = crystalRuns ? Crystal : sfr.Clock;
            var step = crystalRuns || (twoBits && source.Value == 1) ? 1UL : 4;
            Counter.Configure(on.IsSet && GateOpen && (!External || crystalRuns) && !(twoBits && source.Value == 3), step * Prescale);
        }

        private bool External => twoBits ? source.Value == 2 : source.IsSet;
        private bool GateOpen => !gated.IsSet || gate == null || gate() == gateHigh.IsSet;
        private ulong Prescale => 1UL << prescaler.Value;

        private readonly PIC_DataSpace sfr;
        private readonly PICRegister low, high;
        private readonly PICField on, source, oscillator, prescaler, wide, gated, gateHigh, flag;
        private readonly bool twoBits;
        private Func<bool> gate;
        private ulong edges;
        private byte buffer;
    }

    /// <summary>Timer 2 (also 4 and 6): 8 bits with a period register; the time base of the PWM.</summary>
    public class PIC_Timer2 : IPeripheral
    {
        public PIC_Timer2(IMachine machine, PIC_DataSpace dataspace, int number = 2, uint lastPrescale = 16)
        {
            sfr = dataspace;
            last = lastPrescale;
            var n = number.ToString();
            count = sfr.Register("TMR" + n);
            period = sfr.Register("PR" + n);
            on = sfr.Field("TMR" + n + "ON");
            prescaler = sfr.Field("T" + n + "CKPS");
            postscaler = sfr.Field("T" + n + "OUTPS", "TOUTPS");
            flag = sfr.Field("TMR" + n + "IF");
            Counter = new CycleCounter(sfr.Clock, "timer" + n, 256, OnPeriod) { Full = 256 };
            count.Reading = () => (byte)Counter.Value;
            count.Written = (o, v) =>
            {
                matches = 0;
                Counter.Set(v);
            };
            period.Written = (o, v) => Counter.Modulo = v + 1UL;
            on.Register.Written += (o, v) =>
            {
                matches = 0;
                Configure();
            };
            sfr.WasReset += OnReset;
            OnReset();
        }

        public CycleCounter Counter { get; }

        /// <summary>The counter went back to 0.</summary>
        public event Action PeriodStarted;

        /// <summary>Oscillator cycles in one count.</summary>
        public ulong CyclesPerCount => 4 * Prescale;

        public ulong Prescale => new ulong[] { 1, 4, 16, last }[prescaler.Value];

        public void Reset()
        {
        }

        private void OnReset()
        {
            matches = 0;
            Counter.Configure(false, 4);
            Counter.Modulo = period.Value + 1UL;
            Counter.Set(0);
            Configure();
        }

        private void Configure()
        {
            Counter.Configure(on.IsSet, CyclesPerCount);
        }

        private void OnPeriod()
        {
            if(++matches > postscaler.Value)
            {
                matches = 0;
                if(flag.Exists)
                {
                    sfr.Raise(flag);
                }
            }
            PeriodStarted?.Invoke();
        }

        private readonly PIC_DataSpace sfr;
        private readonly PICRegister count, period;
        private readonly PICField on, prescaler, postscaler, flag;
        private readonly ulong last;
        private int matches;
    }

    /// <summary>
    /// Capture/compare/PWM module (CCPx), or a PWM-only module (PWMxCON, PWMxDCH, PWMxDCL). PWM takes its period from Timer 2.
    /// Of the enhanced module's bridge modes only the single output is modelled.
    /// </summary>
    public class PIC_CCP : IPeripheral
    {
        /// <param name="pin">"C2", or with a pin selection bit "A2 CCP1SEL:A5".</param>
        public PIC_CCP(IMachine machine, PIC_DataSpace dataspace, PIC_Timer2 timer2, int number = 1, PIC_Timer1 timer1 = null, PIC_Timer1 timer3 = null, string pin = "")
        {
            sfr = dataspace;
            this.timer1 = timer1;
            this.timer2 = timer2;
            this.timer3 = timer3;
            var n = number.ToString();
            pwmOnly = sfr.Register("CCP" + n + "CON") == null;
            if(pwmOnly)
            {
                low = sfr.Register("PWM" + n + "DCL");
                high = sfr.Register("PWM" + n + "DCH");
                mode = sfr.Field("PWM" + n + "EN");
                enable = sfr.Field("PWM" + n + "OE");
                inverted = sfr.Field("PWM" + n + "POL");
                output = sfr.Field("PWM" + n + "OUT");
                fine = sfr.Field("PWM" + n + "DCL.PWM" + n + "DCL");
            }
            else
            {
                low = sfr.Register("CCPR" + n + "L");
                high = sfr.Register("CCPR" + n + "H");
                mode = sfr.Field("CCP" + n + "CON.CCP" + n + "M");
                fine = sfr.Field("CCP" + n + "CON.DC" + n + "B");
                fineHigh = sfr.Field("CCP" + n + "CON.CCP" + n + "X");
                fineLow = sfr.Field("CCP" + n + "CON.CCP" + n + "Y");
            }
            flag = sfr.Field("CCP" + n + "IF");
            number1 = number == 1;
            timerSelect = new[] { sfr.Field("T3CCP1"), sfr.Field("T3CCP2") };
            fall = sfr.Clock.NewAlarm("ccp" + n + "-pwm", () => SetOutput(false));
            compare = sfr.Clock.NewAlarm("ccp" + n + "-compare", OnCompare);
            mode.Register.Written += (o, v) => OnMode(o, v);
            if(!pwmOnly)
            {
                low.Written += (o, v) => ArmCompare();
                high.Written += (o, v) =>
                {
                    if(PWM)
                    {
                        high.Value = o;     // read only in PWM mode
                    }
                    ArmCompare();
                };
            }
            if(timer2 != null)
            {
                timer2.PeriodStarted += OnPeriod;
                timer2.Counter.Moved += () =>
                {
                    if(PWM && !timer2.Counter.Running)
                    {
                        fall.Cancel();
                    }
                };
            }
            foreach(var t in new[] { timer1, timer3 }.Where(t => t != null))
            {
                t.Counter.Moved += ArmCompare;
            }
            var pins = pin.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
            if(pins.Length > 0)
            {
                sfr.WithPin(pins[0], (p, b) => pinA = (p, b));
                sfr.WithPin(pins[0], (p, b) => p.PinChanged += (i, level) => OnPin(p, b, i, level));
            }
            if(pins.Length > 1)
            {
                var parts = pins[1].Split(':');
                alternate = sfr.Field(parts[0]);
                sfr.WithPin(parts[1], (p, b) => pinB = (p, b));
                sfr.WithPin(parts[1], (p, b) => p.PinChanged += (i, level) => OnPin(p, b, i, level));
                alternate.Register.Written += (o, v) =>
                {
                    Release();
                    Drive();
                };
            }
            sfr.WasReset += OnReset;
            OnReset();
        }

        /// <summary>The PWM output's duty cycle, 0 to 1.</summary>
        public double DutyCycle => PWM && timer2.Counter.Running ? Math.Min(1.0, Duty / (4.0 * timer2.Counter.Modulo)) : 0;

        /// <summary>The PWM frequency in Hz, 0 when off.</summary>
        public double Frequency => PWM && timer2.Counter.Running ? sfr.Clock.Frequency / (timer2.CyclesPerCount * timer2.Counter.Modulo) : 0;

        public void Reset()
        {
        }

        private void OnReset()
        {
            fall.Cancel();
            compare.Cancel();
            edges = 0;
            level = false;
            Release();
        }

        private void OnMode(byte o, byte v)
        {
            if(mode.In(o) == mode.Value && !pwmOnly)
            {
                return;
            }
            edges = 0;
            if(PWM)
            {
                if(!timer2.Counter.Running)
                {
                    level = false;
                }
                Drive();
            }
            else
            {
                fall.Cancel();
                var m = mode.Value;
                level = m == 9;                     // compare: clear on match starts high
                if(m == 2 || m == 8 || m == 9)
                {
                    Drive();
                }
                else
                {
                    Release();
                }
                ArmCompare();
            }
        }

        private void OnPeriod()
        {
            if(!PWM)
            {
                return;
            }
            if(!pwmOnly)
            {
                high.Value = low.Value;
            }
            var duty = Duty;
            if(duty == 0)
            {
                SetOutput(false);
                return;
            }
            SetOutput(true);
            if(duty < 4 * timer2.Counter.Modulo)
            {
                fall.In(duty * timer2.Prescale);
            }
            else
            {
                fall.Cancel();
            }
        }

        private void ArmCompare()
        {
            var m = mode.Value;
            var t = Timer;
            if(pwmOnly || t == null || (m != 2 && (m < 8 || m > 11)))
            {
                compare.Cancel();
                return;
            }
            // counts of an external clock or crystal come one by one
            if(t.Counter.Clock != sfr.Clock || !t.Counter.Running)
            {
                compare.Cancel();
                if(t.Counter.Value == Compare && t.Counter.Value != 0)
                {
                    OnCompare();
                }
                return;
            }
            compare.In(t.Counter.CyclesUntil(Compare).Value);
        }

        private void OnCompare()
        {
            sfr.Raise(flag);
            switch(mode.Value)
            {
            case 2: SetOutput(!level); break;
            case 8: SetOutput(true); break;
            case 9: SetOutput(false); break;
            case 11:                                // special event: the timer starts again at 0
                Timer.Counter.Set(0, Timer.Counter.Divider);
                SpecialEvent?.Invoke();
                return;
            }
            ArmCompare();
        }

        /// <summary>Starts an A/D conversion in the modules that do.</summary>
        public event Action SpecialEvent;

        private void OnPin(PIC_Port port, int bit, int i, bool rising)
        {
            var m = mode.Value;
            if(i != bit || pwmOnly || m < 4 || m > 7 || Timer == null || !ReferenceEquals(Selected.Item1, port) || Selected.Item2 != bit || rising == (m == 4))
            {
                return;
            }
            if(++edges < (m == 6 ? 4 : m == 7 ? 16 : 1))
            {
                return;
            }
            edges = 0;
            var v = Timer.Counter.Value;
            low.Value = (byte)v;
            high.Value = (byte)(v >> 8);
            sfr.Raise(flag);
        }

        private void SetOutput(bool value)
        {
            level = value;
            Drive();
        }

        private void Drive()
        {
            if(output != null)
            {
                output.Value = level != inverted.IsSet ? 1 : 0;
            }
            var (port, bit) = Selected;
            port?.SetOverride(bit, pwmOnly ? mode.IsSet && enable.IsSet : mode.Value != 0, level != (pwmOnly ? inverted.IsSet : mode.Value >= 14), this);
        }

        private void Release()
        {
            pinA.Item1?.SetOverride(pinA.Item2, false, false, this);
            pinB.Item1?.SetOverride(pinB.Item2, false, false, this);
        }

        private bool PWM => pwmOnly ? mode.IsSet : mode.Value >= 12;
        private ulong Duty => pwmOnly ? (ulong)(high.Value << 2 | fine.Value)
            : (ulong)(low.Value << 2 | (fine.Exists ? fine.Value : fineHigh.Value << 1 | fineLow.Value));
        private ulong Compare => (ulong)(high.Value << 8 | low.Value);
        private PIC_Timer1 Timer => timer3 != null && (timerSelect[1].IsSet || (timerSelect[0].IsSet && !number1)) ? timer3 : timer1;
        private (PIC_Port, int) Selected => alternate != null && alternate.IsSet ? pinB : pinA;

        private readonly PIC_DataSpace sfr;
        private readonly PIC_Timer1 timer1, timer3;
        private readonly PIC_Timer2 timer2;
        private readonly bool pwmOnly, number1;
        private readonly PICRegister low, high;
        private readonly PICField mode, enable, inverted, output, fine, fineHigh, fineLow, flag, alternate;
        private readonly PICField[] timerSelect;
        private readonly CycleClock.Alarm fall, compare;
        private (PIC_Port, int) pinA, pinB;
        private int edges;
        private bool level;
    }
}
