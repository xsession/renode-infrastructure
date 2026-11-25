//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>One up-counting dsPIC timer: TMR counts at clock/prescale, resets after TMR == PR.</summary>
    internal class dsPIC30_TimerUnit
    {
        public dsPIC30_TimerUnit(IMachine machine, IPeripheral owner, string name, ulong frequency)
        {
            timer = new LimitTimer(machine.ClockSource, frequency, owner, name, limit: 0x10000, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            timer.LimitReached += () => PeriodMatch?.Invoke();
            this.frequency = frequency;
        }

        public event Action PeriodMatch;

        /// <summary>Apply control: on, prescale (1/8/64/256), counting clock, period.</summary>
        public void Configure(bool on, int prescale, ulong clock, ulong period, ulong range = 0x10000)
        {
            var value = Value;
            timer.Enabled = false;
            if(clock == 0)
            {
                clock = 1;
                on = false;
            }
            timer.Frequency = clock;
            timer.Divider = (ulong)prescale;
            timer.Limit = Math.Max(1, Math.Min(period + 1, range));
            timer.Value = value < timer.Limit ? value : 0;
            timer.Enabled = on;
            enabled = on;
        }

        public void Gate(bool counting)
        {
            timer.Enabled = enabled && counting;
        }

        public ulong Value
        {
            get => timer.Value;
            set => timer.Value = value < timer.Limit ? value : 0;
        }

        public bool Running => timer.Enabled;
        public ulong Limit => timer.Limit;
        /// <summary>Counting rate (ticks per second) after the prescaler.</summary>
        public double TickFrequency => (double)timer.Frequency / timer.Divider;

        public void Reset()
        {
            timer.Reset();
            timer.Frequency = frequency;
            timer.Limit = 0x10000;
            timer.Direction = Direction.Ascending;
            timer.Mode = WorkMode.Periodic;
            timer.EventEnabled = true;
            enabled = false;
        }

        private bool enabled;
        private readonly ulong frequency;
        private readonly LimitTimer timer;
    }

    /// <summary>
    /// dsPIC30F Timer1 (type A) at 0x0100: TMR1, PR1, T1CON. TCS selects the external/secondary
    /// oscillator clock (<c>externalFrequency</c>, e.g. a 32.768 kHz crystal); TGATE counts only
    /// while GPIO input 0 (T1CK) is high and sets the interrupt on its falling edge.
    /// </summary>
    public class dsPIC30_Timer1 : dsPIC30_Sfr, IGPIOReceiver
    {
        public dsPIC30_Timer1(IMachine machine, ulong frequency = 30000000, ulong externalFrequency = 32768) : base(machine, 6)
        {
            this.frequency = frequency;
            this.externalFrequency = externalFrequency;
            IRQ = new GPIO();
            unit = new dsPIC30_TimerUnit(machine, this, "timer1", frequency);
            unit.PeriodMatch += () => { if(!Bit(tcon, 6)) { IRQ.Blink(); } };
            Reset();
        }

        public GPIO IRQ { get; }

        public override void Reset()
        {
            unit.Reset();
            pr = 0xFFFF;
            tcon = 0;
            gate = false;
            Apply();
        }

        public void OnGPIO(int number, bool value)
        {
            var was = gate;
            gate = value;
            if(Bit(tcon, 6) && !Bit(tcon, 1))
            {
                unit.Gate(value);
                if(was && !value)
                {
                    IRQ.Blink();
                }
            }
        }

        protected override ushort Read(long offset)
        {
            switch(offset)
            {
            case 0: return (ushort)unit.Value;
            case 2: return pr;
            case 4: return tcon;
            default: return 0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0: unit.Value = Merge((ushort)unit.Value, value, mask); break;
            case 2: pr = Merge(pr, value, mask); Apply(); break;
            case 4: tcon = (ushort)(Merge(tcon, value, mask) & 0xA076); Apply(); break;
            }
        }

        private void Apply()
        {
            var clock = Bit(tcon, 1) ? externalFrequency : frequency;
            unit.Configure(Bit(tcon, 15), Prescale(tcon), clock, pr);
            if(Bit(tcon, 6) && !Bit(tcon, 1))
            {
                unit.Gate(gate);
            }
        }

        internal static int Prescale(ushort tcon) => new[] { 1, 8, 64, 256 }[(tcon >> 4) & 3];

        private ushort pr, tcon;
        private bool gate;
        private readonly ulong frequency, externalFrequency;
        private readonly dsPIC30_TimerUnit unit;
    }

    /// <summary>
    /// dsPIC30F timer pair (type B + type C): Timer2/Timer3 at 0x0106 or Timer4/Timer5 at 0x0114.
    /// Layout: TMRx, TMRyHLD, TMRy, PRx, PRy, TxCON, TyCON. TxCON.T32 joins them into a 32-bit
    /// timer (PRy:PRx, interrupt from the type C timer, TMRyHLD latched on reading TMRx).
    /// IRQ outputs: 0 = Timer2/4, 1 = Timer3/5. GPIO inputs 0/1: gate/external clock pins
    /// (TGATE counts while high, interrupt on the falling edge).
    /// Output compare, input capture and the ADC use <see cref="PeriodMatch"/> and <see cref="Counter"/>.
    /// </summary>
    public class dsPIC30_TimerPair : dsPIC30_Sfr, INumberedGPIOOutput, IGPIOReceiver
    {
        public dsPIC30_TimerPair(IMachine machine, ulong frequency = 30000000, ulong externalFrequency = 0, string name = "timer2") : base(machine, 0x0E)
        {
            this.frequency = frequency;
            this.externalFrequency = externalFrequency;
            Connections = new System.Collections.ObjectModel.ReadOnlyDictionary<int, IGPIO>(
                new System.Collections.Generic.Dictionary<int, IGPIO> { { 0, new GPIO() }, { 1, new GPIO() } });
            units = new[] { new dsPIC30_TimerUnit(machine, this, name + "a", frequency), new dsPIC30_TimerUnit(machine, this, name + "b", frequency) };
            units[0].PeriodMatch += () => Match(0);
            units[1].PeriodMatch += () => Match(1);
            Reset();
        }

        public System.Collections.Generic.IReadOnlyDictionary<int, IGPIO> Connections { get; }

        /// <summary>Timer 0 (type B: Timer2/4) or 1 (type C: Timer3/5) reached its period and reset. In 32-bit mode only 1 fires.</summary>
        public event Action<int> PeriodMatch;

        public bool Is32Bit => Bit(tcon[0], 3);

        /// <summary>Current count of timer 0 or 1 (in 32-bit mode both read the 32-bit counter).</summary>
        public ulong Counter(int which) => units[Is32Bit ? 0 : which].Value;

        public double TickFrequency(int which) => units[Is32Bit ? 0 : which].TickFrequency;

        public ulong Period(int which) => Is32Bit ? ((ulong)pr[1] << 16 | pr[0]) : pr[which];

        public bool Running(int which) => units[Is32Bit ? 0 : which].Running;

        public override void Reset()
        {
            units[0].Reset();
            units[1].Reset();
            pr[0] = pr[1] = 0xFFFF;
            tcon[0] = tcon[1] = 0;
            hld = 0;
            gate[0] = gate[1] = false;
            Apply();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number > 1)
            {
                return;
            }
            var was = gate[number];
            gate[number] = value;
            var which = Is32Bit ? 0 : number;
            if(Is32Bit && number == 1)
            {
                return;
            }
            if(Bit(tcon[which], 6) && !Bit(tcon[which], 1))
            {
                units[which].Gate(value);
                if(was && !value)
                {
                    Connections[Is32Bit ? 1 : which].Blink();
                }
            }
        }

        protected override ushort Read(long offset)
        {
            switch(offset)
            {
            case 0x0:
                if(Is32Bit)
                {
                    var v = units[0].Value;
                    hld = (ushort)(v >> 16);
                    return (ushort)v;
                }
                return (ushort)units[0].Value;
            case 0x2: return hld;
            case 0x4: return Is32Bit ? hld : (ushort)units[1].Value;
            case 0x6: return pr[0];
            case 0x8: return pr[1];
            case 0xA: return tcon[0];
            case 0xC: return tcon[1];
            default: return 0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0x0:
                if(Is32Bit)
                {
                    units[0].Value = ((ulong)hld << 16) | Merge(0, value, mask);
                }
                else
                {
                    units[0].Value = Merge((ushort)units[0].Value, value, mask);
                }
                break;
            case 0x2: hld = Merge(hld, value, mask); break;
            case 0x4: if(!Is32Bit) { units[1].Value = Merge((ushort)units[1].Value, value, mask); } break;
            case 0x6: pr[0] = Merge(pr[0], value, mask); Apply(); break;
            case 0x8: pr[1] = Merge(pr[1], value, mask); Apply(); break;
            case 0xA: tcon[0] = (ushort)(Merge(tcon[0], value, mask) & 0xA07A); Apply(); break;
            case 0xC: tcon[1] = (ushort)(Merge(tcon[1], value, mask) & 0xA072); Apply(); break;
            }
        }

        private void Match(int which)
        {
            var source = Is32Bit ? 1 : which;
            if(!Bit(tcon[which], 6))
            {
                Connections[source].Blink();
            }
            PeriodMatch?.Invoke(source);
        }

        private void Apply()
        {
            if(Is32Bit)
            {
                var clock = Bit(tcon[0], 1) ? externalFrequency : frequency;
                units[0].Configure(Bit(tcon[0], 15), dsPIC30_Timer1.Prescale(tcon[0]), clock, Period(0), 0x100000000UL);
                units[1].Configure(false, 1, frequency, 0xFFFF);
            }
            else
            {
                for(var i = 0; i < 2; i++)
                {
                    var clock = Bit(tcon[i], 1) ? externalFrequency : frequency;
                    units[i].Configure(Bit(tcon[i], 15), dsPIC30_Timer1.Prescale(tcon[i]), clock, pr[i]);
                }
            }
            for(var i = 0; i < 2; i++)
            {
                if(Bit(tcon[i], 6) && !Bit(tcon[i], 1))
                {
                    units[i].Gate(gate[i]);
                }
            }
        }

        private ushort hld;
        private readonly ushort[] pr = new ushort[2];
        private readonly ushort[] tcon = new ushort[2];
        private readonly bool[] gate = new bool[2];
        private readonly ulong frequency, externalFrequency;
        private readonly dsPIC30_TimerUnit[] units;
    }
}
