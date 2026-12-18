//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Common part of the three-phase motor drivers with six control inputs (DRV8301, DRV8323, DRV8316, TMC6300): a
    /// <see cref="BldcMotor"/> hangs on the stage (<see cref="IThreePhaseBridge"/>), the derived class turns its pins
    /// and registers into the high-side / low-side state of each phase (<see cref="ComputeGates"/>), and this class
    /// applies the protections that act on a FET (an over-current with a deglitch time: <see cref="OverCurrentLimit"/>,
    /// <see cref="OverCurrentDeglitch"/>), the current-sense outputs to an ADC, the event list and the views used by
    /// tests: <see cref="Gates"/> ("10 01 00": GH/GL of A, B, C), <see cref="PhaseStates"/> ("HLZ"),
    /// <see cref="Events"/>. Without a motor, <see cref="LoadCurrentA"/>/B/C set the phase currents (A, positive into
    /// the motor). Nothing in this class is taken from a particular data sheet: the derived classes say where their
    /// numbers come from.
    /// </summary>
    public abstract class ThreePhaseDriver : IGPIOReceiver, IThreePhaseBridge
    {
        protected ThreePhaseDriver(IMachine machine, BldcMotor motor, double supply, int pins)
        {
            this.machine = machine;
            this.motor = motor;
            supplyVolts = supply;
            pin = new bool[pins];
            pinDefaults = new bool[pins];
        }

        /// <summary>Attach the motor; call at the end of the derived constructor (after its Reset).</summary>
        protected void AttachMotor()
        {
            motor?.Attach(this);
        }

        public double Supply
        {
            get => supplyVolts;
            set
            {
                Sync();
                var old = supplyVolts;
                supplyVolts = value;
                OnSupplyChanged(old, value);
                Update();
            }
        }

        public double BusVoltage => supplyVolts;

        public double DieTemperature
        {
            get => temperature;
            set
            {
                Sync();
                temperature = value;
                OnTemperatureChanged();
                Update();
            }
        }

        public double LoadCurrentA { get => load[0]; set => SetLoad(0, value); }
        public double LoadCurrentB { get => load[1]; set => SetLoad(1, value); }
        public double LoadCurrentC { get => load[2]; set => SetLoad(2, value); }

        /// <summary>GH/GL (high side / low side on) of A, B, C as three pairs of digits, e.g. "10 01 00".</summary>
        public string Gates
        {
            get
            {
                Sync();
                return string.Join(" ", Enumerable.Range(0, 3).Select(k => (high[k] ? "1" : "0") + (low[k] ? "1" : "0")));
            }
        }

        /// <summary>"H", "L" or "Z" for phases A, B, C.</summary>
        public string PhaseStates
        {
            get
            {
                Sync();
                return new string(Enumerable.Range(0, 3).Select(k => high[k] ? 'H' : low[k] ? 'L' : 'Z').ToArray());
            }
        }

        public string Events => string.Join(",", events);

        public void ClearEvents()
        {
            events.Clear();
        }

        public double PhaseCurrentA => PhaseCurrent(0);
        public double PhaseCurrentB => PhaseCurrent(1);
        public double PhaseCurrentC => PhaseCurrent(2);

        public virtual void Reset()
        {
            for(var i = 0; i < pin.Length; i++)
            {
                pin[i] = pinDefaults[i];
            }
            for(var k = 0; k < 3; k++)
            {
                high[k] = low[k] = false;
                load[k] = current[k] = 0;
                overTimeHigh[k] = overTimeLow[k] = 0;
            }
            temperature = 25;
            events.Clear();
            foreach(var name in timerGeneration.Keys.ToList())
            {
                timerGeneration[name]++;        // pending timers lapse
            }
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= pin.Length)
            {
                return;
            }
            Sync();
            var old = pin[number];
            pin[number] = value;
            OnPin(number, value, old);
            Update();
        }

        public int PhaseDrive(int phase) => high[phase] ? 1 : low[phase] ? 0 : -1;

        public void OnPhaseCurrents(double ia, double ib, double ic, double dt)
        {
            current[0] = ia;
            current[1] = ib;
            current[2] = ic;
            if(CheckOverCurrent(dt))
            {
                Update();
            }
        }

        public void OnSynced()
        {
            PushSense();
        }

        /// <summary>Near an over-current trip point the motor integrates every microsecond, so the deglitch timer is
        /// followed closely.</summary>
        public double FineStep
        {
            get
            {
                for(var k = 0; k < 3; k++)
                {
                    if(high[k] && OverCurrentLimit(k, true) > 0 && current[k] > OverCurrentLimit(k, true) / 2)
                    {
                        return 1e-6;
                    }
                    if(low[k] && OverCurrentLimit(k, false) > 0 && -current[k] > OverCurrentLimit(k, false) / 2)
                    {
                        return 1e-6;
                    }
                }
                return 0;
            }
        }

        /// <summary>The pin levels while no MCU pin drives them (pull-ups / pull-downs of the chip or the board).</summary>
        protected void SetPinDefault(int number, bool level)
        {
            pinDefaults[number] = level;
            pin[number] = level;
        }

        /// <summary>The wanted state of the FETs from the pins and registers (protections not yet applied).</summary>
        protected abstract void ComputeGates(bool[] h, bool[] l);

        /// <summary>A pin changed (after Sync, before Update).</summary>
        protected virtual void OnPin(int number, bool value, bool old)
        {
        }

        protected virtual void OnSupplyChanged(double old, double now)
        {
        }

        protected virtual void OnTemperatureChanged()
        {
        }

        /// <summary>Current (A) above which a conducting FET of phase <paramref name="k"/> is over-current; 0 = no
        /// monitor.</summary>
        protected virtual double OverCurrentLimit(int k, bool highSide) => 0;

        protected virtual double OverCurrentDeglitch => 0;

        /// <summary>The FET has been over its limit for the deglitch time.</summary>
        protected virtual void OnOverCurrent(int k, bool highSide)
        {
        }

        /// <summary>Outputs (nFAULT, nOCTW, DIAG) from the state, after the gates were set.</summary>
        protected virtual void UpdateOutputs()
        {
        }

        /// <summary>The sense outputs to their ADC channels (the derived class knows its amplifiers).</summary>
        protected virtual void PushSense()
        {
        }

        /// <summary>The current through the low-side FET (or its diode) of phase k, positive from the phase to ground
        /// (that is, the phase current flowing out of the motor), 0 while the low side does not conduct.</summary>
        protected double LowSideCurrent(int k)
        {
            var i = current[k];
            var conducts = low[k] || (!high[k] && i > 0);       // FET on, or freewheeling through the low diode
            return conducts ? -i : 0;
        }

        protected void Update()
        {
            var h = new bool[3];
            var l = new bool[3];
            ComputeGates(h, l);
            var changed = false;
            for(var k = 0; k < 3; k++)
            {
                if(h[k] && l[k])
                {
                    h[k] = l[k] = false;        // never both: every driver here has shoot-through protection
                }
                changed |= high[k] != h[k] || low[k] != l[k];
                if(high[k] != h[k])
                {
                    overTimeHigh[k] = 0;
                }
                if(low[k] != l[k])
                {
                    overTimeLow[k] = 0;
                }
                high[k] = h[k];
                low[k] = l[k];
            }
            UpdateOutputs();
            PushSense();
            if(motor != null && changed)
            {
                motor.BridgeChanged();
            }
        }

        protected void Sync()
        {
            motor?.Sync();
        }

        protected double Now => PartTime.Now(machine);

        /// <summary>Run <paramref name="action"/> after <paramref name="seconds"/> unless the timer named
        /// <paramref name="name"/> is started again or cancelled first; the motor is synced before it runs and the
        /// stage updated after.</summary>
        protected void StartTimer(string name, double seconds, Action action)
        {
            timerGeneration.TryGetValue(name, out var g);
            g++;
            timerGeneration[name] = g;
            PartTime.After(machine, seconds, () =>
            {
                if(!timerGeneration.TryGetValue(name, out var now) || now != g)
                {
                    return;
                }
                Sync();
                action();
                Update();
            });
        }

        protected void CancelTimer(string name)
        {
            timerGeneration.TryGetValue(name, out var g);
            timerGeneration[name] = g + 1;
        }

        protected void Log(string e)
        {
            events.Add(e);
        }

        private double PhaseCurrent(int k)
        {
            Sync();
            return current[k];
        }

        private void SetLoad(int k, double amps)
        {
            Sync();
            load[k] = amps;
            if(motor == null)
            {
                current[k] = amps;
                CheckOverCurrent(0);
                Update();
            }
        }

        // true when a protection acted
        private bool CheckOverCurrent(double dt)
        {
            var acted = false;
            for(var k = 0; k < 3; k++)
            {
                var limitHigh = OverCurrentLimit(k, true);
                var limitLow = OverCurrentLimit(k, false);
                var overHigh = high[k] && limitHigh > 0 && current[k] > limitHigh;
                var overLow = low[k] && limitLow > 0 && -current[k] > limitLow;
                overTimeHigh[k] = overHigh ? overTimeHigh[k] + dt : 0;
                overTimeLow[k] = overLow ? overTimeLow[k] + dt : 0;
                if(overHigh && (motor == null || overTimeHigh[k] >= OverCurrentDeglitch * 0.999))
                {
                    overTimeHigh[k] = 0;
                    OnOverCurrent(k, true);
                    acted = true;
                }
                if(overLow && (motor == null || overTimeLow[k] >= OverCurrentDeglitch * 0.999))
                {
                    overTimeLow[k] = 0;
                    OnOverCurrent(k, false);
                    acted = true;
                }
            }
            return acted;
        }

        protected readonly IMachine machine;
        protected readonly BldcMotor motor;
        protected readonly bool[] pin;
        protected readonly bool[] high = new bool[3], low = new bool[3];
        protected readonly double[] current = new double[3];
        protected double supplyVolts, temperature = 25;

        private readonly bool[] pinDefaults;
        private readonly double[] load = new double[3], overTimeHigh = new double[3], overTimeLow = new double[3];
        private readonly List<string> events = new List<string>();
        private readonly Dictionary<string, int> timerGeneration = new Dictionary<string, int>();
    }
}
