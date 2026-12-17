//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Triple half-H-bridge for three-phase brushless motors: TI DRV8313 (<c>chip: "DRV8313"</c>, the default) or ST L6234
    /// (<c>chip: "L6234"</c>, the driver of the SimpleFOC Shield v2). GPIO inputs: 0..2 IN1..IN3, 3..5 EN1..EN3,
    /// 6 nSLEEP, 7 nRESET (DRV8313 only), 8 all three ENx at once (a board that ties them to one pin).
    /// <para>Bridge control, both chips (DRV8313 data sheet SLVSBA5D table 1; L6234 data sheet DocID1107 table 2):
    /// ENx low: OUTx high impedance; ENx high: OUTx follows INx (high = high-side FET on). INx and ENx have internal
    /// pull-downs on the DRV8313, so an unwired input is low.</para>
    /// <para>DRV8313 modes and faults (SLVSBA5D 7.3.5, 7.4.1, tables 2 and 3): nSLEEP low = sleep: outputs Hi-Z, all
    /// internal logic and faults reset; after nSLEEP rises the outputs stay off for about 1 ms (the data sheet's
    /// "approximately 1 ms"). nRESET low clears faults and disables the outputs; inputs are ignored meanwhile.
    /// The constructor's <c>nSleep</c>/<c>nReset</c> are the pin levels while no MCU pin drives them (a board's pull-up:
    /// true; the bare chip has pull-downs: false). nFAULT (<see cref="Fault"/>, open drain: high = released) is pulled low
    /// for: VM under-voltage (VM below <see cref="UvloVoltage"/>, 6.3 V typical rising; no hysteresis is given; all FETs
    /// off, internal logic reset, resumes and releases nFAULT above it); over-temperature (<see cref="DieTemperature"/>
    /// above 160 °C typical, resumes below 160 - 35 °C); over-current: a phase current above <see cref="OcpCurrent"/>
    /// (3 A, the data sheet's minimum; the trip point is 3 to 5 A) for longer than 5 µs (tOCP) disables that channel
    /// until nRESET or a VM cycle below UVLO. Sleep reset releases nFAULT except in UVLO.</para>
    /// <para>L6234: no sleep, reset, fault pin or over-current shutdown; thermal shutdown at 150 °C (minimum; the
    /// restart temperature is not given, 150 °C is used for both). Its supply range is 7 to 52 V; an under-voltage
    /// lockout is not described and not modelled.</para>
    /// <para>Not modelled: switching delays (100-500 ns) and dead time (DRV8313 90 ns, L6234 300 ns), the DRV8313's
    /// uncommitted comparator (nCOMPO) and V3P3 regulator, the analog current limit before tOCP, rDS(on) drops.</para>
    /// <para>Phase outputs: <see cref="PhaseStates"/> ("H", "L", "Z" per phase), <see cref="Duty1"/>..3 (fraction of
    /// the last 20 ms the output was high), <see cref="Voltage1"/>..3 (the mean terminal voltage over that window with
    /// Z counted as VM/2). A <see cref="BldcMotor"/> (constructor <c>motor</c>) is driven by the outputs.
    /// Inline current sense (a board option, e.g. the SimpleFOC Shield's INA240, 10 mΩ x 50 V/V): with <c>adc</c>
    /// and <c>senseChannelA</c>/<c>senseChannelB</c> the phase A/B motor currents are written to those ADC channels as
    /// <c>senseOffset</c> + <c>senseGain</c> (V/A) × current, phase B negated with <c>senseInvertB</c>, clamped to
    /// 0..<c>senseSupply</c>; updated whenever the motor model integrates (bridge changes and every millisecond).</para>
    /// </summary>
    public class TripleHalfBridge : IGPIOReceiver, IThreePhaseBridge
    {
        public TripleHalfBridge(IMachine machine, string chip = "DRV8313", BldcMotor motor = null, double supply = 12,
            bool nSleep = true, bool nReset = true, double ocpCurrent = 3.0,
            Antmicro.Renode.Peripherals.Parts.IAnalogInputs adc = null, int senseChannelA = -1, int senseChannelB = -1,
            double senseGain = 0.5, double senseOffset = 2.5, bool senseInvertB = false, double senseSupply = 5.0)
        {
            this.machine = machine;
            Chip = chip.ToUpperInvariant();
            if(Chip != "DRV8313" && Chip != "L6234")
            {
                throw new ConstructionException("TripleHalfBridge: chip is DRV8313 or L6234");
            }
            this.motor = motor;
            this.supply = supply;
            OcpCurrent = ocpCurrent;
            sleepDefault = nSleep;
            resetDefault = nReset;
            this.adc = adc;
            this.senseChannelA = senseChannelA;
            this.senseChannelB = senseChannelB;
            this.senseGain = senseGain;
            this.senseOffset = senseOffset;
            this.senseInvertB = senseInvertB;
            this.senseSupply = senseSupply;
            Fault = new GPIO();
            Reset();
            motor?.Attach(this);
        }

        public string Chip { get; }

        /// <summary>nFAULT (open drain): high = released (pulled up on the board), low = fault.</summary>
        public GPIO Fault { get; }

        /// <summary>VM in volts.</summary>
        public double Supply
        {
            get => supply;
            set
            {
                Sync();
                supply = value;
                Evaluate();
            }
        }

        public double UvloVoltage { get; set; } = 6.3;

        public double OcpCurrent { get; set; }

        public double DieTemperature
        {
            get => temperature;
            set
            {
                Sync();
                temperature = value;
                Evaluate();
            }
        }

        public double BusVoltage => supply;

        public bool Sleeping => IsDrv && !sleepPin;

        public bool UnderVoltage => IsDrv && supply < UvloVoltage;

        public bool OverTemperature => overTemperature;

        /// <summary>Active faults: "none" or a list of UVLO, TSD, OCP1..OCP3.</summary>
        public string Faults
        {
            get
            {
                var list = new List<string>();
                if(UnderVoltage)
                {
                    list.Add("UVLO");
                }
                if(overTemperature)
                {
                    list.Add("TSD");
                }
                for(var k = 0; k < 3; k++)
                {
                    if(ocp[k])
                    {
                        list.Add("OCP" + (k + 1));
                    }
                }
                return list.Count == 0 ? "none" : string.Join(",", list);
            }
        }

        /// <summary>"H", "L" or "Z" for OUT1, OUT2, OUT3, e.g. "HLZ".</summary>
        public string PhaseStates => new string(Enumerable.Range(0, 3).Select(k => "LHZ"[Drive(k) < 0 ? 2 : Drive(k)]).ToArray());

        public double Duty1 => DutyOf(0);
        public double Duty2 => DutyOf(1);
        public double Duty3 => DutyOf(2);
        public double Voltage1 => VoltageOf(0);
        public double Voltage2 => VoltageOf(1);
        public double Voltage3 => VoltageOf(2);

        /// <summary>What happened, in order: nFAULT=0/1, sleep, awake (outputs back after the wake time), reset (nRESET
        /// low), OCPn (channel n latched off), UVLO+/UVLO-, TSD+/TSD-. <see cref="ClearEvents"/> empties it.</summary>
        public string Events => string.Join(",", events);

        public void ClearEvents()
        {
            events.Clear();
        }

        public double SenseVoltageA { get; private set; }
        public double SenseVoltageB { get; private set; }

        public void Reset()
        {
            for(var k = 0; k < 3; k++)
            {
                input[k] = enable[k] = ocp[k] = false;
                overSince[k] = -1;
                highTime[k] = zTime[k] = 0;
                duty[k] = 0;
                volts[k] = 0;
            }
            sleepPin = sleepDefault;
            resetPin = resetDefault;
            waking = false;
            wakeGeneration++;
            overTemperature = false;
            windowStart = lastChange = PartTime.Now(machine);
            events.Clear();
            underVoltageSeen = faultShown = false;
            Evaluate();
        }

        /// <summary>Make channel <paramref name="channel"/> (1..3) see an over-current right now (a short), when it is on.</summary>
        public void ShortCircuit(int channel)
        {
            Sync();
            var k = channel - 1;
            if(IsDrv && Drive(k) >= 0)
            {
                ocp[k] = true;
                events.Add("OCP" + channel);
                Evaluate();
            }
        }

        public void OnGPIO(int number, bool value)
        {
            Sync();
            var now = PartTime.Now(machine);
            Account(now);
            switch(number)
            {
            case 0: case 1: case 2:
                input[number] = value;
                break;
            case 3: case 4: case 5:
                enable[number - 3] = value;
                break;
            case 6:
                if(value && !sleepPin)
                {
                    var g = ++wakeGeneration;
                    waking = true;
                    PartTime.After(machine, WakeTime, () =>
                    {
                        if(g != wakeGeneration)
                        {
                            return;
                        }
                        Sync();
                        Account(PartTime.Now(machine));
                        waking = false;
                        events.Add("awake");
                        Evaluate();
                        motor?.BridgeChanged();
                    });
                }
                if(!value && sleepPin && IsDrv)
                {
                    events.Add("sleep");
                }
                if(!value && IsDrv)
                {
                    ClearLogic();
                    wakeGeneration++;
                    waking = false;
                }
                sleepPin = value;
                break;
            case 7:
                if(!value && resetPin && IsDrv)
                {
                    events.Add("reset");
                }
                if(!value && IsDrv)
                {
                    ClearLogic();
                }
                resetPin = value;
                break;
            case 8:
                enable[0] = enable[1] = enable[2] = value;
                break;
            default:
                return;
            }
            Evaluate();
            motor?.BridgeChanged();
        }

        /// <summary>Near the over-current trip point the motor integrates every 2 µs, so nFAULT falls on time (tOCP 5 µs).</summary>
        public double FineStep
        {
            get
            {
                if(!IsDrv)
                {
                    return 0;
                }
                for(var k = 0; k < 3; k++)
                {
                    if(Drive(k) >= 0 && Math.Abs(lastCurrent[k]) > OcpCurrent / 2)
                    {
                        return 2e-6;
                    }
                }
                return 0;
            }
        }

        public int PhaseDrive(int phase) => Drive(phase);

        public void OnPhaseCurrents(double ia, double ib, double ic, double dt)
        {
            lastCurrent[0] = ia;
            lastCurrent[1] = ib;
            lastCurrent[2] = ic;
            if(!IsDrv)
            {
                return;
            }
            stepTime += dt;
            for(var k = 0; k < 3; k++)
            {
                if(Math.Abs(lastCurrent[k]) > OcpCurrent && Drive(k) >= 0)
                {
                    if(overSince[k] < 0)
                    {
                        overSince[k] = stepTime - dt;
                    }
                    if(stepTime - overSince[k] > OcpDeglitch && !ocp[k])
                    {
                        ocp[k] = true;
                        events.Add("OCP" + (k + 1));
                        Evaluate();
                    }
                }
                else
                {
                    overSince[k] = -1;
                }
            }
        }

        public void OnSynced()
        {
            if(adc == null)
            {
                return;
            }
            if(senseChannelA >= 0)
            {
                SenseVoltageA = Clamp(senseOffset + senseGain * lastCurrent[0]);
                adc.SetVoltage(senseChannelA, SenseVoltageA);
            }
            if(senseChannelB >= 0)
            {
                SenseVoltageB = Clamp(senseOffset + senseGain * (senseInvertB ? -lastCurrent[1] : lastCurrent[1]));
                adc.SetVoltage(senseChannelB, SenseVoltageB);
            }
        }

        private bool IsDrv => Chip == "DRV8313";

        private double Clamp(double v) => Math.Max(0, Math.Min(senseSupply, v));

        // 1 = high, 0 = low, -1 = high impedance
        private int Drive(int k)
        {
            if(IsDrv)
            {
                if(!sleepPin || !resetPin || supply < UvloVoltage || overTemperature || ocp[k] || waking)
                {
                    return -1;
                }
            }
            else if(overTemperature)
            {
                return -1;
            }
            return enable[k] ? (input[k] ? 1 : 0) : -1;
        }

        private void ClearLogic()
        {
            for(var k = 0; k < 3; k++)
            {
                ocp[k] = false;
                overSince[k] = -1;
            }
        }

        private void Evaluate()
        {
            if(supply < UvloVoltage && IsDrv)
            {
                ClearLogic();       // UVLO resets the internal logic (and so the over-current latch)
            }
            var uv = IsDrv && supply < UvloVoltage;
            if(uv != underVoltageSeen)
            {
                events.Add(uv ? "UVLO+" : "UVLO-");
                underVoltageSeen = uv;
            }
            var limit = IsDrv ? 160.0 : 150.0;
            var restart = IsDrv ? 125.0 : 150.0;
            if(temperature > limit && !overTemperature)
            {
                overTemperature = true;
                events.Add("TSD+");
            }
            else if(temperature < restart && overTemperature)
            {
                overTemperature = false;
                events.Add("TSD-");
            }
            bool fault;
            if(!IsDrv)
            {
                fault = false;
            }
            else if(supply < UvloVoltage)
            {
                fault = true;
            }
            else if(!sleepPin)
            {
                fault = false;
            }
            else
            {
                fault = overTemperature || ocp.Any(x => x);
            }
            if(fault != faultShown)
            {
                events.Add(fault ? "nFAULT=0" : "nFAULT=1");
                faultShown = fault;
            }
            Fault.Set(!fault);
        }

        private void Sync()
        {
            motor?.Sync();
        }

        // time-weighted output level and terminal voltage over a 20 ms window
        private void Account(double now)
        {
            var dt = now - lastChange;
            if(dt > 0)
            {
                for(var k = 0; k < 3; k++)
                {
                    var d = Drive(k);
                    if(d == 1)
                    {
                        highTime[k] += dt;
                    }
                    else if(d < 0)
                    {
                        zTime[k] += dt;
                    }
                }
                lastChange = now;
            }
            var span = now - windowStart;
            if(span >= Window)
            {
                for(var k = 0; k < 3; k++)
                {
                    duty[k] = highTime[k] / span;
                    volts[k] = (highTime[k] + zTime[k] / 2) / span * supply;
                    highTime[k] = zTime[k] = 0;
                }
                windowStart = now;
            }
        }

        private double DutyOf(int k)
        {
            Account(PartTime.Now(machine));
            return duty[k];
        }

        private double VoltageOf(int k)
        {
            Account(PartTime.Now(machine));
            return volts[k];
        }

        private const double WakeTime = 1e-3;
        private const double OcpDeglitch = 5e-6;
        private const double Window = 0.02;

        private readonly IMachine machine;
        private readonly BldcMotor motor;
        private readonly IAnalogInputs adc;
        private readonly int senseChannelA, senseChannelB;
        private readonly double senseGain, senseOffset, senseSupply;
        private readonly bool senseInvertB, sleepDefault, resetDefault;
        private readonly bool[] input = new bool[3], enable = new bool[3], ocp = new bool[3];
        private readonly double[] overSince = new double[3], highTime = new double[3], zTime = new double[3], duty = new double[3],
            volts = new double[3], lastCurrent = new double[3];
        private bool sleepPin, resetPin, overTemperature, waking;
        private int wakeGeneration;
        private bool underVoltageSeen, faultShown;
        private readonly List<string> events = new List<string>();
        private double supply, temperature = 25, windowStart, lastChange, stepTime;
    }
}
