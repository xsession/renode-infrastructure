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
    /// TI DRV8302 three-phase gate driver with two current-shunt amplifiers and a buck regulator, configured by pins
    /// (data sheet SLES267C). GPIO inputs: 0 INH_A, 1 INL_A, 2 INH_B, 3 INL_B, 4 INH_C, 5 INL_C, 6 EN_GATE, 7 M_PWM,
    /// 8 M_OC, 9 GAIN, 10 DC_CAL, 11 OC_ADJ driven by a pin (high = <c>ocAdjHigh</c> volts, 5 V by default: protection
    /// off; low = 0 V: any current trips; the SimpleFOC examples drive it high). Constructor arguments <c>enGate</c>, <c>mPwm</c>, <c>mOc</c>, <c>gain</c>,
    /// <c>dcCal</c> are those pins' levels while no MCU pin drives them (the chip has 100 kΩ pull-downs on EN_GATE,
    /// M_PWM, M_OC, DC_CAL and the INx pins; GAIN's default is not given, taken as low).
    /// <para>Gate outputs (<see cref="GH_A"/>, <see cref="GL_A"/>, ... ; high = FET on) per tables 1 and 2: 6-PWM mode
    /// (M_PWM low): GH = INH, GL = INL, both inputs high = both off; 3-PWM mode (M_PWM high): GH = INH, GL = not INH, INL
    /// ignored. The dead time (50-500 ns by DTC, a minimum inserted between GH and GL) is not modelled.</para>
    /// <para>EN_GATE (7.4.1): low = gates low (MOSFETs Hi-Z) and amplifiers off. A low pulse shorter than 10 µs is a quick
    /// reset (latched faults cleared, ready at once); one longer than 20 µs a full reset, after which the driver is
    /// ready 5 ms (tpd,R_GATE-OP typical) after EN_GATE rises; a pulse of 10 to 20 µs makes the device unresponsive
    /// until a power cycle (PVDD below its under-voltage limit), as the data sheet warns (<see cref="Unresponsive"/>).
    /// nFAULT is released when the gate driver is ready (7.3.4.6), so it is low while EN_GATE is low and during the
    /// start-up.</para>
    /// <para>Protection (7.3.4, table 5): PVDD below 6 V or GVDD below 8 V: gates low, nFAULT low, not latched. GVDD above
    /// 16 V: latched, only a full EN_GATE reset (&gt; 20 µs) clears it. Temperature (<see cref="DieTemperature"/>): above
    /// 130 °C over-temperature warning on nOCTW (cleared below 115 °C); above 150 °C latched shut-down, nFAULT and nOCTW low,
    /// cleared by an EN_GATE reset once below 130 °C. Over-current from VDS sensing: a conducting FET with
    /// |I|·<c>rdsOn</c> above the OC_ADJ voltage (<see cref="OcAdjVoltage"/>; at or above DVDD = 3.3 V the protection is off).
    /// M_OC low (cycle-by-cycle): that FET is switched off until the next PWM cycle (the next edge of the half-bridge's
    /// inputs) and nOCTW is low for 64 µs or until that edge. M_OC high (latch): both FETs of the half-bridge off,
    /// nFAULT latched until an EN_GATE reset.</para>
    /// <para>Shunt amplifiers (7.3.2): SO = VREF/2 - G·(SN - SP), G = 10 V/V (GAIN low) or 40 V/V (GAIN high); DC_CAL high
    /// shorts the inputs (SO = VREF/2). Shunts (<c>shunt</c> Ω) are taken in the low-side legs of the phases
    /// <c>sense1Phase</c>/<c>sense2Phase</c> (default A and B; the data sheet leaves the placement to the board), so a
    /// shunt carries the phase current while that leg's low side conducts (its FET on, or both off with the current
    /// freewheeling through the low diode) and nothing otherwise; SO = VREF/2 + G·shunt·i_phase then. SO is clamped to
    /// 0..<c>soMax</c> (the amplifier's swing is not stated; 6 V). With EN_GATE low the amplifiers are off; the output
    /// level then is not stated and is shown as 0 V. SO1/SO2 go to <c>adc</c> channels <c>so1Channel</c>/<c>so2Channel</c>.
    /// Without a motor, <see cref="LoadCurrentA"/>/B/C set the phase currents (A, positive into the load).</para>
    /// <para>Buck (7.3.3): only its output voltage (<c>buckVoltage</c>, set by the board's divider) and PWRGD (open drain,
    /// <see cref="PowerGood"/>): low when the output is out of regulation; the output follows PVDD below the set voltage
    /// (dropout not modelled), and PVDD below 3.5 V turns it off.</para>
    /// <para>A <see cref="BldcMotor"/> (constructor <c>motor</c>) is driven from the gates: GH on = PVDD, GL on = ground.</para>
    /// </summary>
    public class DRV8302 : IGPIOReceiver, IThreePhaseBridge
    {
        public DRV8302(IMachine machine, BldcMotor motor = null, double pvdd = 24, IAnalogInputs adc = null, int so1Channel = -1,
            int so2Channel = -1, double vref = 3.3, double shunt = 0.002, double rdsOn = 0.005, double ocAdj = 3.3,
            double buckVoltage = 5.0, int sense1Phase = 0, int sense2Phase = 1, double soMax = 6.0,
            bool enGate = false, bool mPwm = false, bool mOc = false, bool gain = false, bool dcCal = false, double ocAdjHigh = 5.0)
        {
            this.ocAdjHigh = ocAdjHigh;
            this.machine = machine;
            this.motor = motor;
            this.adc = adc;
            this.so1Channel = so1Channel;
            this.so2Channel = so2Channel;
            Vref = vref;
            Shunt = shunt;
            RdsOn = rdsOn;
            ocAdjDefault = ocAdj;
            BuckVoltage = buckVoltage;
            sensePhase[0] = sense1Phase;
            sensePhase[1] = sense2Phase;
            this.soMax = soMax;
            defaults = new[] { enGate, mPwm, mOc, gain, dcCal };
            pvddVolts = pvdd;
            GH_A = new GPIO(); GL_A = new GPIO(); GH_B = new GPIO(); GL_B = new GPIO(); GH_C = new GPIO(); GL_C = new GPIO();
            Fault = new GPIO();
            OverCurrentWarning = new GPIO();
            PowerGood = new GPIO();
            gates = new[] { GH_A, GL_A, GH_B, GL_B, GH_C, GL_C };
            Reset();
            motor?.Attach(this);
        }

        public GPIO GH_A { get; }
        public GPIO GL_A { get; }
        public GPIO GH_B { get; }
        public GPIO GL_B { get; }
        public GPIO GH_C { get; }
        public GPIO GL_C { get; }

        /// <summary>nFAULT, open drain: high = released.</summary>
        public GPIO Fault { get; }

        /// <summary>nOCTW, open drain: high = released.</summary>
        public GPIO OverCurrentWarning { get; }

        /// <summary>PWRGD of the buck, open drain: high = released (in regulation).</summary>
        public GPIO PowerGood { get; }

        public double Vref { get; set; }
        public double Shunt { get; set; }
        public double RdsOn { get; set; }
        public double BuckVoltage { get; set; }

        public double Pvdd
        {
            get => pvddVolts;
            set
            {
                Sync();
                if(value < PvddUv)
                {
                    Unresponsive = false;        // a power cycle
                }
                pvddVolts = value;
                Update();
            }
        }

        public double BusVoltage => pvddVolts;

        public double GvddVoltage
        {
            get => gvdd;
            set
            {
                Sync();
                gvdd = value;
                if(gvdd > GvddOv && Ready)
                {
                    gvddOvLatched = true;
                    Log("GVDD-OV");
                }
                Update();
            }
        }

        public double OcAdjVoltage
        {
            get => ocAdjVoltage;
            set
            {
                Sync();
                ocAdjVoltage = value;
                CheckOverCurrent();
                Update();
            }
        }

        public double DieTemperature
        {
            get => temperature;
            set
            {
                Sync();
                temperature = value;
                if(temperature > OtsdSet && !otsdLatched)
                {
                    otsdLatched = true;
                    Log("OTSD");
                }
                if(temperature > OtwSet)
                {
                    otw = true;
                }
                else if(temperature < OtwClear)
                {
                    otw = false;
                }
                Update();
            }
        }

        public double LoadCurrentA { get => load[0]; set => SetLoad(0, value); }
        public double LoadCurrentB { get => load[1]; set => SetLoad(1, value); }
        public double LoadCurrentC { get => load[2]; set => SetLoad(2, value); }

        public bool Unresponsive { get; private set; }

        /// <summary>The gate driver is up (EN_GATE high and its start-up over) and no fault holds it.</summary>
        public bool Ready => enGatePin && !starting && !Unresponsive;

        public int Gain => pin[9] ? 40 : 10;

        public string Mode => pin[7] ? "3-PWM" : "6-PWM";

        public string OcMode => pin[8] ? "latch" : "cycle-by-cycle";

        /// <summary>GH/GL of A, B, C as six digits, e.g. "10 01 00".</summary>
        public string Gates
        {
            get
            {
                Sync();
                return string.Join(" ", Enumerable.Range(0, 3).Select(k => (high[k] ? "1" : "0") + (low[k] ? "1" : "0")));
            }
        }

        public double SO1 => So(0);
        public double SO2 => So(1);

        public double BuckOutput => pvddVolts < 3.5 ? 0 : Math.Min(BuckVoltage, pvddVolts);

        /// <summary>Protection events in order: OC-A-HS (cycle-by-cycle trip of A's high side), OC-LATCH-B, OTSD, GVDD-OV,
        /// QUICK-RESET, FULL-RESET, UNRESPONSIVE, READY.</summary>
        public string Events => string.Join(",", events);

        public void ClearEvents()
        {
            events.Clear();
        }

        public void Reset()
        {
            for(var i = 0; i < 6; i++)
            {
                pin[i] = false;
            }
            enGatePin = defaults[0];
            pin[6] = enGatePin;
            pin[7] = defaults[1];
            pin[8] = defaults[2];
            pin[9] = defaults[3];
            pin[10] = defaults[4];
            for(var k = 0; k < 3; k++)
            {
                load[k] = 0;
                current[k] = 0;
                ocLatch[k] = false;
                cbcHigh[k] = cbcLow[k] = false;
            }
            gvdd = 11;
            temperature = 25;
            ocAdjVoltage = ocAdjDefault;
            gvddOvLatched = otsdLatched = otw = Unresponsive = false;
            octwPulse = false;
            events.Clear();
            starting = false;
            if(enGatePin)
            {
                StartUp();
            }
            Update();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 11)
            {
                OcAdjVoltage = value ? ocAdjHigh : 0;
                return;
            }
            if(number < 0 || number > 10)
            {
                return;
            }
            Sync();
            var now = PartTime.Now(machine);
            if(number == 6)
            {
                if(value == enGatePin)
                {
                    return;
                }
                if(!value)
                {
                    fellAt = now;
                }
                else
                {
                    var low = now - fellAt;
                    if(low < QuickReset)
                    {
                        ClearLatches(false);
                        Log("QUICK-RESET");
                    }
                    else if(low <= FullReset)
                    {
                        Unresponsive = true;
                        Log("UNRESPONSIVE");
                    }
                    else
                    {
                        ClearLatches(true);
                        Log("FULL-RESET");
                        enGatePin = true;
                        pin[6] = true;
                        StartUp();
                        Update();
                        return;
                    }
                }
                enGatePin = value;
                pin[6] = value;
                Update();
                return;
            }
            if(number < 6 && pin[number] != value)
            {
                // a new PWM cycle of this half-bridge ends a cycle-by-cycle current limit
                var k = number / 2;
                if(cbcHigh[k] || cbcLow[k])
                {
                    cbcHigh[k] = cbcLow[k] = false;
                    octwPulse = false;
                }
            }
            pin[number] = value;
            Update();
        }

        public int PhaseDrive(int phase) => high[phase] ? 1 : low[phase] ? 0 : -1;

        public void OnPhaseCurrents(double ia, double ib, double ic, double dt)
        {
            current[0] = ia;
            current[1] = ib;
            current[2] = ic;
            if(CheckOverCurrent())
            {
                Update();
            }
        }

        public void OnSynced()
        {
            PushSense();
        }

        /// <summary>Near the VDS trip point the motor integrates every 2 µs, so the protection acts on time.</summary>
        public double FineStep
        {
            get
            {
                if(ocAdjVoltage >= Dvdd || !Ready)
                {
                    return 0;
                }
                for(var k = 0; k < 3; k++)
                {
                    if((high[k] || low[k]) && Math.Abs(current[k]) * RdsOn > ocAdjVoltage / 2)
                    {
                        return 2e-6;
                    }
                }
                return 0;
            }
        }

        private void SetLoad(int k, double amps)
        {
            Sync();
            load[k] = amps;
            if(motor == null)
            {
                current[k] = amps;
                CheckOverCurrent();
                Update();
            }
        }

        private void Sync()
        {
            motor?.Sync();
        }

        private void StartUp()
        {
            starting = true;
            var g = ++startGeneration;
            PartTime.After(machine, StartUpTime, () =>
            {
                if(g != startGeneration)
                {
                    return;
                }
                Sync();
                starting = false;
                if(enGatePin && !Unresponsive)
                {
                    Log("READY");
                }
                Update();
            });
        }

        private void ClearLatches(bool full)
        {
            for(var k = 0; k < 3; k++)
            {
                ocLatch[k] = false;
                cbcHigh[k] = cbcLow[k] = false;
            }
            octwPulse = false;
            if(temperature < OtsdClear)
            {
                otsdLatched = false;
            }
            if(full && gvdd <= GvddOv)
            {
                gvddOvLatched = false;
            }
        }

        // true when a protection changed something
        private bool CheckOverCurrent()
        {
            if(ocAdjVoltage >= Dvdd || !Ready)
            {
                return false;
            }
            var changed = false;
            for(var k = 0; k < 3; k++)
            {
                var vds = Math.Abs(current[k]) * RdsOn;
                var hsTrip = high[k] && current[k] > 0 && vds > ocAdjVoltage;
                var lsTrip = low[k] && current[k] < 0 && vds > ocAdjVoltage;
                if(!hsTrip && !lsTrip)
                {
                    continue;
                }
                if(pin[8])
                {
                    if(!ocLatch[k])
                    {
                        ocLatch[k] = true;
                        Log("OC-LATCH-" + "ABC"[k]);
                        changed = true;
                    }
                }
                else
                {
                    if(hsTrip && !cbcHigh[k])
                    {
                        cbcHigh[k] = true;
                        Log("OC-" + "ABC"[k] + "-HS");
                        changed = true;
                    }
                    if(lsTrip && !cbcLow[k])
                    {
                        cbcLow[k] = true;
                        Log("OC-" + "ABC"[k] + "-LS");
                        changed = true;
                    }
                    if(changed)
                    {
                        octwPulse = true;
                        var g = ++octwGeneration;
                        PartTime.After(machine, OctwPulse, () =>
                        {
                            if(g == octwGeneration)
                            {
                                octwPulse = false;
                                Update();
                            }
                        });
                    }
                }
            }
            return changed;
        }

        private void Update()
        {
            var uv = pvddVolts < PvddUv || gvdd < GvddUv;
            var off = !Ready || uv || gvddOvLatched || otsdLatched;
            var changedGates = false;
            for(var k = 0; k < 3; k++)
            {
                bool h, l;
                var inh = pin[2 * k];
                var inl = pin[2 * k + 1];
                if(pin[7])
                {
                    h = inh;
                    l = !inh;
                }
                else
                {
                    h = inh && !inl;
                    l = inl && !inh;
                }
                if(off || ocLatch[k])
                {
                    h = l = false;
                }
                if(cbcHigh[k])
                {
                    h = false;
                }
                if(cbcLow[k])
                {
                    l = false;
                }
                changedGates |= high[k] != h || low[k] != l;
                high[k] = h;
                low[k] = l;
                gates[2 * k].Set(h);
                gates[2 * k + 1].Set(l);
            }
            var fault = !Ready || uv || gvddOvLatched || otsdLatched || ocLatch.Any(x => x);
            Fault.Set(!fault);
            OverCurrentWarning.Set(!(otw || otsdLatched || octwPulse));
            PowerGood.Set(pvddVolts >= 3.5 && pvddVolts >= BuckVoltage);
            PushSense();            // GAIN, DC_CAL, EN_GATE act on the amplifier outputs at once
            if(motor != null && changedGates)
            {
                motor.BridgeChanged();
            }
        }

        private double So(int amp)
        {
            Sync();
            return SenseVoltage(amp);
        }

        private double SenseVoltage(int amp)
        {
            if(!enGatePin || Unresponsive)
            {
                return 0;
            }
            if(pin[10])
            {
                return Vref / 2;
            }
            var k = sensePhase[amp];
            var i = current[k];
            // the low-side leg conducts: its FET is on, or both are off and the current freewheels through the low diode
            var conducts = low[k] || (!high[k] && i > 0);
            var shuntCurrent = conducts ? i : 0;       // SN - SP = -shunt * i_phase with SP at the shunt's ground end
            var v = Vref / 2 + Gain * Shunt * shuntCurrent;
            return Math.Max(0, Math.Min(soMax, v));
        }

        private void PushSense()
        {
            if(adc == null)
            {
                return;
            }
            if(so1Channel >= 0)
            {
                adc.SetVoltage(so1Channel, SenseVoltage(0));
            }
            if(so2Channel >= 0)
            {
                adc.SetVoltage(so2Channel, SenseVoltage(1));
            }
        }

        private void Log(string e)
        {
            events.Add(e);
        }

        private const double PvddUv = 6.0, GvddUv = 8.0, GvddOv = 16.0, Dvdd = 3.3;
        private const double OtwSet = 130, OtwClear = 115, OtsdSet = 150, OtsdClear = 130;
        private const double QuickReset = 10e-6, FullReset = 20e-6, StartUpTime = 5e-3, OctwPulse = 64e-6;

        private readonly IMachine machine;
        private readonly BldcMotor motor;
        private readonly IAnalogInputs adc;
        private readonly int so1Channel, so2Channel;
        private readonly double soMax, ocAdjHigh, ocAdjDefault;
        private readonly bool[] defaults;
        private readonly GPIO[] gates;
        private readonly bool[] pin = new bool[11], high = new bool[3], low = new bool[3], ocLatch = new bool[3],
            cbcHigh = new bool[3], cbcLow = new bool[3];
        private readonly double[] load = new double[3], current = new double[3];
        private readonly int[] sensePhase = new int[2];
        private readonly List<string> events = new List<string>();
        private bool enGatePin, starting, gvddOvLatched, otsdLatched, otw, octwPulse;
        private double pvddVolts, gvdd, temperature, ocAdjVoltage, fellAt = double.NegativeInfinity;
        private int startGeneration, octwGeneration;
    }
}
