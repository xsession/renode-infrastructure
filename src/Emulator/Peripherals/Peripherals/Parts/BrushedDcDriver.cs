//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Single brushed-DC-motor H-bridge drivers that drive an <see cref="HBridgeMotor"/> (constructor <c>motor</c>; give
    /// it <c>coastOnLow: true</c> so that coasting and braking differ): the bridge state (forward, reverse, brake = both
    /// outputs low, coast = Hi-Z) is passed to the motor as its IN1/IN2 (10, 01, 11, 00), so PWM on any input is
    /// averaged by the motor's first-order model.
    /// <list type="bullet">
    /// <item><c>chip: "DRV8838"</c> (TI data sheet SLVSBA4F, table 7-2; the Pololu DRV8838 carrier): GPIO 0 PH, 1 EN,
    /// 2 nSLEEP. nSLEEP low: coast (sleep); EN low: brake; EN high: PH low = forward (OUT1 H, OUT2 L), PH high = reverse.
    /// Inputs have ~100 kΩ pull-downs; the Pololu carrier pulls SLEEP up (10 kΩ): constructor <c>nSleep</c> is its level
    /// while no MCU pin drives it (default high). Wake-up after nSLEEP rises: 30 µs (twake, maximum; no typical given).
    /// Over-current (7.3.5.2, table 7-4): an output current above IOCP (1.9 to 3.5 A, no typical value: the minimum
    /// 1.9 A, <see cref="OcpCurrent"/>) for tDEG = 1 µs disables the bridge (Hi-Z) for tRETRY = 1 ms, then it retries.
    /// Thermal shutdown (<see cref="DieTemperature"/>): above 160 °C (typical) Hi-Z, back below 150 °C (table 7-4).
    /// VCC under-voltage (<see cref="LogicSupply"/>): below 1.7 V Hi-Z, back above 1.8 V. VM has no UVLO. No fault
    /// pin.</item>
    /// <item><c>chip: "MAX14870"</c> (Maxim data sheet 19-7062 Rev 0, 9/14, function table; the Pololu MAX14870
    /// carrier): GPIO 0 DIR, 1 PWM, 2 nEN. nEN high: Hi-Z (shutdown); PWM low: brake; PWM high: DIR high = forward (M1 =
    /// VDD), DIR low = reverse. The carrier pulls nEN and PWM low (100 kΩ): constructor <c>nEn</c> default low. Enable
    /// turn-on delay 23 µs, turn-off 50 µs (typical). Current regulation with a sense resistor (<c>senseResistor</c>
    /// &gt; 0; 0 = SNS grounded, as the carrier ships): when the motor current reaches 0.1 V / RSENSE the bridge is
    /// reversed (fast decay) for tOFF = 15 µs, then driven again; the minimum on-time is 2.5 µs (tCR_BL).
    /// Over-current: above 6 A (typical) for 1 µs the bridge is disabled and nFAULT (<see cref="Fault"/>, open drain)
    /// goes low; after 2 ms (tOC_TO) the outputs are re-enabled and nFAULT released - if the current is still too high
    /// it trips again (autoretry). Thermal shutdown above 160 °C, nFAULT low, back at 150 °C. VDD UVLO: 3.8 V rising
    /// (typical), 400 mV hysteresis; it is not reported on nFAULT.</item>
    /// <item><c>chip: "MD10C"</c> (Cytron MD10C user's manual Rev 3.0): GPIO 0 DIR, 1 PWM. PWM low: brake low (both
    /// outputs low); PWM high: DIR low = forward (output A high), DIR high = reverse. Locked-antiphase drive is the
    /// same table with PWM held high and the PWM signal on DIR (50 % = stop). Test buttons A / B
    /// (<see cref="ButtonA"/>, <see cref="ButtonB"/>) drive A to B / B to A while pressed. The manual states 5 to 30 V,
    /// 13 A continuous, 30 A peak, PWM up to 20 kHz and no current limit or protection, so none is modelled.</item>
    /// </list>
    /// The winding current (for the current limit and protections, and <see cref="Current"/>) follows L·di/dt = V -
    /// (R + rDS(on))·i - e with e = back-EMF from the motor's speed (its constant RatedVoltage / NoLoadRpm), the
    /// terminal voltage V = ±VM driving, 0 braking, and, when coasting with current flowing, -VM·sign(i) (the body
    /// diodes) until it reaches zero. <c>motorResistance</c> and <c>motorInductance</c> are those of the motor (the
    /// HBridgeMotor has no electrical constants); the motor's speed itself stays the HBridgeMotor's first-order
    /// response to the applied voltage. VM (<see cref="Supply"/>) is passed to the motor as its supply.
    /// <see cref="OutputShort"/> puts a short across the outputs (for the protection tests).
    /// For tests: <see cref="State"/>, <see cref="Current"/>, <see cref="PeakCurrent"/>, <see cref="RegulationCycles"/>,
    /// <see cref="Events"/> (OCP, RETRY, TSD+, TSD-, UVLO+, UVLO-, SLEEP, WAKE).
    /// </summary>
    public class BrushedDcDriver : IGPIOReceiver
    {
        public BrushedDcDriver(IMachine machine, HBridgeMotor motor = null, string chip = "DRV8838", double supply = 0,
            double motorResistance = 2.0, double motorInductance = 0.001, double senseResistor = 0, double rdsOn = -1,
            bool nSleep = true, bool nEn = false, double ocpCurrent = -1)
        {
            this.machine = machine;
            this.motor = motor;
            Chip = chip.ToUpperInvariant();
            if(Chip != "DRV8838" && Chip != "MAX14870" && Chip != "MD10C")
            {
                throw new ConstructionException("BrushedDcDriver: chip is DRV8838, MAX14870 or MD10C");
            }
            MotorResistance = motorResistance;
            MotorInductance = motorInductance;
            SenseResistor = senseResistor;
            // HS + LS on-resistance: DRV8838 280 mΩ typ (SLVSBA4F 6.5), MAX14870 280 mΩ typ at 25 °C; MD10C: not given
            RdsOn = rdsOn >= 0 ? rdsOn : Chip == "MD10C" ? 0 : 0.28;
            OcpCurrent = ocpCurrent > 0 ? ocpCurrent : Chip == "DRV8838" ? 1.9 : Chip == "MAX14870" ? 6.0 : 0;
            supplyVolts = supply > 0 ? supply : motor?.Supply ?? 12;
            if(motor != null)
            {
                motor.Supply = supplyVolts;
            }
            sleepDefault = nSleep;
            enDefault = nEn;
            Fault = new GPIO();
            Reset();
        }

        public string Chip { get; }

        /// <summary>nFAULT (MAX14870, open drain): high = released, low = over-current or thermal shutdown.</summary>
        public GPIO Fault { get; }

        /// <summary>A short across the outputs (wiring 10 mΩ, 1 µH, no back-EMF) in place of the motor while true.</summary>
        public bool OutputShort
        {
            get => outputShort;
            set
            {
                Advance();
                outputShort = value;
                Apply();
            }
        }

        public double MotorResistance { get; set; }
        public double MotorInductance { get; set; }
        public double SenseResistor { get; set; }
        public double RdsOn { get; set; }
        public double OcpCurrent { get; set; }

        /// <summary>VM / VDD / the MD10C's power input (V).</summary>
        public double Supply
        {
            get => supplyVolts;
            set
            {
                Advance();
                supplyVolts = value;
                if(motor != null)
                {
                    motor.Supply = value;
                }
                if(Chip == "MAX14870")
                {
                    if(!underVoltage && value < 3.4)
                    {
                        underVoltage = true;
                        Log("UVLO+");
                    }
                    else if(underVoltage && value >= 3.8)
                    {
                        underVoltage = false;
                        Log("UVLO-");
                    }
                }
                Apply();
            }
        }

        /// <summary>DRV8838 VCC (V): UVLO below 1.7 V, back above 1.8 V.</summary>
        public double LogicSupply
        {
            get => logicVolts;
            set
            {
                Advance();
                logicVolts = value;
                if(Chip == "DRV8838")
                {
                    if(!underVoltage && value < 1.7)
                    {
                        underVoltage = true;
                        Log("UVLO+");
                    }
                    else if(underVoltage && value > 1.8)
                    {
                        underVoltage = false;
                        Log("UVLO-");
                    }
                }
                Apply();
            }
        }

        public double DieTemperature
        {
            get => temperature;
            set
            {
                Advance();
                temperature = value;
                if(Chip != "MD10C")
                {
                    if(!thermal && value > 160)
                    {
                        thermal = true;
                        Log("TSD+");
                    }
                    else if(thermal && value < 150)
                    {
                        thermal = false;
                        Log("TSD-");
                    }
                }
                Apply();
            }
        }

        public bool ButtonA
        {
            get => buttonA;
            set
            {
                Advance();
                buttonA = value;
                Apply();
            }
        }

        public bool ButtonB
        {
            get => buttonB;
            set
            {
                Advance();
                buttonB = value;
                Apply();
            }
        }

        /// <summary>"forward", "reverse", "brake" or "coast": the bridge now.</summary>
        public string State
        {
            get
            {
                Advance();
                return Names[(int)bridge];
            }
        }

        /// <summary>Winding current (A), positive from OUT1/M1/A to OUT2/M2/B.</summary>
        public double Current
        {
            get
            {
                Advance();
                return current;
            }
        }

        public double PeakCurrent
        {
            get
            {
                Advance();
                return peak;
            }
        }

        public void ClearStatistics()
        {
            Advance();
            peak = Math.Abs(current);
            RegulationCycles = 0;
        }

        /// <summary>Times the MAX14870 current regulation switched to its 15 µs fast decay.</summary>
        public long RegulationCycles { get; private set; }

        public long OcpTrips { get; private set; }

        public string Events => string.Join(",", events);

        public void Reset()
        {
            input0 = input1 = false;
            input2 = Chip == "DRV8838" ? sleepDefault : Chip == "MAX14870" ? enDefault : false;
            outputsOn = Chip == "DRV8838" ? input2 : Chip == "MAX14870" ? !input2 : true;
            logicVolts = 5;
            temperature = 25;
            thermal = underVoltage = ocpOff = regulating = false;
            buttonA = buttonB = false;
            current = peak = 0;
            RegulationCycles = OcpTrips = 0;
            events.Clear();
            last = PartTime.Now(machine);
            generation++;
            bridge = Bridge.Coast;
            Apply();
        }

        public void OnGPIO(int number, bool value)
        {
            Advance();
            switch(number)
            {
            case 0: input0 = value; break;
            case 1: input1 = value; break;
            case 2:
                if(Chip == "MD10C" || input2 == value)
                {
                    input2 = value;
                    break;
                }
                input2 = value;
                if(Chip == "DRV8838")
                {
                    if(!value)
                    {
                        outputsOn = false;          // sleep: at once
                        Log("SLEEP");
                    }
                    else
                    {
                        Delay("en", 30e-6, () => { outputsOn = input2; Log("WAKE"); });
                    }
                }
                else
                {
                    var enable = !value;
                    Delay("en", enable ? 23e-6 : 50e-6, () => outputsOn = !input2);
                }
                break;
            default: return;
            }
            Apply();
        }

        private enum Bridge { Forward, Reverse, Brake, Coast }

        // what the inputs ask for
        private Bridge Wanted()
        {
            switch(Chip)
            {
            case "DRV8838":
                if(!outputsOn)
                {
                    return Bridge.Coast;
                }
                return !input1 ? Bridge.Brake : input0 ? Bridge.Reverse : Bridge.Forward;
            case "MAX14870":
                if(!outputsOn)
                {
                    return Bridge.Coast;
                }
                return !input1 ? Bridge.Brake : input0 ? Bridge.Forward : Bridge.Reverse;
            default:
                if(buttonA != buttonB)
                {
                    return buttonA ? Bridge.Forward : Bridge.Reverse;
                }
                return !input1 ? Bridge.Brake : input0 ? Bridge.Reverse : Bridge.Forward;
            }
        }

        // the bridge after protections and the current regulation
        private void Apply()
        {
            var wanted = Wanted();
            var driving = wanted == Bridge.Forward || wanted == Bridge.Reverse;
            if(!driving)
            {
                regulating = false;
            }
            Bridge b;
            if(thermal || underVoltage || ocpOff)
            {
                b = Bridge.Coast;
            }
            else if(regulating)
            {
                b = wanted == Bridge.Forward ? Bridge.Reverse : Bridge.Forward;      // fast decay: polarity reversed
            }
            else
            {
                b = wanted;
            }
            SetBridge(b);
            Fault.Set(!(Chip == "MAX14870" && (thermal || ocpOff)));
            ScheduleNext();
        }

        private void SetBridge(Bridge b)
        {
            if(b == bridge && motorSet)
            {
                return;
            }
            bridge = b;
            motorSet = true;
            if(motor == null)
            {
                return;
            }
            var in1 = b == Bridge.Forward || b == Bridge.Brake;
            var in2 = b == Bridge.Reverse || b == Bridge.Brake;
            motor.OnGPIO(0, in1);
            motor.OnGPIO(1, in2);
        }

        private double BackEmf()
        {
            if(motor == null || motor.NoLoadRpm == 0 || outputShort)
            {
                return 0;
            }
            return motor.RatedVoltage / motor.NoLoadRpm * motor.Speed;
        }

        private double Resistance => Math.Max(1e-6, (outputShort ? ShortResistance : MotorResistance) + RdsOn + SenseResistor);

        private double Tau => Math.Max(1e-9, outputShort ? ShortInductance : MotorInductance) / Resistance;

        // the voltage across the winding for the present bridge state and current
        private double Terminal()
        {
            switch(bridge)
            {
            case Bridge.Forward: return supplyVolts;
            case Bridge.Reverse: return -supplyVolts;
            case Bridge.Brake: return 0;
            default: return current > 0 ? -supplyVolts : current < 0 ? supplyVolts : 0;
            }
        }

        private void Advance()
        {
            var now = PartTime.Now(machine);
            var dt = now - last;
            if(dt <= 0)
            {
                return;
            }
            last = now;
            var e = BackEmf();
            var v = Terminal();
            var tau = Tau;
            var target = (v - e) / Resistance;
            if(bridge == Bridge.Coast)
            {
                if(current == 0)
                {
                    return;
                }
                // the diodes conduct until the current reaches zero
                var zero = (0 - target) / (current - target);
                var tZero = zero > 0 && zero < 1 ? -tau * Math.Log(zero) : double.PositiveInfinity;
                current = dt >= tZero ? 0 : target + (current - target) * Math.Exp(-dt / tau);
            }
            else
            {
                current = target + (current - target) * Math.Exp(-dt / tau);
            }
            peak = Math.Max(peak, Math.Abs(current));
        }

        // time until |i| reaches `level` while driving with the present terminal voltage (infinity: never)
        private double TimeTo(double level)
        {
            var e = BackEmf();
            var target = (Terminal() - e) / Resistance;
            var sign = bridge == Bridge.Reverse ? -1 : 1;
            var a = sign * target;
            var i = sign * current;
            if(i >= level)
            {
                return 0;
            }
            if(a <= level)
            {
                return double.PositiveInfinity;
            }
            return -Tau * Math.Log((a - level) / (a - i));
        }

        private void ScheduleNext()
        {
            var g = ++generation;
            if(bridge != Bridge.Forward && bridge != Bridge.Reverse)
            {
                return;
            }
            var limit = Chip == "MAX14870" && SenseResistor > 0 && !regulating ? 0.1 / SenseResistor : double.PositiveInfinity;
            var tLimit = double.IsInfinity(limit) ? double.PositiveInfinity : Math.Max(TimeTo(limit), minOnUntil - PartTime.Now(machine));
            var tOcp = OcpCurrent > 0 ? TimeTo(OcpCurrent) + 1e-6 : double.PositiveInfinity;
            var t = Math.Min(tLimit, tOcp);
            if(double.IsInfinity(t) || t > 0.05)
            {
                t = Math.Min(t, 0.05);              // the back-EMF changes: look again later
                if(double.IsInfinity(t))
                {
                    return;
                }
            }
            PartTime.After(machine, Math.Max(1e-7, t), () =>
            {
                if(g != generation)
                {
                    return;
                }
                Advance();
                if(OcpCurrent > 0 && Math.Abs(current) > OcpCurrent && !ocpOff)
                {
                    TripOcp();
                    return;
                }
                if(!double.IsInfinity(limit) && Math.Abs(current) >= limit * 0.999 && !regulating)
                {
                    regulating = true;
                    RegulationCycles++;
                    Apply();
                    Delay("reg", 15e-6, () =>
                    {
                        regulating = false;
                        minOnUntil = PartTime.Now(machine) + 2.5e-6;
                    });
                    return;
                }
                ScheduleNext();
            });
        }

        private void TripOcp()
        {
            ocpOff = true;
            regulating = false;
            OcpTrips++;
            Log("OCP");
            Apply();
            Delay("ocp", Chip == "MAX14870" ? 2e-3 : 1e-3, () =>
            {
                ocpOff = false;
                Log("RETRY");
            });
        }

        // run `action` after `seconds` (bringing the current up to date before and the bridge after), unless the timer
        // of that name is started again first
        private void Delay(string name, double seconds, Action action)
        {
            timers.TryGetValue(name, out var g);
            timers[name] = ++g;
            PartTime.After(machine, seconds, () =>
            {
                if(timers[name] != g)
                {
                    return;
                }
                Advance();
                action();
                Apply();
            });
        }

        private void Log(string e)
        {
            if(events.Count < 200)
            {
                events.Add(e);
            }
        }

        private const double ShortResistance = 0.01, ShortInductance = 1e-6;

        private static readonly string[] Names = { "forward", "reverse", "brake", "coast" };

        private readonly IMachine machine;
        private readonly HBridgeMotor motor;
        private readonly bool sleepDefault, enDefault;
        private readonly List<string> events = new List<string>();
        private readonly Dictionary<string, int> timers = new Dictionary<string, int>();
        private Bridge bridge;
        private bool input0, input1, input2, outputsOn, thermal, underVoltage, ocpOff, regulating, buttonA, buttonB, motorSet, outputShort;
        private double supplyVolts, logicVolts = 5, temperature = 25, current, peak, last, minOnUntil;
        private int generation;
    }
}
