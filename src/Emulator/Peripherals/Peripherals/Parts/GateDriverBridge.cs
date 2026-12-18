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
    /// Three half-bridges (N-channel MOSFET pairs on a <c>supply</c> bus) each driven by an International Rectifier /
    /// Infineon half-bridge gate driver, as in hobby BLDC power stages: <c>chip</c> IR2104 or IR2110. It drives a
    /// <see cref="BldcMotor"/> (constructor <c>motor</c>) as an <see cref="IThreePhaseBridge"/>.
    /// <list type="bullet">
    /// <item><b>IR2104</b> (Data Sheet No. PD60046-O; IRS2104 PD60267 for the successor): one logic input IN per
    /// phase, high side in phase with IN (HO = IN, LO = not IN), internally set deadtime 520 ns typ. (both off between
    /// one side turning off and the other turning on), shutdown input SD turns off both channels. GPIO inputs: IN A, B,
    /// C = 0, 1, 2; SD A, B, C = 3, 4, 5 (the data sheet's SD is active low - its bar is lost in the text version; low
    /// = off; unwired = <c>sdDefault</c>, high, as boards tie it to VCC).</item>
    /// <item><b>IR2110</b> (Data Sheet No. PD60147-O): independent HIN (in phase with HO) and LIN (in phase with LO) per
    /// phase, no deadtime and no cross-conduction prevention: HIN and LIN high together turn both FETs on
    /// (shoot-through: <see cref="ShootThroughs"/> counts it; the phase is shown as off while it lasts). SD high turns
    /// both outputs off (one SD pin shared by the three drivers here). GPIO inputs: HIN A, LIN A, HIN B, LIN B, HIN C,
    /// LIN C = 0..5; SD = 6.</item>
    /// <item>Under-voltage lockout on the gate supply <c>vcc</c> (IR2104: 8.9 V rising / 8.2 V falling typ. (IRS2104);
    /// IR2110: 8.5 / 8.2 V): both outputs off.</item>
    /// <item>Propagation delays (IR2104 680 / 150 ns, IR2110 120 / 94 ns) are below the emulation's time step and not
    /// modelled; the IR2104 deadtime is (the outputs are off for 520 ns after IN changes: <see cref="PhaseStates"/>
    /// shows it exactly; the motor, which integrates in steps of microseconds, hardly sees such a short gap). The high
    /// side's bootstrap supply is taken as always charged.</item>
    /// </list>
    /// <see cref="PhaseStates"/> ("H", "L" or "Z" per phase), <see cref="States"/> (their sequence),
    /// <see cref="ShootThroughs"/>, <see cref="Events"/>.
    /// </summary>
    public class GateDriverBridge : IGPIOReceiver, IThreePhaseBridge
    {
        public GateDriverBridge(IMachine machine, string chip = "IR2104", BldcMotor motor = null, double supply = 12,
            double vcc = 12, bool sdDefault = true)
        {
            this.machine = machine;
            Chip = chip.ToUpperInvariant();
            if(Chip != "IR2104" && Chip != "IR2110")
            {
                throw new ConstructionException("GateDriverBridge: chip is IR2104 or IR2110");
            }
            this.motor = motor;
            supplyVoltage = supply;
            this.vcc = vcc;
            this.sdDefault = Chip == "IR2104" ? sdDefault : false;
            Reset();
            motor?.Attach(this);
        }

        public string Chip { get; }

        public double Vcc
        {
            get => vcc;
            set
            {
                motor?.Sync();
                vcc = value;
                var rising = Chip == "IR2104" ? 8.9 : 8.5;
                if(vcc < 8.2)
                {
                    uv = true;
                }
                else if(vcc >= rising)
                {
                    uv = false;
                }
                motor?.BridgeChanged();
            }
        }

        public double BusVoltage => supplyVoltage;

        public double Supply
        {
            get => supplyVoltage;
            set
            {
                motor?.Sync();
                supplyVoltage = value;
                motor?.BridgeChanged();
            }
        }

        public int ShootThroughs { get; private set; }
        public string Events => string.Join(",", events);
        public string PhaseStates => string.Concat(Enumerable.Range(0, 3).Select(k => Drive(k) == 1 ? "H" : Drive(k) == 0 ? "L" : "Z"));

        /// <summary>The sequence of <see cref="PhaseStates"/> as it changed (at most 64 entries).</summary>
        public string States => string.Join(",", states);

        public double FineStep => 0;

        public void Reset()
        {
            for(var k = 0; k < 3; k++)
            {
                high[k] = low[k] = false;
                sd[k] = sdDefault;
                changed[k] = double.NegativeInfinity;
            }
            ShootThroughs = 0;
            events.Clear();
            states.Clear();
            lastStates = null;
            uv = vcc < (Chip == "IR2104" ? 8.9 : 8.5);
        }

        public void OnGPIO(int number, bool value)
        {
            motor?.Sync();
            Note();             // a deadtime that ended since the last change (its scheduled note may come late)
            var now = PartTime.Now(machine);
            if(Chip == "IR2104")
            {
                if(number < 3)
                {
                    if(high[number] != value)
                    {
                        changed[number] = now;
                        var phase = number;
                        PartTime.After(machine, Deadtime, () =>
                        {
                            // the motor integrates up to now with the drive it is given: the deadtime just passed, so it
                            // is told that this phase was off (unless IN changed again since, which synced already)
                            ending = changed[phase] == now ? phase : -1;
                            motor?.Sync();
                            ending = -1;
                            Note();
                            motor?.BridgeChanged();
                        });
                    }
                    high[number] = value;
                    low[number] = !value;
                }
                else if(number < 6)
                {
                    sd[number - 3] = value;
                }
            }
            else
            {
                if(number < 6)
                {
                    var k = number / 2;
                    if(number % 2 == 0)
                    {
                        high[k] = value;
                    }
                    else
                    {
                        low[k] = value;
                    }
                    if(high[k] && low[k] && !sdPin && !uv)
                    {
                        ShootThroughs++;
                        if(events.Count < 50)
                        {
                            events.Add("SHOOT-THROUGH" + "ABC"[k]);
                        }
                    }
                }
                else if(number == 6)
                {
                    sdPin = value;
                }
            }
            Note();
            motor?.BridgeChanged();
        }

        public int PhaseDrive(int phase) => Drive(phase);

        public void OnPhaseCurrents(double ia, double ib, double ic, double dt)
        {
        }

        public void OnSynced()
        {
        }

        private void Note()
        {
            var st = PhaseStates;
            if(st != lastStates && states.Count < 64)
            {
                states.Add(st);
            }
            lastStates = st;
        }

        private int Drive(int k)
        {
            if(uv)
            {
                return -1;
            }
            if(Chip == "IR2104")
            {
                if(!sd[k] || k == ending || PartTime.Now(machine) - changed[k] < Deadtime)
                {
                    return -1;
                }
                return high[k] ? 1 : 0;
            }
            if(sdPin || (high[k] && low[k]))
            {
                return -1;
            }
            return high[k] ? 1 : low[k] ? 0 : -1;
        }

        private const double Deadtime = 520e-9;
        private int ending = -1;

        private readonly IMachine machine;
        private readonly BldcMotor motor;
        private readonly bool sdDefault;
        private readonly bool[] high = new bool[3], low = new bool[3], sd = new bool[3];
        private readonly double[] changed = new double[3];
        private readonly List<string> events = new List<string>();
        private readonly List<string> states = new List<string>();
        private string lastStates;
        private double supplyVoltage, vcc;
        private bool uv, sdPin;
    }
}
