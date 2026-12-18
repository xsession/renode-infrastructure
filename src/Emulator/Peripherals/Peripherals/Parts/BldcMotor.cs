//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// A three-phase power stage that a <see cref="BldcMotor"/> hangs on (DRV8313 / L6234 triple half-bridge, DRV8302
    /// gate driver with its MOSFETs). The motor asks it for the state of each phase terminal and tells it the phase
    /// currents it computes, so the stage can model its current sensing and over-current protection.
    /// </summary>
    public interface IThreePhaseBridge
    {
        /// <summary>Terminal <paramref name="phase"/> (0..2): 1 = high side on (bus voltage), 0 = low side on (ground),
        /// -1 = both off (high impedance; a current still flowing commutates to a body diode).</summary>
        int PhaseDrive(int phase);

        /// <summary>The bus voltage the high sides connect to (V).</summary>
        double BusVoltage { get; }

        /// <summary>Phase currents (A, positive into the motor) after an integration step of <paramref name="dt"/> s.</summary>
        void OnPhaseCurrents(double ia, double ib, double ic, double dt);

        /// <summary>The motor has brought its state up to the current virtual time.</summary>
        void OnSynced();

        /// <summary>The longest time (s) the motor may run before it integrates again so that the stage sees its
        /// currents in time (e.g. near an over-current trip point); 0 = no demand.</summary>
        double FineStep { get; }
    }

    /// <summary>
    /// Three-phase permanent-magnet motor (BLDC / PMSM, star connected) driven by an <see cref="IThreePhaseBridge"/>
    /// (the driver's <c>motor</c> constructor argument attaches it). This is a minimal textbook model, not one taken
    /// from a particular motor's data sheet; every constant is a constructor argument:
    /// <list type="bullet">
    /// <item>Electrical, per phase: v_k - v_n = R·i_k + L·di_k/dt + e_k, with sinusoidal back-EMF
    /// e_k = <c>ke</c>·ω·sin(θe - k·120°), θe = <c>polePairs</c>·θ. All three terminals driven: the star point v_n
    /// follows from i_a + i_b + i_c = 0; two driven: the third carries no current; a terminal switched off while its
    /// current flows is clamped by a body diode (to ground for a current into the motor, to the bus for one out of it)
    /// until the current reaches zero. Diode drops and the FETs' on-resistance are neglected.</item>
    /// <item>Mechanical: J·dω/dt = T_e - b·ω - load, T_e = Σ ke·i_k·sin(θe - k·120°) (so that Σ e_k·i_k = T_e·ω);
    /// <see cref="LoadTorque"/> acts as Coulomb friction (it holds a rotor at rest while |T_e| is smaller).</item>
    /// <item>Hall sensors (<see cref="HallA"/>, B, C): HallK is high while sin(θe - k·120°) &gt; 0, the usual 120°
    /// placement. Their edges are produced while the model integrates: at every change of the bridge, every
    /// millisecond (a periodic update) and, for 5 L/R after a change of the bridge, every L/(4R) (at most 1 ms), so a
    /// current transient is followed closely; the stage can ask for finer updates (<see cref="IThreePhaseBridge.FineStep"/>).</item>
    /// </list>
    /// Integration: semi-implicit Euler, at most 5 µs per step. Defaults (a small gimbal-type motor): 7 pole pairs,
    /// 5 Ω, 2 mH, ke 0.05 V·s/rad, J 2e-5 kg·m², b 1e-5 N·m·s.
    /// For tests: <see cref="Speed"/> (rpm, signed), <see cref="Angle"/> (degrees 0..360), <see cref="Revolutions"/>
    /// (signed turns since reset), <see cref="CurrentA"/>/B/C, <see cref="Torque"/>.
    /// </summary>
    public class BldcMotor : IGPIOSender
    {
        public BldcMotor(IMachine machine, int polePairs = 7, double resistance = 5.0, double inductance = 0.002, double ke = 0.05,
            double inertia = 2e-5, double friction = 1e-5, double loadTorque = 0, double updatePeriod = 0.001)
        {
            this.machine = machine;
            PolePairs = polePairs;
            Resistance = resistance;
            Inductance = inductance;
            Ke = ke;
            Inertia = inertia;
            Friction = friction;
            LoadTorque = loadTorque;
            HallA = new GPIO();
            HallB = new GPIO();
            HallC = new GPIO();
            this.updatePeriod = updatePeriod;
            Reset();
            if(updatePeriod > 0)
            {
                Schedule(updatePeriod);
            }
        }

        public int PolePairs { get; set; }
        public double Resistance { get; set; }
        public double Inductance { get; set; }
        public double Ke { get; set; }
        public double Inertia { get; set; }
        public double Friction { get; set; }
        public double LoadTorque { get; set; }

        public GPIO HallA { get; }
        public GPIO HallB { get; }
        public GPIO HallC { get; }

        public double Speed
        {
            get
            {
                Sync();
                return omega * 60 / (2 * Math.PI);
            }
        }

        public double Angle
        {
            get
            {
                Sync();
                var d = theta * 180 / Math.PI % 360;
                return d < 0 ? d + 360 : d;
            }
        }

        public double Revolutions
        {
            get
            {
                Sync();
                return theta / (2 * Math.PI);
            }
        }

        /// <summary>Mean speed (rpm) over about the last <see cref="MeanWindow"/> seconds (from the angle turned), for
        /// drives whose instantaneous speed ripples (open-loop / stepping).</summary>
        public double MeanSpeed
        {
            get
            {
                Sync();
                Sample(true);
                if(history.Count < 2)
                {
                    return 0;
                }
                var first = history.Peek();
                var dt = last - first.Item1;
                return dt <= 0 ? 0 : (theta - first.Item2) / dt * 60 / (2 * Math.PI);
            }
        }

        public double MeanWindow { get; set; } = 1.0;

        public double CurrentA => Current(0);
        public double CurrentB => Current(1);
        public double CurrentC => Current(2);

        public double Torque
        {
            get
            {
                Sync();
                return torque;
            }
        }

        /// <summary>The hall code C·4 + B·2 + A.</summary>
        public int HallCode
        {
            get
            {
                Sync();
                return (hall[2] ? 4 : 0) | (hall[1] ? 2 : 0) | (hall[0] ? 1 : 0);
            }
        }

        public double Current(int phase)
        {
            Sync();
            return current[phase];
        }

        /// <summary>Place the rotor at <paramref name="degrees"/> (mechanical), at rest.</summary>
        public void SetAngle(double degrees)
        {
            Sync();
            theta = degrees * Math.PI / 180;
            omega = 0;
            UpdateHalls();
        }

        public void Attach(IThreePhaseBridge bridge)
        {
            this.bridge = bridge;
        }

        /// <summary>The bridge changed a phase (called after <see cref="Sync"/>): follow the transient closely.</summary>
        public void BridgeChanged()
        {
            transientUntil = PartTime.Now(machine) + 5 * Inductance / Math.Max(1e-6, Resistance);
            var period = NextPeriod();
            if(period < scheduledPeriod)
            {
                Schedule(period);
            }
        }

        public void Reset()
        {
            theta = omega = torque = 0;
            history.Clear();
            current[0] = current[1] = current[2] = 0;
            last = PartTime.Now(machine);
            UpdateHalls();
        }

        /// <summary>Bring the motor up to the current virtual time with the bridge's present state (the driver calls
        /// it before it changes a phase).</summary>
        public void Sync()
        {
            if(syncing)
            {
                return;
            }
            syncing = true;
            try
            {
                var now = PartTime.Now(machine);
                var dt = now - last;
                if(dt > 0)
                {
                    var steps = (int)Math.Ceiling(dt / MaxStep);
                    var h = dt / steps;
                    for(var s = 0; s < steps; s++)
                    {
                        Step(h);
                    }
                    last = now;
                    Sample(false);
                }
                bridge?.OnSynced();
            }
            finally
            {
                syncing = false;
            }
        }

        // (time, angle) every 10 ms, kept for MeanWindow
        private void Sample(bool force)
        {
            if(force || history.Count == 0 || last - lastSample >= 0.01)
            {
                history.Enqueue(Tuple.Create(last, theta));
                lastSample = last;
            }
            while(history.Count > 2 && last - history.Peek().Item1 > MeanWindow)
            {
                history.Dequeue();
            }
        }

        private void Schedule(double period)
        {
            var g = ++tickGeneration;
            scheduledPeriod = period;
            PartTime.After(machine, period, () =>
            {
                if(g != tickGeneration)
                {
                    return;
                }
                Sync();
                Schedule(NextPeriod());
            });
        }

        private double NextPeriod()
        {
            var period = updatePeriod > 0 ? updatePeriod : 1e-3;
            if(PartTime.Now(machine) < transientUntil)
            {
                period = Math.Min(period, Math.Max(MaxStep, Inductance / Math.Max(1e-6, Resistance) / 4));
            }
            var fine = bridge?.FineStep ?? 0;
            if(fine > 0)
            {
                period = Math.Min(period, Math.Max(1e-6, fine));
            }
            return period;
        }

        private void Step(double h)
        {
            var thetaE = PolePairs * theta;
            var bus = bridge?.BusVoltage ?? 0;
            var v = new double[3];
            var e = new double[3];
            var on = new bool[3];
            var diode = new bool[3];
            var sines = new double[3];
            for(var k = 0; k < 3; k++)
            {
                sines[k] = Math.Sin(thetaE - k * 2 * Math.PI / 3);
                e[k] = Ke * omega * sines[k];
                var drive = bridge?.PhaseDrive(k) ?? -1;
                if(drive >= 0)
                {
                    on[k] = true;
                    v[k] = drive == 1 ? bus : 0;
                }
                else if(Math.Abs(current[k]) > 1e-9)
                {
                    // the body diode takes the current: to ground for a current into the motor, to the bus for one out
                    on[k] = true;
                    diode[k] = true;
                    v[k] = current[k] > 0 ? 0 : bus;
                }
                else
                {
                    current[k] = 0;
                }
            }
            var count = (on[0] ? 1 : 0) + (on[1] ? 1 : 0) + (on[2] ? 1 : 0);
            var r = Resistance;
            var l = Math.Max(1e-9, Inductance);
            var previous = (double[])current.Clone();
            if(count == 3)
            {
                var vn = (v[0] + v[1] + v[2] - e[0] - e[1] - e[2]) / 3;
                for(var k = 0; k < 3; k++)
                {
                    current[k] = (current[k] + h / l * (v[k] - e[k] - vn)) / (1 + h * r / l);
                }
            }
            else if(count == 2)
            {
                var c = !on[0] ? 0 : !on[1] ? 1 : 2;
                var a = c == 0 ? 1 : 0;
                var b = c == 2 ? 1 : 2;
                current[c] = 0;
                var i = (current[a] - current[b]) / 2;
                i = (i + h / (2 * l) * (v[a] - v[b] - e[a] + e[b])) / (1 + h * r / l);
                current[a] = i;
                current[b] = -i;
            }
            else
            {
                current[0] = current[1] = current[2] = 0;
            }
            // a diode stops conducting when its current reaches zero
            for(var k = 0; k < 3; k++)
            {
                if(diode[k] && Math.Sign(current[k]) != Math.Sign(previous[k]))
                {
                    current[k] = 0;
                    if(count == 2)
                    {
                        // only one phase is left connected: no current can flow through it alone (spreading the
                        // remaining current onto the phase that was open would leave a current loop with every FET off)
                        current[0] = current[1] = current[2] = 0;
                        break;
                    }
                    var others = new int[2];
                    var n = 0;
                    for(var j = 0; j < 3; j++)
                    {
                        if(j != k)
                        {
                            others[n++] = j;
                        }
                    }
                    var mean = (current[others[0]] - current[others[1]]) / 2;
                    current[others[0]] = mean;
                    current[others[1]] = -mean;
                }
            }
            torque = Ke * (current[0] * sines[0] + current[1] * sines[1] + current[2] * sines[2]);
            var net = torque - Friction * omega;
            if(Math.Abs(omega) < 1e-9 && Math.Abs(net) <= LoadTorque)
            {
                omega = 0;
            }
            else
            {
                var direction = Math.Abs(omega) > 1e-9 ? Math.Sign(omega) : Math.Sign(net);
                var before = omega;
                omega += (net - LoadTorque * direction) * h / Inertia;
                if(LoadTorque > 0 && Math.Sign(omega) != Math.Sign(before) && before != 0)
                {
                    omega = 0;              // friction stops the rotor; it does not reverse it
                }
            }
            theta += omega * h;
            bridge?.OnPhaseCurrents(current[0], current[1], current[2], h);
            UpdateHalls();
        }

        private void UpdateHalls()
        {
            var thetaE = PolePairs * theta;
            var lines = new[] { HallA, HallB, HallC };
            for(var k = 0; k < 3; k++)
            {
                var level = Math.Sin(thetaE - k * 2 * Math.PI / 3) > 0;
                if(level != hall[k] || !hallValid)
                {
                    hall[k] = level;
                    lines[k].Set(level);
                }
            }
            hallValid = true;
        }

        private const double MaxStep = 5e-6;

        private readonly IMachine machine;
        private readonly double updatePeriod;
        private readonly double[] current = new double[3];
        private readonly bool[] hall = new bool[3];
        private IThreePhaseBridge bridge;
        private bool hallValid, syncing;
        private int tickGeneration;
        private double lastSample;
        private readonly System.Collections.Generic.Queue<Tuple<double, double>> history = new System.Collections.Generic.Queue<Tuple<double, double>>();
        private double theta, omega, torque, last, transientUntil, scheduledPeriod;
    }
}
