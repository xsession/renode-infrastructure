//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// ODrive v3.6 dual-axis motor controller (firmware 0.5.6) seen through its UART ASCII protocol (GPIO1 TX / GPIO2
    /// RX, 115200), with each axis's state machine and cascaded position / velocity controller driving a simple
    /// mechanical axis. Sources: the ODrive 0.5.6 documentation (ASCII protocol page), the fw-v0.5.6 sources
    /// ascii_protocol.cpp (command syntax and reply strings), controller.cpp / controller.hpp (control law and
    /// defaults), trapTraj.hpp (trajectory limits 2 turn/s, 0.5 / 0.5 turn/s²) and motor.hpp (current_lim 10 A,
    /// torque_constant 0.04 Nm/A, torque_lim infinite).
    /// <list type="bullet">
    /// <item>Lines end with \r, \n or !; ';' starts a comment; an optional "*checksum" (XOR of the bytes before '*',
    /// decimal) is checked (a wrong one drops the line) and replies then end "*checksum". Replies end "\r\n".</item>
    /// <item>p axis pos [vel_ff [torque_ff]] (position control), q axis pos [vel_lim [torque_lim]], v axis vel
    /// [torque_ff] (velocity control), c axis torque (torque control), t axis goal (trap trajectory, position control):
    /// no reply. f axis: "pos vel" (turns, turns/s, %f). r property: the value (at most 9 characters, as the firmware's
    /// 10-byte buffer) or "invalid property"; w property value: no reply, or "invalid property" / "not implemented".
    /// es l axis count: "encoder set to count". ss / se / sr / sc: save, erase, reboot (state reset), clear errors; no
    /// reply. i: hardware / firmware / serial-number lines. Errors: "invalid command format", "invalid motor N",
    /// "unknown command".</item>
    /// <item>Axis states (axis.requested_state): 1 IDLE, 3 FULL_CALIBRATION_SEQUENCE (MOTOR_CALIBRATION 4, then
    /// ENCODER_OFFSET_CALIBRATION 7, then IDLE; durations <see cref="CalibrationTime"/> each, placeholders),
    /// 4 and 7 alone, 8 CLOSED_LOOP_CONTROL (needs motor.is_calibrated and encoder.is_ready, else axis.error
    /// INVALID_STATE = 1 and IDLE).</item>
    /// <item>Control (controller.cpp): vel_des = vel_setpoint + pos_gain x (pos_setpoint - pos) (position mode), clamped
    /// to vel_limit; torque = torque_setpoint + vel_gain x (vel_des - vel) + integrator; integrator += vel_integrator_gain
    /// x dt x error, or x 0.99 while the torque is limited; torque limited to min(current_lim x torque_constant,
    /// torque_lim). Overspeed (|vel| &gt; vel_limit_tolerance x vel_limit, 1.2) sets controller error OVERSPEED and
    /// the axis goes IDLE. Input modes 1 PASSTHROUGH (default), 2 VEL_RAMP (vel_ramp_rate turn/s²), 5 TRAP_TRAJ
    /// (trapezoid from the current setpoints; at the end pos_setpoint = goal, trajectory_done = 1); others act as
    /// passthrough. The loop runs at 8 kHz as on the board.</item>
    /// </list>
    /// Not the real hardware (a documented simple model): the FOC current loop, the inverter and the motor
    /// electrics are not emulated (an ideal torque source: torque = torque_constant x Iq); the mechanics are an inertia
    /// <see cref="Inertia"/> (Nm per turn/s², placeholder 0.001) with viscous friction <see cref="Damping"/>
    /// (placeholder 0.001 Nm per turn/s); the encoder is ideal (cpr 8192). Assumed: entering CLOSED_LOOP sets
    /// input_pos and pos_setpoint to the present position; booleans read as 1 / 0; "h" (help) is not modelled
    /// (logged, no reply); the hardware variant string "3.6-56V" and serial number are placeholders; properties not in
    /// the table read "invalid property". Encoder GPIO pins, CAN, USB and the step/direction input are not modelled.
    /// </summary>
    public class ODrive : IPeripheral
    {
        public ODrive(IMachine machine, IUART uart, uint baud = 115200, bool precalibrated = false)
        {
            this.machine = machine;
            this.uart = uart;
            Baud = baud;
            this.precalibrated = precalibrated;
            link = new SerialLink(machine, uart, () => Baud);
            axes = new[] { new Axis(), new Axis() };
            if(uart != null)
            {
                uart.CharReceived += OnByte;
            }
            Reset();
        }

        public uint Baud { get; set; }

        public double VbusVoltage { get; set; } = 24.0;

        public double CalibrationTime { get; set; } = 0.5;

        public double Inertia { get; set; } = 0.001;

        public double Damping { get; set; } = 0.001;

        public string SerialNumber { get; set; } = "000000000000";

        public int Lines { get; private set; }

        public int ChecksumErrors { get; private set; }

        public double Position(int axis) { Update(PartTime.Now(machine)); return A(axis)?.Pos ?? 0; }

        public double Velocity(int axis) { Update(PartTime.Now(machine)); return A(axis)?.Vel ?? 0; }

        public double Torque(int axis) { Update(PartTime.Now(machine)); return A(axis)?.Torque ?? 0; }

        public int State(int axis) => A(axis)?.State ?? -1;

        public int AxisError(int axis) => A(axis)?.Error ?? -1;

        public int ControllerError(int axis) => A(axis)?.ControllerError ?? -1;

        /// <summary>Turn axis <paramref name="axis"/> by hand to <paramref name="turns"/> (any state; the controller then pulls back).</summary>
        public void SetShaftPosition(int axis, double turns)
        {
            Update(PartTime.Now(machine));
            if(A(axis) != null)
            {
                A(axis).Pos = turns;
                A(axis).Vel = 0;
            }
        }

        public void Reset()
        {
            for(var i = 0; i < 2; i++)
            {
                axes[i] = new Axis { Calibrated = precalibrated, EncoderReady = precalibrated };
            }
            line.Clear();
            generation++;
            link.Cancel();
            lastUpdate = PartTime.Now(machine);
        }

        private Axis A(int i) => i == 0 || i == 1 ? axes[i] : null;

        private void OnByte(byte b)
        {
            if(!link.RateMatches)
            {
                return;
            }
            if(b == '\r' || b == '\n' || b == '!')
            {
                var text = Encoding.ASCII.GetString(line.ToArray());
                line.Clear();
                Lines++;
                HandleLine(text);
                return;
            }
            if(line.Count < 255)
            {
                line.Add(b);
            }
        }

        private void HandleLine(string text)
        {
            var semi = text.IndexOf(';');
            if(semi >= 0)
            {
                text = text.Substring(0, semi);
            }
            var useChecksum = false;
            var star = text.IndexOf('*');
            if(star >= 0)
            {
                var sum = 0;
                for(var i = 0; i < star; i++)
                {
                    sum ^= text[i];
                }
                if(!int.TryParse(text.Substring(star + 1).Trim(), out var given) || given != sum)
                {
                    ChecksumErrors++;
                    return;
                }
                useChecksum = true;
                text = text.Substring(0, star);
            }
            Update(PartTime.Now(machine));
            var replies = new List<string>();
            Command(text, replies);
            foreach(var r in replies)
            {
                var s = r;
                if(useChecksum)
                {
                    var sum = 0;
                    foreach(var c in r)
                    {
                        sum ^= c;
                    }
                    s += "*" + sum.ToString(CultureInfo.InvariantCulture);
                }
                link.Send(ReplyDelay, Encoding.ASCII.GetBytes(s + "\r\n"));
            }
        }

        private const double ReplyDelay = 50e-6;    // assumed

        private void Command(string text, List<string> replies)
        {
            var t = text.Trim();
            var w = t.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
            if(t.Length == 0)
            {
                replies.Add("unknown command");
                return;
            }
            bool Num(int i, out double v)
            {
                v = 0;
                return w.Length > i && double.TryParse(w[i], NumberStyles.Float, CultureInfo.InvariantCulture, out v);
            }
            Axis Motor(out bool ok)
            {
                ok = false;
                if(w.Length < 2 || !uint.TryParse(w[1], out var n))
                {
                    return null;
                }
                ok = true;
                if(n > 1)
                {
                    replies.Add($"invalid motor {n}");
                    return null;
                }
                return axes[n];
            }
            switch(t[0])
            {
            case 'p':
            case 'q':
            case 't':
            case 'v':
            case 'c':
            case 'f':
            {
                var ax = Motor(out var ok);
                var needs = t[0] == 'f' ? 2 : 3;
                if(!ok || w.Length < needs || (t[0] != 'f' && !Num(2, out _)))
                {
                    if(!ok || w.Length < needs)
                    {
                        replies.Add("invalid command format");
                    }
                    return;
                }
                if(ax == null)
                {
                    return;
                }
                Num(2, out var a1);
                var n3 = Num(3, out var a2);
                var n4 = Num(4, out var a3);
                switch(t[0])
                {
                case 'p':
                    ax.ControlMode = 3;
                    ax.InputPos = a1;
                    if(n3) { ax.InputVel = a2; }
                    if(n4) { ax.InputTorque = a3; }
                    InputPosUpdated(ax);
                    break;
                case 'q':
                    ax.ControlMode = 3;
                    ax.InputPos = a1;
                    if(n3) { ax.VelLimit = a2; }
                    if(n4) { ax.TorqueLim = a3; }
                    InputPosUpdated(ax);
                    break;
                case 't':
                    ax.InputMode = 5;
                    ax.ControlMode = 3;
                    ax.InputPos = a1;
                    InputPosUpdated(ax);
                    break;
                case 'v':
                    ax.ControlMode = 2;
                    ax.InputVel = a1;
                    if(n3) { ax.InputTorque = a2; }
                    break;
                case 'c':
                    ax.ControlMode = 1;
                    ax.InputTorque = a1;
                    break;
                case 'f':
                    replies.Add(F(ax.Pos) + " " + F(ax.Vel));
                    break;
                }
                return;
            }
            case 'r':
            {
                if(w.Length < 2)
                {
                    replies.Add("invalid command format");
                    return;
                }
                var v = ReadProperty(w[1]);
                replies.Add(v == null ? "invalid property" : (v.Length > 9 ? v.Substring(0, 9) : v));
                return;
            }
            case 'w':
            {
                if(w.Length < 3)
                {
                    replies.Add("invalid command format");
                    return;
                }
                var r = WriteProperty(w[1], w[2]);
                if(r != null)
                {
                    replies.Add(r);
                }
                return;
            }
            case 'e':
                if(t.Length > 1 && t[1] == 's')
                {
                    var p = t.Substring(2).Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
                    if(p.Length < 3 || p[0] != "l" || !uint.TryParse(p[1], out var n) || !int.TryParse(p[2], out var count))
                    {
                        replies.Add("invalid command format");
                        return;
                    }
                    if(n > 1)
                    {
                        replies.Add($"invalid motor {n}");
                        return;
                    }
                    axes[n].Pos = (double)count / axes[n].Cpr;
                    replies.Add($"encoder set to {(uint)count}");
                    return;
                }
                replies.Add("unknown command");
                return;
            case 's':
                if(t.Length > 1)
                {
                    switch(t[1])
                    {
                    case 'r':
                        Reset();
                        break;
                    case 'c':
                        foreach(var ax in axes)
                        {
                            ax.Error = 0;
                            ax.ControllerError = 0;
                        }
                        break;
                    }
                }
                return;
            case 'i':
                replies.Add("Hardware version: 3.6-56V");
                replies.Add("Firmware version: 0.5.6");
                replies.Add("Serial number: " + SerialNumber);
                return;
            case 'h':
                this.Log(LogLevel.Warning, "ODrive: the help text is not modelled");
                return;
            default:
                replies.Add("unknown command");
                return;
            }
        }

        private static string F(double v) => v.ToString("F6", CultureInfo.InvariantCulture);

        private static string B(bool v) => v ? "1" : "0";

        private string ReadProperty(string name)
        {
            switch(name)
            {
            case "vbus_voltage": return F(VbusVoltage);
            case "fw_version_major": return "0";
            case "fw_version_minor": return "5";
            case "fw_version_revision": return "6";
            case "hw_version_major": return "3";
            case "hw_version_minor": return "6";
            case "hw_version_variant": return "56";
            }
            if(!AxisName(name, out var ax, out var rest))
            {
                return null;
            }
            switch(rest)
            {
            case "error": return ax.Error.ToString(CultureInfo.InvariantCulture);
            case "current_state": return ax.State.ToString(CultureInfo.InvariantCulture);
            case "requested_state": return ax.Requested.ToString(CultureInfo.InvariantCulture);
            case "motor.is_calibrated": return B(ax.Calibrated);
            case "motor.error": return "0";
            case "motor.config.current_lim": return F(ax.CurrentLim);
            case "motor.config.torque_constant": return F(ax.TorqueConstant);
            case "motor.config.torque_lim": return double.IsInfinity(ax.TorqueLim) ? "inf" : F(ax.TorqueLim);
            case "motor.current_control.Iq_setpoint": return F(ax.Torque / ax.TorqueConstant);
            case "encoder.is_ready": return B(ax.EncoderReady);
            case "encoder.error": return "0";
            case "encoder.pos_estimate": return F(ax.Pos);
            case "encoder.vel_estimate": return F(ax.Vel);
            case "encoder.shadow_count": return ((long)Math.Floor(ax.Pos * ax.Cpr)).ToString(CultureInfo.InvariantCulture);
            case "encoder.config.cpr": return ax.Cpr.ToString(CultureInfo.InvariantCulture);
            case "controller.error": return ax.ControllerError.ToString(CultureInfo.InvariantCulture);
            case "controller.config.control_mode": return ax.ControlMode.ToString(CultureInfo.InvariantCulture);
            case "controller.config.input_mode": return ax.InputMode.ToString(CultureInfo.InvariantCulture);
            case "controller.config.pos_gain": return F(ax.PosGain);
            case "controller.config.vel_gain": return F(ax.VelGain);
            case "controller.config.vel_integrator_gain": return F(ax.VelIntGain);
            case "controller.config.vel_limit": return F(ax.VelLimit);
            case "controller.config.vel_limit_tolerance": return F(ax.VelLimitTolerance);
            case "controller.config.vel_ramp_rate": return F(ax.VelRampRate);
            case "controller.config.enable_vel_limit": return B(ax.EnableVelLimit);
            case "controller.config.enable_overspeed_error": return B(ax.EnableOverspeed);
            case "controller.input_pos": return F(ax.InputPos);
            case "controller.input_vel": return F(ax.InputVel);
            case "controller.input_torque": return F(ax.InputTorque);
            case "controller.pos_setpoint": return F(ax.PosSet);
            case "controller.vel_setpoint": return F(ax.VelSet);
            case "controller.torque_setpoint": return F(ax.TorqueSet);
            case "controller.trajectory_done": return B(ax.TrajDone);
            case "trap_traj.config.vel_limit": return F(ax.TrapVel);
            case "trap_traj.config.accel_limit": return F(ax.TrapAccel);
            case "trap_traj.config.decel_limit": return F(ax.TrapDecel);
            }
            return null;
        }

        private string WriteProperty(string name, string value)
        {
            if(!AxisName(name, out var ax, out var rest))
            {
                return ReadProperty(name) == null ? "invalid property" : "not implemented";
            }
            var isNum = double.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out var v);
            if(!isNum)
            {
                return "not implemented";
            }
            switch(rest)
            {
            case "requested_state": RequestState(ax, (int)v); return null;
            case "controller.config.control_mode": ax.ControlMode = (int)v; return null;
            case "controller.config.input_mode": ax.InputMode = (int)v; return null;
            case "controller.config.pos_gain": ax.PosGain = v; return null;
            case "controller.config.vel_gain": ax.VelGain = v; return null;
            case "controller.config.vel_integrator_gain": ax.VelIntGain = v; return null;
            case "controller.config.vel_limit": ax.VelLimit = v; return null;
            case "controller.config.vel_limit_tolerance": ax.VelLimitTolerance = v; return null;
            case "controller.config.vel_ramp_rate": ax.VelRampRate = v; return null;
            case "controller.config.enable_vel_limit": ax.EnableVelLimit = v != 0; return null;
            case "controller.config.enable_overspeed_error": ax.EnableOverspeed = v != 0; return null;
            case "controller.input_pos": ax.InputPos = v; InputPosUpdated(ax); return null;
            case "controller.input_vel": ax.InputVel = v; return null;
            case "controller.input_torque": ax.InputTorque = v; return null;
            case "motor.config.current_lim": ax.CurrentLim = v; return null;
            case "motor.config.torque_constant": ax.TorqueConstant = v; return null;
            case "motor.config.torque_lim": ax.TorqueLim = v; return null;
            case "trap_traj.config.vel_limit": ax.TrapVel = v; return null;
            case "trap_traj.config.accel_limit": ax.TrapAccel = v; return null;
            case "trap_traj.config.decel_limit": ax.TrapDecel = v; return null;
            case "error": ax.Error = (int)v; return null;
            case "controller.error": ax.ControllerError = (int)v; return null;
            }
            return ReadProperty(name) == null ? "invalid property" : "not implemented";
        }

        private bool AxisName(string name, out Axis ax, out string rest)
        {
            ax = null;
            rest = null;
            if(name.StartsWith("axis0.", StringComparison.Ordinal))
            {
                ax = axes[0];
            }
            else if(name.StartsWith("axis1.", StringComparison.Ordinal))
            {
                ax = axes[1];
            }
            else
            {
                return false;
            }
            rest = name.Substring(6);
            return true;
        }

        private void RequestState(Axis ax, int state)
        {
            ax.Requested = state;
            var g = generation;
            switch(state)
            {
            case 1:
                ax.State = 1;
                break;
            case 3:
            case 4:
            case 7:
                if(state == 7 && !ax.Calibrated)
                {
                    ax.Error |= 1;
                    ax.State = 1;
                    break;
                }
                ax.State = state == 3 ? 4 : state;
                PartTime.After(machine, CalibrationTime, () =>
                {
                    if(g != generation || ax.State != (state == 3 ? 4 : state))
                    {
                        return;
                    }
                    if(ax.State == 4)
                    {
                        ax.Calibrated = true;
                        if(state == 3)
                        {
                            ax.State = 7;
                            PartTime.After(machine, CalibrationTime, () =>
                            {
                                if(g == generation && ax.State == 7)
                                {
                                    ax.EncoderReady = true;
                                    ax.State = 1;
                                }
                            });
                            return;
                        }
                    }
                    else
                    {
                        ax.EncoderReady = true;
                    }
                    ax.State = 1;
                });
                break;
            case 8:
                if(!ax.Calibrated || !ax.EncoderReady)
                {
                    ax.Error |= 1;  // INVALID_STATE
                    ax.State = 1;
                    break;
                }
                ax.InputPos = ax.PosSet = ax.Pos;
                ax.VelSet = ax.InputVel = 0;
                ax.TorqueSet = ax.InputTorque = 0;
                ax.Integrator = 0;
                ax.TrajDone = true;
                ax.State = 8;
                break;
            default:
                this.Log(LogLevel.Warning, "ODrive: requested state {0} not modelled", state);
                ax.Error |= 1;
                break;
            }
        }

        private void InputPosUpdated(Axis ax)
        {
            if(ax.InputMode != 5)
            {
                return;
            }
            Update(PartTime.Now(machine));
            ax.Traj = Plan(ax.PosSet, ax.VelSet, ax.InputPos, ax.TrapVel, ax.TrapAccel, ax.TrapDecel);
            ax.TrajTime = 0;
            ax.TrajDone = false;
        }

        // a trapezoidal profile from (xi, vi) to xf
        private static Trajectory Plan(double xi, double vi, double xf, double vmax, double amax, double dmax)
        {
            var tr = new Trajectory { Xi = xi, Vi = vi, Xf = xf };
            var dX = xf - xi;
            var stop = vi * vi / (2 * dmax);
            var s = dX - Math.Sign(vi) * stop >= 0 ? 1 : -1;
            tr.Ar = s * amax;
            tr.Dr = -s * dmax;
            tr.Vr = s * vmax;
            if(s * vi > s * tr.Vr)
            {
                tr.Ar = -s * amax;
            }
            tr.Ta = (tr.Vr - vi) / tr.Ar;
            tr.Td = -tr.Vr / tr.Dr;
            var dXmin = 0.5 * tr.Ta * (tr.Vr + vi) + 0.5 * tr.Td * tr.Vr;
            if(s * dX < s * dXmin)
            {
                tr.Vr = s * Math.Sqrt(Math.Max((tr.Dr * vi * vi + 2 * tr.Ar * tr.Dr * dX) / (tr.Dr - tr.Ar), 0));
                tr.Ta = Math.Max(0, (tr.Vr - vi) / tr.Ar);
                tr.Td = Math.Max(0, -tr.Vr / tr.Dr);
                tr.Tv = 0;
            }
            else
            {
                tr.Tv = (dX - dXmin) / tr.Vr;
            }
            tr.Tf = tr.Ta + tr.Tv + tr.Td;
            tr.YAccel = xi + vi * tr.Ta + 0.5 * tr.Ar * tr.Ta * tr.Ta;
            return tr;
        }

        private void Update(double now)
        {
            const double dt = 1.0 / 8000;
            while(now - lastUpdate >= dt)
            {
                lastUpdate += dt;
                foreach(var ax in axes)
                {
                    Step(ax, dt);
                }
            }
        }

        private void Step(Axis ax, double dt)
        {
            var torque = 0.0;
            if(ax.State == 8)
            {
                // input modes
                switch(ax.InputMode)
                {
                case 2:
                {
                    var maxStep = Math.Abs(ax.VelRampRate * dt);
                    ax.VelSet += Math.Max(-maxStep, Math.Min(maxStep, ax.InputVel - ax.VelSet));
                    ax.TorqueSet = ax.InputTorque;
                    break;
                }
                case 5:
                    if(!ax.TrajDone && ax.Traj != null)
                    {
                        ax.TrajTime += dt;
                        var tr = ax.Traj;
                        var t = ax.TrajTime;
                        if(t > tr.Tf)
                        {
                            ax.ControlMode = 3;
                            ax.PosSet = tr.Xf;
                            ax.VelSet = 0;
                            ax.TorqueSet = 0;
                            ax.TrajDone = true;
                        }
                        else if(t < tr.Ta)
                        {
                            ax.PosSet = tr.Xi + tr.Vi * t + 0.5 * tr.Ar * t * t;
                            ax.VelSet = tr.Vi + tr.Ar * t;
                        }
                        else if(t < tr.Ta + tr.Tv)
                        {
                            ax.PosSet = tr.YAccel + tr.Vr * (t - tr.Ta);
                            ax.VelSet = tr.Vr;
                        }
                        else
                        {
                            var td = t - tr.Tf;
                            ax.PosSet = tr.Xf + 0.5 * tr.Dr * td * td;
                            ax.VelSet = tr.Dr * td;
                        }
                    }
                    break;
                default:
                    ax.PosSet = ax.InputPos;
                    ax.VelSet = ax.InputVel;
                    ax.TorqueSet = ax.InputTorque;
                    break;
                }
                // control law
                var velLim = ax.VelLimit;
                if(ax.EnableVelLimit)
                {
                    ax.VelSet = Math.Max(-velLim, Math.Min(velLim, ax.VelSet));
                }
                torque = ax.TorqueSet;
                if(ax.ControlMode >= 2)
                {
                    var velDes = ax.VelSet;
                    if(ax.ControlMode >= 3)
                    {
                        velDes += ax.PosGain * (ax.PosSet - ax.Pos);
                    }
                    if(ax.EnableVelLimit)
                    {
                        velDes = Math.Max(-velLim, Math.Min(velLim, velDes));
                    }
                    var vErr = velDes - ax.Vel;
                    torque += ax.VelGain * vErr + ax.Integrator;
                    var tlim = Math.Min(ax.CurrentLim * ax.TorqueConstant, ax.TorqueLim);
                    var limited = Math.Abs(torque) > tlim;
                    torque = Math.Max(-tlim, Math.Min(tlim, torque));
                    if(limited)
                    {
                        ax.Integrator *= 0.99;
                    }
                    else
                    {
                        ax.Integrator += ax.VelIntGain * dt * vErr;
                    }
                }
                else if(ax.ControlMode == 1)
                {
                    var tlim = Math.Min(ax.CurrentLim * ax.TorqueConstant, ax.TorqueLim);
                    torque = Math.Max(-tlim, Math.Min(tlim, torque));
                }
                else
                {
                    torque = 0;
                }
                if(ax.EnableOverspeed && Math.Abs(ax.Vel) > ax.VelLimitTolerance * velLim)
                {
                    ax.ControllerError |= 0x01; // OVERSPEED
                    ax.Error |= 0x200;          // CONTROLLER_FAILED
                    ax.State = 1;
                    torque = 0;
                }
            }
            ax.Torque = torque;
            var acc = (torque - Damping * ax.Vel) / Inertia;
            ax.Vel += acc * dt;
            ax.Pos += ax.Vel * dt;
        }

        private class Trajectory
        {
            public double Xi, Vi, Xf, Ar, Dr, Vr, Ta, Tv, Td, Tf, YAccel;
        }

        private class Axis
        {
            public int State = 1, Requested, Error, ControllerError;
            public bool Calibrated, EncoderReady, TrajDone = true;
            public int ControlMode = 3, InputMode = 1, Cpr = 8192;
            public double PosGain = 20, VelGain = 1.0 / 6, VelIntGain = 2.0 / 6, VelLimit = 2, VelLimitTolerance = 1.2,
                VelRampRate = 1;
            public bool EnableVelLimit = true, EnableOverspeed = true;
            public double CurrentLim = 10, TorqueConstant = 0.04, TorqueLim = double.PositiveInfinity;
            public double TrapVel = 2, TrapAccel = 0.5, TrapDecel = 0.5;
            public double InputPos, InputVel, InputTorque, PosSet, VelSet, TorqueSet, Integrator;
            public double Pos, Vel, Torque, TrajTime;
            public Trajectory Traj;
        }

        private readonly IMachine machine;
        private readonly IUART uart;
        private readonly SerialLink link;
        private readonly bool precalibrated;
        private readonly Axis[] axes;
        private readonly List<byte> line = new List<byte>();
        private double lastUpdate;
        private int generation;
    }
}
