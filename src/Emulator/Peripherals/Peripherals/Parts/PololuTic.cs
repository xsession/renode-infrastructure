//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Pololu Tic stepper motor controller (T825, T834, T500, T249, 36v4) in its I2C interface, default address 14
    /// (0x0E); facts from the Tic user's guide (Pololu 0J71) sections 5.4, 6, 7, 8 and 10:
    /// <list type="bullet">
    /// <item>I2C: quick command = command byte; 7-bit write = command + 1 byte; 32-bit write = command + 4 bytes, least
    /// significant first; block read = write command + offset, then read up to 15 bytes (little-endian values).
    /// Commands: E0 set target position, E3 set target velocity, EC halt and set position, 89 halt and hold, 8C reset
    /// command timeout, 86 de-energize, 85 energize, 83 exit safe start, 8F enter safe start, B0 reset, 8A clear driver
    /// error, E6 max speed, E5 starting speed, EA max acceleration, E9 max deceleration, 94 step mode, 91 current limit,
    /// 92 decay mode, A1 get variable, A2 get variable and clear errors occurred. (Settings, homing, TTL serial and
    /// USB are not modelled.)</item>
    /// <item>Variables (section 7): 00 operation state (2 de-energized, 4 soft error, 10 normal), 01 misc flags (bit 0
    /// energized, bit 1 position uncertain), 02 error status (u16: 0 intentionally de-energized, 1 driver error, 2 low
    /// VIN, 3 kill switch, 4 required input invalid, 5 serial error, 6 command timeout, 7 safe start violation, 8 ERR
    /// line high), 04 errors occurred (u32), 09 planning mode (0 off, 1 target position, 2 target velocity), 0A target
    /// position, 0E target velocity, 12 starting speed, 16 max speed, 1A max deceleration, 1E max acceleration, 22
    /// current position, 26 current velocity, 2A acting target position, 32 device reset (0 power-up), 33 VIN (mV,
    /// <c>vin</c>), 35 up time (ms), 49 step mode, 4A current limit, 4B decay mode, 4C input state. Speeds are in
    /// microsteps per 10000 s, accelerations in microsteps per 100 s².</item>
    /// <item>Defaults (section 6): max speed 2 000 000, starting speed 0, max acceleration 40 000, max deceleration 0
    /// (= use the acceleration), full step, command timeout 1000 ms (<c>commandTimeout</c> s, 0 = off), current limit
    /// per model (T825 / T834 192 mA, T500 174 mA, T249 200 mA, 36v4 215 mA - stored as given here, not encoded).</item>
    /// <item>Errors (5.4): "intentionally de-energized" is 0 at startup; safe start violation is set while the state
    /// is not normal and so at startup (the guide implies it); "exit safe start" clears it for 200 ms and it stays
    /// clear once normal operation is reached. A command timeout is cleared (and the timer restarted) by set target
    /// position/velocity, halt and set position, halt and hold, energize, exit safe start, reset and reset command
    /// timeout. Going from normal to a soft error: the default response, decelerate to hold (target velocity 0).
    /// De-energized: no stepping.</item>
    /// <item>Motion: the step planner is approximated by integration every 1 ms: the speed moves toward the target
    /// (velocity mode) or toward a stop at the target (position mode, decelerating at the max deceleration) at the
    /// max acceleration, limited to the max speed, starting from the starting speed. The real planner's exact
    /// per-step timing is not modelled.</item>
    /// </list>
    /// <see cref="CurrentPosition"/>, <see cref="CurrentVelocity"/>, <see cref="ErrorStatus"/>,
    /// <see cref="OperationState"/>, <see cref="Energized"/>.
    /// </summary>
    public class PololuTic : II2CPeripheral
    {
        public PololuTic(IMachine machine, string model = "T825", double vin = 12, double commandTimeout = 1.0)
        {
            this.machine = machine;
            Model = model.ToUpperInvariant();
            Vin = vin;
            CommandTimeout = commandTimeout;
            Reset();
        }

        public string Model { get; }
        public double Vin { get; set; }
        public double CommandTimeout { get; set; }

        public long CurrentPosition { get { Advance(); return (long)Math.Round(position); } }
        public long CurrentVelocity { get { Advance(); return (long)Math.Round(velocity); } }
        public long TargetPosition => targetPosition;
        public long TargetVelocity => targetVelocity;
        public int PlanningMode => planning;
        public int ErrorStatus { get { Advance(); return Errors(PartTime.Now(machine)); } }
        public int OperationState { get { Advance(); return State(PartTime.Now(machine)); } }
        public bool Energized { get { Advance(); return State(PartTime.Now(machine)) == 10; } }
        public long MaxSpeed => maxSpeed;
        public long MaxAcceleration => maxAccel;
        public int StepMode => stepMode;
        public int Commands { get; private set; }

        public void Reset()
        {
            start = last = PartTime.Now(machine);
            position = velocity = 0;
            targetPosition = targetVelocity = 0;
            planning = 0;
            maxSpeed = 2000000;
            startingSpeed = 0;
            maxAccel = 40000;
            maxDecel = 0;
            stepMode = 0;
            switch(Model)
            {
            case "T500": currentLimit = 174; break;
            case "T249": currentLimit = 200; break;
            case "36V4": currentLimit = 215; break;
            default: currentLimit = 192; break;
            }
            decay = 0;
            deEnergized = false;
            safeStartSet = true;
            safeStartExit = double.NegativeInfinity;
            wasNormal = false;
            lastCommand = start;
            errorsOccurred = 0;
            readOffset = 0;
            readCommand = 0;
            Commands = 0;
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            Advance();
            var now = PartTime.Now(machine);
            Commands++;
            var c = data[0];
            long v32 = data.Length >= 5 ? (long)(int)(data[1] | data[2] << 8 | data[3] << 16 | data[4] << 24) : 0;
            var has32 = data.Length >= 5;
            switch(c)
            {
            case 0xE0: if(has32) { targetPosition = v32; planning = 1; Clear(now); } break;
            case 0xE3: if(has32) { targetVelocity = Math.Max(-500000000, Math.Min(500000000, v32)); planning = 2; Clear(now); } break;
            case 0xEC: if(has32) { position = v32; velocity = 0; planning = 0; Clear(now); } break;
            case 0x89: velocity = 0; planning = 0; Clear(now); break;
            case 0x8C: lastCommand = now; timedOut = false; break;
            case 0x86: deEnergized = true; break;
            case 0x85: deEnergized = false; Clear(now); break;
            case 0x83: safeStartExit = now; Clear(now); break;
            case 0x8F: safeStartSet = true; safeStartExit = double.NegativeInfinity; break;
            case 0xB0:
                velocity = 0; planning = 0; Clear(now);
                safeStartSet = true; safeStartExit = double.NegativeInfinity; wasNormal = false;
                break;
            case 0x8A: break;
            case 0xE6: if(has32) maxSpeed = Math.Max(0, Math.Min(500000000, v32)); break;
            case 0xE5: if(has32) startingSpeed = Math.Max(0, Math.Min(500000000, v32)); break;
            case 0xEA: if(has32) maxAccel = Math.Max(100, v32); break;
            case 0xE9: if(has32) maxDecel = v32 == 0 ? 0 : Math.Max(100, v32); break;
            case 0x94: if(data.Length > 1) stepMode = data[1] & 0x7F; break;
            case 0x91: if(data.Length > 1) currentLimit = data[1] & 0x7F; break;
            case 0x92: if(data.Length > 1) decay = data[1] & 0x7F; break;
            case 0xA1:
            case 0xA2:
                readCommand = c;
                readOffset = data.Length > 1 ? data[1] : 0;
                break;
            }
            Advance();
        }

        public byte[] Read(int count = 1)
        {
            Advance();
            var vars = Variables();
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                var k = readOffset + i;
                r[i] = k < vars.Length ? vars[k] : (byte)0;
            }
            readOffset += count;
            if(readCommand == 0xA2)
            {
                errorsOccurred = 0;
                readCommand = 0xA1;
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        private void Clear(double now)
        {
            lastCommand = now;
            timedOut = false;
        }

        private int Errors(double now)
        {
            var e = 0;
            if(deEnergized) e |= 1;
            if(timedOut) e |= 1 << 6;
            if(safeStartSet && now - safeStartExit > 0.2) e |= 1 << 7;
            return e;
        }

        private int State(double now)
        {
            var e = Errors(now);
            if(deEnergized)
            {
                return 2;
            }
            return e == 0 ? 10 : 4;
        }

        private void Advance()
        {
            var now = PartTime.Now(machine);
            while(last < now)
            {
                var dt = Math.Min(Step, now - last);
                var t = last + dt;
                if(CommandTimeout > 0 && t - lastCommand >= CommandTimeout && !timedOut)
                {
                    timedOut = true;
                }
                var e = Errors(t);
                // safe start: once normal operation is reached while the exit is active, the violation stays clear
                if(safeStartSet && t - safeStartExit <= 0.2 && (e & ~(1 << 7)) == 0)
                {
                    safeStartSet = false;
                    e = Errors(t);
                }
                var normal = e == 0;
                if(wasNormal && !normal && !deEnergized)
                {
                    // decelerate to hold
                    planning = 2;
                    targetVelocity = 0;
                }
                if(!normal && e != 0)
                {
                    safeStartSet = true;
                    safeStartExit = double.NegativeInfinity;
                }
                wasNormal = normal;
                var run = normal || (!deEnergized && planning == 2 && targetVelocity == 0);
                if(!run || deEnergized)
                {
                    if(deEnergized)
                    {
                        velocity = 0;
                    }
                    last = t;
                    continue;
                }
                Plan(dt);
                last = t;
            }
        }

        private void Plan(double dt)
        {
            // units: microsteps/s and microsteps/s²
            var vmax = maxSpeed / 10000.0;
            var acc = maxAccel / 100.0;
            var dec = (maxDecel == 0 ? maxAccel : maxDecel) / 100.0;
            var v = velocity / 10000.0;
            double target;
            if(planning == 2)
            {
                target = Math.Max(-vmax, Math.Min(vmax, targetVelocity / 10000.0));
            }
            else if(planning == 1)
            {
                var dist = targetPosition - position;
                var stop = v * v / (2 * dec);
                if(Math.Abs(dist) < 0.5 && Math.Abs(v) < dec * dt + startingSpeed / 10000.0)
                {
                    position = targetPosition;
                    velocity = 0;
                    return;
                }
                target = Math.Sign(dist) * vmax;
                if(Math.Sign(dist) == Math.Sign(v) && stop >= Math.Abs(dist))
                {
                    target = 0;
                }
            }
            else
            {
                return;
            }
            var vs = startingSpeed / 10000.0;
            double nv;
            if(Math.Abs(target - v) <= vs && Math.Abs(v) <= vs && Math.Abs(target) <= vs)
            {
                nv = target;
            }
            else
            {
                var slowing = Math.Abs(target) < Math.Abs(v) || Math.Sign(target) != Math.Sign(v);
                var a = slowing ? dec : acc;
                nv = target > v ? Math.Min(target, v + a * dt) : Math.Max(target, v - a * dt);
                if(Math.Abs(nv) < vs && Math.Abs(target) >= vs && Math.Sign(target) == Math.Sign(nv == 0 ? target : nv))
                {
                    nv = Math.Sign(target) * vs;
                }
            }
            var np = position + (v + nv) / 2 * dt;
            if(planning == 1 && (targetPosition - position) * (targetPosition - np) <= 0)
            {
                np = targetPosition;
                nv = 0;
            }
            position = np;
            velocity = nv * 10000.0;
        }

        private byte[] Variables()
        {
            var now = PartTime.Now(machine);
            var b = new byte[0x4D];
            var e = Errors(now);
            b[0] = (byte)State(now);
            b[1] = (byte)(State(now) == 10 ? 1 : 0);
            Put(b, 0x02, e, 2);
            Put(b, 0x04, errorsOccurred | e, 4);
            b[0x09] = (byte)planning;
            Put(b, 0x0A, targetPosition, 4);
            Put(b, 0x0E, targetVelocity, 4);
            Put(b, 0x12, startingSpeed, 4);
            Put(b, 0x16, maxSpeed, 4);
            Put(b, 0x1A, maxDecel, 4);
            Put(b, 0x1E, maxAccel, 4);
            Put(b, 0x22, (long)Math.Round(position), 4);
            Put(b, 0x26, (long)Math.Round(velocity), 4);
            Put(b, 0x2A, targetPosition, 4);
            b[0x32] = 0;
            Put(b, 0x33, (long)Math.Round(Vin * 1000), 2);
            Put(b, 0x35, (long)((now - start) * 1000), 4);
            b[0x49] = (byte)stepMode;
            b[0x4A] = (byte)Math.Min(255, currentLimit);
            b[0x4B] = (byte)decay;
            b[0x4C] = (byte)(planning == 1 ? 3 : planning == 2 ? 4 : 2);
            return b;
        }

        private static void Put(byte[] b, int at, long v, int n)
        {
            for(var i = 0; i < n; i++)
            {
                b[at + i] = (byte)(v >> (8 * i));
            }
        }

        private const double Step = 0.001;

        private readonly IMachine machine;
        private double position, velocity, start, last, lastCommand, safeStartExit;
        private long targetPosition, targetVelocity, maxSpeed, startingSpeed, maxAccel, maxDecel;
        private int planning, stepMode, currentLimit, decay, readOffset, errorsOccurred;
        private byte readCommand;
        private bool deEnergized, safeStartSet, wasNormal, timedOut;
    }
}
