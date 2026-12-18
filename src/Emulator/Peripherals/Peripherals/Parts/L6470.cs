//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// ST L6470 dSPIN: stepper driver with a motion engine, controlled over SPI (data sheet DocID16737 Rev 7, March 2015).
    /// Register it on the SPI bus at its CS pin; <c>devices</c> &gt; 1 makes it a daisy chain of that many L6470 on one CS
    /// (figure 18: SDO of device k into SDI of device k + 1; the MCU's MOSI feeds device 0, MISO comes from the last).
    /// GPIO inputs (shared by the chain): 0 STBY\RST (low = standby/reset; default high), 1 SW (switch to ground = low;
    /// pulled up: default high), 2 STCK (step clock). Outputs <see cref="Busy"/> (BUSY\SYNC, open drain, low while any
    /// device executes a command - the pins wired together, 6.17.1) and <see cref="Flag"/> (FLAG, open drain, low while
    /// any device has an alarm enabled in ALARM_EN - or-wired, 6.18).
    /// <para>SPI (7, 9.2): 8-bit frames, CS high after every byte (in a chain: after every byte per device); a byte is
    /// taken when CS rises, and what a device answers is shifted out during the next frame: all zero except for GetParam
    /// and GetStatus (whose answer bytes follow the command byte, MSB first, while the host sends NOP). A command byte
    /// sent while an answer is still pending aborts that answer. More bytes than devices in one CS-low frame shift
    /// through: each device keeps the last byte it saw.</para>
    /// <para>Registers (table 9, units 9.1): ABS_POS 01 (22 bit, microsteps), EL_POS 02, MARK 03, SPEED 04 (read only,
    /// step/tick · 2^-28), ACC 05 / DEC 06 (2^-40 step/tick², reset 0x08A = 2008 step/s²), MAX_SPEED 07 (2^-18, 0x041 =
    /// 991.8 step/s), MIN_SPEED 08 (2^-24, bit 12 LSPD_OPT), KVAL_HOLD/RUN/ACC/DEC 09-0C (0x29), INT_SPEED 0D, ST_SLP 0E,
    /// FN_SLP_ACC 0F, FN_SLP_DEC 10, K_THERM 11, ADC_OUT 12 (read only), OCD_TH 13 (0x8: 3.38 A), STALL_TH 14, FS_SPD 15,
    /// STEP_MODE 16 (0x07: 1/128), ALARM_EN 17 (0xFF), CONFIG 18 (0x2E88), STATUS 19 (read only). Writing a WS register
    /// (ABS_POS, EL_POS, ACC, DEC, MIN_SPEED, ALARM_EN) while the motor runs, a WH register (INT_SPEED, ST_SLP,
    /// FN_SLP_*, STEP_MODE, CONFIG) outside High Z or a read-only one: NOTPERF_CMD. A tick is 250 ns.</para>
    /// <para>Commands (table 38): NOP, SetParam, GetParam, Run, StepClock, Move, GoTo, GoTo_DIR, GoUntil, ReleaseSW,
    /// GoHome, GoMark, ResetPos, ResetDevice, SoftStop, HardStop, SoftHiZ, HardHiZ, GetStatus. Unknown command codes and
    /// register addresses: WRONG_CMD. Move and StepClock while the motor is not stopped, GoTo/GoTo_DIR/GoHome/GoMark while
    /// BUSY: NOTPERF_CMD. Any motion command leaves High Z.</para>
    /// <para>Motion: speeds in full steps/s (whatever the step mode), positions in microsteps of STEP_MODE. A positioning
    /// command starts at MIN_SPEED, accelerates with ACC up to MAX_SPEED and decelerates with DEC to arrive at the target;
    /// Run accelerates (or decelerates) to its speed, clamped to MIN_SPEED..MAX_SPEED, and turning round decelerates to
    /// zero first; SoftStop decelerates to MIN_SPEED and stops; HardStop stops at once; GoTo takes the shorter way round
    /// the 22-bit position. BUSY is low until the target position or, for Run, the target speed is reached. The SW input
    /// (falling edge = switch turn-on: SW_EVN) makes a HardStop with SW_MODE = 0 (CONFIG bit 4, the default) and ends a
    /// GoUntil (ACT: reset ABS_POS or copy it to MARK, then SoftStop - HardStop with SW_MODE = 0); ReleaseSW runs at
    /// MIN_SPEED (at least 5 step/s) until SW opens, then does its ACT and a HardStop. In step-clock mode each STCK rising
    /// edge moves one microstep.</para>
    /// <para>STATUS (table 34): HiZ, BUSY (low = busy), SW_F (1 = switch closed), SW_EVN, DIR (1 = forward), MOT_STATUS
    /// (00 stopped, 01 acceleration, 10 deceleration, 11 constant speed), NOTPERF_CMD, WRONG_CMD, UVLO (low = under-voltage
    /// or reset), TH_WRN, TH_SD, OCD, STEP_LOSS_A/B (all active low), SCK_MOD. The latched flags are cleared by GetStatus
    /// (not by GetParam(STATUS)). After power-up and reset the UVLO flag is low (and so FLAG) and the bridges are High Z.
    /// Protections: VS (<see cref="Supply"/>) below VSthOff 7.2 V: UVLO flag, High Z, no motion commands until VS is over
    /// VSthOn 8.2 V (typical values, table 5); <see cref="DieTemperature"/> over 130 °C: TH_WRN; over 160 °C: TH_SD and
    /// High Z until below 130 °C. With <c>windingResistance</c> &gt; 0 the phase current peak is taken as VS · KVAL / 256 /
    /// R (KVAL_HOLD/RUN/ACC/DEC by the motion state; back-EMF, BEMF compensation and K_THERM are not modelled): over
    /// (OCD_TH + 1) · 375 mA raises OCD, and with OC_SD (CONFIG bit 7, the default) the bridges go High Z until GetStatus.
    /// Stall detection (STEP_LOSS), the ADC input (ADC_OUT reads 0), the PWM frequency, slew rate and the clock options are
    /// not modelled.</para>
    /// <para>For tests: <see cref="AbsPos"/>, <see cref="Speed"/> (full steps/s, signed), <see cref="Angle"/> (degrees, a
    /// motor with <c>stepsPerRev</c> full steps), <see cref="State"/>, <see cref="StatusRegister"/>; methods
    /// <c>Position(device)</c>, <c>SpeedOf(device)</c>; <see cref="Events"/>.</para>
    /// </summary>
    public class L6470 : ISPIPeripheral, IGPIOReceiver
    {
        public L6470(IMachine machine, int devices = 1, double supply = 12, int stepsPerRev = 200,
            double windingResistance = 0)
        {
            this.machine = machine;
            count = Math.Max(1, devices);
            vs = supply;
            StepsPerRev = stepsPerRev;
            WindingResistance = windingResistance;
            Busy = new GPIO();
            Flag = new GPIO();
            chain = Enumerable.Range(0, count).Select(i => new Device(this, i)).ToArray();
            preOut = new byte[count];
            Reset();
        }

        public GPIO Busy { get; }
        public GPIO Flag { get; }

        public int StepsPerRev { get; set; }
        public double WindingResistance { get; set; }

        public double Supply
        {
            get => vs;
            set
            {
                Advance();
                vs = value;
                foreach(var d in chain)
                {
                    d.CheckSupply();
                }
                Outputs();
            }
        }

        public double DieTemperature
        {
            get => temperature;
            set
            {
                Advance();
                temperature = value;
                foreach(var d in chain)
                {
                    d.CheckTemperature();
                }
                Outputs();
            }
        }

        /// <summary>ABS_POS of device 0 (microsteps, signed 22 bit).</summary>
        public double AbsPos => Position(0);

        /// <summary>Speed of device 0, full steps/s, negative in reverse.</summary>
        public double Speed => SpeedOf(0);

        /// <summary>Shaft angle of device 0's motor in degrees (from ABS_POS).</summary>
        public double Angle
        {
            get
            {
                Advance();
                return chain[0].FullSteps * 360.0 / StepsPerRev;
            }
        }

        public string State
        {
            get
            {
                Advance();
                return chain[0].StateName;
            }
        }

        /// <summary>STATUS of device 0 (read without clearing).</summary>
        public int StatusRegister
        {
            get
            {
                Advance();
                return chain[0].Status();
            }
        }

        public double Position(int device)
        {
            Advance();
            return chain[device].AbsPos();
        }

        public double SpeedOf(int device)
        {
            Advance();
            return chain[device].Velocity;
        }

        public string Events => string.Join(",", events);

        public void Reset()
        {
            last = PartTime.Now(machine);
            standby = !(pinStby = true);
            pinSw = true;
            pinStck = false;
            frame.Clear();
            Array.Clear(preOut, 0, preOut.Length);
            events.Clear();
            foreach(var d in chain)
            {
                d.PowerUp();
            }
            tickArmed = false;
            Outputs();
        }

        public byte Transmit(byte data)
        {
            var i = frame.Count;
            frame.Add(data);
            if(i < count)
            {
                return preOut[count - 1 - i];
            }
            return frame[i - count];
        }

        public void FinishTransmission()
        {
            var n = frame.Count;
            if(n == 0)
            {
                return;
            }
            Advance();
            for(var d = 0; d < count; d++)
            {
                var k = n - 1 - d;
                if(k < 0)
                {
                    break;
                }
                preOut[d] = standby ? (byte)0 : chain[d].Byte(frame[k]);
            }
            frame.Clear();
            Outputs();
            Arm();
        }

        public void OnGPIO(int number, bool value)
        {
            Advance();
            switch(number)
            {
            case 0:
                if(value == pinStby)
                {
                    return;
                }
                pinStby = value;
                if(!value)
                {
                    standby = true;
                    foreach(var d in chain)
                    {
                        d.PowerUp();
                    }
                    Log("STANDBY");
                }
                else
                {
                    standby = false;
                    Log("WAKE");
                }
                break;
            case 1:
                if(value == pinSw)
                {
                    return;
                }
                pinSw = value;
                foreach(var d in chain)
                {
                    d.Switch(!value);
                }
                break;
            case 2:
                if(value && !pinStck)
                {
                    foreach(var d in chain)
                    {
                        d.StepClock();
                    }
                }
                pinStck = value;
                break;
            default:
                return;
            }
            Outputs();
            Arm();
        }

        private void Outputs()
        {
            Busy.Set(standby || !chain.Any(d => d.IsBusy));
            Flag.Set(!chain.Any(d => d.FlagActive));
        }

        // brings every device's motion up to the present time in steps of at most 50 µs
        private void Advance()
        {
            var now = PartTime.Now(machine);
            var dt = now - last;
            if(dt <= 0)
            {
                return;
            }
            last = now;
            if(standby)
            {
                return;
            }
            var steps = (int)Math.Ceiling(dt / MaxStep);
            var h = dt / steps;
            for(var s = 0; s < steps; s++)
            {
                var moving = false;
                foreach(var d in chain)
                {
                    moving |= d.Step(h);
                }
                if(!moving)
                {
                    break;
                }
            }
        }

        // a periodic look while anything moves, so that BUSY, FLAG and the positions follow without SPI traffic
        private void Arm()
        {
            if(tickArmed || !chain.Any(d => d.Moving))
            {
                return;
            }
            tickArmed = true;
            PartTime.After(machine, Tick, () =>
            {
                tickArmed = false;
                Advance();
                Outputs();
                Arm();
            });
        }

        private void Log(string e)
        {
            if(events.Count < 200)
            {
                events.Add(e);
            }
        }

        private const double MaxStep = 50e-6, Tick = 200e-6, TickSeconds = 250e-9;

        private readonly IMachine machine;
        private readonly int count;
        private readonly Device[] chain;
        private readonly byte[] preOut;
        private readonly List<byte> frame = new List<byte>();
        private readonly List<string> events = new List<string>();
        private double vs, temperature = 25, last;
        private bool standby, pinStby = true, pinSw = true, pinStck, tickArmed;

        private enum Motion { Stopped, Run, Position, Stop, StepClock, GoUntil, ReleaseSw }

        private class Device
        {
            public Device(L6470 owner, int index)
            {
                this.owner = owner;
                this.index = index;
            }

            public void PowerUp()
            {
                Array.Clear(reg, 0, reg.Length);
                reg[0x05] = 0x08A;
                reg[0x06] = 0x08A;
                reg[0x07] = 0x041;
                reg[0x09] = reg[0x0A] = reg[0x0B] = reg[0x0C] = 0x29;
                reg[0x0D] = 0x0408;
                reg[0x0E] = 0x19;
                reg[0x0F] = reg[0x10] = 0x29;
                reg[0x13] = 0x8;
                reg[0x14] = 0x40;
                reg[0x15] = 0x027;
                reg[0x16] = 0x07;
                reg[0x17] = 0xFF;
                reg[0x18] = 0x2E88;
                pos = 0;
                v = 0;
                motion = Motion.Stopped;
                motStatus = 0;
                hiZ = true;
                busy = false;
                forward = false;                    // DIR after a reset: not stated; reverse assumed
                flags = 0;
                uvloLatched = true;                 // forced low by a reset (power-up included)
                CheckSupply();
                CheckTemperature();
                cmd = -1;
                need = 0;
                args.Clear();
                answer.Clear();
                stopToHiZ = false;
            }

            public bool Moving => motion != Motion.Stopped && motion != Motion.StepClock;
            public bool IsBusy => busy;
            public double Velocity => forward || v == 0 ? v : -v;
            public double FullSteps => pos;

            public string StateName => hiZ ? "hiz" : motion.ToString().ToLowerInvariant();

            public bool FlagActive
            {
                get
                {
                    var en = reg[0x17];
                    return ((en & 0x01) != 0 && (flags & OcdFlag) != 0)
                        || ((en & 0x02) != 0 && (flags & ThSdFlag) != 0)
                        || ((en & 0x04) != 0 && (flags & ThWrnFlag) != 0)
                        || ((en & 0x08) != 0 && uvloLatched)
                        || ((en & 0x40) != 0 && (flags & SwEvnFlag) != 0)
                        || ((en & 0x80) != 0 && (flags & (WrongFlag | NotPerfFlag)) != 0);
                }
            }

            public long AbsPos()
            {
                var micro = (long)Math.Round(pos * Micro);
                return Wrap22(micro);
            }

            public int Status()
            {
                var s = 0;
                if(hiZ)
                {
                    s |= 1;
                }
                if(!busy)
                {
                    s |= 2;
                }
                if(!owner.pinSw)
                {
                    s |= 4;
                }
                if((flags & SwEvnFlag) != 0)
                {
                    s |= 8;
                }
                if(forward)
                {
                    s |= 0x10;
                }
                s |= motStatus << 5;
                if((flags & NotPerfFlag) != 0)
                {
                    s |= 0x80;
                }
                if((flags & WrongFlag) != 0)
                {
                    s |= 0x100;
                }
                if(!uvloLatched)
                {
                    s |= 0x200;
                }
                if((flags & ThWrnFlag) == 0)
                {
                    s |= 0x400;
                }
                if((flags & ThSdFlag) == 0)
                {
                    s |= 0x800;
                }
                if((flags & OcdFlag) == 0)
                {
                    s |= 0x1000;
                }
                s |= 0x6000;                        // STEP_LOSS_A/B: no stall (not modelled)
                if(motion == Motion.StepClock)
                {
                    s |= 0x8000;
                }
                return s;
            }

            public void CheckSupply()
            {
                if(!underVoltage && owner.vs < VsOff)
                {
                    underVoltage = true;
                    uvloLatched = true;
                    HardHiZ();
                    owner.Log("UVLO" + Suffix);
                }
                else if(underVoltage && owner.vs >= VsOn)
                {
                    underVoltage = false;
                }
            }

            public void CheckTemperature()
            {
                var t = owner.temperature;
                if(t > ThWrn)
                {
                    flags |= ThWrnFlag;
                    warning = true;
                }
                else
                {
                    warning = false;
                }
                if(!shutdown && t > ThSd)
                {
                    shutdown = true;
                    flags |= ThSdFlag;
                    HardHiZ();
                    owner.Log("TH_SD" + Suffix);
                }
                else if(shutdown && t < ThWrn)
                {
                    shutdown = false;
                }
            }

            // one byte from the host; returns what this device shifts out in the next frame
            public byte Byte(byte b)
            {
                if(need > 0)
                {
                    args.Add(b);
                    need--;
                    if(need == 0)
                    {
                        Execute();
                    }
                    return Next();
                }
                if(answer.Count > 0)
                {
                    if(b == 0)
                    {
                        return Next();              // the host's NOP while the answer goes out
                    }
                    answer.Clear();                 // a new command aborts the pending answer
                }
                Command(b);
                return Next();
            }

            public void Switch(bool closed)
            {
                if(!closed)
                {
                    if(motion == Motion.ReleaseSw)
                    {
                        SwitchAction(releaseAct);
                        HardStop();
                    }
                    return;
                }
                flags |= SwEvnFlag;
                if(motion == Motion.GoUntil)
                {
                    SwitchAction(untilAct);
                    if((reg[0x18] & 0x10) == 0)
                    {
                        HardStop();
                    }
                    else
                    {
                        SoftStop(false);
                    }
                    owner.Log("SW-GOUNTIL" + Suffix);
                    return;
                }
                if((reg[0x18] & 0x10) == 0 && motion != Motion.Stopped && motion != Motion.ReleaseSw)
                {
                    HardStop();
                    owner.Log("SW-HARDSTOP" + Suffix);
                }
            }

            public void StepClock()
            {
                if(motion != Motion.StepClock)
                {
                    return;
                }
                pos += (forward ? 1.0 : -1.0) / Micro;
            }

            // one step of the motion engine; true while moving
            public bool Step(double h)
            {
                if(motion == Motion.Stopped || motion == Motion.StepClock)
                {
                    return false;
                }
                var before = v;
                var a = Acc;
                var d = Dec;
                var vmin = MinSpeed;
                switch(motion)
                {
                case Motion.Run:
                case Motion.GoUntil:
                case Motion.ReleaseSw:
                {
                    var target = runSpeed;
                    var wantForward = runForward;
                    if(v > 0 && forward != wantForward)
                    {
                        v = Math.Max(0, v - d * h);
                        Advance(before, h);
                        if(v == 0)
                        {
                            forward = wantForward;
                        }
                        break;
                    }
                    forward = wantForward;
                    if(v < vmin && v < target)
                    {
                        v = Math.Min(vmin, target);
                        before = v;
                    }
                    if(v < target)
                    {
                        v = Math.Min(target, v + a * h);
                    }
                    else if(v > target)
                    {
                        v = Math.Max(target, v - d * h);
                    }
                    Advance(before, h);
                    if(motion == Motion.Run && v == target && busy)
                    {
                        busy = false;               // Run: BUSY until the target speed is reached
                    }
                    break;
                }
                case Motion.Position:
                {
                    var r = targetPos - pos;
                    var wantForward = r >= 0;
                    if(v > 0 && forward != wantForward)
                    {
                        v = Math.Max(0, v - d * h);
                        Advance(before, h);
                        if(v == 0)
                        {
                            forward = wantForward;
                        }
                        break;
                    }
                    forward = wantForward;
                    var dist = Math.Abs(r);
                    if(dist <= 1e-9)
                    {
                        Finish();
                        break;
                    }
                    if(v < vmin)
                    {
                        v = vmin;
                        before = v;
                    }
                    var allowed = Math.Sqrt(vmin * vmin + 2 * d * dist);
                    var next = Math.Min(Math.Min(v + a * h, MaxSpeed), allowed);
                    if(next < 1e-6)
                    {
                        next = Math.Min(allowed, 1e-3);
                    }
                    v = next;
                    var move = 0.5 * (before + v) * h;
                    if(move <= 0)
                    {
                        move = v * h;
                    }
                    if(move >= dist)
                    {
                        pos = targetPos;
                        Finish();
                        before = 1;                 // reported as deceleration until here
                        break;
                    }
                    pos += forward ? move : -move;
                    break;
                }
                case Motion.Stop:
                    v = Math.Max(0, v - d * h);
                    Advance(before, h);
                    if(v <= vmin)
                    {
                        Finish();
                        if(stopToHiZ)
                        {
                            hiZ = true;
                        }
                    }
                    break;
                }
                motStatus = motion == Motion.Stopped ? 0 : v > before + 1e-9 ? 1 : v < before - 1e-9 ? 2 : 3;
                CheckCurrent();
                return motion != Motion.Stopped;
            }

            private void Advance(double before, double h)
            {
                var move = 0.5 * (before + v) * h;
                pos += forward ? move : -move;
            }

            private void Finish()
            {
                v = 0;
                motion = Motion.Stopped;
                motStatus = 0;
                busy = false;
                CheckCurrent();
            }

            private void CheckCurrent()
            {
                if(owner.WindingResistance <= 0 || hiZ)
                {
                    return;
                }
                int kval;
                switch(motStatus)
                {
                case 0: kval = reg[0x09]; break;
                case 1: kval = reg[0x0B]; break;
                case 2: kval = reg[0x0C]; break;
                default: kval = reg[0x0A]; break;
                }
                var peak = owner.vs * kval / 256.0 / owner.WindingResistance;
                var limit = ((reg[0x13] & 15) + 1) * 0.375;
                if(peak > limit)
                {
                    if((flags & OcdFlag) == 0)
                    {
                        owner.Log("OCD" + Suffix);
                    }
                    flags |= OcdFlag;
                    ocdActive = true;
                    if((reg[0x18] & 0x80) != 0)
                    {
                        HardHiZ();
                    }
                }
                else
                {
                    ocdActive = false;
                }
            }

            private byte Next() => answer.Count > 0 ? answer.Dequeue() : (byte)0;

            private void Command(byte b)
            {
                cmd = b;
                args.Clear();
                need = 0;
                if(b == 0x00)
                {
                    return;                         // NOP
                }
                if((b & 0xE0) == 0x00 || (b & 0xE0) == 0x20)
                {
                    var p = b & 0x1F;
                    if(p < 1 || p > 0x19)
                    {
                        Wrong();
                        return;
                    }
                    if((b & 0xE0) == 0x20)
                    {
                        // GetParam: the answer follows
                        var value = ReadParam(p);
                        var len = Bytes[p];
                        for(var i = len - 1; i >= 0; i--)
                        {
                            answer.Enqueue((byte)(value >> (8 * i)));
                        }
                        return;
                    }
                    need = Bytes[p];
                    return;
                }
                switch(b & 0xFE)
                {
                case 0x50: case 0x40: case 0x60 & 0xFE: case 0x68:
                    need = 3;
                    return;
                case 0x58:
                    if(Moving || v != 0)
                    {
                        NotPerf();
                        return;
                    }
                    forward = (b & 1) != 0;
                    hiZ = false;
                    motion = Motion.StepClock;
                    busy = false;
                    owner.Log("STEPCLOCK" + Suffix);
                    return;
                }
                if((b & 0xF2) == 0x82)
                {
                    need = 3;                       // GoUntil
                    return;
                }
                if((b & 0xF2) == 0x92)
                {
                    ReleaseSw((b & 8) != 0, (b & 1) != 0);
                    return;
                }
                switch(b)
                {
                case 0x70: GoTo(0, null); return;
                case 0x78: GoTo(Signed22(reg[0x03]), null); return;
                case 0xD8:
                    pos = 0;
                    return;
                case 0xC0:
                    PowerUp();
                    owner.Log("RESETDEVICE" + Suffix);
                    return;
                case 0xB0: SoftStop(false); return;
                case 0xB8: HardStop(); return;
                case 0xA0: SoftStop(true); return;
                case 0xA8: HardHiZ(); return;
                case 0xD0:
                    var s = Status();
                    answer.Enqueue((byte)(s >> 8));
                    answer.Enqueue((byte)s);
                    // GetStatus releases the latched flags (those whose condition has gone)
                    flags = 0;
                    if(warning)
                    {
                        flags |= ThWrnFlag;
                    }
                    if(shutdown)
                    {
                        flags |= ThSdFlag;
                    }
                    if(ocdActive)
                    {
                        flags |= OcdFlag;
                    }
                    uvloLatched = underVoltage;
                    return;
                }
                Wrong();
            }

            private void Execute()
            {
                var b = cmd;
                var value = 0;
                foreach(var x in args)
                {
                    value = (value << 8) | x;
                }
                if((b & 0xE0) == 0x00)
                {
                    WriteParam(b & 0x1F, value);
                    return;
                }
                if((b & 0xFE) == 0x50)
                {
                    Run((b & 1) != 0, value & 0xFFFFF);
                    return;
                }
                if((b & 0xFE) == 0x40)
                {
                    if(motion != Motion.Stopped || v != 0)
                    {
                        NotPerf();
                        return;
                    }
                    var n = value & 0x3FFFFF;
                    var dirForward = (b & 1) != 0;
                    if(!CanMove())
                    {
                        return;
                    }
                    StartPosition(pos + (dirForward ? n : -n) / (double)Micro);
                    owner.Log("MOVE" + Suffix);
                    return;
                }
                if(b == 0x60)
                {
                    GoTo(Signed22(value & 0x3FFFFF), null);
                    return;
                }
                if((b & 0xFE) == 0x68)
                {
                    GoTo(Signed22(value & 0x3FFFFF), (b & 1) != 0);
                    return;
                }
                if((b & 0xF2) == 0x82)
                {
                    GoUntil((b & 8) != 0, (b & 1) != 0, value & 0xFFFFF);
                }
            }

            private bool CanMove()
            {
                if(underVoltage || shutdown || (ocdActive && (reg[0x18] & 0x80) != 0))
                {
                    NotPerf();
                    return false;
                }
                hiZ = false;
                return true;
            }

            private void Run(bool fwd, int spd)
            {
                if(!CanMove())
                {
                    return;
                }
                runForward = fwd;
                runSpeed = Clamp(spd * SpeedUnit);
                if(motion == Motion.Stopped)
                {
                    forward = fwd;
                }
                motion = Motion.Run;
                busy = true;
                owner.Log("RUN" + Suffix);
            }

            private void GoTo(long target, bool? dir)
            {
                if(busy)
                {
                    NotPerf();
                    return;
                }
                if(!CanMove())
                {
                    return;
                }
                var here = AbsPos();
                long delta;
                if(dir == null)
                {
                    delta = Wrap22(target - here);              // the shorter way
                }
                else
                {
                    delta = (target - here) & 0x3FFFFF;
                    if(dir == false && delta != 0)
                    {
                        delta -= 0x400000;
                    }
                }
                StartPosition(pos + delta / (double)Micro);
                owner.Log("GOTO" + Suffix);
            }

            private void GoUntil(bool act, bool fwd, int spd)
            {
                if(!CanMove())
                {
                    return;
                }
                untilAct = act;
                runForward = fwd;
                runSpeed = Clamp(spd * SpeedUnit);
                if(motion == Motion.Stopped)
                {
                    forward = fwd;
                }
                motion = Motion.GoUntil;
                busy = true;
                owner.Log("GOUNTIL" + Suffix);
            }

            private void ReleaseSw(bool act, bool fwd)
            {
                if(!CanMove())
                {
                    return;
                }
                if(owner.pinSw)
                {
                    SwitchAction(act);              // already open
                    HardStop();
                    return;
                }
                releaseAct = act;
                runForward = fwd;
                var lspd = (reg[0x08] & 0x1000) != 0;
                runSpeed = MinSpeed < 5 || lspd ? 5 : MinSpeed;
                forward = fwd;
                motion = Motion.ReleaseSw;
                busy = true;
                owner.Log("RELEASESW" + Suffix);
            }

            private void SwitchAction(bool act)
            {
                if(act)
                {
                    reg[0x03] = (int)(AbsPos() & 0x3FFFFF);
                }
                else
                {
                    pos = 0;
                }
            }

            private void StartPosition(double target)
            {
                targetPos = target;
                motion = Motion.Position;
                busy = Math.Abs(target - pos) > 1e-12 || v != 0;
                if(!busy)
                {
                    motion = Motion.Stopped;
                }
            }

            private void SoftStop(bool toHiZ)
            {
                hiZ = hiZ && !CanLeaveHiZ();
                stopToHiZ = toHiZ;
                if(motion == Motion.Stopped || motion == Motion.StepClock || v == 0)
                {
                    Finish();
                    hiZ = toHiZ || hiZ;
                    return;
                }
                motion = Motion.Stop;
                busy = true;
            }

            private void HardStop()
            {
                hiZ = hiZ && !CanLeaveHiZ();
                Finish();
            }

            private void HardHiZ()
            {
                Finish();
                hiZ = true;
            }

            private bool CanLeaveHiZ() => !(underVoltage || shutdown || (ocdActive && (reg[0x18] & 0x80) != 0));

            private int ReadParam(int p)
            {
                switch(p)
                {
                case 0x01: return (int)(AbsPos() & 0x3FFFFF);
                case 0x04: return (int)Math.Min(0xFFFFF, Math.Round(v / SpeedUnit));
                case 0x12: return 0;
                case 0x19: return Status();
                default: return reg[p] & Mask[p];
                }
            }

            private void WriteParam(int p, int value)
            {
                value &= Mask[p];
                var stopped = motion == Motion.Stopped && v == 0;
                switch(Rule[p])
                {
                case 'R':
                    NotPerf();
                    return;
                case 'S':
                    if(!stopped)
                    {
                        NotPerf();
                        return;
                    }
                    break;
                case 'H':
                    if(!hiZ)
                    {
                        NotPerf();
                        return;
                    }
                    break;
                }
                if(p == 0x01)
                {
                    pos = Signed22(value) / (double)Micro;
                    return;
                }
                if(p == 0x16)
                {
                    var full = pos;
                    reg[p] = value;
                    pos = Math.Round(full * Micro) / Micro;
                    return;
                }
                reg[p] = value;
            }

            private void Wrong()
            {
                flags |= WrongFlag;
                owner.Log("WRONG_CMD" + Suffix);
            }

            private void NotPerf()
            {
                flags |= NotPerfFlag;
                owner.Log("NOTPERF" + Suffix);
            }

            private double Clamp(double s) => Math.Max(MinSpeed, Math.Min(MaxSpeed, s));

            private int Micro => 1 << Math.Min(7, reg[0x16] & 7);
            private double Acc => reg[0x05] * Math.Pow(2, -40) / (TickSeconds * TickSeconds);
            private double Dec => reg[0x06] * Math.Pow(2, -40) / (TickSeconds * TickSeconds);
            private double MaxSpeed => reg[0x07] * Math.Pow(2, -18) / TickSeconds;
            private double MinSpeed => (reg[0x08] & 0xFFF) * Math.Pow(2, -24) / TickSeconds;
            private static double SpeedUnit => Math.Pow(2, -28) / TickSeconds;

            private string Suffix => owner.count > 1 ? "@" + index : "";

            private static long Wrap22(long x)
            {
                x &= 0x3FFFFF;
                return x >= 0x200000 ? x - 0x400000 : x;
            }

            private static long Signed22(long x) => Wrap22(x);

            // bytes per register (by address), masks and write rules: R read only, S when stopped, H in High Z, W always
            private static readonly int[] Bytes = { 0, 3, 2, 3, 3, 2, 2, 2, 2, 1, 1, 1, 1, 2, 1, 1, 1, 1, 1, 1, 1, 2, 1, 1, 2, 2 };
            private static readonly int[] Mask =
            {
                0, 0x3FFFFF, 0x1FF, 0x3FFFFF, 0xFFFFF, 0xFFF, 0xFFF, 0x3FF, 0x1FFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x3FFF, 0xFF,
                0xFF, 0xFF, 0xF, 0x1F, 0xF, 0x7F, 0x3FF, 0xFF, 0xFF, 0xFFFF, 0xFFFF
            };
            private const string Rule = "-SSWRSSWSWWWWHHHHWRWWWHSHR";

            private const int OcdFlag = 1, ThSdFlag = 2, ThWrnFlag = 4, SwEvnFlag = 8, WrongFlag = 16, NotPerfFlag = 32;
            private const double VsOff = 7.2, VsOn = 8.2, ThWrn = 130, ThSd = 160;

            private readonly L6470 owner;
            private readonly int index;
            private readonly int[] reg = new int[0x1A];
            private readonly List<byte> args = new List<byte>();
            private readonly Queue<byte> answer = new Queue<byte>();
            private Motion motion;
            private double pos, v, targetPos, runSpeed;
            private int motStatus, flags, cmd, need;
            private bool hiZ, busy, forward, runForward, uvloLatched, underVoltage, warning, shutdown, ocdActive,
                stopToHiZ, untilAct, releaseAct;
        }
    }
}
