//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// One channel of an H-bridge (L298N, L293D, TB6612FNG) driving a brushed DC motor: input 0 IN1, 1 IN2,
    /// 2 EN/PWM (unconnected = enabled, the L298N jumper), 3 STBY (TB6612FNG, active low; unconnected = on).
    /// IN1/IN2 = 10 forward, 01 reverse, 11 brake (00: L298N brake... free running on the TB6612FNG with
    /// <c>coastOnLow: true</c>), EN low = coast. The applied voltage is <see cref="Supply"/> minus the bridge drop
    /// (<see cref="Drop"/>, 2 V for an L298N, 0.2 V for a TB6612FNG) times the EN duty cycle; the motor is a
    /// first-order model: no-load speed <see cref="NoLoadRpm"/> at <see cref="RatedVoltage"/> and time constant
    /// <see cref="TimeConstant"/>. <see cref="Speed"/> in RPM (signed), <see cref="Duty"/> the measured EN duty.
    /// </summary>
    public class HBridgeMotor : IGPIOReceiver
    {
        public HBridgeMotor(IMachine machine, double supply = 9, double drop = 2, double ratedVoltage = 6, double noLoadRpm = 200,
                            double timeConstant = 0.1, bool coastOnLow = false)
        {
            this.machine = machine;
            Supply = supply;
            Drop = drop;
            RatedVoltage = ratedVoltage;
            NoLoadRpm = noLoadRpm;
            TimeConstant = timeConstant;
            this.coastOnLow = coastOnLow;
            Reset();
        }

        public double Supply { get; set; }
        public double Drop { get; set; }
        public double RatedVoltage { get; set; }
        public double NoLoadRpm { get; set; }
        public double TimeConstant { get; set; }

        public double Speed
        {
            get
            {
                Integrate(PartTime.Now(machine));
                return speed;
            }
        }

        /// <summary>Duty cycle of EN over the last PWM periods (1 when EN is unconnected or constantly high).</summary>
        public double Duty
        {
            get
            {
                Integrate(PartTime.Now(machine));
                return duty;
            }
        }

        public string Direction => in1 && !in2 ? "forward" : !in1 && in2 ? "reverse" : in1 && in2 ? "brake" : coastOnLow ? "coast" : "brake";

        public void Reset()
        {
            in1 = in2 = false;
            en = true;
            enSeen = false;
            stby = true;
            speed = 0;
            duty = 1;
            last = 0;
            enHigh = 0;
            windowStart = 0;
        }

        public void OnGPIO(int number, bool value)
        {
            var now = PartTime.Now(machine);
            Integrate(now);
            switch(number)
            {
            case 0: in1 = value; break;
            case 1: in2 = value; break;
            case 2:
                if(!enSeen)
                {
                    enSeen = true;
                    windowStart = now;
                    enHigh = 0;
                }
                en = value;
                break;
            case 3: stby = value; break;
            default: break;
            }
        }

        // the motor and the duty cycle estimate up to `now`
        private void Integrate(double now)
        {
            var dt = now - last;
            if(dt <= 0)
            {
                return;
            }
            if(en)
            {
                enHigh += dt;
            }
            if(enSeen && now - windowStart >= 0.02)
            {
                duty = enHigh / (now - windowStart);
                windowStart = now;
                enHigh = 0;
            }
            else if(!enSeen)
            {
                duty = 1;
            }
            double volts = 0;
            var driving = stby && (in1 != in2);
            if(driving)
            {
                var d = enSeen ? (en && duty >= 0.999 ? 1 : duty) : 1;
                volts = Math.Max(0, Supply - Drop) * d * (in1 ? 1 : -1);
            }
            var target = volts / RatedVoltage * NoLoadRpm;
            var tau = driving || (stby && in1 && in2) || !coastOnLow ? TimeConstant : TimeConstant * 5;   // coasting slows down more slowly
            speed = target + (speed - target) * Math.Exp(-dt / tau);
            last = now;
        }

        private readonly IMachine machine;
        private readonly bool coastOnLow;
        private bool in1, in2, en, enSeen, stby;
        private double speed, duty, last, enHigh, windowStart;
    }
}
