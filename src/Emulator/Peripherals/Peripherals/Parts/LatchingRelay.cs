//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Magnetic latching (bistable) relay module with two trigger inputs, as DFRobot's Gravity "Magnetic Latching Relay
    /// Module" (DFR0996; wiki facts: trigger ends A and B, "a pulse with a width of more than 2 ms" reverses the relay
    /// state, action (set) time 8 ms or less, reset time 5 ms or less, the state is kept without power).
    /// GPIO inputs: 0 = trigger A, 1 = trigger B (MCU pins, active high).
    /// <list type="bullet">
    /// <item>A high pulse of at least <c>minPulse</c> (2 ms) on A sets the relay (COM to contact A, <see cref="SetState"/>
    /// true) <c>setTime</c> (8 ms) after the pulse started; on B it resets it (COM to contact B) after <c>resetTime</c>
    /// (5 ms). Which trigger moves the contact which way is not stated on the wiki: A = set is an assumption, as is
    /// the operate time being the data's maximum.</item>
    /// <item>Shorter pulses do nothing (<see cref="ShortPulses"/>). Both inputs high: the coil sees no net drive and
    /// nothing changes (assumed).</item>
    /// <item>The contact state survives a Renode reset (it is mechanical); <c>initialSet</c> is the state at start.</item>
    /// </list>
    /// <see cref="Output"/> follows the A contact (high = COM-A closed). <see cref="Switchings"/>.
    /// </summary>
    public class LatchingRelay : IGPIOReceiver
    {
        public LatchingRelay(IMachine machine, bool initialSet = false, double minPulse = 0.002, double setTime = 0.008,
            double resetTime = 0.005)
        {
            this.machine = machine;
            SetState = initialSet;
            MinPulse = minPulse;
            SetTime = setTime;
            ResetTime = resetTime;
            Output = new GPIO();
            Output.Set(initialSet);
            Reset();
        }

        public GPIO Output { get; }
        public bool SetState { get; private set; }
        public double MinPulse { get; }
        public double SetTime { get; }
        public double ResetTime { get; }
        public int Switchings { get; private set; }
        public int ShortPulses { get; private set; }

        public void Reset()
        {
            level[0] = level[1] = false;
            generation[0]++;
            generation[1]++;
            Switchings = ShortPulses = 0;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number > 1 || level[number] == value)
            {
                return;
            }
            level[number] = value;
            var now = PartTime.Now(machine);
            if(value)
            {
                rise[number] = now;
                var g = ++generation[number];
                PartTime.After(machine, MinPulse, () =>
                {
                    if(g != generation[number] || !level[number] || level[1 - number])
                    {
                        return;
                    }
                    // the coil has had its minimum pulse: the armature moves within the operate time
                    var target = number == 0;
                    var rest = Math.Max(0, (target ? SetTime : ResetTime) - MinPulse);
                    PartTime.After(machine, rest, () => Move(target));
                });
            }
            else
            {
                if(now - rise[number] < MinPulse)
                {
                    ShortPulses++;
                }
                generation[number]++;
            }
        }

        private void Move(bool set)
        {
            if(SetState != set)
            {
                Switchings++;
            }
            SetState = set;
            Output.Set(set);
        }

        private readonly IMachine machine;
        private readonly bool[] level = new bool[2];
        private readonly double[] rise = new double[2];
        private readonly int[] generation = new int[2];
    }
}
