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
    /// Mechanical rotary encoder with push button (KY-040): outputs <see cref="A"/> (CLK), <see cref="B"/> (DT)
    /// and <see cref="Switch"/> (SW, low while pressed) go to MCU pin inputs; all idle high (the module's pull-ups).
    /// <see cref="Turn"/> rotates by whole detents (positive: clockwise, A leads B), each detent a full quadrature
    /// cycle of four edges spread over <paramref name="detentTime"/>; <see cref="Press"/> pushes the button.
    /// </summary>
    public class RotaryEncoder : IGPIOSender
    {
        public RotaryEncoder(IMachine machine, double detentTime = 4e-3)
        {
            this.machine = machine;
            this.detentTime = detentTime;
            A = new GPIO();
            B = new GPIO();
            Switch = new GPIO();
            Reset();
        }

        public GPIO A { get; }
        public GPIO B { get; }
        public GPIO Switch { get; }

        public int Position { get; private set; }

        public void Reset()
        {
            A.Set(true);
            B.Set(true);
            Switch.Set(true);
            Position = 0;
            queue.Clear();
            busy = false;
        }

        public void Turn(int detents)
        {
            var dir = Math.Sign(detents);
            for(var i = 0; i < Math.Abs(detents); i++)
            {
                // clockwise: A falls first; counter-clockwise: B falls first
                var first = dir > 0 ? A : B;
                var second = dir > 0 ? B : A;
                queue.Enqueue(() => first.Set(false));
                queue.Enqueue(() => second.Set(false));
                queue.Enqueue(() => first.Set(true));
                queue.Enqueue(() => { second.Set(true); Position += dir; });
            }
            if(!busy)
            {
                Next();
            }
        }

        public void Press(double seconds = 0.1)
        {
            Switch.Set(false);
            PartTime.After(machine, seconds, () => Switch.Set(true));
        }

        private void Next()
        {
            if(queue.Count == 0)
            {
                busy = false;
                return;
            }
            busy = true;
            queue.Dequeue()();
            PartTime.After(machine, detentTime / 4, Next);
        }

        private readonly IMachine machine;
        private readonly double detentTime;
        private readonly Queue<Action> queue = new Queue<Action>();
        private bool busy;
    }
}
