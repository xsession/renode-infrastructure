//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Nordic
{
    /// <summary>
    /// nRF52840 QDEC: quadrature decoder sampling every SAMPLEPER (128 µs × 2^n, up to 131 ms). The encoder is
    /// driven by <see cref="Rotate"/> (steps to move, consumed one per sample; two at once count as a double
    /// transition) or <see cref="CountsPerSecond"/> (a steady speed). Each sample sets SAMPLE (-1, 0, 1, or 2 for
    /// a double transition) and raises SAMPLERDY; ACC accumulates (ACCOF instead when it would leave -1024..1023),
    /// ACCDBL counts double transitions; after REPORTPER samples REPORTRDY (non-zero ACC or ACCDBL) and DBLRDY
    /// (non-zero ACCDBL) are raised. READCLRACC / RDCLRACC / RDCLRDBL and all SHORTS are implemented.
    /// LEDPOL, LEDPRE, DBFEN and PSEL are kept as configuration.
    /// </summary>
    public class NRF52840_QDEC : NRF52_Base
    {
        public NRF52840_QDEC(IMachine machine) : base(machine)
        {
            Reset();
        }

        public void Rotate(int counts)
        {
            pending += counts;
        }

        public double CountsPerSecond { get; set; }

        public override void Reset()
        {
            running = false;
            token++;
            pending = 0;
            fraction = 0;
            samples = 0;
            sample = 0;
            acc = accRead = 0;
            accDbl = accDblRead = 0;
            base.Reset();
        }

        protected override void ResetValues()
        {
            W(0x504, 1);
            W(0x540, 0x10);
        }

        protected override bool TryRead(long offset, out uint value)
        {
            switch(offset)
            {
            case 0x50C: value = (uint)sample; return true;
            case 0x514: value = (uint)acc; return true;
            case 0x518: value = (uint)accRead; return true;
            case 0x544: value = accDbl; return true;
            case 0x548: value = accDblRead; return true;
            }
            value = 0;
            return false;
        }

        protected override void OnTask(long offset)
        {
            switch(offset)
            {
            case 0x0: // START
                if((R(Enable) & 1) == 0 || running)
                {
                    return;
                }
                running = true;
                samples = 0;
                token++;
                Schedule(token);
                break;
            case 0x4: // STOP
                running = false;
                token++;
                RaiseEvent(0x110);
                break;
            case 0x8: // READCLRACC
                accRead = acc;
                acc = 0;
                accDblRead = accDbl;
                accDbl = 0;
                break;
            case 0xC: // RDCLRACC
                accRead = acc;
                acc = 0;
                break;
            case 0x10: // RDCLRDBL
                accDblRead = accDbl;
                accDbl = 0;
                break;
            }
        }

        protected override void OnShorts(long eventOffset)
        {
            switch(eventOffset)
            {
            case 0x104: // REPORTRDY
                if(Short(0)) { OnTask(0x8); }
                if(Short(2)) { OnTask(0xC); }
                if(Short(3)) { OnTask(0x4); }
                break;
            case 0x100: // SAMPLERDY
                if(Short(6)) { OnTask(0x8); }
                if(Short(1)) { OnTask(0x4); }
                break;
            case 0x10C: // DBLRDY
                if(Short(4)) { OnTask(0x10); }
                if(Short(5)) { OnTask(0x4); }
                break;
            }
        }

        private void Schedule(int t)
        {
            var periodUs = 128.0 * (1 << (int)Math.Min(10u, R(0x508) & 0xF));
            machine.ScheduleAction(TimeInterval.FromMicroseconds(1) * periodUs, _ =>
            {
                if(t != token || !running)
                {
                    return;
                }
                TakeSample(periodUs);
                if(t == token && running)
                {
                    Schedule(t);
                }
            });
        }

        private void TakeSample(double periodUs)
        {
            fraction += CountsPerSecond * periodUs * 1e-6;
            var whole = (int)Math.Truncate(fraction);
            fraction -= whole;
            pending += whole;
            var step = Math.Max(-2, Math.Min(2, pending));
            pending -= step;
            if(Math.Abs(step) == 2)
            {
                sample = 2;
                accDbl = Math.Min(15u, accDbl + 1);
            }
            else
            {
                sample = step;
                var next = acc + step;
                if(next > 1023 || next < -1024)
                {
                    RaiseEvent(0x108); // ACCOF
                }
                else
                {
                    acc = next;
                }
            }
            RaiseEvent(0x100);
            samples++;
            uint[] report = { 10, 40, 80, 120, 160, 200, 240, 280, 1 };
            var per = report[Math.Min(8u, R(0x510) & 0xF)];
            if(samples >= per)
            {
                samples = 0;
                if(acc != 0 || accDbl != 0)
                {
                    RaiseEvent(0x104);
                }
                if(accDbl != 0)
                {
                    RaiseEvent(0x10C);
                }
            }
        }

        private bool running;
        private int token;
        private int pending;
        private double fraction;
        private uint samples;
        private int sample;
        private int acc;
        private int accRead;
        private uint accDbl;
        private uint accDblRead;
    }
}
