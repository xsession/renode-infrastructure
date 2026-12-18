//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// 74HC164 8-bit serial-in parallel-out shift register (or a chain of <c>chips</c>, each QH feeding the next one's
    /// A input), from TI SCLS115G: GPIO input 0 = A, 1 = B (the serial data is A AND B; an unconnected input is high,
    /// as when it is tied to VCC), 2 = CLK (the register shifts on the rising edge: QA takes A AND B, QB takes QA ...),
    /// 3 = CLR (active low, asynchronous: every output low; unconnected = high). There is no output latch: the outputs
    /// change at the clock edge. GPIO outputs 0-7 are chip 0's QA-QH, 8-15 the next chip's ...
    /// <see cref="Value"/> is the outputs as hex, chip 0 in the lowest byte.
    /// </summary>
    public class ShiftRegister164 : IGPIOReceiver, INumberedGPIOOutput
    {
        public ShiftRegister164(IMachine machine, int chips = 1)
        {
            q = new bool[8 * chips];
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < q.Length; i++)
            {
                c[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public string Value
        {
            get
            {
                ulong v = 0;
                for(var i = 0; i < q.Length && i < 64; i++)
                {
                    if(q[i])
                    {
                        v |= 1UL << i;
                    }
                }
                return "0x" + v.ToString("X" + (q.Length / 4));
            }
        }

        /// <summary>The outputs of chip <paramref name="chip"/> (bit 0 = QA).</summary>
        public int Byte(int chip)
        {
            var v = 0;
            for(var i = 0; i < 8; i++)
            {
                if(q[8 * chip + i])
                {
                    v |= 1 << i;
                }
            }
            return v;
        }

        public int Clocks { get; private set; }

        public void Reset()
        {
            Array.Clear(q, 0, q.Length);
            a = b = clr = true;
            clk = false;
            Clocks = 0;
            Update();
        }

        public void OnGPIO(int number, bool value)
        {
            switch(number)
            {
            case 0: a = value; break;
            case 1: b = value; break;
            case 2:
                if(value && !clk && clr)
                {
                    for(var i = q.Length - 1; i > 0; i--)
                    {
                        q[i] = q[i - 1];
                    }
                    q[0] = a && b;
                    Clocks++;
                    Update();
                }
                clk = value;
                break;
            case 3:
                clr = value;
                if(!value)
                {
                    Array.Clear(q, 0, q.Length);
                    Update();
                }
                break;
            }
        }

        private void Update()
        {
            for(var i = 0; i < q.Length; i++)
            {
                Connections[i].Set(q[i]);
            }
        }

        private readonly bool[] q;
        private bool a, b, clk, clr;
    }
}
