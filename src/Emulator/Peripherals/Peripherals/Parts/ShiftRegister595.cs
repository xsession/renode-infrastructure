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
    /// 74HC595 serial-in parallel-out shift register, or a chain of <paramref name="chips"/> of them: input 0
    /// SER (DS), 1 SRCLK (SHCP), 2 RCLK (STCP, latch), 3 OE (active low; unconnected = outputs on),
    /// 4 SRCLR (active low; unconnected = high). On SRCLK rising the register shifts towards QH (Q7) and takes SER;
    /// QH' feeds the next chip. On RCLK rising the outputs latch. GPIO outputs 0-7 are chip 0's QA-QH, 8-15 the
    /// next chip's, ... <see cref="Value"/> is the latched outputs as hex, chip 0 in the lowest byte.
    /// </summary>
    public class ShiftRegister595 : IGPIOReceiver, INumberedGPIOOutput
    {
        public ShiftRegister595(IMachine machine, int chips = 1)
        {
            this.chips = chips;
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 8 * chips; i++)
            {
                c[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            shift = new bool[8 * chips];
            latch = new bool[8 * chips];
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public string Value
        {
            get
            {
                ulong v = 0;
                for(var i = 0; i < latch.Length && i < 64; i++)
                {
                    if(latch[i])
                    {
                        v |= 1UL << i;
                    }
                }
                return "0x" + v.ToString("X" + (2 * chips));
            }
        }

        /// <summary>The latched byte of chip n (bit 0 = QA).</summary>
        public int Byte(int chip)
        {
            var v = 0;
            for(var i = 0; i < 8; i++)
            {
                if(latch[8 * chip + i])
                {
                    v |= 1 << i;
                }
            }
            return v;
        }

        public void Reset()
        {
            Array.Clear(shift, 0, shift.Length);
            Array.Clear(latch, 0, latch.Length);
            ser = srclk = rclk = false;
            oe = false;
            UpdateOutputs();
        }

        public void OnGPIO(int number, bool value)
        {
            switch(number)
            {
            case 0: ser = value; break;
            case 1:
                if(value && !srclk)
                {
                    // QA..QH of chip 0, then chip 1 ...: data enters at chip 0's QA and moves up
                    for(var i = shift.Length - 1; i > 0; i--)
                    {
                        shift[i] = shift[i - 1];
                    }
                    shift[0] = ser;
                }
                srclk = value;
                break;
            case 2:
                if(value && !rclk)
                {
                    Array.Copy(shift, latch, shift.Length);
                    UpdateOutputs();
                }
                rclk = value;
                break;
            case 3:
                oe = value;
                UpdateOutputs();
                break;
            case 4:
                if(!value)
                {
                    Array.Clear(shift, 0, shift.Length);
                }
                break;
            default: break;
            }
        }

        private void UpdateOutputs()
        {
            for(var i = 0; i < latch.Length; i++)
            {
                Connections[i].Set(latch[i] && !oe);
            }
        }

        private readonly int chips;
        private readonly bool[] shift, latch;
        private bool ser, srclk, rclk, oe;
    }
}
