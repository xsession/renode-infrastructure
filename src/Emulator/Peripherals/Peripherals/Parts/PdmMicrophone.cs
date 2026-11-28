//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.RP2040;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// PDM MEMS microphone (MP34DT05/MP34DT06 on the Nano RP2040 Connect) whose DATA pin is read by a PIO program:
    /// a second-order sigma-delta modulator gives one bit each time the pin is sampled at a new instant (each
    /// PIO <c>IN</c> on the clock edge), so the bit stream follows the PIO's clock exactly. The sound is a tone of
    /// <see cref="ToneFrequency"/> Hz and peak <see cref="ToneAmplitude"/> (16-bit PCM units of full scale; 0 is
    /// silence).
    /// </summary>
    public class PdmMicrophone : IPeripheral
    {
        public PdmMicrophone(IMachine machine, RP2040_IOBank gpio, int dataPin)
        {
            gpio.AttachInputSource(dataPin, Bit);
            Reset();
        }

        public double ToneFrequency { get; set; } = 1000;

        public int ToneAmplitude { get; set; }

        /// <summary>Bits produced so far.</summary>
        public ulong Bits => bits;

        public void Reset()
        {
            integrator1 = integrator2 = 0;
            output = 1;
            lastTime = -1;
            bits = 0;
        }

        private bool Bit(double t)
        {
            if(t > lastTime)
            {
                lastTime = t;
                var x = Math.Max(-1.0, Math.Min(1.0, ToneAmplitude / 32768.0)) * Math.Sin(2 * Math.PI * ToneFrequency * t);
                integrator1 += x - output;
                integrator2 += integrator1 - output;
                output = integrator2 >= 0 ? 1 : -1;
                bits++;
            }
            return output > 0;
        }

        private double integrator1, integrator2, output, lastTime;
        private ulong bits;
    }
}
