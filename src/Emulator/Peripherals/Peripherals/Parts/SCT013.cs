//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// YHDC SCT-013 split-core current transformer on an ADC input, with the usual interface (OpenEnergyMonitor): a burden
    /// resistor across the secondary and a bias of VCC/2 from two equal resistors (and a 10 uF capacitor) on its other end,
    /// so the input is VCC/2 plus the AC voltage of the burden. The voltage goes to ADC channel <c>channel</c>.
    /// <para><c>variant</c>: "000" (100 A : 50 mA, 2000 turns, current output: the burden is <c>burden</c>, default 33 Ohm,
    /// OpenEnergyMonitor's value for 5 V; 22 Ohm on their 3.3 V boards) or "005", "010", "015", "020", "025", "030", "050",
    /// "060", "000V" (the versions with a built-in burden: 1 V rms at the rated 5 ... 60 A, 100 A for 000V).</para>
    /// <para>The primary current is a sine of <see cref="Current"/> A rms at <see cref="Frequency"/> Hz (50 Hz default);
    /// the input is updated <see cref="StepsPerCycle"/> times a cycle (100). The ADC clips it at 0 and VCC (an over-range
    /// current flattens the peaks as on the real input).</para>
    /// Not in the sources, so chosen here: an ideal transformer (no phase error, no ratio error, no saturation), a stiff bias
    /// (the 10 uF capacitor's ripple is not modelled), the update rate, <see cref="Harmonic3"/> (0: a pure sine) as an
    /// option to give the waveform a third harmonic (fraction of the fundamental).
    /// </summary>
    public class SCT013 : IPeripheral
    {
        public SCT013(IMachine machine, IAnalogInputs adc, int channel, string variant = "000", double burden = 33,
                      double current = 0, double frequency = 50, double vcc = 5.0)
        {
            this.machine = machine;
            this.adc = adc;
            this.channel = channel;
            Variant = variant;
            if(variant == "000")
            {
                VoltsPerAmp = burden / 2000.0;
            }
            else
            {
                var rated = variant == "000V" ? 100 : int.TryParse(variant, out var a) && a > 0 ? a : -1;
                if(rated < 0)
                {
                    throw new RecoverableException("SCT013: variant must be 000, 000V or the rated current (005 ... 060)");
                }
                VoltsPerAmp = 1.0 / rated;
            }
            Current = current;
            Frequency = frequency;
            Vcc = vcc;
            Reset();
        }

        public string Variant { get; }

        /// <summary>Volts rms at the input per primary ampere rms.</summary>
        public double VoltsPerAmp { get; }

        /// <summary>Primary current, A rms.</summary>
        public double Current { get; set; }

        public double Frequency { get; set; }

        public double Vcc { get; set; }

        public double Harmonic3 { get; set; }

        public int StepsPerCycle { get; set; } = 100;

        public double Voltage { get; private set; }

        public void Reset()
        {
            var g = ++generation;
            start = PartTime.Now(machine);
            Action tick = null;
            tick = () =>
            {
                if(g != generation)
                {
                    return;
                }
                var t = PartTime.Now(machine) - start;
                var w = 2 * Math.PI * Frequency * t;
                var ac = Current * VoltsPerAmp * Math.Sqrt(2) * (Math.Sin(w) + Harmonic3 * Math.Sin(3 * w));
                Voltage = Math.Max(0, Math.Min(Vcc, Vcc / 2 + ac));
                adc?.SetVoltage(channel, Voltage);
                PartTime.After(machine, 1.0 / (Math.Max(1, Frequency) * Math.Max(4, StepsPerCycle)), tick);
            };
            tick();
        }

        private readonly IMachine machine;
        private readonly IAnalogInputs adc;
        private readonly int channel;
        private double start;
        private int generation;
    }
}
