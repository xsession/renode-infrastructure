//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Allegro ACS758 Hall-effect current sensor (CB package, 100 uOhm conductor) on its module board; the output to ADC
    /// channel <c>channel</c>. <c>variant</c> (selection guide of the ACS758 data sheet, sensitivity at VCC = 5 V):
    /// "050B" +-50 A 40 mV/A, "050U" 50 A 60 mV/A, "100B" +-100 A 20 mV/A, "100U" 100 A 40 mV/A, "150B" +-150 A 13.3 mV/A,
    /// "150U" 150 A 26.7 mV/A, "200B" +-200 A 10 mV/A, "200U" 200 A 20 mV/A. Zero current: VCC/2 (bidirectional) or
    /// 0.12·VCC (unidirectional, 0.6 V at 5 V), ratiometric (data sheet, Quiescent Output Voltage and its definition).
    /// Not stated in the data sheet, and so chosen here: the output saturation limits (the output is kept within 0 V and
    /// VCC). See <see cref="AllegroCurrentSensor"/> for the common behaviour.
    /// </summary>
    public class ACS758 : AllegroCurrentSensor
    {
        public ACS758(IMachine machine, IAnalogInputs adc, int channel, string variant = "050B", double current = 0, double vcc = 5.0)
            : base(machine, adc, channel, current, vcc)
        {
            Variant = (variant ?? "").ToUpperInvariant().Replace("ACS758", "").Replace("LCB-", "").Replace("KCB-", "").Replace("ECB-", "");
            if(!Variants.TryGetValue(Variant, out spec))
            {
                throw new RecoverableException($"ACS758: variant must be one of {string.Join(", ", Variants.Keys)}");
            }
            Reset();
        }

        public string Variant { get; }

        public override double Sensitivity => spec.Item2 / 1000.0;

        public override bool Unidirectional => Variant.EndsWith("U");

        public override double Range => spec.Item1;

        protected override double UnidirectionalZero => 0.12;

        protected override (double, double) Saturation(double supply) => (0, supply);

        private readonly (double, double) spec;

        private static readonly Dictionary<string, (double, double)> Variants = new Dictionary<string, (double, double)>
        {
            ["050B"] = (50, 40), ["050U"] = (50, 60), ["100B"] = (100, 20), ["100U"] = (100, 40),
            ["150B"] = (150, 13.3), ["150U"] = (150, 26.7), ["200B"] = (200, 10), ["200U"] = (200, 20),
        };
    }
}
