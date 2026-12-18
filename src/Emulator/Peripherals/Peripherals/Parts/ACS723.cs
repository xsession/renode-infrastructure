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
    /// Allegro ACS723 isolated Hall-effect current sensor (SOIC-8) on a module board that brings VIOUT out directly
    /// (not the SparkFun board with its extra op-amp stage); output to ADC channel <c>channel</c>. <c>variant</c>
    /// (ACS723 data sheet, selection guide and performance tables, sensitivity at VCC = 5 V): "05AB" +-5 A 400 mV/A,
    /// "10AU" 10 A 400 mV/A, "10AB" +-10 A 200 mV/A, "20AU" 20 A 200 mV/A, "20AB" +-20 A 100 mV/A, "40AU" 40 A 100 mV/A,
    /// "40AB" +-40 A 50 mV/A. Zero current: 0.5·VCC (bidirectional) or 0.1·VCC (unidirectional). The output is held
    /// within the data sheet's saturation limits VOL 0.5 V and VOH VCC - 0.5 V (given there as max/min with RL 4.7 kOhm;
    /// the limits themselves are used here). The data sheet specifies VCC 4.5 to 5.5 V; outside that the model just scales.
    /// See <see cref="AllegroCurrentSensor"/> for the common behaviour.
    /// </summary>
    public class ACS723 : AllegroCurrentSensor
    {
        public ACS723(IMachine machine, IAnalogInputs adc, int channel, string variant = "05AB", double current = 0, double vcc = 5.0)
            : base(machine, adc, channel, current, vcc)
        {
            Variant = (variant ?? "").ToUpperInvariant().Replace("ACS723", "").Replace("LLCTR-", "").Replace("-T", "");
            if(!Variants.TryGetValue(Variant, out spec))
            {
                throw new RecoverableException($"ACS723: variant must be one of {string.Join(", ", Variants.Keys)}");
            }
            Reset();
        }

        public string Variant { get; }

        public override double Sensitivity => spec.Item2 / 1000.0;

        public override bool Unidirectional => Variant.EndsWith("U");

        public override double Range => spec.Item1;

        protected override double UnidirectionalZero => 0.1;

        protected override (double, double) Saturation(double supply) => (0.5, supply - 0.5);

        private readonly (double, double) spec;

        private static readonly Dictionary<string, (double, double)> Variants = new Dictionary<string, (double, double)>
        {
            ["05AB"] = (5, 400), ["10AU"] = (10, 400), ["10AB"] = (10, 200), ["20AU"] = (20, 200), ["20AB"] = (20, 100),
            ["40AU"] = (40, 100), ["40AB"] = (40, 50),
        };
    }
}
