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
    /// TI LM386 low-voltage audio power amplifier as the hobby "LM386 module" uses it: an MCU pin (or a voltage) through a
    /// volume potentiometer into IN+ (pin 3), IN- (pin 2) at ground, output (pin 5) to a speaker through a capacitor.
    /// Facts from the data sheet SNAS545D (Aug. 2023):
    /// <list type="bullet">
    /// <item>Gain (8.3, 9.2.1.2.1): pins 1-8 open: 20 (the internal 1.35 kΩ); a capacitor across pins 1-8: 200; a resistor
    /// R in series with that capacitor: between. From the equivalent schematic (15 kΩ feedback, 150 Ω + 1.35 kΩ emitter
    /// resistors): G = 2 · 15 kΩ / (150 Ω + 1.35 kΩ ∥ R) (<c>gainResistor</c>: -1 = pins open, 0 = capacitor only). The
    /// constructor's <c>gain</c> sets G directly instead when it is not 0 (20 to 200).</item>
    /// <item>Bias (overview): the output sits at half the supply with no input (<see cref="Bias"/>). The inputs are
    /// ground-referenced (50 kΩ to ground, 9.2.1.2.2), so the data sheet's minimum circuit (figure 9-1) is DC coupled:
    /// a pin's average level shifts the output too. <c>couplingTau</c> (s) &gt; 0 puts an input capacitor in
    /// (first-order high-pass, τ = C · the 50 kΩ input resistance).</item>
    /// <item>Supply (recommended operating conditions): 4 to 12 V (LM386N-4: 5 to 18 V); outside 4..18 V the model
    /// refuses to start.</item>
    /// <item>Clipping: the data sheet gives no output swing figure; the output is limited to <c>headroom</c> volts from
    /// each rail, 0.7 V by default, taken from the typical output power (325 mW into 8 Ω at 6 V and 10 % THD: about
    /// 2.3 V peak, so 0.7 V short of VS/2).</item>
    /// </list>
    /// Input: GPIO input 0 is an MCU pin (push-pull, <c>sourceHigh</c> volts when high) through the volume pot
    /// (<see cref="Volume"/>, 0..1; the pot's loading by the 50 kΩ input is neglected); or set <see cref="InputVoltage"/>.
    /// Not modelled: the 300 kHz bandwidth, the bypass pin, distortion below clipping, the speaker's impedance.
    /// <see cref="OutputVoltage"/> now; <see cref="Level"/> = (output - VS/2) / (VS/2), the speaker's source for embeddyn's
    /// AudioCapture ("sysbus.amp.Level"; the speaker's coupling capacitor is the capture's high-pass).
    /// For tests: <see cref="OutputPeakVolts"/> (largest |output - VS/2|), <see cref="OutputMin"/>/<see cref="OutputMax"/>,
    /// <see cref="Clipped"/>, and from the input pin <see cref="Frequency"/> and <see cref="Notes"/> (as <see cref="Buzzer"/>).
    /// </summary>
    public class LM386 : IGPIOReceiver
    {
        public LM386(IMachine machine, double supply = 9, double gain = 0, double gainResistor = -1, double volume = 1.0,
            double sourceHigh = 5.0, double couplingTau = 0, double headroom = 0.7)
        {
            this.machine = machine;
            if(supply < 4 || supply > 18)
            {
                throw new ConstructionException("LM386: the supply is 4 to 12 V (LM386N-4: 5 to 18 V)");
            }
            this.supply = supply;
            if(gain != 0)
            {
                if(gain < 20 || gain > 200)
                {
                    throw new ConstructionException("LM386: the gain is 20 to 200");
                }
                Gain = gain;
            }
            else
            {
                GainResistor = gainResistor;
            }
            Volume = volume;
            SourceHigh = sourceHigh;
            CouplingTau = couplingTau;
            Headroom = headroom;
            notes = new Buzzer(machine);
            Reset();
        }

        /// <summary>The gain set by a resistor (Ω) in series with a capacitor across pins 1 and 8 (-1: pins open).</summary>
        public static double GainFor(double resistor)
        {
            if(resistor < 0)
            {
                return 2 * 15000.0 / (150 + 1350);
            }
            var parallel = resistor == 0 ? 0 : 1350 * resistor / (1350 + resistor);
            return 2 * 15000.0 / (150 + parallel);
        }

        public double Gain { get; set; }

        /// <summary>A resistor (Ω) in series with a capacitor across pins 1 and 8 (-1: pins open): sets <see cref="Gain"/>.</summary>
        public double GainResistor
        {
            get => gainResistor;
            set
            {
                gainResistor = value;
                Gain = GainFor(value);
            }
        }
        public double Volume { get; set; }
        public double SourceHigh { get; set; }
        public double CouplingTau { get; set; }
        public double Headroom { get; set; }

        public double Supply
        {
            get => supply;
            set
            {
                Advance(PartTime.Now(machine));
                supply = value;
                Record();
            }
        }

        public double Bias => supply / 2;

        /// <summary>The voltage at IN+ (after the volume pot); setting it drives the amplifier from an analog source.</summary>
        public double InputVoltage
        {
            get => input;
            set
            {
                var now = PartTime.Now(machine);
                Advance(now);
                SetInput(value);
                Record();
            }
        }

        public double OutputVoltage
        {
            get
            {
                Advance(PartTime.Now(machine));
                return Output();
            }
        }

        public double Level
        {
            get
            {
                Advance(PartTime.Now(machine));
                return (Output() - Bias) / Bias;
            }
        }

        public double OutputPeakVolts => Math.Max(Math.Abs(OutputMax - Bias), Math.Abs(OutputMin - Bias));
        public double OutputMin { get; private set; }
        public double OutputMax { get; private set; }

        /// <summary>The output reached a clipping limit since the last reset / <see cref="ClearStatistics"/>.</summary>
        public bool Clipped { get; private set; }

        public double Frequency => notes.Frequency;
        public string Notes => notes.Notes;

        public void ClearStatistics()
        {
            Clipped = false;
            OutputMin = OutputMax = Output();
        }

        public void Reset()
        {
            input = 0;
            coupled = 0;
            last = PartTime.Now(machine);
            notes.Reset();
            ClearStatistics();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0)
            {
                return;
            }
            notes.OnGPIO(0, value);
            var now = PartTime.Now(machine);
            Advance(now);
            SetInput(value ? SourceHigh * Volume : 0);
            Record();
        }

        // a step of the input: through a coupling capacitor the step passes and then decays
        private void SetInput(double v)
        {
            coupled += v - input;
            input = v;
        }

        private void Advance(double now)
        {
            var dt = now - last;
            if(dt > 0 && CouplingTau > 0)
            {
                coupled *= Math.Exp(-dt / CouplingTau);
            }
            if(dt > 0)
            {
                last = now;
            }
        }

        private double Output()
        {
            var vin = CouplingTau > 0 ? coupled : input;
            var raw = Bias + Gain * vin;
            var low = Headroom;
            var high = supply - Headroom;
            if(raw < low)
            {
                return low;
            }
            return raw > high ? high : raw;
        }

        private void Record()
        {
            var vin = CouplingTau > 0 ? coupled : input;
            var raw = Bias + Gain * vin;
            var v = Output();
            if(v != raw)
            {
                Clipped = true;
            }
            OutputMin = Math.Min(OutputMin, v);
            OutputMax = Math.Max(OutputMax, v);
        }

        private readonly IMachine machine;
        private readonly Buzzer notes;
        private double supply, input, coupled, last, gainResistor = -1;
    }
}
