//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// HLW8012 single-phase energy metering chip (Sonoff POW and many smart plugs; the BL0937 is a relative) with its usual
    /// front end: a current shunt (<c>currentResistor</c>, 1 mOhm) on V1 and a resistor divider from the line on V2
    /// (<c>voltageDivider</c>, the ratio (R_up + R_down)/R_down, 2351 for 5 x 470 kOhm over 1 kOhm as in the Sonoff POW).
    /// <para>Outputs (square waves, 50 % duty): <see cref="CF"/> at a frequency proportional to the active power,
    /// F_CF = 48·V1·V2·fosc/(128·Vref²), and <see cref="CF1"/> at F_CF1 = 24·V1·fosc/(512·Vref) (current) or
    /// 2·V2·fosc/(512·Vref) (voltage), with V1, V2 the rms pin voltages (V1·V2 times the power factor for CF),
    /// fosc = 3.579 MHz and Vref = 2.43 V (data sheet section 3.2 for CF and the current output; the voltage formula is the one
    /// the HLW8012 drivers - xoseperez/hlw8012, ESPHome - compute back with). GPIO input 0 is SEL: it selects what CF1
    /// shows. Which level means current is not consistent between the sources (the data sheet's pin table: SEL low =
    /// current; xoseperez/hlw8012 and its author's Sonoff POW measurements: SEL high = current): <c>currentWhenSelHigh</c>
    /// (default true, as the widely used library assumes).</para>
    /// <para>Set <see cref="Voltage"/> (V rms), <see cref="Current"/> (A rms) and <see cref="PowerFactor"/>; a new frequency
    /// takes effect at the next edge of each output.</para>
    /// Not in the sources read, so chosen here: the CF pulse shape (50 % duty like CF1; the data sheet's CF pulse width
    /// was not found), no settling time after SEL changes, no limit on the inputs (the data sheet's V1 range is ±30.9 mV rms,
    /// V2 ±495 mV rms; beyond them the real outputs are not specified), no reactive or no-load threshold (a few mW of
    /// active power still makes CF run, very slowly), an output frequency below 0.05 Hz is taken as stopped (low).
    /// </summary>
    public class HLW8012 : IGPIOReceiver
    {
        public HLW8012(IMachine machine, double voltage = 230, double current = 0, double powerFactor = 1,
                       double currentResistor = 0.001, double voltageDivider = 2351, bool currentWhenSelHigh = true)
        {
            this.machine = machine;
            CF = new GPIO();
            CF1 = new GPIO();
            Voltage = voltage;
            Current = current;
            PowerFactor = powerFactor;
            CurrentResistor = currentResistor;
            VoltageDivider = voltageDivider;
            CurrentWhenSelHigh = currentWhenSelHigh;
            cf = new Clock(this, CF, () => PowerFrequency);
            cf1 = new Clock(this, CF1, () => CurrentMode ? CurrentFrequency : VoltageFrequency);
            Reset();
        }

        public GPIO CF { get; }

        public GPIO CF1 { get; }

        /// <summary>Line voltage, V rms.</summary>
        public double Voltage { get; set; }

        /// <summary>Load current, A rms.</summary>
        public double Current { get; set; }

        public double PowerFactor { get; set; }

        public double CurrentResistor { get; }

        public double VoltageDivider { get; }

        public bool CurrentWhenSelHigh { get; }

        public bool Sel { get; private set; }

        /// <summary>CF1 shows the current now.</summary>
        public bool CurrentMode => Sel == CurrentWhenSelHigh;

        public double ActivePower => Voltage * Current * PowerFactor;

        public double PowerFrequency => 48 * V1 * V2 * PowerFactor * Fosc / (128 * Vref * Vref);

        public double CurrentFrequency => 24 * V1 * Fosc / (512 * Vref);

        public double VoltageFrequency => 2 * V2 * Fosc / (512 * Vref);

        public long CfPulses => cf.Pulses;

        public long Cf1Pulses => cf1.Pulses;

        public void Reset()
        {
            Sel = false;
            cf.Start();
            cf1.Start();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                Sel = value;
            }
        }

        private double V1 => Math.Abs(Current) * CurrentResistor;

        private double V2 => Math.Abs(Voltage) / VoltageDivider;

        private readonly IMachine machine;
        private readonly Clock cf, cf1;

        private const double Fosc = 3.579e6, Vref = 2.43;

        /// <summary>A square wave whose frequency is read again at each edge.</summary>
        private class Clock
        {
            public Clock(HLW8012 owner, GPIO pin, Func<double> frequency)
            {
                this.owner = owner;
                this.pin = pin;
                this.frequency = frequency;
            }

            public long Pulses { get; private set; }

            public void Start()
            {
                var g = ++generation;
                level = false;
                pin.Unset();
                Pulses = 0;
                Action edge = null;
                edge = () =>
                {
                    if(g != generation)
                    {
                        return;
                    }
                    var f = frequency();
                    if(f < 0.05)
                    {
                        level = false;
                        pin.Unset();
                        PartTime.After(owner.machine, 0.01, edge);     // look again in 10 ms
                        return;
                    }
                    level = !level;
                    pin.Set(level);
                    if(level)
                    {
                        Pulses++;
                    }
                    PartTime.After(owner.machine, 0.5 / f, edge);
                };
                PartTime.After(owner.machine, 0.01, edge);
            }

            private readonly HLW8012 owner;
            private readonly GPIO pin;
            private readonly Func<double> frequency;
            private bool level;
            private int generation;
        }
    }
}
