//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Sharp GP2Y1010AU0F optical dust sensor: an IR LED pulsed by the MCU and a photodiode whose amplified output Vo goes
    /// to ADC channel <c>channel</c>. GPIO input 0 is the LED drive. On the bare sensor the MCU pulls the LED pin low
    /// through a transistor to light it (the data sheet's circuit with 150 Ohm and 220 uF; DFRobot's code writes LOW to
    /// light it): <c>ledActiveLow</c> true, the default. Modules with an inverting transistor on the board (Waveshare: "ILED
    /// HIGH") take false.
    /// <para>Data sheet: pulse cycle 10 ± 1 ms, pulse width 0.32 ± 0.02 ms, the output is specified 0.28 ms after the LED is
    /// lit; output with no dust Voc 0.9 V typ (0-1.5 V), sensitivity K 0.5 V per 0.1 mg/m3 (0.35-0.65); linear up to
    /// 0.5 mg/m3 (Waveshare's wiki). The model's Vo during a pulse is <see cref="Voc"/> + K·<see cref="Density"/>/0.1:
    /// it rises linearly from the LED's edge and is complete 0.28 ms after it, holds while the LED is lit and until
    /// 0.04 ms after it goes dark, then falls back to <see cref="DarkVoltage"/>. The emulated AVR ADC takes its value at
    /// the end of the conversion (about 0.1 ms after the start, the real one 12 us after it), which the hold covers for the
    /// usual sketch (LED on, 280 us, analogRead, 40 us, LED off).</para>
    /// Not in the data sheet, so chosen here: Vo with the LED dark (0 V; a sketch that does not pulse the LED reads 0),
    /// the rise shape, the hold after the LED goes dark, the output above 0.5 mg/m3 (a tenth of the slope, at most 3.6 V;
    /// DFRobot's code treats more than 3.5 V as over range). Not modelled: the pulse-width dependence of the output, the
    /// temperature drift of Voc, the LED's RC supply.
    /// </summary>
    public class GP2Y1010AU0F : IGPIOReceiver
    {
        public GP2Y1010AU0F(IMachine machine, IAnalogInputs adc, int channel, double density = 0, bool ledActiveLow = true,
                            double voc = 0.9, double sensitivity = 0.5)
        {
            this.machine = machine;
            this.adc = adc;
            this.channel = channel;
            LedActiveLow = ledActiveLow;
            Density = density;
            Voc = voc;
            Sensitivity = sensitivity;
            Reset();
        }

        public bool LedActiveLow { get; }

        /// <summary>Dust density, mg/m3.</summary>
        public double Density { get; set; }

        /// <summary>Output voltage with no dust, V.</summary>
        public double Voc { get; set; }

        /// <summary>V per 0.1 mg/m3.</summary>
        public double Sensitivity { get; set; }

        public double DarkVoltage { get; set; } = 0;

        public bool LedOn { get; private set; }

        public int Pulses { get; private set; }

        public double Voltage { get; private set; }

        /// <summary>Vo 0.28 ms into a pulse for the dust density now.</summary>
        public double PulseVoltage
        {
            get
            {
                var v = Voc + Sensitivity * Math.Max(0, Density) / 0.1;
                var knee = Voc + Sensitivity * 5;
                if(v > knee)
                {
                    v = knee + (v - knee) / 10;
                }
                return Math.Min(v, 3.6);
            }
        }

        public void Reset()
        {
            generation++;
            LedOn = false;
            Pulses = 0;
            ledLevel = LedActiveLow;
            Output(DarkVoltage);
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0 || value == ledLevel)
            {
                return;
            }
            ledLevel = value;
            var on = value != LedActiveLow;
            if(on == LedOn)
            {
                return;
            }
            LedOn = on;
            var g = ++generation;
            if(on)
            {
                Pulses++;
                // rise in four steps to the full value 0.28 ms after the edge
                for(var i = 1; i <= 4; i++)
                {
                    var share = i / 4.0;
                    PartTime.After(machine, Rise * share, () =>
                    {
                        if(g == generation)
                        {
                            Output(DarkVoltage + share * (PulseVoltage - DarkVoltage));
                        }
                    });
                }
            }
            else
            {
                PartTime.After(machine, Hold, () =>
                {
                    if(g == generation)
                    {
                        Output(DarkVoltage);
                    }
                });
            }
        }

        private void Output(double volts)
        {
            Voltage = volts;
            adc?.SetVoltage(channel, volts);
        }

        private readonly IMachine machine;
        private readonly IAnalogInputs adc;
        private readonly int channel;
        private bool ledLevel;
        private int generation;

        private const double Rise = 0.28e-3, Hold = 0.04e-3;
    }
}
