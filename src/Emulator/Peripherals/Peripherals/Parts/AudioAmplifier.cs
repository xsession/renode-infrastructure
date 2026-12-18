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
    /// Analog-input audio power amplifiers as the hobby modules use them: an MCU pin (or a voltage) through the module's
    /// volume pot and input capacitor into the amplifier, the output to a speaker. <c>chip</c> picks the part; the
    /// facts per part (anything not listed is not modelled):
    /// <list type="bullet">
    /// <item><b>PAM8302A</b> (Diodes DS41333 rev. 6-2, May 2021; Adafruit "Mono 2.5W Class D"): mono, filterless
    /// class D, BTL. Gain A = 20·log(RF / (RI + RIN)) with RF = 150 kΩ, RI = 10 kΩ: 23.5 dB with no external RIN
    /// (<c>inputResistor</c> Ω adds RIN). Input high-pass: CI with the 10 kΩ RI (+ RIN) (<c>inputCapacitance</c> µF,
    /// 0 = DC coupled). Supply 2.0-5.5 V; UVLO at 2.1 V or below shuts it down until the supply is reset or SD is
    /// cycled. SD (GPIO 2) low = shutdown (VSL 0.4 V / VSH 1.2 V). Over-temperature 135 °C typ. with 30 °C hysteresis
    /// (self-recovering). Short-circuit protection exists (feature list) but its behaviour is not described: the
    /// outputs are off while <see cref="OutputShort"/> is set.</item>
    /// <item><b>PAM8610</b> (Diodes DS36447 rev. 2-3, September 2020): stereo 10 W class D, BTL, supply 7-15 V.
    /// The DC volume control (32 steps, -75 dB to +32 dB, set by VOLUME/VREF per the data sheet's table 1) - the
    /// table's values are not in the text version that could be read, so the gain is set directly (<c>gainDb</c>,
    /// -75..32; the module's volume pot is the input attenuator <see cref="Volume"/>). SD (GPIO 2) low = shutdown;
    /// MUTE (GPIO 3) high = outputs disabled. Short circuit (any output short) is latched and cleared only by
    /// cycling SD low and high. Over-temperature shutdown 150 °C with 40 °C hysteresis. FADE ramps (&lt; 1 ms with FADE
    /// high) are not modelled.</item>
    /// <item><b>TDA2030A</b> (ST Doc ID 1459 rev. 2, July 2011): class AB, single-ended output. Non-inverting gain
    /// 1 + R1/R2 (table 7: R1 22 kΩ, R2 680 Ω recommended; <c>r1</c>, <c>r2</c>). Supply ±6 to ±22 V or single 12 to
    /// 44 V (<c>supply</c> = total; with a single supply the output sits at half of it and the speaker is AC coupled).
    /// Input resistance R3 22 kΩ (table 7) for the input high-pass. Thermal shutdown at 145 °C typ. (assumed
    /// self-recovering at 135 °C: the data sheet gives no hysteresis). Short circuit: current limiting (output 0 here
    /// while <see cref="OutputShort"/>). The output swing is not tabulated: <c>headroom</c> volts from each rail
    /// (default 1.5 V: an assumption).</item>
    /// </list>
    /// Inputs: GPIO 0 left, 1 right (MCU pins, push-pull, <c>sourceHigh</c> V when high, through <see cref="Volume"/>);
    /// or <see cref="InputLeft"/>/<see cref="InputRight"/> in volts. A mono part uses the left input. Outputs:
    /// <see cref="OutputLeft"/>/<see cref="OutputRight"/> (V, differential for BTL, around mid-supply for single-ended),
    /// <see cref="Level"/>/<see cref="LevelRight"/> = output / its full swing (-1..1), the speaker's source for embeddyn's
    /// AudioCapture ("sysbus.amp.Level"). For tests: <see cref="OutputPeakVolts"/>, <see cref="Clipped"/>,
    /// <see cref="Frequency"/>/<see cref="Notes"/> of the left pin, <see cref="Events"/>, <see cref="GainDb"/>.
    /// </summary>
    public class AudioAmplifier : IGPIOReceiver
    {
        public AudioAmplifier(IMachine machine, string chip = "PAM8302A", double supply = 5, double gainDb = 0,
            double volume = 1.0, double sourceHigh = 5.0, double inputCapacitance = 0, double inputResistor = 0,
            double r1 = 22000, double r2 = 680, double headroom = 1.5, bool sd = true)
        {
            this.machine = machine;
            Chip = chip.ToUpperInvariant();
            switch(Chip)
            {
            case "PAM8302A":
                Btl = true; Stereo = false;
                MinSupply = 2.0; MaxSupply = 5.5; UvLevel = 2.1;
                OtTrip = 135; OtRelease = 105;
                inputImpedance = 10e3 + inputResistor;
                this.gainDb = 20 * Math.Log10(150e3 / (10e3 + inputResistor));
                break;
            case "PAM8610":
                Btl = true; Stereo = true;
                MinSupply = 7; MaxSupply = 15; UvLevel = 7;
                OtTrip = 150; OtRelease = 110;
                if(gainDb < -75 || gainDb > 32)
                {
                    throw new ConstructionException("AudioAmplifier: the PAM8610 gain is -75 to +32 dB");
                }
                this.gainDb = gainDb;
                inputImpedance = 0;
                latchShort = true;
                break;
            case "TDA2030A":
                Btl = false; Stereo = false;
                MinSupply = 12; MaxSupply = 44; UvLevel = 12;
                OtTrip = 145; OtRelease = 135;
                this.gainDb = 20 * Math.Log10(1 + r1 / r2);
                inputImpedance = 22e3;
                break;
            default:
                if(!CustomChip(Chip))
                {
                    throw new ConstructionException("AudioAmplifier: chip is PAM8302A, PAM8610 or TDA2030A");
                }
                this.gainDb = gainDb;
                break;
            }
            this.supply = supply;
            if(supply < MinSupply || supply > MaxSupply)
            {
                throw new ConstructionException($"AudioAmplifier: the {Chip} supply is {MinSupply} to {MaxSupply} V");
            }
            Volume = volume;
            SourceHigh = sourceHigh;
            Headroom = headroom;
            CouplingTau = inputImpedance > 0 ? inputImpedance * inputCapacitance * 1e-6 : 0;
            sdDefault = sd;
            notes = new Buzzer(machine);
            Reset();
        }

        public string Chip { get; }
        public bool Btl { get; protected set; }
        public bool Stereo { get; protected set; }
        public double MinSupply { get; protected set; }
        public double MaxSupply { get; protected set; }
        public double UvLevel { get; protected set; }
        public double OtTrip { get; protected set; }
        public double OtRelease { get; protected set; }

        public virtual double GainDb => gainDb;
        public double Gain => Math.Pow(10, GainDb / 20.0);
        public double CouplingTau { get; set; }
        public double Volume { get; set; }
        public double SourceHigh { get; set; }
        public double Headroom { get; set; }

        public double Supply
        {
            get => supply;
            set
            {
                Advance();
                supply = value;
                if(supply < UvLevel)
                {
                    if(!underVoltage)
                    {
                        Log("UV");
                    }
                    underVoltage = true;
                }
                else if(underVoltage && Chip != "PAM8302A")
                {
                    underVoltage = false;       // PAM8302A: only a supply reset (from below POR, taken as 0 V here) or SD clears it
                }
                if(value <= 0)
                {
                    underVoltage = false;
                }
                Record();
            }
        }

        public double DieTemperature
        {
            get => temperature;
            set
            {
                Advance();
                temperature = value;
                if(value >= OtTrip && !overTemperature)
                {
                    overTemperature = true;
                    Log("OT");
                }
                else if(value <= OtRelease && overTemperature)
                {
                    overTemperature = false;
                    Log("OT-");
                }
            }
        }

        public bool OutputShort
        {
            get => outputShort;
            set
            {
                Advance();
                var wasOn = On;
                outputShort = value;
                if(value && wasOn && latchShort && !shortLatched)
                {
                    shortLatched = true;
                    Log("SC");
                }
            }
        }

        public double InputLeft
        {
            get => input[0];
            set
            {
                Advance();
                SetInput(0, value);
                Record();
            }
        }

        public double InputRight
        {
            get => input[1];
            set
            {
                Advance();
                SetInput(1, value);
                Record();
            }
        }

        public bool Active
        {
            get
            {
                Advance();
                return On;
            }
        }

        /// <summary>The full output swing (V peak) before clipping.</summary>
        public double Rail => Btl ? supply : supply / 2 - Headroom;

        public double OutputLeft => Output(0);
        public double OutputRight => Output(1);
        public double Level => Btl ? Output(0) / supply : Output(0) / (supply / 2);
        public double LevelRight => Btl ? Output(1) / supply : Output(1) / (supply / 2);

        public double OutputPeakVolts { get; private set; }
        public bool Clipped { get; private set; }
        public bool OverTemperature => overTemperature;
        public bool ShortLatched => shortLatched;
        public double Frequency => notes.Frequency;
        public string Notes => notes.Notes;
        public string Events => string.Join(",", events);

        public void ClearStatistics()
        {
            Advance();
            OutputPeakVolts = 0;
            Clipped = false;
        }

        public virtual void Reset()
        {
            last = PartTime.Now(machine);
            input[0] = input[1] = coupled[0] = coupled[1] = 0;
            sdPin = sdDefault;
            mutePin = false;
            overTemperature = shortLatched = outputShort = underVoltage = false;
            temperature = 25;
            events.Clear();
            notes.Reset();
            OutputPeakVolts = 0;
            Clipped = false;
        }

        public virtual void OnGPIO(int number, bool value)
        {
            Advance();
            switch(number)
            {
            case 0:
            case 1:
                if(number == 0)
                {
                    notes.OnGPIO(0, value);
                }
                SetInput(number, value ? SourceHigh * Volume : 0);
                Record();
                return;
            case 2:
                if(value == sdPin)
                {
                    return;
                }
                sdPin = value;
                if(!value)
                {
                    shortLatched = false;
                    underVoltage = supply < UvLevel;
                    Log("SHUTDOWN");
                }
                else
                {
                    Log("ON");
                }
                break;
            case 3:
                mutePin = value;
                break;
            }
            Record();
        }

        protected virtual bool CustomChip(string chip) => false;

        protected bool On => sdPin && !mutePin && !underVoltage && supply >= MinSupply - 1e-9 && supply <= MaxSupply + 1e-9
            && !overTemperature && !shortLatched && !outputShort;

        protected void Log(string e)
        {
            if(events.Count < 100)
            {
                events.Add(e);
            }
        }

        protected void Advance()
        {
            var now = PartTime.Now(machine);
            var dt = now - last;
            if(dt <= 0)
            {
                return;
            }
            if(CouplingTau > 0)
            {
                var k = Math.Exp(-dt / CouplingTau);
                coupled[0] *= k;
                coupled[1] *= k;
            }
            last = now;
        }

        protected void Record()
        {
            if(!On)
            {
                return;
            }
            for(var ch = 0; ch < (Stereo ? 2 : 1); ch++)
            {
                var raw = Raw(ch);
                var v = Clamp(raw);
                if(v != raw)
                {
                    Clipped = true;
                }
                OutputPeakVolts = Math.Max(OutputPeakVolts, Math.Abs(v));
            }
        }

        private void SetInput(int ch, double v)
        {
            coupled[ch] += v - input[ch];
            input[ch] = v;
        }

        private double Raw(int ch)
        {
            var src = Stereo ? ch : 0;
            var vin = CouplingTau > 0 ? coupled[src] : input[src];
            return Gain * vin;
        }

        private double Clamp(double v) => Math.Max(-Rail, Math.Min(Rail, v));

        private double Output(int ch)
        {
            Advance();
            if(!Stereo && ch == 1)
            {
                return 0;
            }
            return On ? Clamp(Raw(ch)) : 0;
        }

        protected readonly IMachine machine;
        private readonly Buzzer notes;
        private readonly bool sdDefault;
        private readonly double gainDb;
        private readonly double inputImpedance;
        private readonly bool latchShort;
        private readonly double[] input = new double[2], coupled = new double[2];
        private readonly List<string> events = new List<string>();
        private double supply, temperature = 25, last;
        private bool sdPin, mutePin, overTemperature, shortLatched, outputShort, underVoltage;
    }
}
