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
    /// TI TPA3116D2 stereo class-D amplifier, as the common "TPA3116D2 board" uses it: an MCU pin (or a voltage) through a
    /// volume pot and an input capacitor into each channel's differential input. Facts from the data sheet SLOS708G
    /// (April 2012, revised December 2017):
    /// <list type="bullet">
    /// <item>Gain (7.3.1, table 1): one GAIN/SLV pin with a resistor divider, read by an internal ADC: 20, 26, 32 or 36 dB
    /// (master or slave). It is latched at power-up and cannot change while the device is powered: <see cref="GainSetting"/>
    /// is what the divider sets, <see cref="GainDb"/> what was latched (at construction and when PVCC comes back above its
    /// under-voltage level). The input impedance follows the gain: 60, 30, 15, 9 kΩ; with the recommended input
    /// capacitors 1.5, 3.3, 5.6, 10 µF (table 1) the input high-pass τ = Zi·Ci is 90, 99, 84, 90 ms
    /// (<c>inputCapacitance</c> in µF, 0 = the recommended one; <see cref="CouplingTau"/> 0 = DC coupled).</item>
    /// <item>Output: BTL, differential output = gain · differential input, limited to ±PVCC, or to the PLIMIT "virtual
    /// rail" 4 × V(PLIMIT) when that is lower (7.3.5, equation 2; <c>plimit</c> volts, 0 = PLIMIT tied to GVDD: no
    /// limit). PBTL (<c>pbtl</c>, LINP/LINN grounded at power-up, 7.3.x): mono, the right input drives both outputs.
    /// The switching, the output filter, the speaker impedance and distortion below clipping are not modelled.</item>
    /// <item>SDZ low (GPIO 2): shutdown, outputs High Z, toff 2 µs; high: outputs on after ton 10 ms (table 6.x); a low
    /// SDZ clears the latched faults. MUTE high (GPIO 3): outputs High Z. Default levels <c>sdz</c> high, MUTE low (as
    /// most boards strap them).</item>
    /// <item>Faults (table 4): over-current (an output short: <see cref="OutputShort"/>), over-temperature above 150 °C
    /// (<see cref="DieTemperature"/>) and too high DC offset (7.3.9: the output at or above the table 5 offset - 0.96 V at
    /// 4.5 V, 1.3 V at 6 V, 2.6 V at 12 V, 3.9 V at 18 V, linear between - for more than 420 ms) pull FAULTZ
    /// (<see cref="Fault"/>, open drain) low and put the outputs in High Z, latched until SDZ goes low. PVCC under 4.5 V
    /// or over 27 V: High Z, self-clearing, not on FAULTZ.</item>
    /// </list>
    /// Inputs: GPIO 0 left, 1 right: MCU pins (push-pull, <c>sourceHigh</c> V when high) through the volume pot
    /// (<see cref="Volume"/>); or <see cref="InputLeft"/>/<see cref="InputRight"/> in volts. <see cref="Level"/> /
    /// <see cref="LevelRight"/> = output / PVCC (-1..1, 0 when High Z): the speakers' sources for embeddyn's AudioCapture
    /// ("sysbus.amp.Level"), as the LM386's Level. For tests: <see cref="OutputPeakVolts"/>, <see cref="Clipped"/>,
    /// <see cref="Frequency"/>/<see cref="Notes"/> of the left input pin, <see cref="Events"/>.
    /// </summary>
    public class TPA3116D2 : IGPIOReceiver
    {
        public TPA3116D2(IMachine machine, double pvcc = 12, int gainDb = 20, bool pbtl = false, double volume = 1.0,
            double sourceHigh = 5.0, double inputCapacitance = 0, double plimit = 0, bool sdz = true)
        {
            this.machine = machine;
            if(Array.IndexOf(Gains, gainDb) < 0)
            {
                throw new ConstructionException("TPA3116D2: the gain is 20, 26, 32 or 36 dB");
            }
            supply = pvcc;
            GainSetting = gainDb;
            Pbtl = pbtl;
            Volume = volume;
            SourceHigh = sourceHigh;
            capacitance = inputCapacitance;
            Plimit = plimit;
            sdzDefault = sdz;
            Fault = new GPIO();
            notes = new Buzzer(machine);
            Reset();
        }

        public GPIO Fault { get; }

        /// <summary>The gain (dB) the GAIN/SLV divider sets; it takes effect at the next power-up.</summary>
        public int GainSetting
        {
            get => gainSetting;
            set
            {
                if(Array.IndexOf(Gains, value) < 0)
                {
                    throw new RecoverableException("TPA3116D2: the gain is 20, 26, 32 or 36 dB");
                }
                gainSetting = value;
            }
        }

        /// <summary>The latched gain (dB).</summary>
        public int GainDb => gainDb;
        public double Gain => Math.Pow(10, gainDb / 20.0);
        public double InputImpedance => Zi[Array.IndexOf(Gains, gainDb)];
        public double CouplingTau { get; set; }

        public bool Pbtl { get; }
        public double Volume { get; set; }
        public double SourceHigh { get; set; }
        public double Plimit { get; set; }

        public double Supply
        {
            get => supply;
            set
            {
                Advance();
                var wasUv = supply < UvLevel;
                supply = value;
                if(wasUv && supply >= UvLevel)
                {
                    Latch();                        // a power-up: the gain is read again, then the start-up
                    Log("POWER-UP");
                    if(sdzPin)
                    {
                        StartUp();
                    }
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
                if(value > 150 && !overTemperature)
                {
                    overTemperature = true;
                    Log("OT");
                }
                Update();
            }
        }

        public bool OutputShort
        {
            get => outputShort;
            set
            {
                Advance();
                outputShort = value;
                if(value && Active && !overCurrent)
                {
                    overCurrent = true;
                    Log("OC");
                }
                Update();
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
                WatchDc();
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
                WatchDc();
            }
        }

        /// <summary>Outputs switching (not shut down, muted, starting, protected).</summary>
        public bool Active
        {
            get
            {
                Advance();
                return On;
            }
        }

        public double OutputLeft => Output(0);
        public double OutputRight => Output(1);

        public double Level => supply > 0 ? Output(0) / supply : 0;
        public double LevelRight => supply > 0 ? Output(1) / supply : 0;

        public double OutputPeakVolts { get; private set; }
        public bool Clipped { get; private set; }
        public bool DcFault => dcFault;
        public bool OverCurrent => overCurrent;
        public bool OverTemperature => overTemperature;

        public double Frequency => notes.Frequency;
        public string Notes => notes.Notes;

        public string Events => string.Join(",", events);

        public void ClearStatistics()
        {
            Advance();
            OutputPeakVolts = 0;
            Clipped = false;
        }

        public void Reset()
        {
            last = PartTime.Now(machine);
            input[0] = input[1] = coupled[0] = coupled[1] = 0;
            sdzPin = sdzDefault;
            mutePin = false;
            overCurrent = overTemperature = dcFault = outputShort = false;
            dcSince[0] = dcSince[1] = -1;
            starting = false;
            events.Clear();
            notes.Reset();
            Latch();
            OutputPeakVolts = 0;
            Clipped = false;
            generation++;
            if(sdzPin)
            {
                StartUp();
            }
            Update();
        }

        public void OnGPIO(int number, bool value)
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
                WatchDc();
                return;
            case 2:
                if(value == sdzPin)
                {
                    return;
                }
                sdzPin = value;
                if(!value)
                {
                    overCurrent = false;
                    overTemperature = temperature > 150;
                    dcFault = false;
                    generation++;
                    starting = false;
                    Log("SHUTDOWN");
                }
                else
                {
                    StartUp();
                }
                break;
            case 3:
                mutePin = value;
                break;
            default:
                return;
            }
            Update();
        }

        private bool PowerOk => supply >= UvLevel && supply <= OvLevel;

        private bool On => sdzPin && !starting && !mutePin && PowerOk && !overCurrent && !overTemperature && !dcFault;

        private void Latch()
        {
            gainDb = gainSetting;
            var i = Array.IndexOf(Gains, gainDb);
            var c = capacitance > 0 ? capacitance : Caps[i];
            CouplingTau = Zi[i] * c * 1e-6;
        }

        private void StartUp()
        {
            starting = true;
            var g = ++generation;
            PartTime.After(machine, TurnOn, () =>
            {
                if(g != generation)
                {
                    return;
                }
                Advance();
                starting = false;
                Log("ON");
                Update();
                WatchDc();
            });
        }

        private void SetInput(int ch, double v)
        {
            coupled[ch] += v - input[ch];
            input[ch] = v;
        }

        private void Advance()
        {
            var now = PartTime.Now(machine);
            var dt = now - last;
            if(dt <= 0)
            {
                return;
            }
            // DC detect: the output stayed at or beyond the offset threshold, same polarity, for 420 ms
            if(On)
            {
                var threshold = DcThreshold(supply);
                for(var ch = 0; ch < 2; ch++)
                {
                    // the output over this interval starts at Raw(ch) and decays with the coupling capacitor
                    var start = Raw(ch);
                    double stay;
                    if(Math.Abs(start) < threshold)
                    {
                        stay = 0;
                    }
                    else
                    {
                        stay = CouplingTau > 0 ? Math.Min(dt, CouplingTau * Math.Log(Math.Abs(start) / threshold)) : dt;
                    }
                    if(stay <= 0)
                    {
                        dcSince[ch] = -1;
                        continue;
                    }
                    if(dcSince[ch] < 0 || Math.Sign(start) != dcSign[ch])
                    {
                        dcSince[ch] = last;
                        dcSign[ch] = Math.Sign(start);
                    }
                    if(last + stay - dcSince[ch] > DcTime && !dcFault)
                    {
                        dcFault = true;
                        Log("DC");
                    }
                    if(stay < dt)
                    {
                        dcSince[ch] = -1;
                    }
                }
            }
            if(CouplingTau > 0)
            {
                var k = Math.Exp(-dt / CouplingTau);
                coupled[0] *= k;
                coupled[1] *= k;
            }
            last = now;
            Update();
            WatchDc();
        }

        // while the output sits beyond the DC threshold, look again when the 420 ms would be over
        private void WatchDc()
        {
            if(!On || dcWatch)
            {
                return;
            }
            var threshold = DcThreshold(supply);
            if(Math.Abs(Raw(0)) < threshold && Math.Abs(Raw(1)) < threshold)
            {
                return;
            }
            dcWatch = true;
            var wait = 0.05;
            for(var ch = 0; ch < 2; ch++)
            {
                if(dcSince[ch] >= 0)
                {
                    wait = Math.Min(wait, Math.Max(1e-6, dcSince[ch] + DcTime - PartTime.Now(machine) + 1e-6));
                }
            }
            PartTime.After(machine, wait, () =>
            {
                dcWatch = false;
                Advance();
            });
        }

        // the differential output before the High Z switch
        private double Raw(int ch)
        {
            var src = Pbtl ? 1 : ch;
            var vin = CouplingTau > 0 ? coupled[src] : input[src];
            return Gain * vin;
        }

        private double Rail => Plimit > 0 ? Math.Min(supply, 4 * Plimit) : supply;

        private double Clamp(double v) => Math.Max(-Rail, Math.Min(Rail, v));

        private double Output(int ch)
        {
            Advance();
            return On ? Clamp(Raw(ch)) : 0;
        }

        private void Record()
        {
            Update();
            if(!On)
            {
                return;
            }
            for(var ch = 0; ch < 2; ch++)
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

        private void Update()
        {
            Fault.Set(!(overCurrent || overTemperature || dcFault));
            if(outputShort && On && !overCurrent)
            {
                overCurrent = true;
                Log("OC");
                Fault.Set(false);
            }
        }

        private static double DcThreshold(double pvcc)
        {
            if(pvcc <= DcV[0])
            {
                return DcT[0] * pvcc / DcV[0];
            }
            for(var i = 1; i < DcV.Length; i++)
            {
                if(pvcc <= DcV[i])
                {
                    return DcT[i - 1] + (DcT[i] - DcT[i - 1]) * (pvcc - DcV[i - 1]) / (DcV[i] - DcV[i - 1]);
                }
            }
            return DcT[DcT.Length - 1] * pvcc / DcV[DcV.Length - 1];
        }

        private void Log(string e)
        {
            if(events.Count < 100)
            {
                events.Add(e);
            }
        }

        private static readonly int[] Gains = { 20, 26, 32, 36 };
        private static readonly double[] Zi = { 60e3, 30e3, 15e3, 9e3 };
        private static readonly double[] Caps = { 1.5, 3.3, 5.6, 10 };
        private static readonly double[] DcV = { 4.5, 6, 12, 18 };
        private static readonly double[] DcT = { 0.96, 1.3, 2.6, 3.9 };
        private const double UvLevel = 4.5, OvLevel = 27, TurnOn = 10e-3, DcTime = 0.42;

        private readonly IMachine machine;
        private readonly Buzzer notes;
        private readonly bool sdzDefault;
        private readonly double capacitance;
        private readonly double[] input = new double[2], coupled = new double[2], dcSince = new double[2];
        private readonly int[] dcSign = new int[2];
        private readonly System.Collections.Generic.List<string> events = new System.Collections.Generic.List<string>();
        private double supply, temperature = 25, last;
        private int gainSetting, gainDb, generation;
        private bool sdzPin, mutePin, starting, overCurrent, overTemperature, dcFault, outputShort, dcWatch;
    }
}
