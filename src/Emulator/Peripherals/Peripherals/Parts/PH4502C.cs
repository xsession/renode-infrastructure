//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// PH-4502C pH sensor board (5 V) with its electrode: PO to ADC channel <c>channel</c>, DO (<see cref="DigitalOut"/>).
    /// From Silicon Chip's analysis of the board (September 2023): a TLC4502 stage amplifies the electrode by 3 (measured
    /// 2.997), the reference electrode is biased so that PO is 2.50 V at pH 7 (trimmer VR1, <see cref="Offset"/>), and the
    /// measured curve runs from 3.742 V at pH 0 to 1.255 V at pH 14 - the Nernst slope times 3, falling with pH:
    /// PO = Offset + 3·59.16 mV·(T + 273.15)/298.15·(7 - pH). A comparator against trimmer VR2 (<see cref="Threshold"/>, V)
    /// pulls DO low while PO is above it (acid side). TO (the board's own temperature) is not modelled: the article gives no
    /// scale for it. Not stated in the sources read, and so chosen here: the DO trimmer at 3.0 V.
    /// </summary>
    public class PH4502C : IPeripheral
    {
        public PH4502C(IMachine machine, IAnalogInputs adc, int channel, double ph = 7, double temperature = 25, double vcc = 5.0,
                       double threshold = 3.0)
        {
            this.adc = adc;
            this.channel = channel;
            this.ph = ph;
            this.temperature = temperature;
            Vcc = vcc;
            threshold_ = threshold;
            DigitalOut = new GPIO();
            Reset();
        }

        public GPIO DigitalOut { get; }

        public double Ph { get => ph; set { ph = value; Update(); } }

        public double Temperature { get => temperature; set { temperature = value; Update(); } }

        public double Offset { get => offset; set { offset = value; Update(); } }

        public double Gain { get => gain; set { gain = value; Update(); } }

        public double Threshold { get => threshold_; set { threshold_ = value; Update(); } }

        public double Vcc { get; }

        public double Voltage { get; private set; }

        public bool Alarm { get; private set; }

        public void Reset()
        {
            Update();
        }

        private void Update()
        {
            var e = -0.05916 * (temperature + 273.15) / 298.15 * (ph - 7);   // electrode, 0 V at pH 7
            Voltage = Math.Max(0, Math.Min(Vcc, offset + gain * e));
            adc?.SetVoltage(channel, Voltage);
            Alarm = Voltage > threshold_;
            DigitalOut.Set(!Alarm);
        }

        private readonly IAnalogInputs adc;
        private readonly int channel;
        private double ph, temperature, threshold_, offset = 2.5, gain = 3.0;
    }
}
