//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// KY-026 flame sensor module (and the 4-pin "flame sensor" boards like it): an infrared receiver (760-1100 nm) whose
    /// voltage goes to AO (ADC channel <c>channel</c>) and to an LM393 comparator with a trimmer; DO (<see cref="DigitalOut"/>)
    /// goes high when the flame is detected (Joy-IT sensor kit page: the analog signal is inverted - more IR gives a
    /// lower voltage - and "a logical high signal on the digital pin" when the trimmer's value is exceeded).
    /// <see cref="Intensity"/> is the relative IR irradiance, 0 (dark) to 1 (the receiver saturated, a flame close by).
    /// Not stated in the sources read, and so chosen here: the transfer AO = VCC·(1 - Intensity), linear; the trimmer
    /// (<see cref="Threshold"/>, the AO voltage below which DO is high, 2.5 V); <c>doActiveHigh</c> false gives the
    /// boards whose DO goes low on a flame.
    /// </summary>
    public class FlameSensorModule : IPeripheral
    {
        public FlameSensorModule(IMachine machine, IAnalogInputs adc, int channel, double intensity = 0, double vcc = 5.0, double threshold = 2.5,
                                 bool doActiveHigh = true)
        {
            this.adc = adc;
            this.channel = channel;
            this.intensity = intensity;
            Vcc = vcc;
            threshold_ = threshold;
            DoActiveHigh = doActiveHigh;
            DigitalOut = new GPIO();
            Reset();
        }

        public GPIO DigitalOut { get; }

        public double Intensity { get => intensity; set { intensity = value; Update(); } }

        public double Threshold { get => threshold_; set { threshold_ = value; Update(); } }

        public double Vcc { get; }

        public bool DoActiveHigh { get; }

        public double Voltage { get; private set; }

        public bool Detected { get; private set; }

        public void Reset()
        {
            Update();
        }

        private void Update()
        {
            Voltage = Vcc * (1 - Math.Max(0, Math.Min(1, intensity)));
            adc?.SetVoltage(channel, Voltage);
            Detected = Voltage < threshold_;
            DigitalOut.Set(Detected == DoActiveHigh);
        }

        private readonly IAnalogInputs adc;
        private readonly int channel;
        private double intensity, threshold_;
    }
}
