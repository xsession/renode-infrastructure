//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Trinamic (Analog Devices) TMC6300 low-voltage three-phase BLDC/PMSM driver with integrated MOSFETs and direct
    /// six-line control (data sheet Rev. 1.01, 2019-11-06). GPIO inputs: 0 UH, 1 UL, 2 VH, 3 VL, 4 WH, 5 WL
    /// (1 = that FET on, pin table), 6 VIO/NSTDBY (the I/O supply: low = standby and reset; constructor <c>vio</c> is
    /// its level while no MCU pin drives it, high as on a board that feeds VIO from its logic supply).
    /// <para>Bridge: each FET follows its input; "internal break-before-make logic ensures that no cross-conduction
    /// occurs" (section 2) - what the outputs do when both inputs of a phase are high is not stated: both FETs are
    /// taken off then (Hi-Z). Input delay (250-500 ns, inputs sampled with 12 MHz) is not modelled.</para>
    /// <para>Protection (section 5, DC characteristics): short to GND - the high side conducts with VS - VOx above
    /// the short-to-GND threshold (0.5 to 0.8 V, no typical value given: 0.65 V used, <see cref="ShortToGndVolts"/>)
    /// - and short to VS - the low side conducts with VOx above 1.2 V (typical, <see cref="ShortToVsVolts"/>); the
    /// voltage is the current times the FET's RDSon (170 mΩ typical, <c>rdsOn</c>) plus, for the low side, the sense
    /// resistor at BRUV/BRW (<c>senseResistor</c>). The detector delay is 1 µs and the chip "retries three times"
    /// before it switches off: taken as 3 µs over the threshold. Then all bridges switch off and DIAG goes high,
    /// latched until VIO/NSTDBY is cycled ("Reset by VIO cycle"). Over-temperature (<see cref="DieTemperature"/>):
    /// above 150 °C the bridges switch off and DIAG goes high; the driver stays off until the temperature is below
    /// the 120 °C pre-warning level, DIAG stays high until a VIO cycle (figure 5.1: set by short or ot, reset by
    /// NSTDBY / power-on reset). VS under-voltage (<see cref="Supply"/>): below 1.6 V (falling) the chip is in reset,
    /// it starts again above 1.8 V (rising); DIAG is not set by it. VS operating range 2 to 11 V.</para>
    /// <para>DIAG (<see cref="Diag"/>) is a push-pull output, high = error. Current sense (section 4): the low sides of
    /// U and V share BRUV, W has BRW; with <c>senseResistor</c> &gt; 0 their voltages (resistor times the low-side
    /// currents) go to <c>adc</c> channels <c>senseUVChannel</c> / <c>senseWChannel</c> (<see cref="SenseUV"/>,
    /// <see cref="SenseW"/>).</para>
    /// <para>A <see cref="BldcMotor"/> (constructor <c>motor</c>) is driven by the outputs.</para>
    /// </summary>
    public class TMC6300 : ThreePhaseDriver
    {
        public TMC6300(IMachine machine, BldcMotor motor = null, double supply = 8, bool vio = true, double rdsOn = 0.17,
            double senseResistor = 0, IAnalogInputs adc = null, int senseUVChannel = -1, int senseWChannel = -1)
            : base(machine, motor, supply, 7)
        {
            RdsOn = rdsOn;
            SenseResistor = senseResistor;
            this.adc = adc;
            this.senseUVChannel = senseUVChannel;
            this.senseWChannel = senseWChannel;
            Diag = new GPIO();
            SetPinDefault(6, vio);
            Reset();
            AttachMotor();
        }

        /// <summary>DIAG: high = driver error (short or over-temperature), until a VIO cycle.</summary>
        public GPIO Diag { get; }

        public double RdsOn { get; set; }
        public double SenseResistor { get; set; }
        public double ShortToGndVolts { get; set; } = 0.65;
        public double ShortToVsVolts { get; set; } = 1.2;

        public bool Standby => !pin[6];
        public bool UnderVoltage => underVoltage;
        public bool ShortDetected => shortLatched;
        public bool OverTemperature => overTemperature;
        public bool DiagActive => diagLatched;

        public double SenseUV
        {
            get
            {
                Sync();
                return SenseResistor * (LowSideCurrent(0) + LowSideCurrent(1));
            }
        }

        public double SenseW
        {
            get
            {
                Sync();
                return SenseResistor * LowSideCurrent(2);
            }
        }

        public override void Reset()
        {
            base.Reset();
            shortLatched = diagLatched = overTemperature = false;
            underVoltage = supplyVolts < UvFalling;
            Update();
        }

        protected override void OnPin(int number, bool value, bool old)
        {
            if(number == 6 && !value && old)
            {
                shortLatched = diagLatched = false;         // VIO cycle: standby resets the chip
                Log("STANDBY");
            }
            else if(number == 6 && value && !old)
            {
                Log("WAKE");
            }
        }

        protected override void OnSupplyChanged(double old, double now)
        {
            if(!underVoltage && now < UvFalling)
            {
                underVoltage = true;
                shortLatched = diagLatched = false;         // power-on reset
                Log("UV+");
            }
            else if(underVoltage && now >= UvRising)
            {
                underVoltage = false;
                Log("UV-");
            }
        }

        protected override void OnTemperatureChanged()
        {
            if(!overTemperature && temperature > OtShutdown)
            {
                overTemperature = true;
                diagLatched = true;
                Log("OT");
            }
            else if(overTemperature && temperature < OtRelease)
            {
                overTemperature = false;
                Log("OT-");
            }
        }

        protected override void ComputeGates(bool[] h, bool[] l)
        {
            var off = Standby || underVoltage || shortLatched || overTemperature;
            for(var k = 0; k < 3; k++)
            {
                var hi = pin[2 * k];
                var lo = pin[2 * k + 1];
                h[k] = !off && hi && !lo;
                l[k] = !off && lo && !hi;
            }
        }

        protected override double OverCurrentLimit(int k, bool highSide)
        {
            return highSide ? ShortToGndVolts / RdsOn : ShortToVsVolts / (RdsOn + SenseResistor);
        }

        protected override double OverCurrentDeglitch => 3e-6;

        protected override void OnOverCurrent(int k, bool highSide)
        {
            if(shortLatched)
            {
                return;
            }
            shortLatched = diagLatched = true;
            Log((highSide ? "S2G-" : "S2VS-") + "UVW"[k]);
        }

        protected override void UpdateOutputs()
        {
            Diag.Set(diagLatched && !Standby && !underVoltage);
        }

        protected override void PushSense()
        {
            if(adc == null)
            {
                return;
            }
            if(senseUVChannel >= 0)
            {
                adc.SetVoltage(senseUVChannel, SenseResistor * (LowSideCurrent(0) + LowSideCurrent(1)));
            }
            if(senseWChannel >= 0)
            {
                adc.SetVoltage(senseWChannel, SenseResistor * LowSideCurrent(2));
            }
        }

        private const double UvFalling = 1.6, UvRising = 1.8, OtShutdown = 150, OtRelease = 120;

        private readonly IAnalogInputs adc;
        private readonly int senseUVChannel, senseWChannel;
        private bool shortLatched, diagLatched, overTemperature, underVoltage;
    }
}
