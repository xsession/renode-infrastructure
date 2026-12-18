//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Avia HX710A / HX710B, 24-bit ADC with a fixed gain of 128 and a 2-wire interface (the HX711's, with other meanings of the
    /// extra pulses). Input 0 is PD_SCK; <see cref="Dout"/> goes to the MCU's DOUT pin.
    /// <list type="bullet">
    /// <item>DOUT high: no data. DOUT low: a conversion is ready. Each rising edge of PD_SCK shifts out the next bit, MSB first;
    /// after the 24 data bits, 1, 2 or 3 more pulses (25, 26, 27 in all) select the next conversion and the 25th pulls DOUT high
    /// again: 25 = differential input at 10 Hz, 26 = the HX710A's temperature / the HX710B's DVDD-AVDD difference at 40 Hz,
    /// 27 = differential input at 40 Hz.</item>
    /// <item>Data: 24 bits two's complement, saturating at 800000h / 7FFFFFh. The full-scale differential input is
    /// ±0.5 · VREF / 128 (±20 mV at VREF = 5 V), so code = 2^23 · VIN · 128 / (VREF / 2).</item>
    /// <item>After power-on, a reset or power-down, and after the input or the rate changes, DOUT stays high for 4 output periods
    /// (the A/B data sheet); with the same selection the next result comes one period later.</item>
    /// <item>PD_SCK high for more than 60 µs powers the chip down; going low again resets it and conversions start again.</item>
    /// </list>
    /// Sources: HX710 (English) and HX710(A/B) (Chinese) data sheets of Avia Semiconductor: table 3, figures 2 and 3, the key
    /// characteristics table.
    /// Not stated in the data sheets, and so chosen here: the scale of the HX710A's temperature and of the HX710B's DVDD-AVDD
    /// reading (they are given as raw codes, <see cref="TemperatureCode"/> and <see cref="SupplyDifferenceCode"/>), and the
    /// selection after a power-down: the English sheet says it returns to differential 10 Hz, the A/B sheet says it is kept
    /// (unless the power-down falls in the period in which the selection changed); this model keeps it.
    /// Not modelled: noise, offset and gain errors, the 10 µs-level timing limits T1..T4.
    /// </summary>
    public class HX710 : IGPIOReceiver
    {
        public HX710(IMachine machine, string variant = "B", double reference = 5.0)
        {
            if(variant != "A" && variant != "B")
            {
                throw new ArgumentException("variant is A (temperature) or B (DVDD-AVDD)");
            }
            this.machine = machine;
            Variant = variant;
            Reference = reference;
            Dout = new GPIO();
            Reset();
        }

        public GPIO Dout { get; }

        public string Variant { get; }

        /// <summary>The differential input INP - INN in volts (±20 mV full scale at VREF = 5 V).</summary>
        public double InputVoltage { get; set; }

        /// <summary>The voltage at VREF (1.8 V to AVDD).</summary>
        public double Reference { get; set; }

        /// <summary>HX710A: the code of the temperature conversion (its scale is not given; the A/B sheet says about 20.4 counts per
        /// degree in 15 stable bits, with large offsets from chip to chip).</summary>
        public int TemperatureCode { get; set; }

        /// <summary>HX710B: the code of the DVDD-AVDD conversion (its scale is not given in the data sheet).</summary>
        public int SupplyDifferenceCode { get; set; }

        /// <summary>The next conversion: 25, 26 or 27 (pulses that selected it).</summary>
        public int Selection => selection;

        public double SamplesPerSecond => selection == 25 ? 10 : 40;

        public bool PoweredDown { get; private set; }

        public int Conversions { get; private set; }

        public void Reset()
        {
            selection = 25;
            pulses = 0;
            highSince = -1;
            PoweredDown = false;
            Conversions = 0;
            Start(Settling);
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0 || value == clock)
            {
                return;
            }
            clock = value;
            var now = PartTime.Now(machine);
            if(value)
            {
                highSince = now;
                PartTime.After(machine, PowerDownTime, () => CheckPowerDown(now));
                if(!ready && pulses == 0)
                {
                    return;                                             // no data: the pulse does nothing
                }
                pulses++;
                if(pulses <= 24)
                {
                    Dout.Set(((data >> (24 - pulses)) & 1) != 0);
                }
                else if(pulses == 25)
                {
                    frameSelection = selection;
                    ready = false;
                    Dout.Set(true);                                     // the 25th pulse pulls DOUT high
                }
                return;
            }
            if(PoweredDown)
            {
                PoweredDown = false;                                    // back to normal operation: a reset
                pulses = 0;
                Start(Settling);
            }
            else if(pulses >= 25)
            {
                // the 25th, 26th or 27th pulse: each one chooses again until the next result is ready
                selection = Math.Min(27, pulses);
                Start(selection == frameSelection ? 1 : Settling);
            }
            highSince = -1;
        }

        private void CheckPowerDown(double since)
        {
            if(clock && highSince == since && !PoweredDown)
            {
                PoweredDown = true;
                generation++;
                ready = false;
                Dout.Set(true);
            }
        }

        /// <summary>Conversions with the selection that is set; the first result after <paramref name="periods"/> periods.</summary>
        private void Start(int periods)
        {
            var mine = ++generation;
            ready = false;
            Dout.Set(true);
            PartTime.After(machine, periods / SamplesPerSecond, () => Convert(mine));
        }

        private void Convert(int mine)
        {
            if(mine != generation)
            {
                return;
            }
            double code;
            if(selection == 26)
            {
                code = Variant == "A" ? TemperatureCode : SupplyDifferenceCode;
            }
            else
            {
                code = Reference <= 0 ? 0 : InputVoltage * 128 / (Reference / 2) * 8388608;
            }
            var v = (int)Math.Round(Math.Max(-8388608, Math.Min(8388607, code)));
            if(pulses == 0 || pulses >= 25)
            {
                pulses = 0;
                data = (uint)v & 0xFFFFFF;                              // a result is not changed while it is read out
                ready = true;
                Conversions++;
                Dout.Set(false);
            }
            PartTime.After(machine, 1 / SamplesPerSecond, () => Convert(mine));
        }

        private readonly IMachine machine;
        private uint data;
        private int selection, frameSelection, pulses, generation;
        private bool ready, clock;
        private double highSince;

        private const int Settling = 4;                                 // output periods after a reset or a new selection
        private const double PowerDownTime = 60e-6;
    }
}
