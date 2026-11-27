//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>An ADC with settable input voltages (implemented by the AVR ADC and other MCU ADC models).</summary>
    public interface IAnalogInputs : IPeripheral
    {
        void SetVoltage(int channel, double volts);
    }

    /// <summary>
    /// Analog sensor modules on an ADC channel: <c>kind</c> selects the transfer function, the physical
    /// quantity is <see cref="Value"/>, and the module's output voltage is written to <paramref name="adc"/>
    /// channel <paramref name="channel"/> whenever it changes. A digital output (<see cref="DigitalOut"/>,
    /// the modules' comparator "DO" pin, active low) switches at <see cref="Threshold"/> (in units of Value).
    /// <list type="bullet">
    /// <item>"potentiometer" / "joystick": Value = position 0..1 → Vcc·Value (a joystick axis rests at 0.5).</item>
    /// <item>"ldr": Value = illuminance in lux → LDR (GL5528: 10 kΩ at 10 lux, γ = 0.7) to GND with a 10 kΩ
    /// resistor to Vcc, so the voltage falls as light rises (the common module wiring).</item>
    /// <item>"soil": Value = volumetric moisture 0..1 → capacitive sensor v1.2: about 3.0 V dry to 1.2 V wet.</item>
    /// <item>"mq2": Value = gas concentration in ppm (LPG/smoke) → load-resistor voltage from Rs/R0 = 21.9·ppm^-0.47
    /// (datasheet LPG curve), R0 = 10 kΩ clean air, RL = 5 kΩ.</item>
    /// <item>"sound": Value = sound level 0..1 → microphone module envelope around Vcc/2.</item>
    /// <item>"lm35": Value = temperature °C → 10 mV/°C. "tmp36": 500 mV + 10 mV/°C.</item>
    /// <item>"voltage": Value is the voltage itself.</item>
    /// </list>
    /// </summary>
    public class AnalogSensor : IGPIOSender
    {
        public AnalogSensor(IMachine machine, IAnalogInputs adc, int channel, string kind = "potentiometer", double value = 0.5, double vcc = 5.0, double threshold = double.NaN)
        {
            this.adc = adc;
            this.channel = channel;
            Kind = kind.ToLowerInvariant();
            Vcc = vcc;
            Threshold = threshold;
            DigitalOut = new GPIO();
            this.value = value;
            Update();
        }

        public string Kind { get; }

        public double Vcc { get; set; }

        public double Threshold { get; set; }

        public GPIO DigitalOut { get; }

        public double Value
        {
            get => value;
            set
            {
                this.value = value;
                Update();
            }
        }

        public double Voltage { get; private set; }

        public void Reset()
        {
            Update();
        }

        private void Update()
        {
            double v;
            switch(Kind)
            {
            case "potentiometer":
            case "joystick":
                v = Vcc * Clamp(value, 0, 1);
                break;
            case "ldr":
            {
                var lux = Math.Max(0.01, value);
                var r = 10000 * Math.Pow(lux / 10.0, -0.7);
                v = Vcc * r / (r + 10000);
                break;
            }
            case "soil":
                v = 3.0 - 1.8 * Clamp(value, 0, 1);
                break;
            case "mq2":
            {
                var ppm = Math.Max(1, value);
                var rs = 10000 * 21.9 * Math.Pow(ppm, -0.47);
                v = Vcc * 5000 / (5000 + rs);
                break;
            }
            case "sound":
                v = Vcc / 2 + Vcc / 2 * Clamp(value, 0, 1);
                break;
            case "lm35":
                v = 0.01 * value;
                break;
            case "tmp36":
                v = 0.5 + 0.01 * value;
                break;
            default:
                v = value;
                break;
            }
            Voltage = Clamp(v, 0, Vcc);
            adc?.SetVoltage(channel, Voltage);
            if(!double.IsNaN(Threshold))
            {
                DigitalOut.Set(!(value >= Threshold));
            }
            else
            {
                DigitalOut.Set(true);
            }
        }

        private static double Clamp(double v, double lo, double hi) => Math.Max(lo, Math.Min(hi, v));

        private readonly IAnalogInputs adc;
        private readonly int channel;
        private double value;
    }

    /// <summary>
    /// Digital-output modules: PIR motion sensor (HC-SR501: output high for <see cref="HoldTime"/> after
    /// <see cref="Trigger"/>), push button / tilt switch / IR obstacle sensor (<see cref="Press"/>, <see cref="Release"/>,
    /// output low while active when <c>activeLow</c>). <see cref="Output"/> goes to the MCU pin's input.
    /// </summary>
    public class DigitalSensor : IGPIOSender
    {
        public DigitalSensor(IMachine machine, bool activeLow = false, double holdTime = 0)
        {
            this.machine = machine;
            ActiveLow = activeLow;
            HoldTime = holdTime;
            Output = new GPIO();
            Reset();
        }

        public GPIO Output { get; }

        public bool ActiveLow { get; }

        /// <summary>Seconds the output stays active after a trigger (PIR: 2.5-300 s by its potentiometer).</summary>
        public double HoldTime { get; set; }

        public bool Active { get; private set; }

        public void Reset()
        {
            generation++;
            Set(false);
        }

        public void Press()
        {
            generation++;
            Set(true);
        }

        public void Release()
        {
            generation++;
            Set(false);
        }

        /// <summary>Activate for <see cref="HoldTime"/> (or <paramref name="seconds"/>), as a PIR does on motion.</summary>
        public void Trigger(double seconds = 0)
        {
            var g = ++generation;
            Set(true);
            var t = seconds > 0 ? seconds : HoldTime > 0 ? HoldTime : 0.05;
            PartTime.After(machine, t, () =>
            {
                if(g == generation)
                {
                    Set(false);
                }
            });
        }

        private void Set(bool active)
        {
            Active = active;
            Output.Set(active != ActiveLow);
        }

        private readonly IMachine machine;
        private int generation;
    }
}
