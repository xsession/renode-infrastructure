//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Allegro A3144 unipolar Hall-effect switch (KY-003 and other modules): an open-collector output that pulls low while the
    /// flux density <see cref="FluxDensity"/> (gauss; positive is the pole the data sheet's B means, a south pole at the
    /// branded face) has risen past the operate point <see cref="OperatePoint"/>, and is released (the module's pull-up makes it
    /// high) once it falls below the release point <see cref="ReleasePoint"/>.
    /// <para>Data sheet limits at 25 °C: BOP 70 to 350 G, BRP 50 to 330 G, hysteresis at least 20 G, 55 G typical. No typical
    /// BOP is given; the defaults here are BOP 155 G and BRP 100 G (55 G hysteresis), a chip in the middle of the range.
    /// The output's fall and rise times (0.18 and 0.04 µs) are not modelled.</para>
    /// <see cref="Output"/> goes to the MCU pin's input.
    /// </summary>
    public class HallSwitch : IGPIOSender
    {
        public HallSwitch(IMachine machine, double operatePoint = 155, double releasePoint = 100)
        {
            if(releasePoint >= operatePoint)
            {
                throw new ArgumentException("The release point must be below the operate point");
            }
            OperatePoint = operatePoint;
            ReleasePoint = releasePoint;
            Output = new GPIO();
            Reset();
        }

        public GPIO Output { get; }

        public double OperatePoint { get; }

        public double ReleasePoint { get; }

        /// <summary>The output transistor is on (the pin reads low).</summary>
        public bool On { get; private set; }

        public double FluxDensity
        {
            get => flux;
            set
            {
                flux = value;
                if(!On && flux > OperatePoint)
                {
                    On = true;
                }
                else if(On && flux < ReleasePoint)
                {
                    On = false;
                }
                Output.Set(!On);
            }
        }

        public void Reset()
        {
            flux = 0;
            On = false;
            Output.Set(true);
        }

        private double flux;
    }

    /// <summary>
    /// GUVA-S12SD UV photodiode module (Adafruit 1918 and its copies): the photodiode current through an op-amp, Vout =
    /// 4.3 V per µA of photocurrent, and UV index ≈ Vout / 0.1 V (the module's own transfer, 240-370 nm). The voltage goes to
    /// ADC channel <c>channel</c>. Set <see cref="UvIndex"/> (or <see cref="Photocurrent"/> in µA).
    /// The output is limited to 0..<see cref="Vcc"/>; how close the op-amp gets to the rail is not stated and not modelled.
    /// </summary>
    public class UvSensorModule : IPeripheral
    {
        public UvSensorModule(IMachine machine, IAnalogInputs adc, int channel, double vcc = 5.0, double uvIndex = 0)
        {
            this.adc = adc;
            this.channel = channel;
            Vcc = vcc;
            UvIndex = uvIndex;
        }

        public double Vcc { get; set; }

        public double UvIndex
        {
            get => Photocurrent * VoltsPerMicroampere / VoltsPerIndex;
            set => Photocurrent = Math.Max(0, value) * VoltsPerIndex / VoltsPerMicroampere;
        }

        /// <summary>Photodiode current in µA.</summary>
        public double Photocurrent
        {
            get => current;
            set
            {
                current = Math.Max(0, value);
                Voltage = Math.Min(Vcc, current * VoltsPerMicroampere);
                adc?.SetVoltage(channel, Voltage);
            }
        }

        public double Voltage { get; private set; }

        public void Reset()
        {
            Photocurrent = current;
        }

        private readonly IAnalogInputs adc;
        private readonly int channel;
        private double current;

        private const double VoltsPerMicroampere = 4.3;
        private const double VoltsPerIndex = 0.1;
    }

    /// <summary>
    /// MAX4466 electret microphone amplifier module (Adafruit 1063 and copies): the output sits at VCC/2 in silence and swings
    /// rail to rail, Vout = VCC/2 + <see cref="Gain"/> · microphone voltage, gain 25 to 125 by the trimmer. The voltage goes
    /// to ADC channel <c>channel</c>.
    /// <para>Set <see cref="Input"/> (the capsule's voltage, V) - embeddyn's microphone feed (AudioFeed) can drive it as a
    /// target "sysbus.mic.Input*scale" - or <see cref="SoundPressure"/> (Pa) with the capsule's <see cref="Sensitivity"/>.
    /// The capsule's sensitivity is not stated by the module's maker; the default -44 dBV/Pa (6.3 mV/Pa) is that of common
    /// 9.7 mm electret capsules. The amplifier's bandwidth and the trimmer's default position (taken as 25x) are not modelled
    /// / not stated.</para>
    /// </summary>
    public class ElectretAmplifier : IPeripheral
    {
        public ElectretAmplifier(IMachine machine, IAnalogInputs adc, int channel, double vcc = 5.0, double gain = 25,
            double sensitivity = -44)
        {
            this.adc = adc;
            this.channel = channel;
            Vcc = vcc;
            Gain = gain;
            Sensitivity = sensitivity;
            Update();
        }

        public double Vcc { get; set; }

        /// <summary>The trimmer's gain, 25 to 125.</summary>
        public double Gain
        {
            get => gain;
            set
            {
                gain = Math.Max(25, Math.Min(125, value));
                Update();
            }
        }

        /// <summary>dBV per pascal of the capsule.</summary>
        public double Sensitivity { get; set; }

        public double Input
        {
            get => input;
            set
            {
                input = value;
                Update();
            }
        }

        public double SoundPressure
        {
            get => input / Math.Pow(10, Sensitivity / 20);
            set => Input = value * Math.Pow(10, Sensitivity / 20);
        }

        public double Voltage { get; private set; }

        public void Reset()
        {
            input = 0;
            Update();
        }

        private void Update()
        {
            Voltage = Math.Max(0, Math.Min(Vcc, Vcc / 2 + gain * input));
            adc?.SetVoltage(channel, Voltage);
        }

        private readonly IAnalogInputs adc;
        private readonly int channel;
        private double gain;
        private double input;
    }

    /// <summary>
    /// PAM8403 filterless class-D stereo amplifier module (3 W per channel into 4 Ω at 5 V): the inputs are AC coupled, the
    /// gain is 24 dB (x15.85), and the bridge-tied outputs swing ±<see cref="Vdd"/> at most.
    /// <para>GPIO inputs 0 (left) and 1 (right) take a pin's logic level (PWM or tone() from an MCU, high = <see cref="LogicHigh"/>
    /// volts); <see cref="InputLeft"/> / <see cref="InputRight"/> take a voltage (a DAC). <see cref="OutputLeft"/> /
    /// <see cref="OutputRight"/> are the voltages across the speakers now: what embeddyn's speaker (AudioCapture, source
    /// "sysbus.amp.OutputLeft*0.2") plays. <see cref="FrequencyLeft"/> / <see cref="FrequencyRight"/> measure the period of a
    /// pin input from its rising edges. <see cref="Shutdown"/> (SHDN low) and <see cref="Mute"/> silence it.</para>
    /// Not stated in the data sheet found, and chosen here: the input coupling's corner (time constant 10 ms, about 16 Hz),
    /// <see cref="Volume"/> (1 = no volume potentiometer, as on the plain module). The class-D carrier, the output filter of
    /// the speaker and the amplifier's distortion near clipping are not modelled.
    /// </summary>
    public class ClassDAmplifier : IGPIOReceiver
    {
        public ClassDAmplifier(IMachine machine, double vdd = 5.0, double logicHigh = 5.0)
        {
            this.machine = machine;
            Vdd = vdd;
            LogicHigh = logicHigh;
            Reset();
        }

        public double Vdd { get; set; }

        public double LogicHigh { get; set; }

        public double Volume { get; set; } = 1;

        public bool Shutdown { get; set; }

        public bool Mute { get; set; }

        public double InputLeft
        {
            get => channels[0].Input;
            set => channels[0].Set(value, PartTime.Now(machine));
        }

        public double InputRight
        {
            get => channels[1].Input;
            set => channels[1].Set(value, PartTime.Now(machine));
        }

        public double OutputLeft => Output(0);

        public double OutputRight => Output(1);

        public double FrequencyLeft => channels[0].Frequency(PartTime.Now(machine));

        public double FrequencyRight => channels[1].Frequency(PartTime.Now(machine));

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number > 1)
            {
                return;
            }
            var now = PartTime.Now(machine);
            if(value && channels[number].Input < LogicHigh / 2)
            {
                channels[number].Rise(now);
            }
            channels[number].Set(value ? LogicHigh : 0, now);
        }

        public void Reset()
        {
            channels[0] = new Channel();
            channels[1] = new Channel();
        }

        private double Output(int i)
        {
            if(Shutdown || Mute)
            {
                return 0;
            }
            var v = Gain * Volume * channels[i].Coupled(PartTime.Now(machine));
            return Math.Max(-Vdd, Math.Min(Vdd, v));
        }

        private readonly IMachine machine;
        private readonly Channel[] channels = new Channel[2];

        private const double Gain = 15.85;                                      // 24 dB
        private const double Tau = 0.010;

        private class Channel
        {
            public double Input;

            /// <summary>The input less what the coupling capacitor holds: a one-pole high-pass.</summary>
            public double Coupled(double now)
            {
                return Input - Held(now);
            }

            public void Set(double input, double now)
            {
                held = Held(now);
                at = now;
                Input = input;
            }

            public void Rise(double now)
            {
                if(lastRise >= 0 && now > lastRise)
                {
                    period = now - lastRise;
                }
                lastRise = now;
            }

            public double Frequency(double now)
            {
                return period > 0 && now - lastRise < 2 * period + 0.05 ? 1 / period : 0;
            }

            private double Held(double now)
            {
                return Input + (held - Input) * Math.Exp(-Math.Max(0, now - at) / Tau);
            }

            private double held;
            private double at;
            private double lastRise = -1;
            private double period;
        }
    }
}
