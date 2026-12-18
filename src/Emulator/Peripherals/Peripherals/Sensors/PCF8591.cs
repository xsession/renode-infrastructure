//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// NXP PCF8591 8-bit A/D and D/A converter, four analog inputs and one output, I2C 0x48-0x4F (1001 A2 A1 A0). Data sheet rev 7,
    /// Linux hwmon/pcf8591.c, Adafruit PCF8591 library:
    /// <list type="bullet">
    /// <item>The second byte of a write is the control byte: AOEF 6 (analog output on), AIP 5..4 (four single-ended, three
    /// differential against AIN3, mixed, two differential), AINC 2 (the channel advances after each conversion), channel
    /// 1..0 (a channel the mode does not have converts the highest one). Further bytes go to the DAC: AOUT =
    /// AGND + (VREF - AGND) × n / 256 while AOEF is set, high impedance (shown as 0 V) otherwise.</item>
    /// <item>A read sends the result of the previous conversion first (0x80 after power-on); each byte sent starts the next
    /// conversion of the current channel. Single-ended: n = 256 × (Vin - AGND) / (VREF - AGND), limited to 0..255;
    /// differential: two's complement of 256 × (V+ - V-) / (VREF - AGND), limited to -128..127.</item>
    /// </list>
    /// VREF and AGND are construction arguments (5 V and 0 V, as on the common YL-40 module). The internal oscillator and EXT
    /// pin are not modelled; conversion is immediate.
    /// </summary>
    [Chip("PCF8591", 0x48)]
    public class PCF8591 : SensorChip
    {
        public PCF8591(IMachine machine, double vref = 5.0, double agnd = 0.0) : base(machine)
        {
            this.vref = vref;
            this.agnd = agnd;
            Reset();
        }

        [Measures("V", 0, 5)] public double Voltage0 { get; set; }
        [Measures("V", 0, 5)] public double Voltage1 { get; set; }
        [Measures("V", 0, 5)] public double Voltage2 { get; set; }
        [Measures("V", 0, 5)] public double Voltage3 { get; set; }

        /// <summary>The DAC's output, V (0 while AOEF is clear: the pin is high impedance).</summary>
        public double Output => (control & 0x40) != 0 ? agnd + (vref - agnd) * dac / 256.0 : 0;

        public int DacValue => dac;

        public override void Write(byte[] data)
        {
            foreach(var value in data)
            {
                if(written++ == 0)
                {
                    control = value & 0x77;
                    channel = control & 3;
                }
                else
                {
                    dac = value;
                }
            }
        }

        public override byte[] Read(int count = 1)
        {
            var answer = new byte[count];
            for(var i = 0; i < count; i++)
            {
                answer[i] = result;
                result = Convert();
                if((control & 0x04) != 0)
                {
                    channel = (channel + 1) % Channels;
                }
            }
            return answer;
        }

        public override void FinishTransmission()
        {
            written = 0;
        }

        protected override void PowerOn()
        {
            control = 0;
            channel = 0;
            dac = 0;
            written = 0;
            result = 0x80;
        }

        protected override void Sample()
        {
        }

        private int Channels => new[] { 4, 3, 3, 2 }[control >> 4 & 3];

        private byte Convert()
        {
            var inputs = new[] { Voltage0, Voltage1, Voltage2, Voltage3 };
            var ch = Math.Min(channel, Channels - 1);
            var span = vref - agnd;
            switch(control >> 4 & 3)
            {
            case 1:
                return Differential(inputs[ch] - inputs[3], span);
            case 2:
                return ch < 2 ? SingleEnded(inputs[ch], span) : Differential(inputs[2] - inputs[3], span);
            case 3:
                return ch == 0 ? Differential(inputs[0] - inputs[1], span) : Differential(inputs[2] - inputs[3], span);
            default:
                return SingleEnded(inputs[ch], span);
            }
        }

        private byte SingleEnded(double v, double span) => (byte)Clamp(Math.Floor(256 * (v - agnd) / span), 0, 255);

        private static byte Differential(double v, double span) => (byte)(sbyte)Clamp(Math.Floor(256 * v / span), -128, 127);

        private readonly double vref, agnd;
        private int control, channel, dac, written;
        private byte result;
    }
}
