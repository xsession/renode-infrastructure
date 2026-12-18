//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Parts;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Analog Devices AD7606 (8 channels), AD7606-6 (6) and AD7606-4 (4): 16-bit simultaneous-sampling SAR ADC with bipolar inputs
    /// of ±10 V or ±5 V, here in its serial mode (PAR/SER SEL = 1) with one DOUT line on the SPI MISO.
    /// <list type="bullet">
    /// <item>GPIO inputs: 0 = CONVST A, 1 = CONVST B, 2 = RESET, 3 = RANGE (high: ±10 V), 4..6 = OS0..OS2, 7 = STBY (low:
    /// standby). Outputs: <see cref="Interrupt"/> = BUSY (high while converting), <see cref="FirstData"/> = FRSTDATA.</item>
    /// <item>A rising CONVST edge holds its group (A: V1..V4, B: V5..V8); the conversion starts when both have risen and BUSY goes
    /// high; edges while BUSY is high do nothing. BUSY is high for 4 µs, with oversampling N for N · 4 µs + (N − 1) · 1 µs
    /// (tCONV and tACQ); then the results are in the output registers. OS2..OS0 (N = 1, 2, 4 .. 64; 111 not allowed) are
    /// latched on the falling edge of BUSY for the next conversion.</item>
    /// <item>Serial read: 16 SCLKs per channel, MSB first, in ascending order on DOUTA (V5..V8, V1..V4 on DOUTB, the
    /// <c>dout</c> argument); CS may frame the whole read or each channel. FRSTDATA goes high when CS falls while V1 is next on
    /// DOUTA and low after the 16th SCLK. Data read while BUSY is high are those of the previous conversion; the end of a
    /// conversion starts a new read at V1.</item>
    /// <item>Coding: two's complement, 1 LSB = FSR / 65536 (FSR 20 V or 10 V), code transitions midway between integer LSBs.
    /// RESET (its rising edge) aborts a conversion and clears the output registers.</item>
    /// </list>
    /// Source: AD7606 preliminary data sheet Rev. PrG (pin functions, theory of operation, serial interface, reading during
    /// conversion, oversampling, timing table 2, ADC transfer function).
    /// Chosen here, not stated there: the bits after the last channel are 0; the order on DOUTA of the AD7606-6/-4 is ascending
    /// like the AD7606's; tCONV is the 4 µs the preliminary sheet gives as maximum (the final sheet was not reachable); the
    /// average of oversampled conversions of a steady input is the same code. Not modelled: the parallel interface (DB15..0,
    /// RD) and BYTE mode, the internal/external reference choice, the input impedance and filter, the STBY wake-up time.
    /// </summary>
    [Chip("AD7606", 0)]
    [Chip("AD7606-6", 0, "channels=6")]
    [Chip("AD7606-4", 0, "channels=4")]
    public class AD7606 : SensorChip
    {
        public AD7606(IMachine machine, int channels = 8, string dout = "A") : base(machine)
        {
            if(channels != 4 && channels != 6 && channels != 8)
            {
                throw new ArgumentException("channels is 8 (AD7606), 6 or 4");
            }
            this.channels = channels;
            onB = dout == "B";
            FirstData = new GPIO();
            Reset();
        }

        [Measures("V", -10, 10)] public double Voltage1 { get => volts[0]; set => volts[0] = value; }
        [Measures("V", -10, 10)] public double Voltage2 { get => volts[1]; set => volts[1] = value; }
        [Measures("V", -10, 10)] public double Voltage3 { get => volts[2]; set => volts[2] = value; }
        [Measures("V", -10, 10)] public double Voltage4 { get => volts[3]; set => volts[3] = value; }
        [Measures("V", -10, 10)] public double Voltage5 { get => volts[4]; set => volts[4] = value; }
        [Measures("V", -10, 10)] public double Voltage6 { get => volts[5]; set => volts[5] = value; }
        [Measures("V", -10, 10)] public double Voltage7 { get => volts[6]; set => volts[6] = value; }
        [Measures("V", -10, 10)] public double Voltage8 { get => volts[7]; set => volts[7] = value; }

        public GPIO FirstData { get; }

        /// <summary>The level of the RANGE pin when it is not wired (high: ±10 V).</summary>
        public bool Range { get => range; set => range = value; }

        public bool Busy => busy;

        public int Oversampling => 1 << oversampling;

        public int Conversions { get; private set; }

        public short GetResult(int channel) => (short)results[channel];

        public override void Write(byte[] bytes)
        {
            this.Log(LogLevel.Warning, "This chip has no I2C port");
        }

        public override byte[] Read(int count = 1)
        {
            return new byte[count];
        }

        public override byte Transmit(byte value)
        {
            if(!selected)
            {
                selected = true;                                        // the first byte after CS fell
                FirstData.Set(onB ? false : word == 0 && half == 0);
            }
            var order = onB ? (word + 4) % 8 : word;
            var code = word < channels ? results[onB ? order % channels : order] : 0;
            var answer = half == 0 ? (byte)(code >> 8) : (byte)code;
            if(++half == 2)
            {
                half = 0;
                word++;
                FirstData.Set(false);                                   // the 16th SCLK
            }
            return answer;
        }

        public override void FinishTransmission()
        {
            selected = false;
            FirstData.Set(false);
        }

        public override void OnGPIO(int number, bool value)
        {
            switch(number)
            {
            case 0:
            case 1:
                if(value && !pins[number] && !busy && !standby)
                {
                    held[number] = true;
                    if(held[0] && held[1])
                    {
                        Start();
                    }
                }
                break;
            case 2:
                if(value && !pins[2])
                {
                    Abort();
                }
                break;
            case 3:
                range = value;
                break;
            case 7:
                standby = !value;
                break;
            }
            if(number >= 0 && number < pins.Length)
            {
                pins[number] = value;
            }
        }

        protected override void PowerOn()
        {
            Array.Clear(results, 0, results.Length);
            Array.Clear(pins, 0, pins.Length);
            Array.Clear(held, 0, held.Length);
            busy = standby = selected = false;
            word = half = 0;
            oversampling = 0;
            generation++;
            Interrupt.Set(false);
            FirstData.Set(false);
            Conversions = 0;
        }

        protected override void Sample()
        {
        }

        private void Start()
        {
            held[0] = held[1] = false;
            var hold = new double[8];
            Array.Copy(volts, hold, 8);                                 // the track-and-holds go into hold
            busy = true;
            Interrupt.Set(true);
            var n = 1 << oversampling;
            var mine = ++generation;
            PartTime.After(machine, n * ConversionTime + (n - 1) * AcquisitionTime, () =>
            {
                if(mine != generation)
                {
                    return;
                }
                var lsb = (range ? 20.0 : 10.0) / 65536;
                for(var i = 0; i < 8; i++)
                {
                    results[i] = Math.Max(-32768, Math.Min(32767, (int)Math.Round(hold[i] / lsb))) & 0xFFFF;
                }
                word = half = 0;                                        // the next read starts at V1
                Conversions++;
                var os = (pins[6] ? 4 : 0) | (pins[5] ? 2 : 0) | (pins[4] ? 1 : 0);
                if(os == 7)
                {
                    this.Log(LogLevel.Warning, "OS = 111 is not allowed; oversampling stays {0}", 1 << oversampling);
                }
                else
                {
                    oversampling = os;                                  // latched on the falling edge of BUSY
                }
                busy = false;
                Interrupt.Set(false);
            });
        }

        private void Abort()
        {
            generation++;
            busy = false;
            held[0] = held[1] = false;
            Array.Clear(results, 0, results.Length);
            word = half = 0;
            Interrupt.Set(false);
        }

        private readonly int channels;
        private readonly bool onB;
        private readonly double[] volts = new double[8];
        private readonly int[] results = new int[8];
        private readonly bool[] pins = new bool[8];
        private readonly bool[] held = new bool[2];
        private bool busy, standby, selected, range;
        private int word, half, oversampling, generation;

        private const double ConversionTime = 4e-6;
        private const double AcquisitionTime = 1e-6;
    }
}
