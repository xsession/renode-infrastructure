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
    /// Microchip MCP3008 (and MCP3004), a 10-bit successive-approximation ADC with 8 (4) inputs on SPI, modes 0,0 and 1,1.
    /// <list type="bullet">
    /// <item>With CS low, the first clock with DIN high is the start bit (leading zeros are allowed, so an 8-bit SPI port can align
    /// the frame where it wants). Then SGL/DIFF and D2, D1, D0: single-ended CHn, or the pseudo-differential pairs CH0/CH1,
    /// CH2/CH3, CH4/CH5, CH6/CH7 with D0 telling which of the two is IN+ (D2 is "don't care" on the MCP3004).</item>
    /// <item>The input is held at the end of the sample period (1.5 clocks from the fourth rising edge after the start bit). DOUT
    /// is high impedance until the null bit (0) that the master reads on the 6th clock after the start bit, then B9..B0 high bit
    /// first, then, while CS stays low, B1..B9 low bit first and zeros from then on.</item>
    /// <item>Code = 1024 · VIN / VREF, 0 to 1023; in the pseudo-differential mode VIN = IN+ − IN-, and IN+ at or below IN- gives 0.</item>
    /// <item>Raising CS ends the frame; a new conversion needs CS high and low again.</item>
    /// </list>
    /// The inputs are <see cref="Channel0"/> .. <see cref="Channel7"/> in volts; other parts drive them through
    /// <see cref="IAnalogInputs.SetVoltage"/> (the MCP3008 is an <c>adc</c> for <c>Parts.AnalogSensor</c> and the analog modules).
    /// <see cref="Reference"/> is the voltage at VREF.
    /// Not stated in the data sheet, and so chosen here: the level of the high-impedance DOUT bits (read as 0, see
    /// <see cref="FloatingLevel"/>), and the transition points of the code (an ideal converter: code = floor(1024 · VIN / VREF)).
    /// Not modelled: offset, gain and linearity errors, the minimum clock rate (the hold capacitor's droop), IN- outside
    /// VSS ± 100 mV.
    /// </summary>
    [Chip("MCP3008", 0)]
    [Chip("MCP3004", 0, "inputs=4")]
    public class MCP3008 : SensorChip, IAnalogInputs
    {
        public MCP3008(IMachine machine, int inputs = 8, double reference = 5.0) : this(machine, inputs, reference, 10)
        {
        }

        /// <summary>For the relatives with the same frame and more bits (MCP3204/MCP3208: 12).</summary>
        protected MCP3008(IMachine machine, int inputs, double reference, int bits) : base(machine)
        {
            if(inputs != 4 && inputs != 8)
            {
                throw new ArgumentException("The part has 4 or 8 inputs");
            }
            this.inputs = inputs;
            this.bits = bits;
            Reference = reference;
            DOUT = new GPIO();
            Reset();
        }

        [Measures("V", 0, 5)] public double Channel0 { get => volts[0]; set => volts[0] = value; }
        [Measures("V", 0, 5)] public double Channel1 { get => volts[1]; set => volts[1] = value; }
        [Measures("V", 0, 5)] public double Channel2 { get => volts[2]; set => volts[2] = value; }
        [Measures("V", 0, 5)] public double Channel3 { get => volts[3]; set => volts[3] = value; }
        [Measures("V", 0, 5)] public double Channel4 { get => volts[4]; set => volts[4] = value; }
        [Measures("V", 0, 5)] public double Channel5 { get => volts[5]; set => volts[5] = value; }
        [Measures("V", 0, 5)] public double Channel6 { get => volts[6]; set => volts[6] = value; }
        [Measures("V", 0, 5)] public double Channel7 { get => volts[7]; set => volts[7] = value; }

        /// <summary>The DOUT pin when the chip is wired pin by pin (GPIO inputs 0 = CS, 1 = CLK, 2 = DIN); it shows
        /// <see cref="FloatingLevel"/> while high impedance.</summary>
        public GPIO DOUT { get; }

        /// <summary>The voltage at the VREF pin (0.25 V to VDD in the data sheet's recommended range).</summary>
        public double Reference { get; set; }

        /// <summary>The level the master reads while DOUT is high impedance.</summary>
        public bool FloatingLevel { get; set; }

        /// <summary>The code of the last conversion, and how many were made.</summary>
        public int LastCode { get; private set; }

        public int Conversions { get; private set; }

        public void SetVoltage(int channel, double volts)
        {
            if(channel < 0 || channel >= inputs)
            {
                this.Log(LogLevel.Warning, "There is no input CH{0}", channel);
                return;
            }
            this.volts[channel] = volts;
        }

        public override void Write(byte[] data)
        {
            this.Log(LogLevel.Warning, "This chip has no I2C port");
        }

        public override byte[] Read(int count = 1)
        {
            var answer = new byte[count];
            for(var i = 0; i < count; i++)
            {
                answer[i] = 0xFF;
            }
            return answer;
        }

        public override byte Transmit(byte data)
        {
            var answer = 0;
            for(var bit = 7; bit >= 0; bit--)
            {
                answer = answer << 1 | (Output() ? 1 : 0);              // what DOUT shows when the master samples
                Clock((data >> bit & 1) != 0);                          // the rising edge takes DIN
            }
            return (byte)answer;
        }

        public override void FinishTransmission()
        {
            clock = Waiting;                                            // CS high: DOUT high impedance, ready for a start bit
        }

        /// <summary>Pin-level wiring (a firmware that bit-bangs SPI): 0 = CS (active low), 1 = CLK, 2 = DIN. DIN is taken on
        /// the rising edge of CLK, DOUT changes on the falling edge (modes 0,0 and 1,1 alike).</summary>
        public override void OnGPIO(int number, bool value)
        {
            switch(number)
            {
            case 0:
                if(value == selected)
                {
                    selected = !value;
                    if(selected)
                    {
                        clock = Waiting;
                        DOUT.Set(FloatingLevel);
                    }
                    else
                    {
                        FinishTransmission();
                        DOUT.Set(FloatingLevel);
                    }
                }
                break;
            case 1:
                if(selected && value && !clk)
                {
                    Clock(din);
                }
                else if(selected && !value && clk)
                {
                    DOUT.Set(Output());
                }
                clk = value;
                break;
            case 2:
                din = value;
                break;
            }
        }

        protected override void PowerOn()
        {
            Array.Clear(volts, 0, volts.Length);
            clock = Waiting;
            config = 0;
            code = 0;
            selected = clk = din = false;
            DOUT.Set(FloatingLevel);
            LastCode = 0;
            Conversions = 0;
        }

        protected override void Sample()
        {
        }

        /// <summary>DOUT for the clock that comes, the <see cref="clock"/>-th after the start bit.</summary>
        private bool Output()
        {
            if(clock == Done)
            {
                return false;                                           // zeros after the low-bit-first copy
            }
            if(clock == Waiting || clock < NullBit)
            {
                return FloatingLevel;                                   // high impedance
            }
            if(clock == NullBit)
            {
                return false;
            }
            if(clock <= NullBit + bits)
            {
                return (code >> (NullBit + bits - clock) & 1) != 0;     // B9 .. B0 (B11 .. B0)
            }
            return (code >> (clock - NullBit - bits) & 1) != 0;         // B1 .. B9 (B1 .. B11)
        }

        private void Clock(bool din)
        {
            if(clock == Waiting)
            {
                if(din)
                {
                    clock = 1;                                          // the start bit; the next clock takes SGL/DIFF
                    config = 0;
                }
                return;
            }
            if(clock == Done)
            {
                return;
            }
            if(clock <= 4)
            {
                config = config << 1 | (din ? 1 : 0);                   // SGL/DIFF, D2, D1, D0
                if(clock == 4)
                {
                    Convert();                                          // the sample period ends on the next clock
                }
            }
            clock++;
            if(clock > NullBit + 2 * bits - 1)
            {
                clock = Done;
            }
        }

        private void Convert()
        {
            var single = (config & 8) != 0;
            var select = config & (inputs == 8 ? 7 : 3);
            double vin;
            if(single)
            {
                vin = volts[select];
            }
            else
            {
                var pair = select & ~1;
                vin = (select & 1) == 0 ? volts[pair] - volts[pair + 1] : volts[pair + 1] - volts[pair];
            }
            var full = 1 << bits;
            code = Reference <= 0 ? full - 1 : (int)Math.Max(0, Math.Min(full - 1, Math.Floor(full * vin / Reference)));
            LastCode = code;
            Conversions++;
        }

        private readonly int inputs, bits;
        private readonly double[] volts = new double[8];
        private int clock, config, code;
        private bool selected, clk, din;

        private const int Waiting = -1;                                 // no start bit yet
        private const int Done = 1000;                                  // the frame is over until CS rises
        private const int NullBit = 6;                                  // the clock (after the start bit) on which it is read
    }
}
