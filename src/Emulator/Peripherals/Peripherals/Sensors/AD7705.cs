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
    /// Analog Devices AD7705 (2 fully differential inputs) and AD7706 (3 pseudo-differential inputs), 16-bit sigma-delta ADC with
    /// a PGA of 1..128, on SPI (CPOL = CPHA = 1 in the data sheet's examples; this model takes the bytes in any mode).
    /// <list type="bullet">
    /// <item>Every access starts with a write to the communications register: 0/DRDY (must be 0; a 1 is skipped bit by bit
    /// until a 0 comes), RS2..RS0, R/W, STBY, CH1..CH0. RS: 0 communications, 1 setup (power-on 01h), 2 clock (05h), 3 data
    /// (16 bits, read only; a write must still give 16 bits), 4 test (00h), 5 no operation, 6 offset (24 bits, 1F4000h),
    /// 7 gain (24 bits, 5761AB h); after the access the part waits for a communications write again. Reading the communications
    /// register gives DRDY in bit 7. 32 or more clocks with DIN high reset the part.</item>
    /// <item>Setup: MD1 MD0 (00 normal, 01 self-calibration, 10 zero-scale system calibration, 11 full-scale system calibration;
    /// they return to 00 when it is done), G2..G0 (gain 2^G), B/U (1 unipolar), BUF, FSYNC (1 holds the filter in reset).
    /// Clock: 000, CLKDIS, CLKDIV, CLK, FS1, FS0; the output rate is 20/25/100/200 Hz (CLK = 0, MCLK 1 MHz) or 50/60/250/500 Hz
    /// (CLK = 1, MCLK 2.4576 MHz), scaled here with the master clock given (<see cref="MasterClock"/>, after CLKDIV).</item>
    /// <item>Data: unipolar straight binary 0..FFFFh for 0..VREF/GAIN, bipolar offset binary (8000h at 0 V) for ±VREF/GAIN; all
    /// ones above positive full scale, all zeros below negative full scale.</item>
    /// <item>DRDY (the <see cref="Interrupt"/> pin, active low, and bit 7 of the communications register) goes low with a new
    /// word, high when the data register is read; a word that was not read is replaced with DRDY high for 500 MCLK periods
    /// before it. FSYNC going low: the first word after 3 output periods (DRDY stays low if it was). Self-calibration: mode bits
    /// back to 00 after 6 periods, DRDY low after 9; a system calibration 3 and 4 periods.</item>
    /// <item>STBY = 1: standby, no conversions; the registers are kept.</item>
    /// </list>
    /// Channels (table VII): AD7705 CH 00 = AIN1(+)/AIN1(−) (<see cref="Input1"/>), 01 = AIN2 (<see cref="Input2"/>), 10 = AIN1(−)
    /// shorted to itself (0 V), 11 = AIN1(−)/AIN2(−) (0 V: this model has no single pin voltages); AD7706 (table VIII) 00 = AIN1,
    /// 01 = AIN2, 10 = COMMON shorted (0 V), 11 = AIN3 (<see cref="Input3"/>), each against COMMON.
    /// Source: AD7705/AD7706 data sheet rev. A (on-chip registers, tables V..XIII, DRDY pin description, calibration sequences,
    /// FSYNC and RESET text).
    /// Chosen here, not stated in the data sheet: an ideal transfer function (code = 65536 · VIN · GAIN / VREF unipolar,
    /// 32768 · (1 + VIN · GAIN / VREF) bipolar); a system calibration moves zero or full scale to the input voltage of that moment
    /// (that is what it does on the part), self-calibration restores the ideal ones; the offset and gain registers are stored per
    /// register pair but their values do not scale the data (their format is not given); the power-on FSYNC = 1 of the setup
    /// register holds conversions until FSYNC is written 0 (the RESET text says conversions start, the register table says
    /// FSYNC is 1: the table is followed); a new channel in the communications register is used from the next update without
    /// settling; DOUT reads 0 while the part is not shifting out. Not modelled: noise, the buffer, the MCLK OUT pin, the
    /// RESET pin, tP.
    /// </summary>
    [Chip("AD7705", 0)]
    [Chip("AD7706", 0, "variant=AD7706")]
    public class AD7705 : SensorChip
    {
        public AD7705(IMachine machine, string variant = "AD7705", double reference = 2.5, double masterClock = 4.9152e6) : base(machine)
        {
            if(variant != "AD7705" && variant != "AD7706")
            {
                throw new ArgumentException("variant is AD7705 or AD7706");
            }
            this.variant = variant;
            Reference = reference;
            MasterClock = masterClock;
            Reset();
        }

        /// <summary>AIN1(+) − AIN1(−) (AD7706: AIN1 − COMMON), volts.</summary>
        [Measures("V", -2.5, 2.5)] public double Input1 { get; set; }

        /// <summary>AIN2(+) − AIN2(−) (AD7706: AIN2 − COMMON), volts.</summary>
        [Measures("V", -2.5, 2.5)] public double Input2 { get; set; }

        /// <summary>AD7706 only: AIN3 − COMMON, volts.</summary>
        [Measures("V", -2.5, 2.5)] public double Input3 { get; set; }

        /// <summary>REF IN(+) − REF IN(−): 2.5 V at VDD = 5 V, 1.225 V at 3 V in the data sheet.</summary>
        public double Reference { get; set; }

        /// <summary>The frequency at MCLK IN (the crystal); CLKDIV halves it.</summary>
        public double MasterClock { get; set; }

        public int Setup => setup;

        public int ClockRegister => clockRegister;

        public int LastCode => data;

        public bool Standby => standby;

        /// <summary>The output update rate the clock register and the master clock give, Hz.</summary>
        public double OutputRate
        {
            get
            {
                var clk = (clockRegister >> 2 & 1) != 0;
                var fs = clockRegister & 3;
                var table = clk ? new[] { 50.0, 60.0, 250.0, 500.0 } : new[] { 20.0, 25.0, 100.0, 200.0 };
                var used = MasterClock / ((clockRegister & 0x08) != 0 ? 2 : 1);
                return table[fs] * used / (clk ? 2.4576e6 : 1e6);
            }
        }

        public override void Write(byte[] data)
        {
            this.Log(LogLevel.Warning, "This chip has no I2C port");
        }

        public override byte[] Read(int count = 1)
        {
            return new byte[count];
        }

        public override byte Transmit(byte value)
        {
            var answer = 0;
            for(var bit = 7; bit >= 0; bit--)
            {
                answer = answer << 1 | (Clock((value >> bit & 1) != 0) ? 1 : 0);
            }
            return (byte)answer;
        }

        protected override void PowerOn()
        {
            setup = 0x01;
            clockRegister = 0x05;
            test = 0;
            for(var i = 0; i < 3; i++)
            {
                offsetRegister[i] = 0x1F4000;
                gainRegister[i] = 0x5761AB;
                zero[i] = 0;
                fullScale[i] = double.NaN;
            }
            standby = false;
            channel = 0;
            data = 0;
            state = State.Communications;
            count = shift = 0;
            ones = 0;
            generation++;
            drdy = true;
            Interrupt.Set(true);
        }

        protected override void Sample()
        {
        }

        /// <summary>One SCLK: the bit DOUT shows, then DIN is taken.</summary>
        private bool Clock(bool din)
        {
            var output = false;
            if(state == State.Read)
            {
                output = (outgoing >> (size - 1 - count) & 1) != 0;
            }
            ones = din ? ones + 1 : 0;
            if(ones >= 32)
            {
                Reset();                                                // 32 ones: the part resets
                return output;
            }
            switch(state)
            {
            case State.Communications:
                if(count == 0 && din)
                {
                    break;                                              // waits at the 0/DRDY bit for a 0
                }
                shift = shift << 1 | (din ? 1 : 0);
                if(++count == 8)
                {
                    Command(shift & 0x7F);
                }
                break;
            case State.Write:
                shift = shift << 1 | (din ? 1 : 0);
                if(++count == size)
                {
                    WriteRegister(register, shift);
                    Idle();
                }
                break;
            case State.Read:
                if(++count == size)
                {
                    Idle();
                }
                break;
            }
            return output;
        }

        private void Command(int value)
        {
            register = value >> 4 & 7;
            var read = (value & 0x08) != 0;
            var stby = (value & 0x04) != 0;
            channel = value & 3;
            comm = value;
            if(stby != standby)
            {
                standby = stby;
                if(standby)
                {
                    generation++;                                       // no conversions until it wakes up
                }
                else if(!Busy)
                {
                    Restart(3);
                }
            }
            if(register == 5 || (register == 0 && !read))
            {
                // no operation; a write to the communications register is what the next byte is anyway
                Idle();
                return;
            }
            size = register == 3 ? 16 : register >= 6 ? 24 : 8;
            count = shift = 0;
            if(!read)
            {
                state = State.Write;
                return;
            }
            state = State.Read;
            outgoing = ReadRegister(register);
            if(register == 3)
            {
                SetDrdy(true);                                          // the first read after an update
            }
        }

        private void Idle()
        {
            state = State.Communications;
            count = shift = 0;
        }

        private int ReadRegister(int at)
        {
            switch(at)
            {
            case 0:
                return (drdy ? 0x80 : 0) | comm;
            case 1:
                return setup;
            case 2:
                return clockRegister;
            case 3:
                return data;
            case 4:
                return test;
            case 6:
                return offsetRegister[Pair];
            case 7:
                return gainRegister[Pair];
            default:
                return 0;
            }
        }

        private void WriteRegister(int at, int value)
        {
            switch(at)
            {
            case 1:
                var wasHeld = (setup & 1) != 0;
                setup = value & 0xFF;
                var mode = setup >> 6;
                if(mode != 0)
                {
                    Calibrate(mode);
                }
                else if((setup & 1) != 0)
                {
                    generation++;                                       // FSYNC: the filter is held in reset
                }
                else if(wasHeld && !standby)
                {
                    Restart(3);
                }
                break;
            case 2:
                clockRegister = value & 0xFF;
                break;
            case 4:
                test = value & 0xFF;
                break;
            case 6:
                offsetRegister[Pair] = value & 0xFFFFFF;
                break;
            case 7:
                gainRegister[Pair] = value & 0xFFFFFF;
                break;
            }
        }

        private void Calibrate(int mode)
        {
            var pair = Pair;
            var gain = 1 << (setup >> 3 & 7);
            var input = InputVoltage();
            switch(mode)
            {
            case 1:
                zero[pair] = 0;
                fullScale[pair] = double.NaN;
                break;
            case 2:
                zero[pair] = input;
                break;
            case 3:
                fullScale[pair] = (input - zero[pair]) * gain;          // kept as the span at gain 1
                break;
            }
            var mine = ++generation;
            SetDrdy(true);
            var period = 1 / OutputRate;
            var toMode = mode == 1 ? 6 : 3;
            PartTime.After(machine, toMode * period, () =>
            {
                if(mine == generation)
                {
                    setup &= 0x3F;                                      // MD1 MD0 back to normal
                }
            });
            PartTime.After(machine, (toMode + (mode == 1 ? 3 : 1)) * period, () => Update(mine));
        }

        private bool Busy => (setup & 0xC0) != 0;

        private void Restart(int periods)
        {
            var mine = ++generation;
            PartTime.After(machine, periods / OutputRate, () => Update(mine));
        }

        private void Update(int mine)
        {
            if(mine != generation || standby || (setup & 1) != 0)
            {
                return;
            }
            setup &= 0x3F;
            var code = Convert();
            if(!drdy)
            {
                SetDrdy(true);                                          // a word not read: DRDY high for 500 MCLK periods
                PartTime.After(machine, 500 / MasterClock, () =>
                {
                    if(mine == generation)
                    {
                        data = code;
                        SetDrdy(false);
                    }
                });
            }
            else
            {
                data = code;
                SetDrdy(false);
            }
            PartTime.After(machine, 1 / OutputRate, () => Update(mine));
        }

        private int Convert()
        {
            var gain = 1 << (setup >> 3 & 7);
            var pair = Pair;
            var span = double.IsNaN(fullScale[pair]) ? Reference : fullScale[pair];
            var relative = span <= 0 ? 0 : (InputVoltage() - zero[pair]) * gain / span;
            var unipolar = (setup & 0x04) != 0;
            var code = unipolar ? 65536 * relative : 32768 * (1 + relative);
            return (int)Math.Max(0, Math.Min(65535, Math.Floor(code)));
        }

        private double InputVoltage()
        {
            switch(channel)
            {
            case 0:
                return Input1;
            case 1:
                return Input2;
            case 3:
                return variant == "AD7706" ? Input3 : 0;
            default:
                return 0;
            }
        }

        private int Pair => channel == 2 ? 0 : channel == 3 ? 2 : channel;

        private void SetDrdy(bool high)
        {
            drdy = high;
            Interrupt.Set(high);
        }

        private readonly string variant;
        private readonly int[] offsetRegister = new int[3];
        private readonly int[] gainRegister = new int[3];
        private readonly double[] zero = new double[3];
        private readonly double[] fullScale = new double[3];
        private int setup, clockRegister, test, comm, channel, data, register, size, count, shift, outgoing, ones, generation;
        private bool standby, drdy;
        private State state;

        private enum State
        {
            Communications,
            Write,
            Read
        }
    }
}
