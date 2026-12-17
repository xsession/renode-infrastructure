//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>What the light sensors of TAOS and ams share: cycles of an integration time and a wait, thresholds with a persistence, an INT pin that is active low.</summary>
    public abstract class AmsLightChip : RegisterChip
    {
        protected AmsLightChip(IMachine machine) : base(machine)
        {
        }

        protected override void PowerOn()
        {
            outside = 0;
            Interrupt.Set(true);
        }

        /// <summary>APERS: 0 every cycle, 1-3 that many cycles in a row outside the thresholds, then 5, 10, 15 ... 60.</summary>
        protected bool Persists(int value, int low, int high, int setting)
        {
            outside = value < low || value > high ? outside + 1 : 0;
            return setting == 0 || outside >= (setting <= 3 ? setting : 5 * (setting - 3));
        }

        protected int Word(int register) => Registers[register] | Registers[register + 1] << 8;

        private int outside;
    }

    /// <summary>
    /// TAOS/ams TSL2561 light-to-digital converter, I2C 0x39 (ADDR SEL open), 0x29 or 0x49. The first byte is a command:
    /// 80 select, 40 clear the interrupt, 20 word, 10 block, 3:0 the register. Registers: 00 CONTROL (3 on), 01 TIMING
    /// (gain 16x, manual, 13.7/101/402 ms), 02-05 thresholds of channel 0, 06 INTERRUPT (level, persistence), 0A ID,
    /// 0C-0F channel 0 (visible and infrared) and channel 1 (infrared).
    /// <para>The light is that of a fluorescent lamp: channel 1 counts 0.11 of channel 0 (data sheet, optical
    /// characteristics), and the counts are those the sheet's formula for the T, FN and CL packages turns into
    /// <see cref="Illuminance"/>. The ID is 0x50, what those packages are said to have; the sheet of 2009 has 0x1X.
    /// Not modelled: SMBus alert.</para>
    /// </summary>
    [Chip("TSL2561", 0x39)]
    public class TSL2561 : AmsLightChip
    {
        public TSL2561(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("lx", 0, 40000)] public double Illuminance { get; set; } = 250.0;

        /// <summary>Channel 1 to channel 0: 0.11 fluorescent lamp, 0.5 incandescent lamp.</summary>
        public double InfraredRatio { get; set; } = 0.11;

        protected override bool InterruptUsed => Bits(INTERRUPT, 4, 2) == 1;

        protected override void PowerOn()
        {
            base.PowerOn();
            manualFrom = -1;
            persisted = 0;
            Registers[TIMING] = 0x02;
            Registers[ID] = 0x50;
        }

        protected override int Address(byte first)
        {
            if((first & 0xC0) == 0xC0)
            {
                Interrupt.Set(true);
            }
            return first & 0x0F;
        }

        protected override int Next(int register) => register + 1 & 0x0F;

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case CONTROL:
                Registers[CONTROL] = (byte)(value & 3);
                Start();
                break;
            case TIMING:
                var before = Registers[TIMING];
                Registers[TIMING] = (byte)(value & 0x1B);
                if((value & 3) == 3 && (before & 8) == 0 && (value & 8) != 0)
                {
                    manualFrom = Now;
                }
                else if((value & 3) == 3 && (before & 8) != 0 && (value & 8) == 0 && manualFrom >= 0)
                {
                    Convert((Now - manualFrom) / LongIntegration);
                    manualFrom = -1;
                }
                if((before & 3) != (value & 3))
                {
                    Start();
                }
                break;
            case 2: case 3: case 4: case 5:
                Registers[register] = value;
                break;
            case INTERRUPT:
                Registers[INTERRUPT] = (byte)(value & 0x3F);
                persisted = 0;
                if((value & 0x30) == 0x30)
                {
                    Interrupt.Set(false);
                }
                Start();
                break;
            }
        }

        protected override void Sample()
        {
            Convert(new[] { 11.0 / 322, 81.0 / 322, 1 }[Bits(TIMING, 0, 2)]);
        }

        private void Start()
        {
            StopSampling();
            if(Bits(CONTROL, 0, 2) == 3 && Bits(TIMING, 0, 2) != 3)
            {
                Continuous(new[] { 0.0137, 0.101, LongIntegration }[Bits(TIMING, 0, 2)]);
            }
        }

        /// <summary>One integration, as a part of the 402 ms the formula is made for.</summary>
        private void Convert(double part)
        {
            var most = (int)Math.Min(65535, 322 * 918 * part / 2 - 2);
            var channel0 = Illuminance / PerCount(InfraredRatio) * part * (Bit(TIMING, 4) ? 1 : 1 / 16.0);
            Little(DATA0, Clamp(channel0, 0, most));
            Little(DATA1, Clamp(channel0 * InfraredRatio, 0, most));
            var value = Word(DATA0);
            persisted = value <= Word(2) || value > Word(4) ? persisted + 1 : 0;
            if(InterruptUsed && persisted >= Bits(INTERRUPT, 0, 4))
            {
                Interrupt.Set(false);
            }
        }

        /// <summary>Lux of one count of channel 0 at 402 ms and 16x, from the sheet's table.</summary>
        private static double PerCount(double ratio)
        {
            foreach(var (limit, b, m) in Segments)
            {
                if(ratio <= limit)
                {
                    return Math.Max(1e-5, b - m * ratio);
                }
            }
            return 1e-5;
        }

        private static readonly (double, double, double)[] Segments =
        {
            (0.125, 0.0304, 0.0272), (0.250, 0.0325, 0.0440), (0.375, 0.0351, 0.0544), (0.50, 0.0381, 0.0624),
            (0.61, 0.0224, 0.0310), (0.80, 0.0128, 0.0153), (1.30, 0.00146, 0.00112),
        };

        private double manualFrom;
        private int persisted;

        private const double LongIntegration = 0.402;
        private const int CONTROL = 0x00, TIMING = 0x01, INTERRUPT = 0x06, ID = 0x0A, DATA0 = 0x0C, DATA1 = 0x0E;
    }

    /// <summary>
    /// ams TSL2591 light-to-digital converter, I2C 0x29. Command byte: A0 and the register, or E0 and a special function
    /// (4 force the interrupt, 6, 7 and A clear). Registers: 00 ENABLE, 01 CONTROL (reset, gain 1/25/428/9876, 100-600 ms),
    /// 04-0B thresholds with and without persistence, 0C PERSIST, 11 PID, 12 ID (50), 13 STATUS, 14-17 the channels.
    /// <para>The light is the data sheet's white LED of 4000 K: channel 1 counts 0.166 of channel 0. The counts are those
    /// the usual formula, lux = (C0 - C1)(1 - C1/C0) / (ms · gain / 408), turns into <see cref="Illuminance"/>.</para>
    /// </summary>
    [Chip("TSL2591", 0x29)]
    public class TSL2591 : AmsLightChip
    {
        public TSL2591(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("lx", 0, 88000)] public double Illuminance { get; set; } = 250.0;

        /// <summary>Channel 1 to channel 0: 0.166 white LED, 0.65 infrared of 850 nm (data sheet).</summary>
        public double InfraredRatio { get; set; } = 0.166;

        protected override bool InterruptUsed => (Registers[ENABLE] & 0x90) != 0;

        protected override void PowerOn()
        {
            base.PowerOn();
            Registers[ID] = 0x50;
        }

        protected override int Address(byte first)
        {
            if((first & 0xE0) == 0xE0)
            {
                switch(first & 0x1F)
                {
                case 0x04: Registers[STATUS] |= 0x30; break;
                case 0x06: Put(STATUS, 4, false); break;
                case 0x07: Registers[STATUS] &= 0xCF; break;
                case 0x0A: Put(STATUS, 5, false); break;
                }
                Pin();
            }
            return first & 0x1F;
        }

        protected override int Next(int register) => register + 1 & 0x1F;

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case ENABLE:
                var before = Registers[ENABLE];
                Registers[ENABLE] = (byte)(value & 0xD3);
                if((before & 3) != (value & 3))
                {
                    Put(STATUS, 0, false);
                    Start();
                }
                else if(Converting && before != value)
                {
                    Start();
                }
                Pin();
                break;
            case CONTROL:
                if((value & 0x80) != 0)
                {
                    Reset();
                    return;
                }
                Registers[CONTROL] = (byte)(value & 0x37);
                if(Converting)
                {
                    Start();
                }
                break;
            case 4: case 5: case 6: case 7: case 8: case 9: case 10: case 11:
                Registers[register] = value;
                break;
            case PERSIST:
                Registers[PERSIST] = (byte)(value & 0x0F);
                break;
            }
        }

        protected override void Sample()
        {
            var time = Math.Min(5, Bits(CONTROL, 0, 3));
            var gain = new[] { 1.0, 25, 428, 9876 }[Bits(CONTROL, 4, 2)];
            var most = time == 0 ? 37888 : 65535;
            var channel0 = Illuminance / Math.Pow(Math.Max(0.02, 1 - InfraredRatio), 2) * (time + 1) * 100 * gain / 408;
            Little(DATA0, Clamp(channel0, 0, most));
            Little(DATA1, Clamp(channel0 * InfraredRatio, 0, most));
            var value = Word(DATA0);
            Put(STATUS, 0, true);
            if(Persists(value, Word(4), Word(6), Bits(PERSIST, 0, 4)))
            {
                Put(STATUS, 4, true);
            }
            if(value < Word(8) || value > Word(10))
            {
                Put(STATUS, 5, true);
            }
            Pin();
            if(Bit(ENABLE, 6) && !Interrupt.IsSet)
            {
                Put(ENABLE, 0, false);                                  // SAI: off after an interrupt
                StopSampling();
            }
        }

        private void Start()
        {
            StopSampling();
            if(Bits(ENABLE, 0, 2) == 3)
            {
                Continuous((Math.Min(5, Bits(CONTROL, 0, 3)) + 1) * 0.1);
            }
        }

        private void Pin()
        {
            Interrupt.Set(!(Bit(STATUS, 4) && Bit(ENABLE, 4) || Bit(STATUS, 5) && Bit(ENABLE, 7)));
        }

        private const int ENABLE = 0x00, CONTROL = 0x01, PERSIST = 0x0C, ID = 0x12, STATUS = 0x13, DATA0 = 0x14, DATA1 = 0x16;
    }

    /// <summary>
    /// ams TCS34725 colour sensor with infrared filter, I2C 0x29. Command byte: 80 repeat, A0 go on to the next register,
    /// E0 special (6 clears the interrupt). Registers: 00 ENABLE, 01 ATIME (256 - n cycles of 2.4 ms, 1024 counts each),
    /// 03 WTIME, 04-07 thresholds of the clear channel, 0C PERS, 0D CONFIG (wait long), 0F CONTROL (gain 1/4/16/60),
    /// 12 ID (44), 13 STATUS, 14-1B clear, red, green, blue.
    /// <para>A white thing in light of <see cref="Illuminance"/> and <see cref="ColorTemperature"/> gives the counts that
    /// the maker's application note DN40 turns back into both, without infrared: blue/red = (K - 1391) / 3810; green is
    /// taken as the mean of both. <see cref="Red"/>, <see cref="Green"/> and <see cref="Blue"/> are the part of the light a
    /// coloured thing gives back.</para>
    /// </summary>
    [Chip("TCS34725", 0x29)]
    public class TCS34725 : AmsLightChip
    {
        public TCS34725(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("lx", 0, 30000)] public double Illuminance { get; set; } = 250.0;
        [Measures("K", 2000, 10000)] public double ColorTemperature { get; set; } = 5500.0;
        [Measures("%", 0, 100)] public double Red { get; set; } = 100.0;
        [Measures("%", 0, 100)] public double Green { get; set; } = 100.0;
        [Measures("%", 0, 100)] public double Blue { get; set; } = 100.0;

        protected override bool InterruptUsed => Bit(ENABLE, 4);

        protected override void PowerOn()
        {
            base.PowerOn();
            Registers[ATIME] = 0xFF;
            Registers[WTIME] = 0xFF;
            Registers[ID] = 0x44;
        }

        protected override int Address(byte first)
        {
            stays = (first & 0x60) == 0;
            if((first & 0xFF) == 0xE6)
            {
                Put(STATUS, 4, false);
                Interrupt.Set(true);
            }
            return first & 0x1F;
        }

        protected override int Next(int register)
        {
            // The repeated byte protocol is for one register; its data pairs are read with it all the same.
            return stays && register < DATA ? register : register + 1 & 0x1F;
        }

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case ENABLE:
                var before = Registers[ENABLE];
                Registers[ENABLE] = (byte)(value & 0x1B);
                if(before != Registers[ENABLE])
                {
                    Put(STATUS, 0, Bit(STATUS, 0) && (value & 3) == 3);
                    Start();
                }
                break;
            case ATIME: case WTIME: case CONFIG: case CONTROL:
                Registers[register] = value;
                if(Converting)
                {
                    Start();
                }
                break;
            case 4: case 5: case 6: case 7: case PERS:
                Registers[register] = value;
                break;
            }
        }

        protected override void Sample()
        {
            var most = Math.Min(65535, Cycles * 1024);
            var scale = Cycles * 2.4 * new[] { 1, 4, 16, 60 }[Bits(CONTROL, 0, 2)] / 310;
            var ratio = Math.Max(0.05, (ColorTemperature - 1391) / 3810);
            var red = Illuminance * scale / (0.136 + (1 + ratio) / 2 - 0.444 * ratio);
            var counts = new[] { red * Red / 100, red * (1 + ratio) / 2 * Green / 100, red * ratio * Blue / 100 };
            Little(DATA, Clamp(counts[0] + counts[1] + counts[2], 0, most));
            for(var i = 0; i < 3; i++)
            {
                Little(DATA + 2 + 2 * i, Clamp(counts[i], 0, most));
            }
            Put(STATUS, 0, true);
            if(Persists(Word(DATA), Word(4), Word(6), Bits(PERS, 0, 4)))
            {
                Put(STATUS, 4, true);
            }
            Interrupt.Set(!(Bit(STATUS, 4) && Bit(ENABLE, 4)));
        }

        private int Cycles => 256 - Registers[ATIME];

        private void Start()
        {
            StopSampling();
            if(Bits(ENABLE, 0, 2) == 3)
            {
                var wait = Bit(ENABLE, 3) ? (256 - Registers[WTIME]) * (Bit(CONFIG, 1) ? 12 : 1) : 0;
                Continuous((Cycles + 1 + wait) * 0.0024);
            }
        }

        private bool stays;

        private const int ENABLE = 0x00, ATIME = 0x01, WTIME = 0x03, PERS = 0x0C, CONFIG = 0x0D, CONTROL = 0x0F,
                          ID = 0x12, STATUS = 0x13, DATA = 0x14;
    }

    /// <summary>
    /// ams-OSRAM TCS3430 colour sensor with the CIE filters X, Y and Z and two infrared channels, I2C 0x39. Registers:
    /// 80 ENABLE, 81 ATIME (n + 1 cycles of 2.78 ms, 1024 counts each), 83 WTIME, 84-87 thresholds of channel 0 (Z), 8C PERS,
    /// 8D CFG0 (wait long), 90 CFG1 (gain, channel 3 is X or IR2), 91 REVID, 92 ID (DC), 93 STATUS (write 1 clears),
    /// 94-9B Z, Y, IR1, X or IR2, 9F CFG2 (128x), AB CFG3, D6 AZ_CONFIG, DD INTENAB.
    /// <para>The settings are irradiances of the lamps of the data sheet's table of responsivities: a warm white LED of
    /// 2700 K for X, Y and Z, 730 nm for IR1, 950 nm for IR2. A channel counts only its own setting. The sheet gives no
    /// way to lux. Not modelled: analog saturation, auto zero, sleep after interrupt.</para>
    /// </summary>
    [Chip("TCS3430", 0x39)]
    public class TCS3430 : AmsLightChip
    {
        public TCS3430(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("uW/cm2", 0, 1000)] public double ChannelX { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double ChannelY { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double ChannelZ { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double FarRed { get; set; } = 10.0;
        [Measures("uW/cm2", 0, 1000)] public double Infrared { get; set; } = 10.0;

        protected override bool InterruptUsed => Bit(INTENAB, 4);

        protected override void PowerOn()
        {
            base.PowerOn();
            Registers[CFG0] = 0x80;
            Registers[0x91] = 0x41;
            Registers[0x92] = 0xDC;
            Registers[CFG2] = 0x04;
            Registers[CFG3] = 0x0C;
            Registers[0xD6] = 0x7F;
        }

        protected override byte ReadRegister(int register)
        {
            var value = Registers[register];
            if(register == STATUS && Bit(CFG3, 7))
            {
                Registers[STATUS] = 0;
                Pin();
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case ENABLE: case ATIME: case WTIME: case CFG0: case CFG1: case CFG2:
                var before = Registers[register];
                Registers[register] = value;
                if(register == ENABLE ? before != value : Converting)
                {
                    Start();
                }
                break;
            case STATUS:
                Registers[STATUS] &= (byte)~value;
                Pin();
                break;
            case 0x84: case 0x85: case 0x86: case 0x87: case PERS: case CFG3: case 0xD6:
                Registers[register] = value;
                break;
            case INTENAB:
                Registers[INTENAB] = value;
                if(Converting)
                {
                    Start();
                }
                Pin();
                break;
            }
        }

        protected override void Sample()
        {
            var most = Math.Min(65535, (Registers[ATIME] + 1) * 1024 - 1);
            var gain = Bits(CFG1, 0, 2) == 3 && Bit(CFG2, 4) ? 137.0 : new[] { 1.0, 4, 16, 66 }[Bits(CFG1, 0, 2)];
            var scale = gain / 16 * (Registers[ATIME] + 1) * 2.78 / 400;
            Little(0x94, Clamp(ChannelZ * 12.2 * scale, 0, most));
            Little(0x96, Clamp(ChannelY * 62 * scale, 0, most));
            Little(0x98, Clamp(FarRed * 135 * scale, 0, most));
            Little(0x9A, Clamp((Bit(CFG1, 3) ? Infrared * 160 : ChannelX * 74) * scale, 0, most));
            if(Persists(Word(0x94), Word(0x84), Word(0x86), Bits(PERS, 0, 4)))
            {
                Put(STATUS, 4, true);
            }
            Pin();
        }

        private void Start()
        {
            StopSampling();
            if(Bits(ENABLE, 0, 2) == 3)
            {
                var wait = Bit(ENABLE, 3) ? (Registers[WTIME] + 1) * (Bit(CFG0, 2) ? 12 : 1) : 0;
                Continuous((Registers[ATIME] + 1 + wait) * 0.00278);
            }
        }

        private void Pin()
        {
            Interrupt.Set(!(Bit(STATUS, 4) && Bit(INTENAB, 4)));
        }

        private const int ENABLE = 0x80, ATIME = 0x81, WTIME = 0x83, PERS = 0x8C, CFG0 = 0x8D, CFG1 = 0x90, STATUS = 0x93,
                          CFG2 = 0x9F, CFG3 = 0xAB, INTENAB = 0xDD;
    }

    /// <summary>
    /// ams-OSRAM TSL2585 ambient light, infrared and UVA sensor, I2C 0x39. Registers: 08 UV_CALIB, 80 ENABLE, 81 and 82
    /// MEAS_MODE, 83-84 SAMPLE_TIME (steps of 1.389 us), 85-86 ALS_NR_SAMPLES, 8A-8F thresholds of 24 bits, 92 ID (5C),
    /// 93 STATUS (write 1 clears), 94 ALS_STATUS, 95-9A photopic, infrared and UVA counts, 9B-9C the gains they have,
    /// 9D STATUS2 (data valid until ALS_STATUS is read), 9E STATUS3, B1 CONTROL (soft reset), BA INTENAB, D4-D5 gains of
    /// the first sequencer step.
    /// <para>The settings are irradiances of the data sheet's lamps: a white LED of 2700 K, LEDs of 940 and 365 nm; each
    /// reaches the other channels as the sheet says. The channels are always mapped to modulators as the maker's
    /// drivers do it. A result above 16 bits is stored divided by 2^ALS_SCALE with its bit in ALS_STATUS cleared.
    /// Not modelled: flicker detection, FIFO, automatic gain, the sequencer's other steps and waits, VSYNC, and how
    /// ALS_MSB_POSITION moves the result.</para>
    /// </summary>
    [Chip("TSL2585", 0x39)]
    public class TSL2585 : AmsLightChip
    {
        public TSL2585(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("uW/cm2", 0, 1000)] public double WhiteLight { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double Infrared { get; set; } = 10.0;
        [Measures("uW/cm2", 0, 1000)] public double Ultraviolet { get; set; } = 10.0;

        protected override bool InterruptUsed => Bit(INTENAB, 3);

        protected override void PowerOn()
        {
            base.PowerOn();
            foreach(var (register, value) in Defaults)
            {
                Registers[register] = value;
            }
        }

        protected override byte ReadRegister(int register)
        {
            if(register == ALS_STATUS)
            {
                Array.Copy(result, 0, Registers, ALS_STATUS, result.Length);        // the data registers take the last result
                Put(STATUS2, 6, false);
            }
            return Registers[register];
        }

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case ENABLE:
                Registers[ENABLE] = (byte)((value & 1) == 0 ? 0 : value & 0x43);
                Put(STATUS2, 6, false);
                Start();
                break;
            case CONTROL:
                if((value & 0x08) != 0)
                {
                    Reset();
                }
                break;
            case STATUS:
                Registers[STATUS] &= (byte)~value;
                if((value & 0x08) != 0)
                {
                    Registers[STATUS3] &= 0xCF;
                }
                Pin();
                break;
            case UV_CALIB: case 0x90: case 0x91: case 0x92: case STATUS2: case STATUS3: case 0x9F: case 0xA0:
                break;
            case INTENAB:
                Registers[INTENAB] = value;
                if(Converting)
                {
                    Start();
                }
                Pin();
                break;
            default:
                if(register < ALS_STATUS || register > 0x9C)
                {
                    Registers[register] = value;
                }
                if(Converting && register >= 0x83 && register <= 0x86)
                {
                    Start();
                }
                break;
            }
        }

        protected override void Sample()
        {
            var time = Integration * 100;                               // the table is for 10 ms
            var gains = new[] { Bits(0xD4, 0, 4), Bits(0xD4, 4, 4), Bits(0xD5, 0, 4) };
            var white = WhiteLight * 73.7;
            var infrared = Infrared * 74.8;
            var counts = new[]
            {
                (white + 0.013 * infrared) * Gain(gains[0]) / Gain(8),
                (infrared + 0.029 * white) * Gain(gains[1]) / Gain(8),
                Ultraviolet * 82.8 * Gain(gains[2]) / Gain(11) + 0.002 * infrared * Gain(gains[2]) / Gain(8),
            };
            var scale = Bits(0x81, 0, 4);
            var status = 0;
            Put(STATUS2, 4, false);
            for(var i = 0; i < 3; i++)
            {
                var value = Math.Round(counts[i] * time);
                if(value > 65535)
                {
                    value = Math.Floor(value / (1 << scale));
                    if(value > 0xFFFD)
                    {
                        value = 0xFFFE;
                        Put(STATUS2, 4, true);
                    }
                }
                else
                {
                    status |= 4 >> i;
                }
                result[1 + 2 * i] = (byte)(int)value;
                result[2 + 2 * i] = (byte)((int)value >> 8);
            }
            result[0] = (byte)status;
            result[7] = (byte)(gains[1] << 4 | gains[0]);
            result[8] = (byte)gains[2];
            Put(STATUS2, 6, true);
            var channel = Math.Min(2, Bits(CFG5, 4, 2));
            var seen = Clamp(counts[channel] * time, 0, 0xFFFFFF);
            var low = Word(0x8A) | Registers[0x8C] << 16;
            var high = Word(0x8D) | Registers[0x8F] << 16;
            if(Persists(seen, low, high, Bits(CFG5, 0, 4)) && Bit(INTENAB, 3))
            {
                Put(STATUS, 3, true);
                Put(STATUS3, 5, seen > high);
                Put(STATUS3, 4, seen < low);
            }
            Pin();
        }

        private double Integration =>
            ((Word(0x83) & 0x7FF) + 1) * 1.388889e-6 * ((Word(0x85) & 0x7FF) + 1);

        /// <summary>Relative to 1x, from the typical ratios to 128x of the data sheet; codes 0-13 are 0.5x-4096x.</summary>
        private static double Gain(int code) => Gains[Math.Min(13, code)];

        private void Start()
        {
            StopSampling();
            if(Bits(ENABLE, 0, 2) == 3)
            {
                Continuous(Integration);
            }
        }

        private void Pin()
        {
            Interrupt.Set(!(Bit(STATUS, 3) && Bit(INTENAB, 3)));
        }

        private readonly byte[] result = new byte[9];

        private static readonly double[] Gains =
        {
            128 / 249.13, 128 / 123.85, 128 / 62.97, 128 / 31.72, 128 / 15.53, 128 / 7.97, 128 / 3.99, 128 / 2.01, 128,
            128 * 1.93, 128 * 3.80, 128 * 7.42, 128 * 14.06, 128 * 25.35,
        };

        private static readonly Dictionary<int, byte> Defaults = new Dictionary<int, byte>
        {
            { 0x08, 0x7F }, { 0x81, 0x04 }, { 0x82, 0x0C }, { 0x83, 0xB3 }, { 0x90, 0x06 }, { 0x91, 0x11 }, { 0x92, 0x5C },
            { 0x9E, 0x08 }, { 0xA1, 0x08 }, { 0xA3, 0x01 }, { 0xA7, 0x03 }, { 0xA8, 0x01 }, { 0xA9, 0xC4 }, { 0xCE, 0x80 },
            { 0xCF, 0x01 }, { 0xD0, 0x01 }, { 0xD1, 0x01 }, { 0xD2, 0xFF }, { 0xD3, 0x1F }, { 0xD4, 0x88 }, { 0xD5, 0x08 },
            { 0xD6, 0x88 }, { 0xD7, 0x08 }, { 0xD8, 0x88 }, { 0xD9, 0x08 }, { 0xDA, 0x88 }, { 0xDB, 0x08 }, { 0xE4, 0xFF },
            { 0xE6, 0xD3 }, { 0xF8, 0x02 }, { 0xF9, 0x8F }, { 0xFA, 0x8F }, { 0xFB, 0x8F }, { 0xFC, 0x7F },
        };

        private const int UV_CALIB = 0x08, ENABLE = 0x80, STATUS = 0x93, ALS_STATUS = 0x94, STATUS2 = 0x9D, STATUS3 = 0x9E,
                          CFG5 = 0xA6, CONTROL = 0xB1, INTENAB = 0xBA;
    }

    /// <summary>The spectral sensors of ams: ADCs that run (ATIME + 1)(ASTEP + 1) steps of 2.78 us, gains of 0.5x to 2048x.</summary>
    public abstract class AmsSpectralChip : AmsLightChip
    {
        protected AmsSpectralChip(IMachine machine) : base(machine)
        {
        }

        protected abstract int AstepRegister { get; }
        protected abstract int GainRegister { get; }
        protected abstract int Cycles { get; }

        protected int Steps => (Registers[ATIME] + 1) * (Word(AstepRegister) + 1);

        protected int MostCounts => Math.Min(65535, Steps);

        protected double GainFactor => Math.Pow(2, Math.Min(12, Bits(GainRegister, 0, 5)) - 1);

        protected double IntegrationTime => Steps * 2.78e-6;

        protected void Restart()
        {
            StopSampling();
            if(Bits(ENABLE, 0, 2) == 3)
            {
                var wait = Bit(ENABLE, 3) ? (Registers[WTIME] + 1) * 0.00278 * WaitFactor : 0;
                Continuous(Math.Max(wait, IntegrationTime) * Cycles);
            }
        }

        protected abstract int WaitFactor { get; }

        protected const int ENABLE = 0x80, ATIME = 0x81, WTIME = 0x83, STATUS = 0x93, ASTATUS = 0x94, INTENAB = 0xF9;
    }

    /// <summary>
    /// ams AS7341 spectral sensor with eight bands, a clear and an infrared channel on six ADCs, I2C 0x39. Registers: 80
    /// ENABLE (PON, SP_EN, WEN, SMUXEN), 81 ATIME, 83 WTIME, 84-87 thresholds, 92 ID (24), 93 STATUS (write 1 clears), 94
    /// ASTATUS, 95-A0 the ADCs, A3 STATUS2 (AVALID), A4 STATUS3, A9 CFG0, AA CFG1 (gain), AF CFG6 (SMUX command), B5 CFG12,
    /// BD PERS, CA-CB ASTEP, DB FD_STATUS, F9 INTENAB; 60-6F the data again and 70-74 with bit 4 of CFG0. Which
    /// photodiode an ADC counts comes out of the 20 SMUX bytes written to 00-13; without them all ADCs count nothing.
    /// <para>The settings are irradiances of the data sheet's lamps: a warm white LED of 2700 K for the bands and Clear
    /// (all alike: exactly that lamp), 940 nm for Infrared. Not modelled: flicker detection (no light flickers), FIFO,
    /// automatic gain, SYNS and SYND, analog saturation, the SMUX settings of the chip's ROM.</para>
    /// </summary>
    [Chip("AS7341", 0x39)]
    public class AS7341 : AmsSpectralChip
    {
        public AS7341(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("uW/cm2", 0, 1000)] public double Band415 { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double Band445 { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double Band480 { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double Band515 { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double Band555 { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double Band590 { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double Band630 { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double Band680 { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double Clear { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double Infrared { get; set; } = 10.0;

        protected override int AstepRegister => 0xCA;
        protected override int GainRegister => 0xAA;
        protected override int Cycles => 1;
        protected override int WaitFactor => Bit(CFG0, 2) ? 16 : 1;
        protected override bool InterruptUsed => Bit(INTENAB, 3);

        protected override void PowerOn()
        {
            base.PowerOn();
            Array.Clear(chain, 0, chain.Length);
            Array.Clear(results, 0, results.Length);
            Registers[0x74] = 0x04;
            Registers[0x92] = 0x24;
            Registers[0xAA] = 0x09;
            Registers[CFG6] = 0x10;
            Registers[0xB1] = 0x88;
            Registers[0xB3] = 0xF0;
            Registers[0xBE] = 0x02;
            Little(0xCA, 999);
            Registers[0xCF] = 0x99;
            Registers[0xD6] = 0xFF;
            Registers[0xD7] = 0x21;
            Registers[0xDA] = 0x48;
        }

        protected override byte ReadRegister(int register)
        {
            if(register == ASTATUS || register == 0x60)
            {
                Array.Copy(results, 0, Registers, ASTATUS, results.Length);
            }
            if(register >= 0x60 && register <= 0x6F)
            {
                var at = register - 0x60;                               // ASTATUS, channel 0, three of ITIME, channels 1-5
                return at >= 3 && at <= 5 ? (byte)0 : Registers[ASTATUS + (at < 3 ? at : at - 3)];
            }
            return Registers[register];
        }

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case ENABLE:
                var before = Registers[ENABLE];
                Registers[ENABLE] = (byte)(value & 0x5B);
                if((value & 0x11) == 0x11)
                {
                    Multiplexer();
                    Put(ENABLE, 4, false);                              // done at once
                }
                if(((before ^ value) & 0x0B) != 0)
                {
                    Put(STATUS2, 6, false);
                    Restart();
                }
                break;
            case STATUS:
                Registers[STATUS] &= (byte)~value;
                if((value & 8) != 0)
                {
                    Registers[STATUS3] = 0;
                }
                Pin();
                break;
            case INTENAB:
                Registers[INTENAB] = value;
                if(Converting)
                {
                    Restart();
                }
                Pin();
                break;
            case 0x90: case 0x91: case 0x92: case STATUS2: case STATUS3: case 0xA6: case 0xA7: case 0xDB: case 0xFD:
                break;
            default:
                if(register < 0x60 || register > 0x6F && register < ASTATUS || register > 0xA0)
                {
                    Registers[register] = value;
                }
                if(Converting && (register == ATIME || register == WTIME || register == 0xCA || register == 0xCB))
                {
                    Restart();
                }
                break;
            }
        }

        protected override void Sample()
        {
            Array.Copy(results, 0, Registers, ASTATUS, results.Length);
            var light = new[] { Band415, Band445, Band480, Band515, Band555, Band590, Band630, Band680, Clear, Infrared };
            var counts = new double[7];
            foreach(var (index, high, diode, share) in Photodiodes)
            {
                var converter = high ? chain[index] >> 4 : chain[index] & 15;
                if(converter >= 1 && converter <= 6)
                {
                    counts[converter] += light[diode] * PerIrradiance[diode] * share;
                }
            }
            var scale = GainFactor / 64 * IntegrationTime / 0.0278;
            var saturated = false;
            for(var i = 0; i < 6; i++)
            {
                var value = i == 5 && Bit(ENABLE, 6) ? 0 : Clamp(counts[i + 1] * scale, 0, MostCounts);
                saturated |= value == MostCounts;
                results[1 + 2 * i] = (byte)value;
                results[2 + 2 * i] = (byte)(value >> 8);
            }
            results[0] = (byte)(Bits(0xAA, 0, 4) | (saturated ? 0x80 : 0));
            Array.Copy(results, 0, Registers, ASTATUS, results.Length);
            Registers[STATUS2] = (byte)(saturated ? 0x50 : 0x40);
            if(saturated && Bit(INTENAB, 7))
            {
                Put(STATUS, 7, true);
            }
            var channel = Math.Min(5, Bits(0xB5, 0, 3));
            var seen = results[1 + 2 * channel] | results[2 + 2 * channel] << 8;
            if(Persists(seen, Word(0x84), Word(0x86), Bits(0xBD, 0, 4)) && Bit(INTENAB, 3))
            {
                Put(STATUS, 3, true);
                Registers[STATUS3] = (byte)(seen > Word(0x86) ? 0x20 : 0x10);
            }
            Pin();
        }

        private void Multiplexer()
        {
            switch(Bits(CFG6, 3, 2))
            {
            case 1:
                Array.Copy(chain, Registers, chain.Length);
                break;
            case 2:
                Array.Copy(Registers, chain, chain.Length);
                break;
            }
            Put(0xA6, 2, true);
        }

        private void Pin()
        {
            Interrupt.Set(!(Bit(STATUS, 3) && Bit(INTENAB, 3) || Bit(STATUS, 7) && Bit(INTENAB, 7)));
        }

        private readonly byte[] chain = new byte[20];
        private readonly byte[] results = new byte[13];

        /// <summary>The photodiodes by their half byte in the SMUX memory: byte, high half, band, part of the band's area.</summary>
        private static readonly (int, bool, int, double)[] Photodiodes =
        {
            (1, false, 0, 0.5), (16, false, 0, 0.5), (5, false, 1, 0.5), (12, true, 1, 0.5), (0, true, 2, 0.5), (15, true, 2, 0.5),
            (5, true, 3, 0.5), (13, false, 3, 0.5), (6, true, 4, 0.5), (9, true, 4, 0.5), (4, false, 5, 0.5), (14, true, 5, 0.5),
            (7, false, 6, 0.5), (10, false, 6, 0.5), (3, true, 7, 0.5), (14, false, 7, 0.5), (8, true, 8, 0.5), (17, true, 8, 0.5),
            (19, false, 9, 1.0),
        };

        /// <summary>Counts per uW/cm2 at 64x and 27.8 ms, from the sheet's counts at 107.67 uW/cm2 (infrared: 5135 at 98 uW/cm2, 128x, 100 ms).</summary>
        private static readonly double[] PerIrradiance =
        {
            55 / 107.67, 110 / 107.67, 210 / 107.67, 390 / 107.67, 590 / 107.67, 840 / 107.67, 1350 / 107.67, 1070 / 107.67,
            1750 / 107.67, 5135 / 98.0 / 2 * 0.278,
        };

        private const int STATUS2 = 0xA3, STATUS3 = 0xA4, CFG0 = 0xA9, CFG6 = 0xAF;
    }

    /// <summary>
    /// ams AS7343 (I2C 0x39) and ams-OSRAM TCS3448 (0x59), spectral sensors with twelve bands and clear ("VIS") channels.
    /// Registers: 80 ENABLE, 81 ATIME, 83 WTIME, 84-87 thresholds, 90 STATUS2 (AVALID), 91 STATUS3, 93 STATUS (write 1
    /// clears), 94 ASTATUS, 95-B8 eighteen results, BF CFG0 (bit 4: the registers 20-7F), C6 CFG1 (gain), CF PERS, D4-D5
    /// ASTEP, D6 CFG20 (6, 12 or 18 channels in one to three cycles), F9 INTENAB, FA CONTROL (reset); in the other bank 58
    /// AUXID, 59 REVID, 5A ID (81), 66 CFG12.
    /// <para>The settings are irradiances of the LED pairs in the TCS3448's table of responsivities, which is used for the
    /// AS7343 too. Not modelled: SMUX settings of one's own, flicker detection, FIFO, analog saturation.</para>
    /// </summary>
    [Chip("AS7343", 0x39)]
    [Chip("TCS3448", 0x59)]
    public class AS7343 : AmsSpectralChip
    {
        public AS7343(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("uW/cm2", 0, 500)] public double Band405 { get; set; } = 30.0;
        [Measures("uW/cm2", 0, 500)] public double Band425 { get; set; } = 30.0;
        [Measures("uW/cm2", 0, 500)] public double Band450 { get; set; } = 30.0;
        [Measures("uW/cm2", 0, 500)] public double Band475 { get; set; } = 30.0;
        [Measures("uW/cm2", 0, 500)] public double Band515 { get; set; } = 30.0;
        [Measures("uW/cm2", 0, 500)] public double Band550 { get; set; } = 30.0;
        [Measures("uW/cm2", 0, 500)] public double Band555 { get; set; } = 30.0;
        [Measures("uW/cm2", 0, 500)] public double Band600 { get; set; } = 30.0;
        [Measures("uW/cm2", 0, 500)] public double Band640 { get; set; } = 30.0;
        [Measures("uW/cm2", 0, 500)] public double Band690 { get; set; } = 30.0;
        [Measures("uW/cm2", 0, 500)] public double Band745 { get; set; } = 30.0;
        [Measures("uW/cm2", 0, 500)] public double Infrared { get; set; } = 10.0;
        [Measures("uW/cm2", 0, 500)] public double Clear { get; set; } = 30.0;

        protected override int AstepRegister => 0xD4;
        protected override int GainRegister => 0xC6;
        protected override int Cycles => Math.Max(1, Bits(CFG20, 5, 2));
        protected override int WaitFactor => Bit(CFG0, 2) ? 16 : 1;
        protected override bool InterruptUsed => Bit(INTENAB, 3);

        protected override void PowerOn()
        {
            base.PowerOn();
            Array.Clear(results, 0, results.Length);
            Registers[0x5A] = 0x81;
            Registers[0x65] = 0x02;
            Registers[0x6B] = 0x02;
            Registers[0xC6] = 0x09;
            Registers[0xC7] = 0x0C;
            Registers[0xC9] = 0x80;
            Registers[0xCD] = 0x04;
            Little(0xD4, 999);
            Registers[0xD7] = 0x99;
            Registers[0xDE] = 0xFF;
            Registers[0xDF] = 0x21;
            Registers[0xE0] = 0x67;
            Registers[0xE2] = 0x48;
            Registers[0xF5] = 0x10;
        }

        protected override byte ReadRegister(int register)
        {
            if(register < 0x80 && !Bit(CFG0, 4))
            {
                return 0;
            }
            if(register == ASTATUS)
            {
                Array.Copy(results, 0, Registers, ASTATUS, results.Length);
            }
            return Registers[register];
        }

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case ENABLE:
                var before = Registers[ENABLE];
                Registers[ENABLE] = (byte)(value & 0x4B);               // SMUXEN: done at once
                if(((before ^ value) & 0x0B) != 0)
                {
                    Put(STATUS2, 6, false);
                    Restart();
                }
                break;
            case CONTROL:
                if((value & 8) != 0)
                {
                    Reset();
                }
                break;
            case STATUS:
                Registers[STATUS] &= (byte)~value;
                if((value & 8) != 0)
                {
                    Registers[STATUS3] = 0;
                }
                Pin();
                break;
            case INTENAB:
                Registers[INTENAB] = value;
                if(Converting)
                {
                    Restart();
                }
                Pin();
                break;
            case 0x58: case 0x59: case 0x5A: case STATUS2: case STATUS3: case 0xBB: case 0xBC: case 0xE3: case 0xFD:
                break;
            default:
                if(register < 0x80 ? Bit(CFG0, 4) : register < ASTATUS || register > 0xB8)
                {
                    Registers[register] = value;
                }
                if(Converting && (register == ATIME || register == WTIME || register == 0xD4 || register == 0xD5 || register == CFG20))
                {
                    Restart();
                }
                break;
            }
        }

        protected override void Sample()
        {
            var light = new[]
            {
                Band450 * 2830, Band555 * 3985, Band600 * 5206, Infrared * 8002, Clear * 1129, Clear * 1129,
                Band425 * 2495, Band475 * 949, Band515 * 4003, Band640 * 3690, Clear * 1129, Clear * 1129,
                Band405 * 8144, Band690 * 5872, Band745 * 1095, Band550 * 1651, Clear * 1129, Clear * 1129,
            };
            var scale = GainFactor / 1024 * IntegrationTime / 0.0278 / 15.5;        // the table is for 155 mW/m2 at 1024x
            var saturated = false;
            for(var i = 0; i < 6 * Cycles; i++)
            {
                var value = Clamp(light[i] * scale, 0, MostCounts);
                saturated |= value == MostCounts;
                results[1 + 2 * i] = (byte)value;
                results[2 + 2 * i] = (byte)(value >> 8);
            }
            results[0] = (byte)(Bits(0xC6, 0, 4) | (saturated ? 0x80 : 0));
            Array.Copy(results, 0, Registers, ASTATUS, results.Length);
            Registers[STATUS2] = (byte)(saturated ? 0x50 : 0x40);
            if(saturated && Bit(INTENAB, 7))
            {
                Put(STATUS, 7, true);
            }
            var channel = Math.Min(5, Bits(0x66, 0, 3));
            var seen = results[1 + 2 * channel] | results[2 + 2 * channel] << 8;
            if(Persists(seen, Word(0x84), Word(0x86), Bits(0xCF, 0, 4)) && Bit(INTENAB, 3))
            {
                Put(STATUS, 3, true);
                Registers[STATUS3] = (byte)(seen > Word(0x86) ? 0x20 : 0x10);
            }
            Pin();
        }

        private void Pin()
        {
            Interrupt.Set(!(Bit(STATUS, 3) && Bit(INTENAB, 3) || Bit(STATUS, 7) && Bit(INTENAB, 7)));
        }

        private readonly byte[] results = new byte[37];

        private const int STATUS2 = 0x90, STATUS3 = 0x91, CFG0 = 0xBF, CFG20 = 0xD6, CONTROL = 0xFA;
    }

    /// <summary>
    /// ams AS7262 spectral sensor with six visible bands, I2C 0x49. Its registers are virtual: 00 STATUS (TX_VALID, RX_VALID),
    /// 01 WRITE and 02 READ carry them one byte at a time. Virtual registers: 00-01 HW version (40 3E), 02-03 firmware
    /// version, 04 control (reset, interrupt, gain 1/3.7/16/64, bank, data ready), 05 integration time (2.8 ms), 06
    /// temperature, 07 LEDs, 08-13 raw counts, 14-2B calibrated values as floats, high byte first.
    /// <para>The settings are what the calibrated registers give, in uW/cm2; a count is 1/45 of that at 16x and 166 ms. A
    /// virtual register answers at once. Not modelled: the UART with its AT commands, the firmware update, the time of one
    /// second after a reset; the firmware version reads 0.</para>
    /// </summary>
    [Chip("AS7262", 0x49)]
    public class AS7262 : AmsLightChip
    {
        public AS7262(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("uW/cm2", 0, 1000)] public double Band450 { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double Band500 { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double Band550 { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double Band570 { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double Band600 { get; set; } = 60.0;
        [Measures("uW/cm2", 0, 1000)] public double Band650 { get; set; } = 60.0;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25.0;

        protected override bool InterruptUsed => (virtualRegisters[CONTROL] & 0x40) != 0;

        protected override void PowerOn()
        {
            base.PowerOn();
            Array.Clear(virtualRegisters, 0, virtualRegisters.Length);
            virtualRegisters[0] = 0x40;
            virtualRegisters[1] = 0x3E;
            virtualRegisters[CONTROL] = 0x08;
            virtualRegisters[INT_T] = 0xFF;
            pending = -1;
            answered = false;
            Start();
        }

        protected override int Next(int register) => register;

        protected override byte ReadRegister(int register)
        {
            switch(register)
            {
            case 0:
                return (byte)(answered ? 1 : 0);
            case 2:
                answered = false;
                return answer;
            default:
                return 0;
            }
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register != 1)
            {
                return;
            }
            if(pending >= 0)
            {
                var target = pending;
                pending = -1;
                WriteVirtual(target, value);
                return;
            }
            if((value & 0x80) != 0)
            {
                pending = value & 0x7F;
                return;
            }
            answer = value == 0x06 ? (byte)(sbyte)Clamp(Temperature, -128, 127) : virtualRegisters[value];
            answered = true;
        }

        protected override void Sample()
        {
            var bank = virtualRegisters[CONTROL] >> 2 & 3;
            var gain = new[] { 1, 3.7, 16, 64 }[virtualRegisters[CONTROL] >> 4 & 3];
            var scale = 45 * gain / 16 * virtualRegisters[INT_T] * 2.8 / 166;
            var light = new[] { Band450, Band500, Band550, Band570, Band600, Band650 };
            for(var i = 0; i < 6; i++)
            {
                if(bank == 0 && i > 3 || bank == 1 && (i == 0 || i == 1))
                {
                    continue;                                           // bank 0: V B G Y, bank 1: G Y O R
                }
                var count = Clamp(light[i] * scale, 0, 65535);
                virtualRegisters[0x08 + 2 * i] = (byte)(count >> 8);
                virtualRegisters[0x09 + 2 * i] = (byte)count;
                var calibrated = BitConverter.SingleToInt32Bits(scale > 0 ? (float)(count / scale) : 0);
                for(var k = 0; k < 4; k++)
                {
                    virtualRegisters[0x14 + 4 * i + k] = (byte)(calibrated >> 24 - 8 * k);
                }
            }
            virtualRegisters[CONTROL] |= 0x02;
            Pin();
        }

        private void WriteVirtual(int register, byte value)
        {
            switch(register)
            {
            case CONTROL:
                if((value & 0x80) != 0)
                {
                    Reset();
                    return;
                }
                virtualRegisters[CONTROL] = (byte)(value & 0x7E);
                Start();
                Pin();
                break;
            case INT_T:
                virtualRegisters[INT_T] = value;
                Start();
                break;
            case 0x07:
                virtualRegisters[register] = (byte)(value & 0x3F);
                break;
            }
        }

        private void Start()
        {
            var bank = virtualRegisters[CONTROL] >> 2 & 3;
            var time = Math.Max(1, (int)virtualRegisters[INT_T]) * 0.0028 * (bank >= 2 ? 2 : 1);
            if(bank == 3)
            {
                Single(time);
            }
            else
            {
                Continuous(time);
            }
        }

        private void Pin()
        {
            Interrupt.Set((virtualRegisters[CONTROL] & 0x42) != 0x42);
        }

        private readonly byte[] virtualRegisters = new byte[128];
        private int pending;
        private byte answer;
        private bool answered;

        private const int CONTROL = 0x04, INT_T = 0x05;
    }

    /// <summary>
    /// ams-OSRAM AS7331 UVA, UVB and UVC sensor, I2C 0x74 (to 0x77). In the configuration state it has 8-bit registers: 00 OSR,
    /// 02 AGEN (21), 06 CREG1 (gain 2048x / 2^n, conversion of 2^n ms), 07 CREG2 (divider), 08 CREG3 (mode, clock), 09
    /// BREAK, 0A EDGES, 0B OPTREG; in the measurement state words, low byte first: 0 OSR and STATUS, 1 TEMP, 2-4 MRES1-3.
    /// <para>The settings are irradiances at 360, 300 and 260 nm; a channel counts only its own. Not modelled: the modes
    /// that the SYN pin starts (SYNS, SYND), their clock count, standby, the gains that fast clocks do not reach, a read that
    /// starts without an address. The Interrupt pin is READY.</para>
    /// </summary>
    [Chip("AS7331", 0x74)]
    public class AS7331 : SensorChip
    {
        public AS7331(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("uW/cm2", 0, 10000)] public double UltravioletA { get; set; } = 1000.0;
        [Measures("uW/cm2", 0, 5000)] public double UltravioletB { get; set; } = 50.0;
        [Measures("uW/cm2", 0, 5000)] public double UltravioletC { get; set; } = 0.0;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25.0;

        public override void Reset()
        {
            addressed = false;
            pointer = 0;
            base.Reset();
        }

        public override void Write(byte[] data)
        {
            Update();
            foreach(var value in data)
            {
                if(!addressed)
                {
                    addressed = true;
                    pointer = value & 0x0F;
                    second = false;
                    continue;
                }
                var at = pointer;
                pointer = pointer + 1 & 0x0F;
                if(at == 0)
                {
                    State(value);
                }
                else if(!measuring && at >= 6 && at <= 11)
                {
                    configuration[at] = value;
                }
            }
        }

        public override byte[] Read(int count = 1)
        {
            Update();
            addressed = false;
            var answer = new byte[count];
            for(var i = 0; i < count; i++)
            {
                if(!measuring)
                {
                    answer[i] = pointer == 0 ? Osr : configuration[pointer];
                    pointer = pointer + 1 & 0x0F;
                    continue;
                }
                if(!second)
                {
                    word = Result(pointer);
                }
                answer[i] = (byte)(second ? word >> 8 : word);
                if(second)
                {
                    pointer = pointer == 4 ? 2 : pointer + 1 & 0x0F;
                }
                second = !second;
            }
            return answer;
        }

        public override void FinishTransmission()
        {
            addressed = false;
        }

        protected override bool InterruptUsed => measuring;

        protected override void PowerOn()
        {
            Array.Clear(configuration, 0, configuration.Length);
            configuration[AGEN] = 0x21;
            configuration[CREG1] = 0xA6;
            configuration[CREG2] = 0x40;
            configuration[CREG3] = 0x40;
            configuration[BREAK] = 0x19;
            configuration[0x0A] = 0x01;
            configuration[0x0B] = 0x73;
            Array.Clear(results, 0, results.Length);
            measuring = false;
            poweredDown = true;
            status = 0;
            Interrupt.Set(true);
        }

        protected override void Sample()
        {
            var gain = Math.Pow(2, -Math.Min(11, configuration[CREG1] >> 4));
            var clocks = 1L << 10 + (configuration[CREG1] & 15) % 15;
            var divider = (configuration[CREG2] & 8) != 0 ? 2 << (configuration[CREG2] & 7) : 1;
            var light = new[] { UltravioletA * 385, UltravioletB * 347, UltravioletC * 794 };
            status = status & 0x10 | ((status & 0x08) != 0 ? 0x10 : 0) | 0x08;
            for(var i = 0; i < 3; i++)
            {
                var counts = Math.Round(light[i] * gain * clocks / 65536);
                if(counts > clocks)
                {
                    counts = clocks;
                    status |= 0x20;                                     // ADCOF: more light than the gain allows
                }
                counts = Math.Floor(counts / divider);
                if(counts > 65535)
                {
                    counts = 65535;
                    status |= 0x40;
                }
                results[2 + i] = (int)counts;
            }
            results[1] = Clamp((Temperature + 66.9) / 0.05, 0, 4095);
            if(Period <= 0)
            {
                Interrupt.Set(true);                                    // READY
            }
        }

        private byte Osr => (byte)((poweredDown ? 0x40 : 0) | (Converting ? 0x80 : 0) | (measuring ? 3 : 2));

        private void State(byte value)
        {
            if((value & 0x08) != 0)
            {
                StopSampling();
                PowerOn();
                return;
            }
            poweredDown = (value & 0x40) != 0;
            if((value & 7) == 2)
            {
                measuring = false;
                StopSampling();
                Array.Clear(results, 0, results.Length);
                status = 0;
                Interrupt.Set(true);
            }
            else if((value & 7) == 3)
            {
                measuring = true;
            }
            if(!measuring)
            {
                return;
            }
            if((value & 0x80) == 0)
            {
                StopSampling();
                Interrupt.Set(true);
                return;
            }
            var conversion = (1L << 10 + (configuration[CREG1] & 15) % 15) / (1.024e6 * (1 << (configuration[CREG3] & 3)));
            switch(configuration[CREG3] >> 6)
            {
            case 0:
                Continuous(conversion + configuration[BREAK] * 8e-6);
                Interrupt.Set(false);
                break;
            case 1:
                Single(conversion);
                Interrupt.Set(false);
                break;
            }
        }

        private int Result(int register)
        {
            if(register == 0)
            {
                var flags = status | (Converting ? 0x04 : 0) | (poweredDown && !Converting ? 1 : 0);
                status &= 0x60;
                return Osr | flags << 8;
            }
            if(register > 4)
            {
                return 0;
            }
            status &= ~0x08;
            return results[register];
        }

        private readonly byte[] configuration = new byte[16];
        private readonly int[] results = new int[5];
        private bool addressed, second, measuring, poweredDown;
        private int pointer, word, status;

        private const int AGEN = 2, CREG1 = 6, CREG2 = 7, CREG3 = 8, BREAK = 9;
    }
}
