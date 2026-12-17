//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Parts;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// ams (now ScioSense) AS3935 Franklin lightning sensor: I2C at 0b00000 A1 A0 (0x03 with ADD0 and ADD1 high, as on the
    /// common breakouts) with an auto-incrementing word address, or SPI mode 1 (two bits of mode, 00 write, 01 read, then six
    /// of address; a read is ended by CS going high).
    /// <list type="bullet">
    /// <item>0x00 AFE_GB [5:1] (10010 indoor, 01110 outdoor), PWD [0]; 0x01 NF_LEV [6:4], WDTH [3:0]; 0x02 CL_STAT [6],
    /// MIN_NUM_LIGH [5:4] (1, 5, 9, 16 events in 15 min), SREJ [3:0]; 0x03 LCO_FDIV [7:6] (16, 32, 64, 128), MASK_DIST [5],
    /// INT [3:0] (read only: 0001 noise too high, 0100 disturber, 1000 lightning); 0x04-0x06 the energy of the strike
    /// (21 bits, a pure number); 0x07 DISTANCE [5:0] in km (1 overhead, 0x3F out of range); 0x08 DISP_LCO [7], DISP_SRCO [6],
    /// DISP_TRCO [5], TUN_CAP [3:0] (8 pF steps); 0x09-0x32 the lightning look-up table with its defaults; 0x3A/0x3B
    /// TRCO/SRCO_CALIB_DONE [7] and _NOK [6].</item>
    /// <item>Direct commands: 0x96 written to 0x3C (PRESET_DEFAULT, every register to its default) or 0x3D (CALIB_RCO: both RC
    /// oscillators calibrate, done within the 2 ms of TRCOCAL).</item>
    /// <item>IRQ is active high: it rises with an event and falls when 0x03 is read; MASK_DIST keeps disturbers off it. With a
    /// DISP bit set the pin shows that oscillator instead: the antenna's LC resonance divided by LCO_FDIV, the TRCO (32.26 kHz)
    /// or the SRCO (1.125 MHz, typical values after calibration).</item>
    /// <item>The distance is the data sheet's table: the step nearest to <see cref="Distance"/> among 1 (overhead), 5, 6, 8, 10,
    /// 12, 14, 17, 20, 24, 27, 31, 34, 37 and 40 km; more than 40 km is "out of range" (0x3F).</item>
    /// </list>
    /// Events: <see cref="Strike"/> (a lightning at <see cref="Distance"/> km with <see cref="Energy"/>), <see cref="Disturber"/>,
    /// and <see cref="NoiseLevel"/> (µVrms at the antenna) above the NF_LEV threshold of the indoor or outdoor column.
    /// A storm: <c>strikeInterval</c> (seconds, 0 = none) makes a strike that often. A lightning interrupt comes only when at least
    /// MIN_NUM_LIGH strikes came in the last 15 minutes; toggling CL_STAT high-low-high forgets them. In power-down nothing is
    /// detected and a calibration fails (the oscillators are off).
    /// The antenna is <see cref="AntennaInductance"/> in parallel with <see cref="AntennaCapacitance"/> plus TUN_CAP; the
    /// defaults (100 µH, 960 pF) are a plausible breakout, not from a data sheet: they resonate at 514 kHz with TUN_CAP 0 and
    /// nearest to 500 kHz (499.3 kHz) with TUN_CAP 7 (56 pF).
    /// Not stated in the data sheet, and so chosen here: the INT bits clear when 0x03 is read (the noise bit stays while the noise
    /// is high); events change the registers at once (the data sheet asks the firmware to wait 2 ms after IRQ); PRESET_DEFAULT
    /// clears the calibration flags too; the AFE gain picks the outdoor column of the noise table at 01110 and below; the
    /// distance rounding. Not modelled: the statistics' purge of old events (and the interrupt with INT 0000 that it gives),
    /// the watchdog and spike rejection (WDTH, SREJ: every strike given is detected), the look-up table's meaning.
    /// </summary>
    [Chip("AS3935", 0x03)]
    [Chip("AS3935_STORM", 0x03, "strikeInterval=0.5")]
    public class AS3935 : RegisterChip
    {
        public AS3935(IMachine machine, double strikeInterval = 0) : base(machine)
        {
            this.strikeInterval = strikeInterval;
            Reset();
        }

        /// <summary>Distance to the head of the storm, km, for the strikes that come.</summary>
        [Measures("km", 1, 40)] public double Distance { get; set; } = 14;

        /// <summary>The energy value of the strikes that come (21 bits, no unit).</summary>
        [Measures("", 0, 2097151)] public double Energy { get; set; } = 150000;

        /// <summary>Continuous noise at the antenna, µVrms.</summary>
        public double NoiseLevel
        {
            get => noise;
            set
            {
                noise = value;
                CheckNoise();
            }
        }

        public double AntennaInductance { get; set; } = 100e-6;

        public double AntennaCapacitance { get; set; } = 960e-12;

        /// <summary>The antenna's resonance with the tuning capacitors that are set, Hz.</summary>
        public double AntennaFrequency => 1 / (2 * Math.PI * Math.Sqrt(AntennaInductance * (AntennaCapacitance + Registers[0x08] % 16 * 8e-12)));

        /// <summary>The frequency the IRQ pin shows (0: none, the pin is the interrupt).</summary>
        public double DisplayedFrequency => !Bit(0x08, 7) && !Bit(0x08, 6) && !Bit(0x08, 5) ? 0 : Bit(0x08, 7)
            ? AntennaFrequency / (16 << Bits(0x03, 6, 2)) : Bit(0x08, 6) ? SrcoFrequency : TrcoFrequency;

        public bool PoweredDown => Bit(0x00, 0);

        /// <summary>Strikes counted for the statistics (the last 15 minutes).</summary>
        public int RecentStrikes
        {
            get
            {
                Forget();
                return strikes.Count;
            }
        }

        public void Strike()
        {
            Lightning();
        }

        public void Strike(double distance, double energy)
        {
            Distance = distance;
            Energy = energy;
            Lightning();
        }

        public void Disturber()
        {
            if(PoweredDown || Bit(0x03, 5))
            {
                return;                                                 // MASK_DIST: the pin never rises for one
            }
            Raise(IntDisturber);
        }

        protected override bool SpiRead(byte first) => (first & 0xC0) == 0x40;

        protected override int SpiAddress(byte first) => first & 0x3F;

        protected override byte ReadRegister(int register)
        {
            if(register == 0x3A || register == 0x3B)
            {
                Calibrated();
            }
            var value = Registers[register];
            if(register == 0x03)
            {
                Registers[0x03] = (byte)(Registers[0x03] & 0xF0 | (noisy ? IntNoise : 0));
                if(!Displaying)
                {
                    Interrupt.Set(false);
                }
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case 0x00:
            case 0x01:
                Registers[register] = (byte)(value & (register == 0x00 ? 0x3F : 0x7F));
                CheckNoise();
                break;
            case 0x02:
                var before = Bit(0x02, 6);
                Registers[0x02] = value;
                if(before && !Bit(0x02, 6))
                {
                    clearing = true;                                    // high-low ...
                }
                else if(!before && Bit(0x02, 6) && clearing)
                {
                    clearing = false;                                   // ... -high: the statistics are cleared
                    strikes.Clear();
                }
                break;
            case 0x03:
                Registers[0x03] = (byte)(value & 0xE0 | Registers[0x03] & 0x0F);
                Display();
                break;
            case 0x08:
                Registers[0x08] = (byte)(value & 0xEF);
                Display();
                break;
            case 0x3C:
                if(value == DirectCommand)
                {
                    Defaults();
                    noisy = false;
                    CheckNoise();
                    if(!Displaying)
                    {
                        Interrupt.Set(noisy);
                    }
                    Display();
                }
                break;
            case 0x3D:
                if(value == DirectCommand)
                {
                    Registers[0x3A] = 0;
                    Registers[0x3B] = 0;
                    calibrationDone = Now + CalibrationTime;
                }
                break;
            default:
                if(register >= 0x09 && register <= 0x32)
                {
                    Registers[register] = value;
                }
                break;                                                  // 0x04-0x07, 0x3A, 0x3B: read only
            }
        }

        protected override void PowerOn()
        {
            Defaults();
            strikes.Clear();
            noisy = false;
            clearing = false;
            shown = 0;
            generation++;
            Interrupt.Set(false);
            if(strikeInterval > 0)
            {
                Continuous(strikeInterval);
            }
        }

        protected override bool InterruptUsed => strikeInterval > 0;

        protected override void Sample()
        {
            Lightning();                                                // the storm's next strike
        }

        private void Defaults()
        {
            Array.Clear(Registers, 0, Registers.Length);
            Registers[0x00] = 0x24;                                     // AFE_GB 10010 (indoor)
            Registers[0x01] = 0x21;                                     // NF_LEV 010, WDTH 0001
            Registers[0x02] = 0xC2;                                     // reserved 1, CL_STAT 1, SREJ 0010
            for(var i = 0; i < Table.Length; i++)
            {
                Registers[0x09 + i] = Table[i];
            }
            calibrationDone = double.MaxValue;
        }

        private void Lightning()
        {
            if(PoweredDown)
            {
                return;
            }
            Forget();
            strikes.Enqueue(Now);
            if(strikes.Count < MinimumStrikes[Bits(0x02, 4, 2)])
            {
                return;
            }
            var energy = Unsigned(Energy, 21);
            Registers[0x04] = (byte)energy;
            Registers[0x05] = (byte)(energy >> 8);
            Registers[0x06] = (byte)(energy >> 16 & 0x1F);
            Registers[0x07] = (byte)DistanceCode(Distance);
            Raise(IntLightning);
        }

        private void Raise(int reason)
        {
            Registers[0x03] = (byte)(Registers[0x03] & 0xF0 | reason | (noisy ? IntNoise : 0));
            if(!Displaying)
            {
                Interrupt.Set(true);
            }
        }

        private void Forget()
        {
            while(strikes.Count > 0 && Now - strikes.Peek() > StatisticsWindow)
            {
                strikes.Dequeue();
            }
        }

        private void CheckNoise()
        {
            var outdoor = Bits(0x00, 1, 5) <= 0x0E;
            var level = Bits(0x01, 4, 3);
            var limit = outdoor ? OutdoorNoise[level] : IndoorNoise[level];
            var now = !PoweredDown && noise > limit;
            if(now && !noisy)
            {
                noisy = true;
                Raise(IntNoise);
            }
            else if(!now && noisy)
            {
                noisy = false;
                Registers[0x03] = (byte)(Registers[0x03] & ~IntNoise);
            }
        }

        private void Calibrated()
        {
            if(Now >= calibrationDone)
            {
                calibrationDone = double.MaxValue;
                Registers[0x3A] = (byte)(PoweredDown ? 0x40 : 0x80);
                Registers[0x3B] = (byte)(PoweredDown ? 0x40 : 0x80);
            }
        }

        private bool Displaying => DisplayedFrequency > 0;

        private void Display()
        {
            var frequency = DisplayedFrequency;
            if(frequency == shown)
            {
                return;
            }
            shown = frequency;
            var g = ++generation;
            if(frequency <= 0)
            {
                Interrupt.Set(false);
                return;
            }
            var half = 0.5 / frequency;
            Action toggle = null;
            var level = false;
            toggle = () =>
            {
                if(g != generation)
                {
                    return;
                }
                level = !level;
                Interrupt.Set(level);
                PartTime.After(machine, half, toggle);
            };
            toggle();
            this.Log(LogLevel.Debug, "IRQ shows {0:0.###} kHz", frequency / 1000);
        }

        private static int DistanceCode(double km)
        {
            if(km > 40)
            {
                return 0x3F;
            }
            var best = Steps[0];
            foreach(var step in Steps)
            {
                if(Math.Abs(step - km) < Math.Abs(best - km))
                {
                    best = step;
                }
            }
            return best;
        }

        private readonly double strikeInterval;
        private readonly Queue<double> strikes = new Queue<double>();
        private double noise, calibrationDone = double.MaxValue, shown;
        private bool noisy, clearing;
        private int generation;

        private const int IntNoise = 0x01, IntDisturber = 0x04, IntLightning = 0x08;
        private const byte DirectCommand = 0x96;
        private const double CalibrationTime = 0.002;                   // TRCOCAL, at most
        private const double StatisticsWindow = 15 * 60;
        private const double TrcoFrequency = 32260, SrcoFrequency = 1125000;

        private static readonly int[] Steps = { 1, 5, 6, 8, 10, 12, 14, 17, 20, 24, 27, 31, 34, 37, 40 };
        private static readonly int[] MinimumStrikes = { 1, 5, 9, 16 };
        private static readonly double[] OutdoorNoise = { 390, 630, 860, 1100, 1140, 1570, 1800, 2000 };
        private static readonly double[] IndoorNoise = { 28, 45, 62, 78, 95, 112, 130, 146 };
        private static readonly byte[] Table =
        {
            0xAD, 0x00, 0x25, 0x03, 0x01, 0x22, 0x83, 0x01, 0x1F, 0x43, 0x02, 0x1B, 0x63, 0x03, 0x18, 0x14, 0x05, 0x14, 0x9D, 0x07,
            0x11, 0x6A, 0x0B, 0x0E, 0x1D, 0x11, 0x0C, 0xAB, 0x19, 0x0A, 0x7F, 0x26, 0x08, 0xBD, 0x39, 0x06, 0x9B, 0x56, 0x05, 0xE7,
            0x81, 0x01,
        };
    }
}
