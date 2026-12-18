//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// The command chips of TE Connectivity's MS5837 and MS5803 pressure sensors, I2C 0x76: MS5837-30BA (0 to 30 bar, 0.1 mbar per digit after compensation) and
    /// MS5837-02BA (300 to 1200 mbar, 0.01 mbar). Data sheets MS5837-30BA rev C and MS5837-02BA rev A8, BlueRobotics library:
    /// <list type="bullet">
    /// <item>1E resets; A0 to AC read PROM words 0..6 high byte first: word 0 holds the CRC-4 in bits 15..12 and the version
    /// (0 for both) in bits 11..5, words 1..6 are C1..C6; 40 to 4A convert the pressure (D1) and 50 to 5A the temperature (D2)
    /// with OSR 256 to 8192 in 0.54 to 16.44 ms (typical); 00 reads the 24-bit result, which is 0 without a finished
    /// conversion and is used up by the read.</item>
    /// <item>The raw values are found by bisection from the data sheets' first- and second-order compensation, in the integer arithmetic a host does: the smallest raw value whose compensated result is the setting rounded to a digit.</item>
    /// </list>
    /// The calibration words are invented near the parts' typical ones (each real part has its own); C1 lies where the
    /// BlueRobotics library tells the two models apart (30BA below 37000, 02BA above). The CRC-4 is the data sheets' algorithm.
    /// </summary>
    public abstract class MS58xx : CommandChip
    {
        protected MS58xx(IMachine machine, string variant) : base(machine, 1)
        {
            Variant = variant;
            switch(variant)
            {
            case "30BA":
                Prom = new[] { 0x0000, 34982, 36352, 20328, 22354, 26646, 26146, 0 };
                break;
            case "02BA":
                Prom = new[] { 0x0000, 46372, 43981, 29059, 27842, 31553, 28165, 0 };
                break;
            case "14BA":
                Prom = new[] { 0x0000, 46372, 43981, 29059, 27842, 31553, 28165, 0x1230 };
                break;
            default:
                throw new Exceptions.ConstructionException($"{variant} is not one of 30BA, 02BA, 14BA");
            }
            AddCrc();
            Reset();
        }

        /// <summary>hPa and °C, from the part's properties.</summary>
        protected abstract double PressureSetting { get; }
        protected abstract double TemperatureSetting { get; }

        protected override void PowerOn()
        {
            result = 0;
        }

        protected virtual int PromWords => 7;
        protected virtual int HighestOsr => 5;

        protected override void Command(int command, byte[] arguments)
        {
            if((command & 0xE0) == 0x40 && (command & 1) == 0 && (command & 0x0F) >> 1 <= HighestOsr)
            {
                Silence();
                result = 0;
                ofTemperature = (command & 0x10) != 0;
                Single(new[] { 0.00054, 0.00106, 0.00208, 0.00413, 0.00822, 0.01644 }[(command & 0x0F) >> 1]);
            }
            else if(command == 0x00)
            {
                if(Converting)
                {
                    this.Log(LogLevel.Warning, "ADC read during a conversion: the real chip spoils the result");
                }
                Answer(0, (byte)(result >> 16), (byte)(result >> 8), (byte)result);
                result = 0;
            }
            else if(command == 0x1E)
            {
                Reset();
            }
            else if(command >= 0xA0 && (command & 1) == 0 && command - 0xA0 >> 1 < PromWords)
            {
                var word = Prom[command - 0xA0 >> 1];
                Answer(0, (byte)(word >> 8), (byte)word);
            }
            else
            {
                Silence();
            }
        }

        protected override void Sample()
        {
            var rawTemperature = Solve(raw => Compensate(0, raw).Temperature, Math.Round(TemperatureSetting * 100));
            result = ofTemperature ? rawTemperature : Solve(raw => Compensate(raw, rawTemperature).Pressure, Math.Round(PressureSetting / PressureStep));
        }

        /// <summary>mbar per digit of the compensated pressure.</summary>
        protected virtual double PressureStep => Variant == "02BA" ? 0.01 : 0.1;

        /// <summary>
        /// The data sheet's compensation in its integer arithmetic (64-bit, division truncating as in C, as the BlueRobotics
        /// MS5837 library computes it): pressure in digits of <see cref="PressureStep"/>, temperature in 0.01 °C.
        /// </summary>
        protected virtual (long Pressure, long Temperature) Compensate(long d1, long d2)
        {
            var c = Prom;
            var dt = d2 - c[5] * 256L;
            var temp = 2000 + dt * c[6] / 8388608;
            long off, sens, ti = 0, offi = 0, sensi = 0;
            if(Variant == "02BA")
            {
                off = c[2] * 131072L + c[4] * dt / 64;
                sens = c[1] * 65536L + c[3] * dt / 128;
                if(temp < 2000)
                {
                    ti = 11 * dt * dt / 34359738368;
                    offi = 31 * (temp - 2000) * (temp - 2000) / 8;
                    sensi = 63 * (temp - 2000) * (temp - 2000) / 32;
                }
                return ((d1 * (sens - sensi) / 2097152 - (off - offi)) / 32768, temp - ti);
            }
            off = c[2] * 65536L + c[4] * dt / 128;
            sens = c[1] * 32768L + c[3] * dt / 256;
            if(temp < 2000)
            {
                ti = 3 * dt * dt / 8589934592;
                offi = 3 * (temp - 2000) * (temp - 2000) / 2;
                sensi = 5 * (temp - 2000) * (temp - 2000) / 8;
                if(temp < -1500)
                {
                    offi += 7 * (temp + 1500) * (temp + 1500);
                    sensi += 4 * (temp + 1500) * (temp + 1500);
                }
            }
            else
            {
                ti = 2 * dt * dt / 137438953472;
                offi = (temp - 2000) * (temp - 2000) / 16;
            }
            return ((d1 * (sens - sensi) / 2097152 - (off - offi)) / 8192, temp - ti);
        }

        /// <summary>MS5837: CRC-4 over words 0..6 and a zero word, in bits 15..12 of word 0.</summary>
        protected virtual void AddCrc()
        {
            Prom[0] = Prom[0] & 0x0FFF | Crc4(Prom, 0, 0x0FFF) << 12;
        }

        protected static int Crc4(int[] prom, int word, int keep)
        {
            var copy = (int[])prom.Clone();
            copy[word] &= keep;
            var remainder = 0;
            for(var i = 0; i < 16; i++)
            {
                remainder ^= (i % 2 == 0 ? copy[i / 2] >> 8 : copy[i / 2]) & 0xFF;
                for(var bit = 0; bit < 8; bit++)
                {
                    remainder = (remainder & 0x8000) != 0 ? remainder << 1 ^ 0x3000 : remainder << 1;
                }
                remainder &= 0xFFFF;
            }
            return remainder >> 12 & 0xF;
        }

        private static int Solve(Func<int, long> rising, double wanted)
        {
            var (low, high) = (1, 0xFFFFFF);
            while(low < high)
            {
                var middle = low + high >> 1;
                (low, high) = rising(middle) < wanted ? (middle + 1, high) : (low, middle);
            }
            return low;
        }

        protected readonly int[] Prom;
        protected readonly string Variant;
        private int result;
        private bool ofTemperature;
    }

    /// <summary>MS5837-30BA, 0 to 30 bar (0.1 mbar per digit), -20 to 85 °C: see <see cref="MS58xx"/>.</summary>
    [Chip("MS5837_30BA", 0x76)]
    public class MS5837 : MS58xx
    {
        public MS5837(IMachine machine) : base(machine, "30BA")
        {
        }

        [Measures("hPa", 0, 30000)] public double Pressure { get; set; } = 1013.25;
        [Measures("degC", -20, 85)] public double Temperature { get; set; } = 25;

        protected override double PressureSetting => Pressure;
        protected override double TemperatureSetting => Temperature;
    }

    /// <summary>MS5837-02BA, 300 to 1200 mbar (0.01 mbar per digit), -20 to 85 °C: see <see cref="MS58xx"/>.</summary>
    [Chip("MS5837_02BA", 0x76)]
    public class MS5837_02BA : MS58xx
    {
        public MS5837_02BA(IMachine machine) : base(machine, "02BA")
        {
        }

        [Measures("hPa", 300, 1200)] public double Pressure { get; set; } = 1013.25;
        [Measures("degC", -20, 85)] public double Temperature { get; set; } = 25;

        protected override double PressureSetting => Pressure;
        protected override double TemperatureSetting => Temperature;
    }
}
