//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Texas Instruments HDC2010 and HDC2080 humidity (0 to 100 %) and temperature (-40 to 125 °C) sensors, I2C 0x40 (ADDR low)
    /// or 0x41. Same registers in both (data sheets SNAS693D and SNAS678C):
    /// <list type="bullet">
    /// <item>00-01 temperature, 02-03 humidity, low byte first: T = n / 2^16 × 165 - 40 (HDC2010) or - 40.5 (HDC2080, revision C
    /// of its sheet), RH = n / 2^16 × 100.</item>
    /// <item>04 status: DRDY 7, TH 6, TL 5, HH 4, HL 3, all cleared by reading 04; DRDY also by reading the outputs. 05 and 06
    /// the highest temperature and humidity seen. 07 interrupt enables (same bits). 08-09 offsets (only storage).
    /// 0A-0D thresholds (TEMP_THR_H and RH_THR_H reset to FF).</item>
    /// <item>0E: SOFT_RES 7 (clears itself), AMM 6..4 (manual, 1/120, 1/60, 0.1, 0.2, 1, 2, 5 Hz), HEAT_EN 3, DRDY/INT_EN 2,
    /// INT_POL 1 (1 active high), INT_MODE 0 (0 level, latched until 04 is read; 1 comparator).</item>
    /// <item>0F: TRES 7..6 and HRES 5..4 (14, 11, 9 bits), MEAS_CONF 2..1 (00 both, 01 temperature only), MEAS_TRIG 0 (clears
    /// itself when done). FC-FD manufacturer 0x5449 (49 54), FE-FF device 0x07D0 (D0 07).</item>
    /// </list>
    /// Conversion time is the sum of the data sheet's typical times (T 225/350/610 µs, RH 275/400/660 µs for 9/11/14 bits). The
    /// low bits below the resolution read 0 (the sheet does not say what they hold). Offsets, heater and the thresholds'
    /// comparator mode beyond the four flags are not modelled; INT is high-impedance while DRDY/INT_EN is 0 and is shown
    /// as its inactive level.
    /// </summary>
    [Chip("HDC2080", 0x40)]
    [Chip("HDC2010", 0x40, "variant=HDC2010")]
    public class HDC2080 : RegisterChip
    {
        public HDC2080(IMachine machine, string variant = "HDC2080") : base(machine)
        {
            offset = variant == "HDC2010" ? 40 : 40.5;
            Reset();
        }

        [Measures("degC", -40, 125)] public double Temperature { get; set; } = 25;
        [Measures("%", 0, 100)] public double Humidity { get; set; } = 50;

        protected override bool InterruptUsed => Bit(Config, 2);

        protected override void PowerOn()
        {
            Registers[0x0B] = 0xFF;
            Registers[0x0D] = 0xFF;
            Registers[0xFC] = 0x49;
            Registers[0xFD] = 0x54;
            Registers[0xFE] = 0xD0;
            Registers[0xFF] = 0x07;
            ShowPin();
        }

        protected override byte ReadRegister(int register)
        {
            var value = Registers[register];
            if(register == Status)
            {
                Registers[Status] = 0;
                ShowPin();
            }
            else if(register <= 0x03)
            {
                Put(Status, 7, false);
                ShowPin();
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register <= Status || register >= 0xFC)
            {
                return;
            }
            Registers[register] = value;
            if(register == Config)
            {
                if(Bit(Config, 7))
                {
                    Reset();
                    return;
                }
                var rate = new[] { 0, 1 / 120.0, 1 / 60.0, 0.1, 0.2, 1, 2, 5 }[Bits(Config, 4, 3)];
                if(rate > 0)
                {
                    Continuous(1 / rate);
                }
                else if(Period > 0)
                {
                    StopSampling();
                }
                ShowPin();
            }
            else if(register == Measure && Bit(Measure, 0) && Bits(Config, 4, 3) == 0)
            {
                Single(ConversionTime);
            }
        }

        protected override void Sample()
        {
            Put(Measure, 0, false);
            var temperatureBits = new[] { 14, 11, 9, 14 }[Bits(Measure, 6, 2)];
            var t = Unsigned((Temperature + offset) / 165 * 65536, 16) >> 16 - temperatureBits << 16 - temperatureBits;
            Little(0x00, t);
            if(Bits(Measure, 1, 2) == 0)
            {
                var humidityBits = new[] { 14, 11, 9, 14 }[Bits(Measure, 4, 2)];
                var h = Unsigned(Humidity / 100 * 65536, 16) >> 16 - humidityBits << 16 - humidityBits;
                Little(0x02, h);
                Registers[0x06] = (byte)System.Math.Max(Registers[0x06], h >> 8);
            }
            Registers[0x05] = (byte)System.Math.Max(Registers[0x05], t >> 8);
            var status = 0x80;
            status |= Registers[0x01] > Registers[0x0B] ? 0x40 : 0;
            status |= Registers[0x01] < Registers[0x0A] ? 0x20 : 0;
            status |= Registers[0x03] > Registers[0x0D] ? 0x10 : 0;
            status |= Registers[0x03] < Registers[0x0C] ? 0x08 : 0;
            Registers[Status] |= (byte)status;
            ShowPin();
        }

        private void ShowPin()
        {
            var active = Bit(Config, 2) && (Registers[Status] & Registers[0x07] & 0xF8) != 0;
            Interrupt.Set(active == Bit(Config, 1));
        }

        private double ConversionTime
        {
            get
            {
                var time = new[] { 610e-6, 350e-6, 225e-6, 610e-6 }[Bits(Measure, 6, 2)];
                if(Bits(Measure, 1, 2) == 0)
                {
                    time += new[] { 660e-6, 400e-6, 275e-6, 660e-6 }[Bits(Measure, 4, 2)];
                }
                return time;
            }
        }

        private readonly double offset;

        private const int Status = 0x04;
        private const int Config = 0x0E;
        private const int Measure = 0x0F;
    }
}
