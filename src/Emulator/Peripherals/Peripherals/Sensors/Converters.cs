//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// TI ADS1115 (16 bits) and ADS1015 (12 bits) converters with four inputs (I2C 0x48).
    /// <list type="bullet">
    /// <item>01 configuration (8583 after power-up): bit 15 starts one conversion and is 0 while one runs, 14 to 12 the inputs, 11 to 9
    /// the range, bit 8 one or continuous, 7 to 5 the rate, 4 to 0 the comparator. 00 the result, 02 and 03 the thresholds.</item>
    /// <item>A continuous series finishes its conversion before it takes a new configuration.</item>
    /// <item>ALERT (Interrupt): comparator with hysteresis or window, latched or not, after 1, 2 or 4 conversions, either polarity; or the
    /// end of a conversion when the thresholds' top bits are 1 (high) and 0 (low).</item>
    /// </list>
    /// The inputs are in volts against ground. Not modelled: the limit at the supply, the general call reset, the SMBus alert answer.
    /// </summary>
    [Chip("ADS1115", 0x48)]
    [Chip("ADS1015", 0x48, "variant=ADS1015")]
    public class ADS1115 : WordChip
    {
        public ADS1115(IMachine machine, string variant = "ADS1115") : base(machine)
        {
            if(variant != "ADS1115" && variant != "ADS1015")
            {
                throw new Antmicro.Renode.Exceptions.ConstructionException($"No such variant: {variant}");
            }
            twelve = variant == "ADS1015";
            Reset();
        }

        [Measures("V", 0, 3.3)] public double AIN0 { get; set; } = 1;
        [Measures("V", 0, 3.3)] public double AIN1 { get; set; } = 0;
        [Measures("V", 0, 3.3)] public double AIN2 { get; set; } = 0;
        [Measures("V", 0, 3.3)] public double AIN3 { get; set; } = 0;

        protected override bool InterruptUsed => (Registers[1] & 3) != 3;

        protected override void PowerOn()
        {
            Registers[0] = 0;
            Registers[1] = 0x8583;
            Registers[2] = 0x8000;
            Registers[3] = 0x7FFF;
            running = 0x8583;
            beyond = 0;
            alert = false;
            SetPin(false);
        }

        protected override int Address(byte first) => first & 3;

        protected override void Sample()
        {
            double positive, negative;
            switch(running >> 12 & 7)
            {
            case 0: positive = AIN0; negative = AIN1; break;
            case 1: positive = AIN0; negative = AIN3; break;
            case 2: positive = AIN1; negative = AIN3; break;
            case 3: positive = AIN2; negative = AIN3; break;
            case 4: positive = AIN0; negative = 0; break;
            case 5: positive = AIN1; negative = 0; break;
            case 6: positive = AIN2; negative = 0; break;
            default: positive = AIN3; negative = 0; break;
            }
            var share = (positive - negative) / Ranges[running >> 9 & 7];
            Registers[0] = twelve ? Signed(share * 2048, 12) << 4 : Signed(share * 32768, 16);
            Compare();
            if((running & 0x100) == 0)
            {
                var before = Time;
                running = Registers[1];
                if((running & 0x100) != 0)
                {
                    StopSampling();
                }
                else if(Time != before)
                {
                    Continuous(Time);
                }
            }
        }

        private void Compare()
        {
            if((Registers[1] & 3) == 3)
            {
                beyond = 0;
                alert = false;
                SetPin(false);
                return;
            }
            if(ReadyPin)
            {
                SetPin(true);
                if((running & 0x100) == 0)
                {
                    SetPin(false);                                      // 8 us on the real chip
                }
                return;
            }
            int value = (short)Registers[0], low = (short)Registers[2], high = (short)Registers[3];
            var window = (Registers[1] & 0x10) != 0;
            beyond = value > high || window && value < low ? Math.Min(beyond + 1, 4) : 0;
            if(beyond >= 1 << (Registers[1] & 3))
            {
                alert = true;
            }
            else if((Registers[1] & 4) == 0 && (window ? beyond == 0 : value < low))
            {
                alert = false;
            }
            SetPin(alert);
        }

        protected override int ReadRegister(int register)
        {
            if(register == 1)
            {
                return Registers[1] & 0x7FFF | (Converting ? 0 : 0x8000);
            }
            if(register == 0 && alert && (Registers[1] & 4) != 0)
            {
                alert = false;
                SetPin(false);
            }
            return Registers[register];
        }

        protected override void WriteRegister(int register, int value)
        {
            if(register == 0)
            {
                return;
            }
            Registers[register] = twelve && register > 1 ? value & 0xFFF0 | (register == 3 ? 0x0F : 0) : value;
            if(register != 1)
            {
                return;
            }
            if((value & 3) == 3)
            {
                beyond = 0;
                alert = false;
            }
            if(Converting)
            {
                if((running & 0x100) == 0 && (value & 0x8100) == 0x8100)
                {
                    Begin();                                            // out of the series: the new one counts
                }
            }
            else if((value & 0x100) == 0 || (value & 0x8000) != 0)
            {
                Begin();
            }
            SetPin(alert);
        }

        private void Begin()
        {
            running = Registers[1];
            if((running & 0x100) != 0)
            {
                Single(Time);
            }
            else
            {
                Continuous(Time);
            }
        }

        private void SetPin(bool active)
        {
            var low = (Registers[1] & 8) == 0 || (Registers[1] & 3) == 3;
            Interrupt.Set(active != low);
        }

        private bool ReadyPin => (Registers[3] & 0x8000) != 0 && (Registers[2] & 0x8000) == 0;

        private double Time => 1.0 / (twelve ? Rates12 : Rates16)[running >> 5 & 7];

        private readonly bool twelve;
        private int running, beyond;
        private bool alert;

        private static readonly double[] Ranges = { 6.144, 4.096, 2.048, 1.024, 0.512, 0.256, 0.256, 0.256 };
        private static readonly double[] Rates16 = { 8, 16, 32, 64, 128, 250, 475, 860 };
        private static readonly double[] Rates12 = { 128, 250, 490, 920, 1600, 2400, 3300, 3300 };
    }

    /// <summary>
    /// Nuvoton NAU7802 24-bit converter for load cells (I2C 0x2A).
    /// <list type="bullet">
    /// <item>00: bit 0 resets, bits 1 and 2 switch the digital and the analog half on, bit 3 tells that it is up, bit 4 starts the conversions,
    /// bit 5 tells a new result until it is read, bit 7 takes the supply of the bridge from the chip's regulator (01 bits 5 to 3).</item>
    /// <item>01 bits 2 to 0: gain 1 to 128. 02: rate (10, 20, 40, 80, 320 in a second), input 2 with bit 7, calibration with bit 2, which
    /// clears when it is done. 12 to 14: the result, high byte first.</item>
    /// <item>1F has F in its low half. DRDY (Interrupt) follows bit 5 of 00, or its opposite with bit 7 of 01.</item>
    /// </list>
    /// <see cref="Voltage"/> and <see cref="Voltage2"/> are between the two wires of an input, in mV; full scale is the reference divided by
    /// the gain, the reference being the bridge's supply (<see cref="Supply"/> without the regulator). Not modelled: what the calibration
    /// registers change, the thermometer, the settling after a change of input.
    /// </summary>
    [Chip("NAU7802", 0x2A)]
    public class NAU7802 : RegisterChip
    {
        public NAU7802(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("mV", -11, 11)] public double Voltage { get; set; } = 5;
        public double Voltage2 { get; set; } = 0;
        public double Supply { get; set; } = 3.3;

        protected override bool InterruptUsed => true;

        protected override void PowerOn()
        {
            Array.Clear(Registers, 0, Registers.Length);
            Registers[0x07] = 0x80;
            Registers[0x0E] = 0x80;
            Registers[0x1F] = 0x0F;
            upAt = calibratedAt = double.MaxValue;
            SetPin();
        }

        protected override void Sample()
        {
            var reference = Bit(0x00, 7) ? 4.5 - 0.3 * Bits(0x01, 3, 3) : Supply;
            var volts = (Bit(0x02, 7) ? Voltage2 : Voltage) / 1000;
            Big(0x12, Signed(volts / reference * (1 << Bits(0x01, 0, 3)) * 8388608, 24), 3);
            Put(0x00, 5, true);
            SetPin();
        }

        protected override byte ReadRegister(int register)
        {
            var now = Now;
            if(register == 0x00)
            {
                Put(0x00, 3, now >= upAt);
            }
            else if(register == 0x02 && now >= calibratedAt)
            {
                calibratedAt = double.MaxValue;
                Put(0x02, 2, false);
            }
            else if(register >= 0x12 && register <= 0x14)
            {
                Put(0x00, 5, false);
                SetPin();
            }
            return Registers[register];
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register >= 0x12 && register <= 0x14 || register == 0x1F)
            {
                return;
            }
            switch(register)
            {
            case 0x00:
                if((value & 1) != 0)
                {
                    StopSampling();
                    PowerOn();
                    Registers[0x00] = 1;
                    return;
                }
                if((value & 2) == 0)
                {
                    upAt = double.MaxValue;
                }
                else if(upAt == double.MaxValue)
                {
                    upAt = Now + 0.0002;
                }
                Registers[0x00] = (byte)(value & 0xD6 | Registers[0x00] & 0x28);
                Run();
                break;
            case 0x02:
                var rate = Registers[0x02] & 0x70;
                Registers[0x02] = (byte)(value & 0xF7);
                if((value & 4) != 0)
                {
                    calibratedAt = Now + 4 * Time;
                }
                if((value & 0x70) != rate && Converting)
                {
                    Continuous(Time);
                }
                break;
            default:
                Registers[register] = value;
                SetPin();
                break;
            }
        }

        private void Run()
        {
            var run = (Registers[0x00] & 0x16) == 0x16;
            if(run && !Converting)
            {
                Continuous(Time);
            }
            else if(!run)
            {
                StopSampling();
            }
        }

        private void SetPin()
        {
            Interrupt.Set(Bit(0x00, 5) != Bit(0x01, 7));
        }

        private double Time => 1.0 / new[] { 10, 20, 40, 80, 80, 80, 80, 320 }[Bits(0x02, 4, 3)];

        private double upAt, calibratedAt;
    }

    /// <summary>
    /// Analog Devices (Linear) LTC2471 and LTC2473 16-bit converters with their own 1.25 V reference (I2C 0x14, 0x54 with A0 high).
    /// <list type="bullet">
    /// <item>No registers: a read gives the last result, high byte first, and starts the next conversion. The LTC2471 measures 0 to 1.25 V,
    /// the LTC2473 the difference of its inputs, -1.25 V being 0000.</item>
    /// <item>The one byte to write has 10 in bits 7 and 6, then 1 for 833 instead of 208 conversions a second and 1 for sleep.</item>
    /// </list>
    /// During a conversion the real chip does not answer its address; here it reads FF FF. The place of the two settings in their byte and
    /// what the chip has after power-up are taken from drivers, not from its data sheet. Not modelled: the reference switched off in sleep.
    /// </summary>
    [Chip("LTC2471", 0x14)]
    [Chip("LTC2473", 0x14, "variant=LTC2473")]
    public class LTC2471 : SensorChip
    {
        public LTC2471(IMachine machine, string variant = "LTC2471") : base(machine)
        {
            if(variant != "LTC2471" && variant != "LTC2473")
            {
                throw new Antmicro.Renode.Exceptions.ConstructionException($"No such variant: {variant}");
            }
            difference = variant == "LTC2473";
            Reset();
        }

        [Measures("V", 0, 1.25)] public double Voltage { get; set; } = 0.5;

        public override void Write(byte[] data)
        {
            Update();
            foreach(var value in data)
            {
                if((value & 0xC0) == 0x80)
                {
                    settings = value;
                    restart = true;
                }
            }
        }

        public override byte[] Read(int count = 1)
        {
            Update();
            var answer = new byte[count];
            for(var i = 0; i < count; i++)
            {
                answer[i] = Converting ? (byte)0xFF : (byte)(position < 2 ? result >> 8 - 8 * position : 0xFF);
                position++;
            }
            restart = !Converting;
            return answer;
        }

        public override void FinishTransmission()
        {
            position = 0;
            if(restart)
            {
                restart = false;
                if((settings & 0x10) == 0)
                {
                    Begin();
                }
            }
        }

        protected override void PowerOn()
        {
            settings = 0x80;
            result = 0;
            position = 0;
            restart = false;
            Begin();
        }

        protected override void Sample()
        {
            result = difference ? Unsigned((Voltage + 1.25) / 2.5 * 65536, 16) : Unsigned(Voltage / 1.25 * 65536, 16);
        }

        private void Begin()
        {
            Single((settings & 0x20) != 0 ? 0.0012 : 0.0048);
        }

        private readonly bool difference;
        private byte settings;
        private int result, position;
        private bool restart;
    }
}
