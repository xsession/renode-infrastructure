//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Microchip MCP9808 temperature sensor, -40 to 125 °C, I2C 0x18 to 0x1F (A2 A1 A0).
    /// <list type="bullet">
    /// <item>CONFIG 01, limits 02 to 04 (0.25 °C), ambient temperature 05 (13 bits, 1/16 °C, above them the three limit flags),
    /// identity 06 = 0x0054 and 07 = 0x0400, resolution 08 = 3 (one byte).</item>
    /// <item>Measures after power-on every 30, 65, 130 or 250 ms (0.5 to 0.0625 °C); SHDN stops it, the last value stays.</item>
    /// <item><see cref="SensorChip.Interrupt"/> is the Alert pin: comparator or interrupt mode, critical only, polarity.
    /// The hysteresis is for falling temperatures. CRIT and WIN locks hold until a reset.</item>
    /// </list>
    /// </summary>
    [Chip("MCP9808", 0x18)]
    public class MCP9808 : SizedRegisterChip
    {
        public MCP9808(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("degC", -40, 125)] public double Temperature { get; set; } = 25;

        protected override bool InterruptUsed => (Registers[Config] & 0x0008) != 0;

        protected override void PowerOn()
        {
            pending = false;
            Registers[6] = 0x0054;
            Registers[7] = 0x0400;
            Registers[Resolution] = 3;
            Continuous(ConversionTime);
            ShowAlert();
        }

        protected override int Bytes(int register) => register == Resolution ? 1 : 2;

        protected override int Address(byte first) => first & 0x0F;

        protected override void WriteRegister(int register, int value)
        {
            var locks = Registers[Config] & 0x00C0;
            switch(register)
            {
            case Config:
                if((value & 0x0020) != 0)
                {
                    pending = false;
                }
                value &= 0x07CF;
                if(locks != 0)                                          // a lock holds the settings until a reset
                {
                    value = Registers[Config];
                }
                var changed = (Registers[Config] ^ value) & 0x0100;
                Registers[Config] = value;
                if(changed != 0 && (value & 0x0100) != 0)
                {
                    StopSampling();
                }
                else if(changed != 0)
                {
                    Continuous(ConversionTime);
                }
                ShowAlert();
                break;
            case 2:
            case 3:
                Registers[register] = (locks & 0x0040) != 0 ? Registers[register] : value & 0x1FFC;
                break;
            case 4:
                Registers[register] = (locks & 0x0080) != 0 ? Registers[register] : value & 0x1FFC;
                break;
            case Resolution:
                Registers[Resolution] = value & 3;
                if(Period > 0)
                {
                    Continuous(ConversionTime);
                }
                break;
            }
        }

        protected override void Sample()
        {
            var step = 8 >> Registers[Resolution];
            var raw = (int)Math.Floor(Temperature * 16 / step + 0.5) * step;
            raw = Math.Max(-4096, Math.Min(4095, raw));
            var hysteresis = new[] { 0, 24, 48, 96 }[Registers[Config] >> 9 & 3];
            var old = Registers[Ambient];
            var critical = raw >= Limit(4) || (old & 0x8000) != 0 && raw >= Limit(4) - hysteresis;
            var upper = raw > Limit(2) || (old & 0x4000) != 0 && raw > Limit(2) - hysteresis;
            var lower = raw < Limit(3) - hysteresis || (old & 0x2000) != 0 && raw < Limit(3);
            Registers[Ambient] = raw & 0x1FFF | (critical ? 0x8000 : 0) | (upper ? 0x4000 : 0) | (lower ? 0x2000 : 0);
            if(((old ^ Registers[Ambient]) & 0x6000) != 0)
            {
                pending = true;
            }
            ShowAlert();
        }

        private int Limit(int register) => (Registers[register] & 0x1FFF ^ 0x1000) - 0x1000;

        private void ShowAlert()
        {
            var config = Registers[Config];
            var window = (config & 0x0001) != 0 ? pending : (Registers[Ambient] & 0x6000) != 0;
            var active = (config & 0x0008) != 0 && ((Registers[Ambient] & 0x8000) != 0 || (config & 0x0004) == 0 && window);
            Registers[Config] = config & ~0x0010 | (active ? 0x0010 : 0);
            Interrupt.Set(active == ((config & 0x0002) != 0));
        }

        private double ConversionTime => new[] { 0.030, 0.065, 0.130, 0.250 }[Registers[Resolution]];

        private bool pending;

        private const int Config = 1;
        private const int Ambient = 5;
        private const int Resolution = 8;
    }

    /// <summary>
    /// Analog Devices ADT7410 temperature sensor, -55 to 150 °C, I2C 0x48 to 0x4B (A1 A0).
    /// <list type="bullet">
    /// <item>Temperature 00-01 (13 bits of 1/16 °C with the limit flags below them, or 16 bits of 1/128 °C), status 02,
    /// configuration 03, limits 04 to 0A, identity 0B = 0xCB, reset by the command 2F. The pointer only moves on from the
    /// high to the low byte of a register.</item>
    /// <item>Measures after power-on: 6 ms the first time, then 240 ms each; one shot, one per second (60 ms), shutdown.
    /// RDY in the status is low when a new result is there and goes high when it is read.</item>
    /// <item><see cref="SensorChip.Interrupt"/> is INT, <see cref="Critical"/> is CT; interrupt and comparator mode,
    /// polarities and the fault queue.</item>
    /// </list>
    /// The data sheet gives the identity as 0xCX: the revision in the low bits is the ADT7420's. The status after power-on
    /// is 0x00 in one of its tables and has RDY set in another, which is used here.
    /// </summary>
    [Chip("ADT7410", 0x48)]
    public class ADT7410 : RegisterChip
    {
        public ADT7410(IMachine machine) : base(machine)
        {
            Critical = new GPIO();
            Reset();
        }

        [Measures("degC", -55, 150)] public double Temperature { get; set; } = 25;

        public GPIO Critical { get; }

        protected override bool InterruptUsed => true;

        protected override void PowerOn()
        {
            high = low = critical = latched = false;
            faults = 0;
            Registers[Status] = 0x80;
            new byte[] { 0x20, 0x00, 0x05, 0x00, 0x49, 0x80, 0x05, 0xCB }.CopyTo(Registers, 0x04);
            Single(0.006);
            ShowPins();
        }

        protected override int Address(byte first)
        {
            if(first == 0x2F)
            {
                Reset();
            }
            return first;
        }

        protected override int Next(int register) => register < 0x0A && register != Status && (register & 1) == 0 ? register + 1 : register;

        protected override byte ReadRegister(int register)
        {
            var value = Registers[register];
            if(register == 0x00 || register == 0x01)
            {
                Registers[Status] |= 0x80;
            }
            else if(register == Status)
            {
                Registers[Status] &= 0x80;
            }
            latched = false;
            ShowPins();
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register < Config || register > 0x0A)
            {
                return;
            }
            Registers[register] = register == 0x0A ? (byte)(value & 0x0F) : value;
            if(register == Config)
            {
                switch(Mode)
                {
                case 0:
                    Continuous(0.240);
                    break;
                case 1:
                    Registers[Status] |= 0x80;
                    Single(0.240);
                    break;
                case 2:
                    Registers[Status] |= 0x80;
                    Single(0.060);
                    break;
                default:
                    StopSampling();
                    break;
                }
                ShowPins();
            }
        }

        protected override void Sample()
        {
            var raw = (short)Signed(Temperature * 128, 16);
            if(!Bit(Config, 7))
            {
                raw = (short)(Signed(Temperature * 16, 13) << 3);
            }
            var hysteresis = Registers[0x0A] * 128;
            var (wasHigh, wasLow) = (high, low);
            faults = raw > Limit(0x04) || raw < Limit(0x06) || raw > Limit(0x08) ? faults + 1 : 0;
            var enough = faults > Bits(Config, 0, 2);
            high = raw > Limit(0x04) && enough || high && raw >= Limit(0x04) - hysteresis;
            low = raw < Limit(0x06) && enough || low && raw <= Limit(0x06) + hysteresis;
            critical = raw > Limit(0x08) && enough || critical && raw >= Limit(0x08) - hysteresis;
            latched |= high != wasHigh || low != wasLow;
            Registers[Status] = (byte)((critical ? 0x40 : 0) | (high ? 0x20 : 0) | (low ? 0x10 : 0));
            if(!Bit(Config, 7))
            {
                raw |= (short)((critical ? 4 : 0) | (high ? 2 : 0) | (low ? 1 : 0));
            }
            Big(0x00, raw);
            if(Mode == 1)
            {
                Registers[Config] |= 0x60;                              // the part shuts down after one conversion
            }
            else if(Period == 0)
            {
                Continuous(Mode == 2 ? 1 : 0.240);
            }
            ShowPins();
        }

        private void ShowPins()
        {
            Interrupt.Set((Bit(Config, 4) ? high || low : latched) == Bit(Config, 3));
            Critical.Set(critical == Bit(Config, 2));
        }

        private int Limit(int register) => (short)(Registers[register] << 8 | Registers[register + 1]);

        private int Mode => Bits(Config, 5, 2);

        private bool high, low, critical, latched;
        private int faults;

        private const int Status = 0x02;
        private const int Config = 0x03;
    }

    /// <summary>
    /// NXP PCT2075 temperature sensor and thermostat, -55 to 125 °C. Three address pins with three states each give 27 I2C
    /// addresses; breakout boards with open pins have 0x37.
    /// <list type="bullet">
    /// <item>Temperature 00 (11 bits on the left, 0.125 °C), configuration 01 (one byte), limits 02 = 75 °C and 03 = 80 °C
    /// (0.5 °C), idle time 04 (one byte, in 100 ms). There is no identity register.</item>
    /// <item>Measures after power-on: 28 ms, then once per idle time. Shutdown stops it.</item>
    /// <item><see cref="SensorChip.Interrupt"/> is OS: comparator and interrupt mode, polarity, fault queue.</item>
    /// </list>
    /// The idle time after power-on is 0 in one table of the data sheet and 1 in another: both mean 100 ms, 0 is read here.
    /// </summary>
    [Chip("PCT2075", 0x37)]
    public class PCT2075 : SizedRegisterChip
    {
        public PCT2075(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("degC", -55, 125)] public double Temperature { get; set; } = 25;

        protected override bool InterruptUsed => true;

        protected override void PowerOn()
        {
            active = over = false;
            faults = 0;
            Registers[Hysteresis] = 0x4B00;
            Registers[Limit] = 0x5000;
            Single(ConversionTime);
            ShowPin();
        }

        protected override int Bytes(int register) => register == Config || register == Idle ? 1 : 2;

        protected override int Address(byte first) => first & 0x07;

        protected override int ReadRegister(int register)
        {
            if((Registers[Config] & 0x02) != 0)
            {
                active = false;
                ShowPin();
            }
            return Registers[register];
        }

        protected override void WriteRegister(int register, int value)
        {
            switch(register)
            {
            case Config:
                var was = Registers[Config];
                Registers[Config] = value & 0x1F;
                if((value & 0x01) != 0)
                {
                    StopSampling();
                    active = active && (value & 0x02) == 0;
                }
                else if((was & 0x01) != 0)
                {
                    Single(ConversionTime);
                }
                ShowPin();
                break;
            case Hysteresis:
            case Limit:
                Registers[register] = value & 0xFF80;
                break;
            case Idle:
                Registers[Idle] = value & 0x1F;
                if(Period > 0)
                {
                    Continuous(Cycle);
                }
                break;
            }
        }

        protected override void Sample()
        {
            Registers[0] = Signed(Temperature * 8, 11) << 5;
            var raw = (short)Registers[0];
            var crossed = over ? raw < (short)Registers[Hysteresis] : raw > (short)Registers[Limit];
            faults = crossed ? faults + 1 : 0;
            if(faults >= new[] { 1, 2, 4, 6 }[Registers[Config] >> 3 & 3])
            {
                over = !over;
                faults = 0;
                active = over || (Registers[Config] & 0x02) != 0;
            }
            ShowPin();
            if(Period == 0)
            {
                Continuous(Cycle);
            }
        }

        private void ShowPin()
        {
            Interrupt.Set(active == ((Registers[Config] & 0x04) != 0));
        }

        private double Cycle => 0.1 * Math.Max(1, Registers[Idle]);

        private bool active, over;
        private int faults;

        private const int Config = 1;
        private const int Hysteresis = 2;
        private const int Limit = 3;
        private const int Idle = 4;
        private const double ConversionTime = 0.028;
    }

    /// <summary>
    /// Microchip TC74 temperature sensor, -40 to 125 °C in whole degrees. The part's number ends with its I2C address:
    /// TC74A0 is 0x48, TC74A7 0x4F.
    /// <list type="bullet">
    /// <item>TEMP 00 (two's complement, the next lower degree), CONFIG 01 (standby; data ready, which is clear until the first
    /// conversion and in standby). There is no identity register; the other bits of CONFIG read 0.</item>
    /// <item>Measures after power-on, 8 times per second. Standby stops it, the last value stays.</item>
    /// </list>
    /// </summary>
    [Chip("TC74A0", 0x48)]
    public class TC74 : RegisterChip
    {
        public TC74(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("degC", -40, 125)] public double Temperature { get; set; } = 25;

        protected override void PowerOn()
        {
            Continuous(0.125);
        }

        protected override int Next(int register) => register;

        protected override void WriteRegister(int register, byte value)
        {
            if(register != Config)
            {
                return;
            }
            var was = Bit(Config, 7);
            Put(Config, 7, (value & 0x80) != 0);
            if(Bit(Config, 7))
            {
                Put(Config, 6, false);
                StopSampling();
            }
            else if(was)
            {
                Continuous(0.125);
            }
        }

        protected override void Sample()
        {
            Registers[0] = (byte)Signed(Math.Floor(Temperature), 8);
            Put(Config, 6, true);
        }

        private const int Config = 1;
    }

    /// <summary>
    /// Microchip (SMSC) EMC2101 fan controller: its own temperature, 0 to 85 °C in whole degrees, a remote diode in 0.125 °C,
    /// and a fan with a tachometer. I2C 0x4C. Every read and write is one byte: the pointer does not move.
    /// <list type="bullet">
    /// <item>Temperatures 00, 01 and 10; status 02; configuration 03, rate 04 = 16 per second, limits 05, 07, 08, 13, 14 and 19
    /// (the copies at 09 to 0E too); one shot 0F; tachometer 46, 47 with its limit 48, 49; fan 4A = 0x20, 4B = 0x3F, 4C,
    /// 4D = 0x17, 4E = 1, 4F = 4, table 50 to 5F; identity FD = 0x16, FE = 0x5D, FF = 0x01.</item>
    /// <item>Measures after power-on, 24 ms per result. Reading 01 holds 10, reading 46 holds 47.</item>
    /// <item>The tachometer counts 5400000 / rpm when ALT_TCH has made the pin its input; without it, and with a fan that
    /// stands, it reads 0xFFFF.</item>
    /// <item>The fan's setting comes from 4C or, with PROG cleared, from the table and the remote (or the forced)
    /// temperature: <see cref="FanDrive"/> is the result in percent. <see cref="SensorChip.Interrupt"/> is ALERT, low.</item>
    /// </list>
    /// The fan does not follow the drive: <see cref="FanSpeed"/> is set from outside. Spin-up, the PWM signal itself, the filter,
    /// beta and ideality corrections, the fault queue and diode faults are not modelled. The tachometer's value is taken
    /// with the temperatures.
    /// </summary>
    [Chip("EMC2101", 0x4C)]
    public class EMC2101 : RegisterChip
    {
        public EMC2101(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("degC", 0, 85)] public double Temperature { get; set; } = 25;
        [Measures("degC", -64, 127)] public double ExternalTemperature { get; set; } = 25;
        [Measures("rpm", 100, 16000)] public double FanSpeed { get; set; } = 2000;

        /// <summary>What the chip drives the fan with, 0 to 100 %.</summary>
        public double FanDrive => 100.0 * (Bit(FanConfig, 4) ? 63 - Registers[FanSetting] : Registers[FanSetting]) / 63;

        protected override bool InterruptUsed => !Bit(Config, 7) && !Bit(Config, 2);

        protected override void PowerOn()
        {
            Registers[Rate] = 0x08;
            Registers[0x05] = Registers[0x07] = 0x46;
            Registers[0x16] = 0xA4;
            Registers[0x17] = 0x12;
            Registers[0x18] = 0x08;
            Registers[0x19] = 0x55;
            Registers[0x21] = 0x0A;
            Registers[Tach] = Registers[Tach + 1] = Registers[0x48] = Registers[0x49] = 0xFF;
            Registers[FanConfig] = 0x20;
            Registers[0x4B] = 0x3F;
            Registers[0x4D] = 0x17;
            Registers[0x4E] = 0x01;
            Registers[0x4F] = 0x04;
            for(var i = 0; i < 8; i++)
            {
                Registers[Table + 2 * i] = 0x7F;
                Registers[Table + 2 * i + 1] = 0x3F;
            }
            Registers[0xFD] = 0x16;
            Registers[0xFE] = 0x5D;
            Registers[0xFF] = 0x01;
            external = 0;
            tach = 0xFFFF;
            row = -1;
            Single(ConversionTime);
            ShowAlert();
        }

        protected override int Address(byte first)
        {
            switch(first)
            {
            case 0x09:
                return 0x03;
            case 0x0A:
                return 0x04;
            case 0x0B:
                return 0x05;
            case 0x0D:
                return 0x07;
            case 0x0E:
                return 0x08;
            default:
                return first;
            }
        }

        protected override int Next(int register) => register;

        protected override byte ReadRegister(int register)
        {
            switch(register)
            {
            case 0x01:
                Registers[0x10] = (byte)(external << 5);
                return (byte)(external >> 3);
            case Tach:
                Registers[Tach + 1] = (byte)(tach >> 8);
                return (byte)tach;
            case Status:
                var value = Registers[Status];
                if((value & 0x7B) != 0)
                {
                    Put(Config, 7, true);
                }
                Registers[Status] = 0;
                ShowAlert();
                return value;
            default:
                return Registers[register];
            }
        }

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case Config:
                var was = Registers[Config];
                Registers[Config] = value;
                if(((was ^ value) & 0x40) != 0)
                {
                    if(Bit(Config, 6))
                    {
                        StopSampling();
                    }
                    else
                    {
                        Single(ConversionTime);
                    }
                }
                ShowAlert();
                break;
            case Rate:
                Registers[Rate] = (byte)(value & 0x0F);
                if(Period > 0)
                {
                    Continuous(Cycle);
                }
                break;
            case 0x0F:
                if(Bit(Config, 6))
                {
                    Single(ConversionTime);
                }
                break;
            case 0x19:
                Registers[0x19] = Bit(Config, 1) ? value : Registers[0x19];
                break;
            case FanSetting:
                Registers[FanSetting] = Bit(FanConfig, 5) ? (byte)(value & 0x3F) : Registers[FanSetting];
                break;
            case FanConfig:
                Registers[FanConfig] = (byte)(value & 0x7F);
                DriveFan();
                break;
            case 0x05:
            case 0x07:
            case 0x08:
            case 0x0C:
            case 0x11:
            case 0x12:
            case 0x13:
            case 0x14:
            case 0x16:
            case 0x17:
            case 0x18:
            case 0x21:
            case 0x48:
            case 0x49:
            case 0x4B:
            case 0x4D:
            case 0x4E:
            case 0x4F:
            case 0xBF:
                Registers[register] = value;
                break;
            default:
                if(register >= Table && register < Table + 16 && Bit(FanConfig, 5))
                {
                    Registers[register] = (byte)(value & ((register & 1) == 0 ? 0x7F : 0x3F));
                }
                break;
            }
        }

        protected override void Sample()
        {
            Registers[0x00] = (byte)Clamp(Temperature, -64, 127);
            external = Clamp(ExternalTemperature * 8, -64 * 8, 127 * 8 + 6);
            var limit = Registers[0x48] | Registers[0x49] << 8;
            tach = Bit(Config, 2) && FanSpeed > 0 ? Clamp(5400000 / FanSpeed, 1, 0xFFFF) : 0xFFFF;
            var slow = Bit(Config, 2) && tach > limit;
            if(slow && Bits(FanConfig, 0, 2) != 0)
            {
                tach = 0xFFFF;
            }
            Put(Status, 6, (sbyte)Registers[0x00] >= Registers[0x05]);
            Put(Status, 4, external > Registers[0x07] * 8 + (Registers[0x13] >> 5));
            Put(Status, 3, external < (sbyte)Registers[0x08] * 8 + (Registers[0x14] >> 5));
            critical = external >= Registers[0x19] * 8 || critical && external > (Registers[0x19] - Registers[0x21]) * 8;
            Put(Status, 1, critical);
            Put(Status, 0, slow);
            DriveFan();
            ShowAlert();
            if(Period == 0 && !Bit(Config, 6))
            {
                Continuous(Cycle);
            }
        }

        /// <summary>The table: the last row whose temperature is reached, left again only below it by the hysteresis.</summary>
        private void DriveFan()
        {
            if(Bit(FanConfig, 5))
            {
                row = -1;
                return;
            }
            var temperature = Bit(FanConfig, 6) ? (sbyte)Registers[0x0C] * 8 : external;
            while(row < 7 && temperature >= Registers[Table + 2 * (row + 1)] * 8)
            {
                row++;
            }
            while(row >= 0 && temperature < (Registers[Table + 2 * row] - (Registers[0x4F] & 0x1F)) * 8)
            {
                row--;
            }
            Registers[FanSetting] = row < 0 ? (byte)0 : Registers[Table + 2 * row + 1];
        }

        private void ShowAlert()
        {
            Interrupt.Set(Bit(Config, 7) || Bit(Config, 2) || (Registers[Status] & ~Registers[0x16] & 0x5B) == 0);
        }

        private double Cycle => Registers[Rate] > 9 ? 1.0 / 32 : 16.0 / (1 << Registers[Rate]);

        private int external, tach, row;
        private bool critical;

        private const int Status = 0x02;
        private const int Config = 0x03;
        private const int Rate = 0x04;
        private const int Tach = 0x46;
        private const int FanConfig = 0x4A;
        private const int FanSetting = 0x4C;
        private const int Table = 0x50;
        private const double ConversionTime = 0.024;
    }
}
