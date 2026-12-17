//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// TI TMP117 and TMP119 temperature sensors, -55 to 150 °C, 0.0078125 °C per bit, I2C 0x48 to 0x4B (ADD0).
    /// <list type="bullet">
    /// <item>TEMP 00 (0x8000 until the first conversion), CONFIG 01 = 0x0220, limits 02 and 03, offset 07 (added),
    /// DEVICE_ID 0F: 0x0117, or 0x2117 for the TMP119.</item>
    /// <item>Measures after power-on: 8 averages of 15.5 ms every second. Modes continuous, shutdown, one shot; AVG and CONV
    /// give the cycle. Data_Ready clears by reading TEMP or CONFIG. Soft_Reset works.</item>
    /// <item><see cref="SensorChip.Interrupt"/> is ALERT: alert or therm mode, or data ready, with POL.</item>
    /// </list>
    /// The unlock register and the EEPROM words are only storage: nothing survives a reset. The EEPROM words of a new part
    /// hold an identity of its own, here 0.
    /// </summary>
    [Chip("TMP117", 0x48)]
    [Chip("TMP119", 0x48, "variant=TMP119")]
    public class TMP117 : WordChip
    {
        public TMP117(IMachine machine, string variant = "TMP117") : base(machine)
        {
            identity = variant == "TMP119" ? 0x2117 : 0x0117;
            Reset();
        }

        [Measures("degC", -55, 150)] public double Temperature { get; set; } = 25;

        protected override bool InterruptUsed => true;

        protected override void PowerOn()
        {
            Registers[Result] = 0x8000;
            Registers[Config] = 0x0220;
            Registers[HighLimit] = 0x6000;
            Registers[LowLimit] = 0x8000;
            Registers[Identity] = identity;
            Start();
            ShowAlert();
        }

        protected override int ReadRegister(int register)
        {
            var value = Registers[register];
            if(register == Result || register == Config)
            {
                Registers[Config] &= ~Ready;
            }
            if(register == Config && (value & Therm) == 0)
            {
                Registers[Config] &= ~(High | Low);
            }
            ShowAlert();
            return value;
        }

        protected override void WriteRegister(int register, int value)
        {
            switch(register)
            {
            case Config:
                if((value & 0x0002) != 0)
                {
                    Reset();
                    return;
                }
                Registers[Config] = Registers[Config] & (High | Low) | value & ((value & 0x0C00) == 0x0800 ? 0x03FC : 0x0FFC);
                Start();
                ShowAlert();
                break;
            case Unlock:
                Registers[Unlock] = value & 0x8000;
                break;
            case HighLimit:
            case LowLimit:
            case Offset:
            case 5:
            case 6:
            case 8:
                Registers[register] = value;
                break;
            }
        }

        protected override void Sample()
        {
            var raw = Signed(Signed16(Signed(Temperature * 128, 16)) + Signed16(Registers[Offset]), 16);
            Registers[Result] = raw;
            Registers[Config] |= Ready;
            if(Mode == 3)
            {
                Registers[Config] = Registers[Config] & ~0x0C00 | 0x0400;
            }
            var (high, low) = (Signed16(raw) > Signed16(Registers[HighLimit]), Signed16(raw) < Signed16(Registers[LowLimit]));
            if((Registers[Config] & Therm) == 0)
            {
                Registers[Config] |= (high ? High : 0) | (low ? Low : 0);
            }
            else if(high || low)
            {
                Registers[Config] = Registers[Config] & ~(High | Low) | (high ? High : 0);
            }
            ShowAlert();
            if(Period == 0 && Mode != 1)
            {
                Continuous(cycle);
            }
        }

        private void Start()
        {
            var active = 0.0155 * new[] { 1, 8, 32, 64 }[Registers[Config] >> 5 & 3];
            cycle = Math.Max(active, new[] { 0.0155, 0.125, 0.25, 0.5, 1, 4, 8, 16 }[Registers[Config] >> 7 & 7]);
            if(Mode == 1)
            {
                StopSampling();
            }
            else
            {
                Single(active);
            }
        }

        private void ShowAlert()
        {
            var active = (Registers[Config] & ((Registers[Config] & 0x0004) != 0 ? Ready : High | Low)) != 0;
            Interrupt.Set(active == ((Registers[Config] & 0x0008) != 0));
        }

        private int Mode => Registers[Config] >> 10 & 3;

        private static int Signed16(int value) => (short)value;

        private readonly int identity;
        private double cycle;

        private const int Result = 0x00;
        private const int Config = 0x01;
        private const int HighLimit = 0x02;
        private const int LowLimit = 0x03;
        private const int Unlock = 0x04;
        private const int Offset = 0x07;
        private const int Identity = 0x0F;
        private const int High = 0x8000;
        private const int Low = 0x4000;
        private const int Ready = 0x2000;
        private const int Therm = 0x0010;
    }

    /// <summary>
    /// The thermopile of the TMP006 and TMP007: the voltage an object of one temperature makes on a die of another, by the
    /// formula of TI's user guide with its typical constants and the sensitivity S0 = 6.4e-14 V/K^4.
    /// </summary>
    internal static class Thermopile
    {
        public static double Voltage(double objectTemperature, double dieTemperature)
        {
            var (hot, die) = (objectTemperature + 273.15, dieTemperature + 273.15);
            var d = die - 298.15;
            var sensitivity = 6.4e-14 * (1 + 1.75e-3 * d - 1.678e-5 * d * d);
            var offset = -2.94e-5 - 5.7e-7 * d + 4.63e-9 * d * d;
            var seebeck = sensitivity * (Math.Pow(hot, 4) - Math.Pow(die, 4));
            return offset + (Math.Sqrt(Math.Max(0, 1 + 4 * 13.4 * seebeck)) - 1) / (2 * 13.4);
        }

        public const double Step = 156.25e-9;
    }

    /// <summary>
    /// TI TMP006 infrared thermopile sensor, I2C 0x40 to 0x47 (ADR1, ADR0): the voltage of the thermopile and the die's
    /// temperature, -40 to 125 °C; the firmware calculates the temperature of the object it looks at.
    /// <list type="bullet">
    /// <item>Voltage 00 (156.25 nV per bit), die temperature 01 (14 bits on the left, 1/32 °C), configuration 02 = 0x7400:
    /// RST, MOD (111 measures, 000 is off), CR (4, 2, 1, 0.5, 0.25 results per second), EN, DRDY; identity FE = 0x5449,
    /// FF = 0x0067.</item>
    /// <item>Measures after power-on, one result per second. DRDY clears when a result is read or the configuration is
    /// written. With EN <see cref="SensorChip.Interrupt"/> is the DRDY pin, low when a result is there.</item>
    /// </list>
    /// The field of view, emissivity and the transient error of a warming die are not modelled. S0 is calibrated per design;
    /// here it is 6.4e-14, the value Arduino libraries use.
    /// </summary>
    [Chip("TMP006", 0x40)]
    public class TMP006 : WordChip
    {
        public TMP006(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("degC", -40, 125)] public double Temperature { get; set; } = 25;
        [Measures("degC", -40, 125)] public double ObjectTemperature { get; set; } = 25;

        protected override bool InterruptUsed => (Registers[Config] & 0x0100) != 0;

        protected override void PowerOn()
        {
            Registers[Config] = 0x7400;
            Registers[0xFE] = 0x5449;
            Registers[0xFF] = 0x0067;
            Start();
        }

        protected override int ReadRegister(int register)
        {
            var value = Registers[register];
            if(register == 0x00 || register == 0x01)
            {
                Registers[Config] &= ~Ready;
                ShowReady();
            }
            return value;
        }

        protected override void WriteRegister(int register, int value)
        {
            if(register != Config)
            {
                return;
            }
            if((value & 0x8000) != 0)
            {
                Reset();
                return;
            }
            Registers[Config] = value & 0x7F00;
            Start();
        }

        protected override void Sample()
        {
            var die = Signed(Temperature * 32, 14);
            Registers[0x01] = die << 2;
            Registers[0x00] = Signed(Thermopile.Voltage(ObjectTemperature, ((short)(die << 2) >> 2) / 32.0) / Thermopile.Step, 16);
            Registers[Config] |= Ready;
            ShowReady();
        }

        private void Start()
        {
            if((Registers[Config] & 0x7000) == 0x7000)
            {
                Continuous(new[] { 0.25, 0.5, 1, 2, 4, 4, 4, 4 }[Registers[Config] >> 9 & 7]);
            }
            else
            {
                StopSampling();
            }
            ShowReady();
        }

        private void ShowReady()
        {
            Interrupt.Set((Registers[Config] & (Ready | 0x0100)) != (Ready | 0x0100));
        }

        private const int Config = 0x02;
        private const int Ready = 0x0080;
    }

    /// <summary>
    /// TI TMP007 infrared thermopile sensor, I2C 0x40 to 0x47: as the TMP006, and it calculates the object's temperature.
    /// <list type="bullet">
    /// <item>Voltage 00 (156.25 nV per bit), die 01 and object 03 (14 bits on the left, 1/32 °C), configuration 02 = 0x1440,
    /// status 04, mask 05, limits 06 to 09 (0.5 °C), coefficients 0A to 12, identity 1E = 0x5449 and 1F = 0x0078.</item>
    /// <item>Measures after power-on, 4 averages in 1.01 s; CR gives the other rates. CRTF clears by reading the status or a
    /// result, or writing the configuration.</item>
    /// <item>The limit flags latch in INT mode until the status is read, or follow the limits in COMP mode;
    /// <see cref="SensorChip.Interrupt"/> is ALERT, low when ALRTF and its enable are set.</item>
    /// </list>
    /// The coefficients are only storage: the object's register has the temperature that was set, and the voltage is the one a
    /// TMP006 would give. The internal memory (2A) and the transient correction are not modelled. The data sheet's reset
    /// value of the configuration is printed as 0x1140, its text says 4 averages and Linux has 0x1440, which is used here.
    /// </summary>
    [Chip("TMP007", 0x40)]
    public class TMP007 : WordChip
    {
        public TMP007(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("degC", -40, 125)] public double Temperature { get; set; } = 25;
        [Measures("degC", -40, 125)] public double ObjectTemperature { get; set; } = 25;

        protected override bool InterruptUsed => (Registers[Mask] & 0x8000) != 0;

        protected override void PowerOn()
        {
            var values = new[] { 0x7FC0, 0x8000, 0x7FC0, 0x8000, 0x260E, 0x0106, 0xFF9B, 0xFF3A, 0xFF71, 0x0553, 0x0000, 0x0034, 0x0000 };
            Array.Copy(values, 0, Registers, 0x06, values.Length);
            Registers[Config] = 0x1440;
            Registers[0x1E] = 0x5449;
            Registers[0x1F] = 0x0078;
            Registers[0x2A] = 0x0E00;
            Start();
        }

        protected override int ReadRegister(int register)
        {
            var value = Registers[register];
            if(register == 0x00 || register == 0x01 || register == 0x03 || register == Status)
            {
                Registers[Status] &= ~Ready;
            }
            if(register == Status && !Comparator)
            {
                Registers[Status] = 0;
            }
            ShowAlert();
            return value;
        }

        protected override void WriteRegister(int register, int value)
        {
            switch(register)
            {
            case Config:
                if((value & 0x8000) != 0)
                {
                    Reset();
                    return;
                }
                Registers[Config] = value & 0x1F60;
                Registers[Mask] = Registers[Mask] & 0x7FFF | (value & 0x0100) << 7;
                Registers[Status] &= ~Ready;
                Start();
                break;
            case Mask:
                Registers[Mask] = value & 0xFF00;
                Registers[Config] = Registers[Config] & ~0x0100 | value >> 7 & 0x0100;
                break;
            case 0x06:
            case 0x07:
            case 0x08:
            case 0x09:
                Registers[register] = value & 0xFFC0;
                break;
            default:
                if(register >= 0x0A && register <= 0x12)
                {
                    Registers[register] = value;
                }
                break;
            }
            ShowAlert();
        }

        protected override void Sample()
        {
            Registers[0x01] = Signed(Temperature * 32, 14) << 2;
            Registers[0x03] = Signed(ObjectTemperature * 32, 14) << 2;
            Registers[0x00] = Signed(Thermopile.Voltage(ObjectTemperature, Temperature) / Thermopile.Step, 16);
            var status = Registers[Status] | Ready;
            Limit(ref status, 0x2000, 0x1000, Registers[0x03], Registers[0x06], Registers[0x07]);
            Limit(ref status, 0x0800, 0x0400, Registers[0x01], Registers[0x08], Registers[0x09]);
            Registers[Status] = status;
            ShowAlert();
            if(Period == 0)
            {
                Continuous(cycle);
            }
        }

        private void Limit(ref int status, int highFlag, int lowFlag, int value, int high, int low)
        {
            if((short)value > (short)high)
            {
                status |= highFlag;
            }
            if((short)value < (short)low)
            {
                status = Comparator ? status & ~highFlag : status | lowFlag;
            }
        }

        private void Start()
        {
            var rate = Registers[Config] >> 9 & 7;
            cycle = new[] { 0.26, 0.51, 1.01, 2.01, 4.01, 1, 4, 4 }[rate];
            if((Registers[Config] & 0x1000) != 0)
            {
                Single(new[] { 0.26, 0.51, 1.01, 2.01, 4.01, 0.26, 0.51, 1.01 }[rate]);
            }
            else
            {
                StopSampling();
            }
            ShowAlert();
        }

        private void ShowAlert()
        {
            if((Registers[Status] & Registers[Mask] & 0x7F00) != 0)
            {
                Registers[Status] |= 0x8000;
                Registers[Config] |= 0x0080;
            }
            else if(Comparator || Registers[Status] == 0)
            {
                Registers[Status] &= 0x7FFF;
                Registers[Config] &= ~0x0080;
            }
            Interrupt.Set((Registers[Status] & Registers[Mask] & 0x8000) == 0);
        }

        private bool Comparator => (Registers[Config] & 0x0020) != 0;

        private double cycle;

        private const int Config = 0x02;
        private const int Status = 0x04;
        private const int Mask = 0x05;
        private const int Ready = 0x4000;
    }

    /// <summary>
    /// TI LM73 temperature sensor, -40 to 150 °C. I2C 0x48 (ADDR open), 0x49 (low), 0x4A (high) for the LM73-0; the LM73-1
    /// has 0x4C, 0x4D, 0x4E.
    /// <list type="bullet">
    /// <item>Temperature 00 (128 per °C, 11 to 14 bits on the left), configuration 01 = 0x40, limits 02 and 03 (0.25 °C),
    /// control and status 04 = 0x08, identity 07 = 0x0190. A pointer to another register is not accepted: the old one stays.</item>
    /// <item>Measures after power-on every 10.1 ms (11 bits) to 80.8 ms (14 bits). In shutdown one-shot works and sets DAV.</item>
    /// <item><see cref="SensorChip.Interrupt"/> is ALERT: active above THIGH, until the temperature is below TLOW or the alert
    /// is reset.</item>
    /// </list>
    /// </summary>
    [Chip("LM73", 0x48)]
    public class LM73 : SizedRegisterChip
    {
        public LM73(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("degC", -40, 150)] public double Temperature { get; set; } = 25;

        protected override bool InterruptUsed => (Registers[Config] & 0x20) == 0;

        protected override void PowerOn()
        {
            alert = measured = false;
            Registers[Result] = 0x7FFC;
            Registers[Config] = 0x40;
            Registers[HighLimit] = 0x7FE0;
            Registers[LowLimit] = 0x8000;
            Registers[Identity] = 0x0190;
            Continuous(ConversionTime);
            ShowAlert();
        }

        protected override int Bytes(int register) => register == Config || register == Status ? 1 : 2;

        protected override int Address(byte first) => first <= Status || first == Identity ? first : -1;

        protected override int ReadRegister(int register)
        {
            var value = Registers[register];
            if(register == Status)
            {
                value |= (Interrupt.IsSet ? 0x08 : 0) | (Converting && Period > 0 && measured ? 0x01 : 0);
                Registers[Status] &= 0xE1;                              // the limit flags come back while they are true
            }
            else if(register == Result && Period == 0)
            {
                Registers[Status] &= ~0x01;
            }
            return value;
        }

        protected override void WriteRegister(int register, int value)
        {
            switch(register)
            {
            case Config:
                var was = Registers[Config];
                Registers[Config] = value & 0xF0;
                if((value & 0x08) != 0)
                {
                    alert = false;
                }
                if((value & 0x80) == 0)
                {
                    if((was & 0x80) != 0)
                    {
                        Continuous(ConversionTime);
                    }
                }
                else if((value & 0x04) != 0)
                {
                    Registers[Result] = 0x8000;
                    Registers[Status] &= ~0x01;
                    Single(ConversionTime);
                }
                else if((was & 0x80) == 0)
                {
                    StopSampling();
                }
                ShowAlert();
                break;
            case HighLimit:
            case LowLimit:
                Registers[register] = value & 0xFFE0;
                break;
            case Status:
                Registers[Status] = Registers[Status] & 0x07 | value & 0xE0;
                if(Period > 0)
                {
                    Continuous(ConversionTime);
                }
                break;
            }
        }

        protected override void Sample()
        {
            var bits = 11 + (Registers[Status] >> 5 & 3);
            Registers[Result] = Signed(Temperature * (1 << bits - 9), bits) << 16 - bits;
            measured = true;
            if(Period == 0)
            {
                Registers[Status] |= 0x01;
            }
            if((short)Registers[Result] > (short)Registers[HighLimit])
            {
                alert = true;
                Registers[Status] |= 0x04;
            }
            if((short)Registers[Result] < (short)Registers[LowLimit])
            {
                alert = false;
                Registers[Status] |= 0x02;
            }
            ShowAlert();
        }

        private void ShowAlert()
        {
            Interrupt.Set((alert && (Registers[Config] & 0x20) == 0) == ((Registers[Config] & 0x10) != 0));
        }

        private double ConversionTime => 0.0101 * (1 << (Registers[Status] >> 5 & 3));

        private bool alert, measured;

        private const int Result = 0x00;
        private const int Config = 0x01;
        private const int HighLimit = 0x02;
        private const int LowLimit = 0x03;
        private const int Status = 0x04;
        private const int Identity = 0x07;
    }

    /// <summary>
    /// TI TMP468 temperature sensor: its own and eight remote diodes, I2C 0x48 (ADD to GND), 0x49 (V+), 0x4A (SDA), 0x4B (SCL).
    /// <list type="bullet">
    /// <item>Local temperature 00, remotes 01 to 08 (0.0625 °C, 13 bits on the left); 80 to 88 are the same with the pointer
    /// moving on, for a block read. Software reset 20, THERM and THERM2 status 21 and 22, open diodes 23, configuration 30,
    /// hysteresis 38, two limits, offset and ideality factor for each remote from 39, lock C4, identity FE = 0x5449 and
    /// FF = 0x0468.</item>
    /// <item>Measures after power-on without a pause, 16 ms per channel; CR makes pauses, OS measures once in shutdown.</item>
    /// <item>The registers are locked after power-on: writes only work after 0xEB19 into C4.</item>
    /// <item><see cref="SensorChip.Interrupt"/> is THERM, low while a temperature is over its THERM limit.</item>
    /// </list>
    /// The data sheet gives the configuration's reset value as 0x0F9C and, in the same table and the text, all channels as
    /// enabled; here it is 0x0F9C, so that a driver that does not enable remotes 5 to 8 shows. BUSY is only set during the
    /// first or a one-shot conversion. The THERM2 pin has only its status. Open or shorted diodes are not modelled.
    /// </summary>
    [Chip("TMP468", 0x48)]
    public class TMP468 : WordChip
    {
        public TMP468(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("degC", -40, 125)] public double Temperature { get; set; } = 25;
        [Measures("degC", -55, 150)] public double RemoteTemperature1 { get; set; } = 25;
        [Measures("degC", -55, 150)] public double RemoteTemperature2 { get; set; } = 25;
        [Measures("degC", -55, 150)] public double RemoteTemperature3 { get; set; } = 25;
        [Measures("degC", -55, 150)] public double RemoteTemperature4 { get; set; } = 25;
        [Measures("degC", -55, 150)] public double RemoteTemperature5 { get; set; } = 25;
        [Measures("degC", -55, 150)] public double RemoteTemperature6 { get; set; } = 25;
        [Measures("degC", -55, 150)] public double RemoteTemperature7 { get; set; } = 25;
        [Measures("degC", -55, 150)] public double RemoteTemperature8 { get; set; } = 25;

        protected override bool InterruptUsed => true;

        protected override void PowerOn()
        {
            Registers[Config] = 0x0F9C;
            Registers[Hysteresis] = 0x0080;
            Registers[0x39] = Registers[0x3A] = 0x7FC0;
            for(var first = 0x42; first <= 0x7A; first += 8)
            {
                Registers[first] = Registers[first + 1] = 0x7FC0;
            }
            Registers[Lock] = 0x8000;
            Registers[0xFE] = 0x5449;
            Registers[0xFF] = 0x0468;
            Start();
            Interrupt.Set(true);
        }

        protected override int Next(int register) => register < 0x80 || register > 0x88 ? register : register == 0x88 ? 0x80 : register + 1;

        protected override int ReadRegister(int register)
        {
            if(register >= 0x80 && register <= 0x88)
            {
                return Registers[register - 0x80];
            }
            return register == Config && Converting && Period == 0 ? Registers[Config] | 0x0002 : Registers[register];
        }

        protected override void WriteRegister(int register, int value)
        {
            if(register == Lock)
            {
                Registers[Lock] = value == 0xEB19 ? 0 : value == 0x5CA6 ? 0x8000 : Registers[Lock];
                return;
            }
            if(Registers[Lock] != 0)
            {
                return;
            }
            if(register == 0x20 && (value & 0x8000) != 0)
            {
                Reset();
            }
            else if(register == Config)
            {
                Registers[Config] = value & 0xFFFC;
                Start();
            }
            else if(register == Hysteresis)
            {
                Registers[Hysteresis] = value & 0x7F80;
            }
            else if(register >= 0x39 && register <= 0x7B && (register & 7) < 4 && register != 0x3B)
            {
                Registers[register] = value & ((register & 7) == 1 && register > 0x40 ? 0xFF00 : (register & 7) == 0 ? 0xFFF8 : 0xFFC0);
            }
        }

        protected override void Sample()
        {
            var values = new[] { Temperature, RemoteTemperature1, RemoteTemperature2, RemoteTemperature3, RemoteTemperature4,
                                 RemoteTemperature5, RemoteTemperature6, RemoteTemperature7, RemoteTemperature8 };
            for(var i = 0; i < values.Length; i++)
            {
                if(!Enabled(i))
                {
                    continue;
                }
                var kelvin = values[i] + 273.15;
                if(i > 0)                                               // another ideality factor than the diode's 1.008
                {
                    kelvin *= (2088.0 + (sbyte)(Registers[0x39 + 8 * i] >> 8)) / 2088;
                }
                var offset = i > 0 ? (short)Registers[0x38 + 8 * i] / 128.0 : 0;
                Registers[i] = Signed((kelvin - 273.15 + offset) * 16, 13) << 3;
                Compare(i, i == 0 ? 0x39 : 0x3A + 8 * i, 0x21);
                Compare(i, i == 0 ? 0x3A : 0x3B + 8 * i, 0x22);
            }
            Interrupt.Set(Registers[0x21] == 0);
            Registers[Config] &= ~0x0040;
            if(Period == 0 && (Registers[Config] & 0x0020) == 0)
            {
                Continuous(cycle);
            }
        }

        /// <summary>Set or clear the flag of a channel: 7 is the local one, 8 to 15 are the remotes.</summary>
        private void Compare(int channel, int limit, int status)
        {
            var (value, top, flag) = ((short)Registers[channel], (short)Registers[limit], 1 << 7 + channel);
            if(value > top)
            {
                Registers[status] |= flag;
            }
            else if(value <= top - Registers[Hysteresis])
            {
                Registers[status] &= ~flag;
            }
        }

        private void Start()
        {
            var channels = 0;
            for(var i = 0; i <= 8; i++)
            {
                channels += Enabled(i) ? 1 : 0;
            }
            var active = 0.016 * channels;
            var rate = Registers[Config] >> 2 & 7;
            cycle = rate == 7 ? active : Math.Max(active, 16.0 / (1 << rate));
            if(channels > 0 && ((Registers[Config] & 0x0020) == 0 || (Registers[Config] & 0x0040) != 0))
            {
                Single(active);
            }
            else
            {
                StopSampling();
            }
        }

        private bool Enabled(int channel) => (Registers[Config] >> 7 + channel & 1) != 0;

        private double cycle;

        private const int Config = 0x30;
        private const int Hysteresis = 0x38;
        private const int Lock = 0xC4;
    }
}
