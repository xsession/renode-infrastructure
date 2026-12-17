//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Analog Devices (Maxim) MAX31855K thermocouple converter, SPI mode 0, read only: 32 bits, first the thermocouple in
    /// 0.25 °C (14 bits), a fault bit, then the chip's own temperature in 0.0625 °C (12 bits) and what is wrong.
    /// <para>The first result comes 200 ms after power-on, then one every 70 ms, but not while the chip is selected.
    /// With <see cref="OpenCircuit"/> the fault bit and OC are set and the thermocouple's temperature has all bits set.</para>
    /// The chip takes the thermocouple as linear (41.276 uV/°C for type K) and is wrong by that far from room temperature:
    /// not modelled, it answers the temperature that is set. Shorts to GND and VCC are not modelled.
    /// </summary>
    [Chip("MAX31855", 0)]
    public class MAX31855 : SensorChip
    {
        public MAX31855(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("degC", -200, 1350)] public double Temperature { get; set; } = 25;
        [Measures("degC", -40, 125)] public double ColdJunctionTemperature { get; set; } = 25;

        /// <summary>The thermocouple is broken or not connected.</summary>
        public bool OpenCircuit { get; set; }

        public override void Write(byte[] data)
        {
        }

        public override byte[] Read(int count = 1) => new byte[count];

        public override byte Transmit(byte data)
        {
            if(position == 0)
            {
                Update();
            }
            return position < 4 ? (byte)(result >> 24 - 8 * position++) : (byte)0;
        }

        public override void FinishTransmission()
        {
            position = 0;
        }

        protected override void PowerOn()
        {
            result = 0;
            position = 0;
            Single(0.200);
        }

        protected override void Sample()
        {
            var hot = OpenCircuit ? 0x1FFF : Signed(Temperature * 4, 14);
            result = (uint)hot << 18 | (uint)Signed(ColdJunctionTemperature * 16, 12) << 4 | (OpenCircuit ? 0x00010001u : 0);
            if(Period == 0)
            {
                Continuous(0.070);
            }
        }

        private uint result;
        private int position;
    }

    /// <summary>
    /// Analog Devices (Maxim) MAX31856 thermocouple converter for the types B, E, J, K, N, R, S and T. SPI mode 1 or 3, the
    /// address with bit 7 set writes.
    /// <list type="bullet">
    /// <item>CR0 00, CR1 01 = 3 (type K), MASK 02 = FF, limits 03 to 08, cold junction offset 09 and temperature 0A-0B (14 bits
    /// on the left, 1/64 °C), thermocouple 0C-0E (19 bits on the left, 1/128 °C), fault status 0F.</item>
    /// <item>Off after power-on. 1SHOT starts when the chip is deselected: 143 ms at 60 Hz, 169 ms at 50 Hz, and for each more
    /// sample of the average 33.3 or 40 ms. CMODE measures again every 82 or 98 ms. CJ off saves 25 ms, and 0A-0B can be
    /// written then.</item>
    /// <item><see cref="SensorChip.Interrupt"/> is DRDY, low from a result until it is read; <see cref="Fault"/> is FAULT, low
    /// for a fault that MASK lets through. Comparator and interrupt mode with FAULTCLR.</item>
    /// </list>
    /// The temperature that is set is right for the type that is chosen; the voltage modes (8 and above) read 0.
    /// <see cref="OpenCircuit"/> is only noticed with OCFAULT. Overvoltage is not modelled.
    /// </summary>
    [Chip("MAX31856", 0)]
    public class MAX31856 : RegisterChip
    {
        public MAX31856(IMachine machine) : base(machine)
        {
            Fault = new GPIO();
            Reset();
        }

        [Measures("degC", -200, 1372)] public double Temperature { get; set; } = 25;
        [Measures("degC", -55, 125)] public double ColdJunctionTemperature { get; set; } = 25;

        /// <summary>The thermocouple is broken or not connected.</summary>
        public bool OpenCircuit { get; set; }

        public GPIO Fault { get; }

        public override void FinishTransmission()
        {
            base.FinishTransmission();
            if(start)
            {
                start = false;
                Single(FirstTime);
            }
        }

        protected override bool InterruptUsed => true;

        protected override void PowerOn()
        {
            start = false;
            new byte[] { 0x00, 0x03, 0xFF, 0x7F, 0xC0, 0x7F, 0xFF, 0x80, 0x00 }.CopyTo(Registers, 0);
            Interrupt.Set(true);
            ShowFault();
        }

        protected override bool SpiRead(byte first) => (first & 0x80) == 0;
        protected override int SpiAddress(byte first) => first & 0x0F;
        protected override int Next(int register) => register + 1 & 0x0F;

        protected override byte ReadRegister(int register)
        {
            if(register >= ColdJunction && register < Faults)
            {
                Interrupt.Set(true);
            }
            return Registers[register];
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register > ColdJunction + 1 || register >= ColdJunction && !Bit(Control0, 3))
            {
                return;
            }
            var was = Registers[register];
            Registers[register] = value;
            if(register != Control0)
            {
                return;
            }
            if(Bit(Control0, 1))
            {
                Put(Control0, 1, false);
                Registers[Faults] = Bit(Control0, 2) ? (byte)0 : Registers[Faults];
            }
            if(Bit(Control0, 7))
            {
                Put(Control0, 6, false);
                start = start || (was & 0x80) == 0;
            }
            else if(Bit(Control0, 6))
            {
                start = true;
            }
            else if((was & 0x80) != 0)
            {
                start = false;
                StopSampling();
            }
            ShowFault();
        }

        protected override void Sample()
        {
            Put(Control0, 6, false);
            if(!Bit(Control0, 3))
            {
                Big(ColdJunction, Signed(ColdJunctionTemperature * 64 + (sbyte)Registers[0x09] * 4, 14) << 2);
            }
            var open = OpenCircuit && Bits(Control0, 4, 2) != 0;
            if(!OpenCircuit)
            {
                Big(Hot, Bit(Control1, 3) ? 0 : Signed(Temperature * 128, 19) << 5, 3);
            }
            var hot = (short)(Registers[Hot] << 8 | Registers[Hot + 1]);
            var cold = (short)(Registers[ColdJunction] << 8 | Registers[ColdJunction + 1]);
            var (least, most) = Bits(Control1, 0, 3) switch
            {
                0 => (250, 1820),                                       // B
                1 => (-200, 1000),                                      // E
                2 => (-210, 1200),                                      // J
                3 => (-200, 1372),                                      // K
                4 => (-200, 1300),                                      // N
                5 => (-50, 1768),                                       // R
                6 => (-50, 1768),                                       // S
                _ => (-200, 400),                                       // T
            };
            var faults = (cold < -55 * 256 || cold > 125 * 256 ? 0x80 : 0) | (hot < least * 16 || hot > most * 16 ? 0x40 : 0)
                | Above(0x20, cold, (sbyte)Registers[0x03] * 256, 2 * 256) | Above(0x10, -cold, -(sbyte)Registers[0x04] * 256, 2 * 256)
                | Above(0x08, hot, (short)(Registers[0x05] << 8 | Registers[0x06]), 2 * 16)
                | Above(0x04, -hot, -(short)(Registers[0x07] << 8 | Registers[0x08]), 2 * 16) | (open ? 0x01 : 0);
            Registers[Faults] = (byte)(Bit(Control0, 2) ? Registers[Faults] | faults : faults);
            ShowFault();
            Interrupt.Set(false);
            if(Bit(Control0, 7) && Period == 0)
            {
                Continuous(NextTime);
            }
        }

        /// <summary>A limit's flag; in comparator mode it goes again 2 °C below the limit.</summary>
        private int Above(int flag, int value, int limit, int hysteresis)
        {
            return value > limit - (!Bit(Control0, 2) && (Registers[Faults] & flag) != 0 ? hysteresis : 0) ? flag : 0;
        }

        private void ShowFault()
        {
            Fault.Set((Registers[Faults] & ~Registers[0x02] & 0x3F) == 0);
        }

        private int MoreSamples => Math.Min(16, 1 << Bits(Control1, 4, 3)) - 1;
        private double FirstTime => Bit(Control0, 0) ? 0.169 + MoreSamples * 0.040 - Saved : 0.143 + MoreSamples / 30.0 - Saved;
        private double NextTime => Bit(Control0, 0) ? 0.098 + MoreSamples * 0.020 - Saved : 0.082 + MoreSamples / 60.0 - Saved;
        private double Saved => Bit(Control0, 3) ? 0.025 : 0;

        private bool start;

        private const int Control0 = 0x00;
        private const int Control1 = 0x01;
        private const int ColdJunction = 0x0A;
        private const int Hot = 0x0C;
        private const int Faults = 0x0F;
    }

    /// <summary>
    /// Analog Devices (Maxim) MAX31865 converter for platinum resistors (PT100, PT1000). SPI mode 1 or 3, the address with
    /// bit 7 set writes. The result is the ratio of the sensor to the board's reference resistor in 15 bits: breakout boards
    /// have 430 ohms for a PT100 and 4300 for a PT1000, the constructor's arguments.
    /// <list type="bullet">
    /// <item>Configuration 00, result 01-02 (bit 0 is the fault bit), limits 03 to 06, fault status 07.</item>
    /// <item>Off after power-on. 1-shot starts when the chip is deselected and takes 52 ms (60 Hz) or 62.5 ms (50 Hz); the
    /// automatic mode gives a result every 16.7 or 20 ms. It needs VBIAS.</item>
    /// <item><see cref="SensorChip.Interrupt"/> is DRDY, low from a result until it is read.</item>
    /// </list>
    /// The resistance follows Callendar and Van Dusen (IEC 60751). Without VBIAS the result is 0; the data sheet only says that
    /// it is needed. <see cref="OpenCircuit"/> gives the highest result. Of the faults only the two limits are found, the
    /// fault detection cycle finishes at once and finds nothing, and the wiring (2, 3 or 4 wires) makes no difference.
    /// </summary>
    [Chip("MAX31865", 0)]
    [Chip("MAX31865_PT1000", 0, "nominal=1000,reference=4300")]
    public class MAX31865 : RegisterChip
    {
        public MAX31865(IMachine machine, double nominal = 100, double reference = 430) : base(machine)
        {
            this.nominal = nominal;
            this.reference = reference;
            Reset();
        }

        [Measures("degC", -200, 850)] public double Temperature { get; set; } = 25;

        /// <summary>The sensor is broken or not connected.</summary>
        public bool OpenCircuit { get; set; }

        public override void FinishTransmission()
        {
            base.FinishTransmission();
            if(start)
            {
                start = false;
                Single(Bit(Config, 0) ? 0.0625 : 0.052);
            }
        }

        protected override bool InterruptUsed => true;

        protected override void PowerOn()
        {
            start = false;
            Registers[0x03] = Registers[0x04] = 0xFF;
            Interrupt.Set(true);
        }

        protected override bool SpiRead(byte first) => (first & 0x80) == 0;
        protected override int SpiAddress(byte first) => first & 0x07;
        protected override int Next(int register) => register + 1 & 0x07;

        protected override byte ReadRegister(int register)
        {
            if(register == Result || register == Result + 1)
            {
                Interrupt.Set(true);
            }
            return Registers[register];
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register >= 0x03 && register < Faults)
            {
                Registers[register] = value;
            }
            if(register != Config)
            {
                return;
            }
            var was = Registers[Config];
            Registers[Config] = (byte)(value & ((value & 0x0C) == 0x08 ? 0xF9 : 0xF1));
            if((value & 0x2E) == 0x02)
            {
                Registers[Faults] = 0;
                Put(Result + 1, 0, false);
            }
            if(Bit(Config, 6))
            {
                if((was & 0x40) == 0)
                {
                    Continuous(Bit(Config, 0) ? 0.020 : 1 / 60.0);
                }
                Put(Config, 5, false);
            }
            else
            {
                if((was & 0x40) != 0)
                {
                    StopSampling();
                }
                start = start || Bit(Config, 5);
            }
        }

        protected override void Sample()
        {
            Put(Config, 5, false);
            var raw = !Bit(Config, 7) ? 0 : OpenCircuit ? 0x7FFF : Unsigned(Resistance / reference * 32768, 15);
            if(raw >= (Registers[0x03] << 8 | Registers[0x04]) >> 1)
            {
                Put(Faults, 7, true);
            }
            if(raw <= (Registers[0x05] << 8 | Registers[0x06]) >> 1)
            {
                Put(Faults, 6, true);
            }
            Big(Result, raw << 1 | (Registers[Faults] != 0 ? 1 : 0));
            Interrupt.Set(false);
        }

        private double Resistance
        {
            get
            {
                var t = Temperature;
                var ratio = 1 + 3.9083e-3 * t - 5.775e-7 * t * t;
                return nominal * (t < 0 ? ratio - 4.183e-12 * (t - 100) * t * t * t : ratio);
            }
        }

        private readonly double nominal, reference;
        private bool start;

        private const int Config = 0x00;
        private const int Result = 0x01;
        private const int Faults = 0x07;
    }

    /// <summary>
    /// Microchip MCP9600 and MCP9601 thermocouple converters, I2C 0x60 to 0x67 by the voltage at ADDR; breakout boards have
    /// 0x67.
    /// <list type="bullet">
    /// <item>Hot junction 00, difference 01 and cold junction 02 (1/16 °C), ADC 03 (three bytes, 2 uV), status 04, sensor 05,
    /// device 06, alerts 08 to 13, identity 20 = 0x4010 (MCP9600) or 0x4110. After a register the pointer goes to the
    /// next one.</item>
    /// <item>Measures after power-on. A result takes the ADC's 320, 80, 20 or 5 ms (18 to 12 bits) and 12 ms to calculate.
    /// Shutdown and burst mode; TH Update and Burst Complete stay set until 0 is written.</item>
    /// <item>The recursive filter works. <see cref="SensorChip.Interrupt"/> is the output of alert 1; the others are only in the
    /// status.</item>
    /// </list>
    /// The temperatures that are set are right for the type that is chosen; the ADC's value is calculated with 41.276 uV/°C
    /// whatever the type. <see cref="OpenCircuit"/> sets the input range bit, which is open circuit on the MCP9601; the hot
    /// junction is not updated then. Short circuits are not modelled.
    /// </summary>
    [Chip("MCP9600", 0x67)]
    [Chip("MCP9601", 0x67, "variant=MCP9601")]
    public class MCP9600 : SizedRegisterChip
    {
        public MCP9600(IMachine machine, string variant = "MCP9600") : base(machine)
        {
            identity = variant == "MCP9601" ? 0x4110 : 0x4010;
            Reset();
        }

        [Measures("degC", -200, 1372)] public double Temperature { get; set; } = 25;
        [Measures("degC", -40, 125)] public double ColdJunctionTemperature { get; set; } = 25;

        /// <summary>The thermocouple is broken or not connected.</summary>
        public bool OpenCircuit { get; set; }

        protected override bool InterruptUsed => (Registers[Alert1] & 0x01) != 0;

        protected override void PowerOn()
        {
            Registers[0x20] = identity;
            filtered = double.NaN;
            left = 0;
            asserted = pending = false;
            Continuous(ConversionTime);
            ShowAlert();
        }

        protected override int Bytes(int register) => register == 0x03 ? 3 : register < 0x03 || register >= 0x10 ? 2 : 1;

        protected override int Address(byte first) => first & 0x3F;

        protected override int Next(int register) => register + 1 & 0x3F;

        protected override void WriteRegister(int register, int value)
        {
            switch(register)
            {
            case Status:
                Registers[Status] &= value | 0x3F;
                break;
            case 0x05:
                Registers[register] = value & 0x77;
                filtered = double.NaN;
                break;
            case Device:
                Registers[Device] = value;
                left = 1 << (value >> 2 & 7);
                if((value & 3) == 1)
                {
                    StopSampling();
                }
                else if((value & 3) != 3)
                {
                    Continuous(ConversionTime);
                }
                break;
            default:
                if(register == Alert1 && (value & 0x80) != 0)
                {
                    pending = false;
                }
                if(register >= 0x08 && register < 0x0C)
                {
                    Registers[register] = value & 0x1F;
                }
                else if(register >= 0x0C && register < 0x14)
                {
                    Registers[register] = register < 0x10 ? value : value & 0xFFFC;
                }
                ShowAlert();
                break;
            }
        }

        protected override void Sample()
        {
            var coarse = (Registers[Device] & 0x80) != 0;
            var cold = Signed(ColdJunctionTemperature * (coarse ? 4 : 16), coarse ? 14 : 16) << (coarse ? 2 : 0) & 0xFFFF;
            Registers[0x02] = cold;
            if(OpenCircuit)
            {
                Registers[Status] |= 0x10;
            }
            else
            {
                var bits = 2 * (Registers[Device] >> 5 & 3);
                var code = Math.Round((Temperature - ColdJunctionTemperature) * 41.276 / 2 / (1 << bits)) * (1 << bits);
                var delta = code * 2 / 41.276;
                var weight = 2.0 / ((1 << (Registers[0x05] & 7)) + 1);
                filtered = double.IsNaN(filtered) ? delta : weight * delta + (1 - weight) * filtered;
                Registers[0x03] = Signed(code, 18) << 14 >> 14 & 0xFFFFFF;
                Registers[0x01] = Signed(filtered * 16, 16);
                Registers[0x00] = Signed(filtered * 16 + (short)cold, 16);
                Registers[Status] &= ~0x10;
            }
            Registers[Status] |= 0x40;
            for(var i = 0; i < 4; i++)
            {
                var over = (short)Registers[(Registers[Alert1 + i] & 0x10) != 0 ? 0x02 : 0x00] > (short)Registers[0x10 + i];
                Registers[Status] = Registers[Status] & ~(1 << i) | (over ? 1 << i : 0);
            }
            var (value, limit, margin) = ((short)Registers[(Registers[Alert1] & 0x10) != 0 ? 0x02 : 0x00], (short)Registers[0x10], Registers[0x0C] * 16);
            var was = asserted;
            asserted = (Registers[Alert1] & 0x08) != 0 ? value < limit || asserted && value < limit + margin
                                                       : value > limit || asserted && value > limit - margin;
            pending |= asserted != was;
            ShowAlert();
            if((Registers[Device] & 3) == 2 && --left <= 0)
            {
                Registers[Status] |= 0x80;
                Registers[Device] = Registers[Device] & ~3 | 1;
                StopSampling();
            }
        }

        private void ShowAlert()
        {
            var config = Registers[Alert1];
            var active = (config & 0x01) != 0 && ((config & 0x02) != 0 ? pending : asserted);
            Interrupt.Set(active == ((config & 0x04) != 0));
        }

        private double ConversionTime => 0.012 + new[] { 0.320, 0.080, 0.020, 0.005 }[Registers[Device] >> 5 & 3];

        private readonly int identity;
        private double filtered;
        private int left;
        private bool asserted, pending;

        private const int Status = 0x04;
        private const int Device = 0x06;
        private const int Alert1 = 0x08;
    }
}
