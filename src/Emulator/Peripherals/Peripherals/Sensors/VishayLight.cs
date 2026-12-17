//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Vishay VEML6070 UVA sensor, I2C 0x38 and 0x39. A byte written to 0x38 is the command: 5 ACK, 4 ACK_THD, 3:2
    /// integration time (1/2, 1, 2, 4 T), 1 always one, 0 shut down. A read of 0x38 gives the low byte of the 16-bit result, a
    /// read of 0x39 the high byte: put a <see cref="VEML6070High"/> there that refers to this one.
    /// <para>187 steps per UV index at 1 T, the maker's table for 270 kOhm at RSET; T is 112.5 ms with it. The Interrupt pin is
    /// ACK: low when a result is above 102 or 145 steps. Not modelled: the alert response address 0x0C, whose read
    /// releases ACK on the chip; here the next command does.</para>
    /// </summary>
    [Chip("VEML6070", 0x38)]
    public class VEML6070 : SensorChip
    {
        public VEML6070(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("UVI", 0, 15)] public double UltravioletIndex { get; set; } = 3.0;

        public override void Write(byte[] data)
        {
            Update();
            foreach(var value in data)
            {
                command = value;
                Interrupt.Set(true);
                StopSampling();
                if((value & 1) == 0)
                {
                    Continuous(IntegrationTime);
                }
            }
        }

        public override byte[] Read(int count = 1) => Part(0, count);

        /// <summary>The result's low (0) or high (8) byte, as often as it is asked for.</summary>
        public byte[] Part(int shift, int count)
        {
            Update();
            var answer = new byte[count];
            for(var i = 0; i < count; i++)
            {
                answer[i] = (byte)(result >> shift);
            }
            return answer;
        }

        protected override bool InterruptUsed => (command & 0x20) != 0;

        protected override void PowerOn()
        {
            command = 0x01;
            result = 0;
            Interrupt.Set(true);
        }

        protected override void Sample()
        {
            result = Unsigned(UltravioletIndex * 186.7 * IntegrationTime / T, 16);
            if(InterruptUsed && result > ((command & 0x10) != 0 ? 145 : 102))
            {
                Interrupt.Set(false);
            }
        }

        private double IntegrationTime => T * 0.5 * (1 << (command >> 2 & 3));

        private int command, result;

        private const double T = 0.1125;
    }

    /// <summary>The second address of a <see cref="VEML6070"/>, 0x39: reads give the high byte of its result.</summary>
    public class VEML6070High : II2CPeripheral
    {
        public VEML6070High(VEML6070 low)
        {
            this.low = low;
        }

        public void Reset()
        {
        }

        public void Write(byte[] data)
        {
        }

        public byte[] Read(int count = 1) => low.Part(8, count);

        public void FinishTransmission()
        {
        }

        private readonly VEML6070 low;
    }

    /// <summary>
    /// Vishay VEML6075 UVA and UVB sensor, I2C 0x10. Words, low byte first: 00 UV_CONF (integration time 50-800 ms, HD,
    /// trigger, active force, shut down), 07 UVA, 08 dummy, 09 UVB, 0A and 0B the compensation channels, 0C ID (0026).
    /// <para>0.93 counts per uW/cm2 of UVA and 2.1 of UVB at 50 ms (data sheet). <see cref="VisibleNoise"/> and
    /// <see cref="InfraredNoise"/> are the counts of the compensation channels at 50 ms; what they add to UVA and UVB is what
    /// the maker's coefficients (2.22, 1.33, 2.95, 1.74) take away. The high dynamic setting halves the counts: the sheet
    /// gives no factor.</para>
    /// </summary>
    [Chip("VEML6075", 0x10)]
    public class VEML6075 : WordChip
    {
        public VEML6075(IMachine machine) : base(machine, lowByteFirst: true)
        {
            Reset();
        }

        [Measures("uW/cm2", 0, 20000)] public double UltravioletA { get; set; } = 1500.0;
        [Measures("uW/cm2", 0, 5000)] public double UltravioletB { get; set; } = 100.0;
        public double VisibleNoise { get; set; } = 20.0;
        public double InfraredNoise { get; set; } = 10.0;

        protected override void PowerOn()
        {
            Registers[ID] = 0x0026;
            Continuous(IntegrationTime);
        }

        protected override void WriteRegister(int register, int value)
        {
            if(register != 0)
            {
                return;
            }
            Registers[0] = value & 0x7B;
            StopSampling();
            if((value & 1) != 0)
            {
                return;
            }
            if((value & 2) == 0)
            {
                Continuous(IntegrationTime);
            }
            else if((value & 4) != 0)
            {
                Single(IntegrationTime);
            }
        }

        protected override void Sample()
        {
            var scale = IntegrationTime / 0.05 * ((Registers[0] & 8) != 0 ? 0.5 : 1);
            var visible = Unsigned(VisibleNoise * scale, 16);
            var infrared = Unsigned(InfraredNoise * scale, 16);
            Registers[0x07] = Unsigned(UltravioletA * 0.93 * scale + 2.22 * visible + 1.33 * infrared, 16);
            Registers[0x09] = Unsigned(UltravioletB * 2.1 * scale + 2.95 * visible + 1.74 * infrared, 16);
            Registers[0x0A] = visible;
            Registers[0x0B] = infrared;
        }

        private double IntegrationTime => 0.05 * (1 << Math.Min(4, Registers[0] >> 4 & 7));

        private const int ID = 0x0C;
    }

    /// <summary>
    /// Vishay VCNL4010 and VCNL4020 proximity and ambient light sensors, I2C 0x13. Registers: 80 command (data ready, on
    /// demand, periodic), 81 ID (21), 82 proximity rate, 83 LED current, 84 ambient light rate and averaging, 85-86 ambient
    /// light, 87-88 proximity (high byte first), 89 interrupt control, 8A-8D thresholds, 8E interrupt status (write 1 clears),
    /// 8F modulator timing.
    /// <para>0.25 lx per count. The data sheet gives proximity counts only as a curve over the distance, so the setting
    /// is the count itself, whatever the LED current is.</para>
    /// </summary>
    [Chip("VCNL4010", 0x13)]
    [Chip("VCNL4020", 0x13)]
    public class VCNL4010 : RegisterChip
    {
        public VCNL4010(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("lx", 0, 16383)] public double Illuminance { get; set; } = 250.0;
        [Measures("counts", 0, 65535)] public double ProximityCounts { get; set; } = 2200;

        protected override bool InterruptUsed => (Registers[CONTROL] & 0x0E) != 0;

        protected override void PowerOn()
        {
            Registers[COMMAND] = 0x80;
            Registers[0x81] = 0x21;
            Registers[0x83] = 0x02;
            Registers[LIGHT] = 0x1D;
            Registers[0x8F] = 0x01;
            lightDue = proximityDue = double.MaxValue;
            outside = 0;
            Interrupt.Set(true);
        }

        protected override byte ReadRegister(int register)
        {
            var value = Registers[register];
            if(register == 0x85 || register == 0x86)
            {
                Put(COMMAND, 6, false);
            }
            if(register == 0x87 || register == 0x88)
            {
                Put(COMMAND, 5, false);
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case COMMAND:
                Registers[COMMAND] = (byte)(0x80 | Registers[COMMAND] & 0x60 | value & 0x1F);
                Start();
                break;
            case 0x82:
                Registers[register] = (byte)(value & 0x07);
                break;
            case 0x83:
                Registers[register] = (byte)(value & 0x3F);
                break;
            case CONTROL:
                Registers[register] = value;
                outside = 0;
                Next();
                break;
            case LIGHT: case 0x8A: case 0x8B: case 0x8C: case 0x8D: case 0x8F:
                Registers[register] = value;
                break;
            case STATUS:
                Registers[STATUS] &= (byte)~value;
                Interrupt.Set(Registers[STATUS] == 0);
                break;
            }
        }

        protected override void Sample()
        {
            var now = Now + 1e-9;
            if(now >= lightDue)
            {
                Big(0x85, Unsigned(Illuminance / 0.25, 16));
                Put(COMMAND, 6, true);
                Put(COMMAND, 4, false);
                lightDue = Bits(COMMAND, 0, 1) == 1 && Bit(COMMAND, 2) ? now + LightPeriod : double.MaxValue;
                Judge(3, 2, Registers[0x85] << 8 | Registers[0x86], true);
            }
            if(now >= proximityDue)
            {
                Big(0x87, Unsigned(ProximityCounts, 16));
                Put(COMMAND, 5, true);
                Put(COMMAND, 3, false);
                proximityDue = Bits(COMMAND, 0, 1) == 1 && Bit(COMMAND, 1) ? now + ProximityPeriod : double.MaxValue;
                Judge(2, 3, Registers[0x87] << 8 | Registers[0x88], false);
            }
            Next();
        }

        private void Start()
        {
            var selfTimed = Bit(COMMAND, 0);
            if(selfTimed)
            {
                Registers[COMMAND] &= 0xE7;                             // no demands while self timed
                lightDue = !Bit(COMMAND, 2) ? double.MaxValue : lightDue < double.MaxValue ? lightDue : Now + 0.1;
                proximityDue = !Bit(COMMAND, 1) ? double.MaxValue : proximityDue < double.MaxValue ? proximityDue : Now + 0.0002;
            }
            else
            {
                lightDue = Bit(COMMAND, 4) ? Now + 0.1 : double.MaxValue;
                proximityDue = Bit(COMMAND, 3) ? Now + 0.0002 : double.MaxValue;
            }
            Next();
        }

        private void Next()
        {
            var due = Math.Min(lightDue, proximityDue);
            if(due == double.MaxValue)
            {
                StopSampling();
            }
            else
            {
                Single(Math.Max(0, due - Now));
            }
        }

        private void Judge(int enable, int flag, int value, bool light)
        {
            if(Bit(CONTROL, enable == 3 ? 2 : 3))
            {
                Put(STATUS, flag, true);
            }
            if(Bit(CONTROL, 1) && Bit(CONTROL, 0) == light)
            {
                var low = value < (Registers[0x8A] << 8 | Registers[0x8B]);
                var high = value > (Registers[0x8C] << 8 | Registers[0x8D]);
                outside = low || high ? outside + 1 : 0;
                if(outside >= 1 << Bits(CONTROL, 5, 3))
                {
                    Put(STATUS, low ? 1 : 0, true);
                }
            }
            Interrupt.Set(Registers[STATUS] == 0);
        }

        private double LightPeriod => 1.0 / new[] { 1, 2, 3, 4, 5, 6, 8, 10 }[Bits(LIGHT, 4, 3)];

        private double ProximityPeriod => 1 / (1.953125 * (1 << Bits(0x82, 0, 3)));

        private double lightDue, proximityDue;
        private int outside;

        private const int COMMAND = 0x80, LIGHT = 0x84, CONTROL = 0x89, STATUS = 0x8E;
    }

    /// <summary>
    /// What Vishay's later proximity and light sensors share: words, low byte first, 00 ALS_CONF, 01-02 its thresholds, 03
    /// PS_CONF1 and 2, 04 PS_CONF3 and PS_MS, 05 cancellation, 06-07 the thresholds of the proximity value, 08 the proximity
    /// value. The flags in INT_Flag hold the pin low until they are read.
    /// </summary>
    public abstract class VishayProximityChip : WordChip
    {
        protected VishayProximityChip(IMachine machine) : base(machine, lowByteFirst: true)
        {
        }

        /// <summary>What the white channel sees, with the scale of the ambient light channel: the sheets give none.</summary>
        public double WhiteIlluminance { get; set; } = 250.0;

        protected abstract double Light { get; }
        protected abstract double Proximity { get; }
        protected abstract int LightRegister { get; }
        protected abstract int FlagRegister { get; }
        protected abstract int Identity { get; }
        protected abstract double LightPeriod { get; }
        protected abstract double LuxPerCount { get; }
        protected abstract double ProximityPeriod { get; }
        protected abstract bool WhiteChannel { get; }

        protected override bool InterruptUsed => (Registers[0] & 2) != 0 || (Registers[3] & 0x300) != 0;

        protected override void PowerOn()
        {
            Registers[0] = 0x0001;
            Registers[3] = 0x0001;
            Registers[FlagRegister + 1] = Identity;
            lightDue = proximityDue = double.MaxValue;
            lightOutside = proximityOutside = lastSide = reported = 0;
            Interrupt.Set(true);
        }

        protected override int ReadRegister(int register)
        {
            var value = Registers[register];
            if(register == FlagRegister)
            {
                Registers[register] = 0;
                Interrupt.Set(!LogicClose);
            }
            return value;
        }

        protected override void WriteRegister(int register, int value)
        {
            var before = register < 8 ? Registers[register] : 0;
            if(register >= 8)
            {
                return;
            }
            Registers[register] = value;
            switch(register)
            {
            case 0:
                if((value & 1) != 0)
                {
                    lightDue = double.MaxValue;
                }
                else if(before != value || lightDue == double.MaxValue)
                {
                    lightDue = Now + LightPeriod;
                }
                break;
            case 3:
                if((value & 1) != 0 || (Registers[4] & 8) != 0)
                {
                    proximityDue = double.MaxValue;
                }
                else if(before != value || proximityDue == double.MaxValue)
                {
                    proximityDue = Now + ProximityPeriod;
                }
                break;
            case 4:
                Registers[4] = value & ~4;
                if((Registers[3] & 1) == 0)
                {
                    proximityDue = (value & 8) == 0 ? Math.Min(proximityDue, Now + ProximityPeriod)
                                                    : (value & 4) != 0 ? Now + ProximityPeriod : double.MaxValue;
                }
                break;
            }
            Plan();
        }

        protected override void Sample()
        {
            var now = Now + 1e-9;
            if(now >= lightDue)
            {
                lightDue += LightPeriod * Math.Max(1, Math.Ceiling((now - lightDue) / LightPeriod));
                var value = Registers[LightRegister] = Unsigned(Light / LuxPerCount, 16);
                Registers[LightRegister + 1] = WhiteChannel ? Unsigned(WhiteIlluminance / LuxPerCount, 16) : 0;
                lightOutside = value > Registers[1] || value < Registers[2] ? lightOutside + 1 : 0;
                if((Registers[0] & 2) != 0 && lightOutside >= 1 << (Registers[0] >> 2 & 3))
                {
                    Flag(value > Registers[1] ? 12 : 13);
                }
            }
            if(now >= proximityDue)
            {
                proximityDue = (Registers[4] & 8) != 0 ? double.MaxValue
                    : proximityDue + ProximityPeriod * Math.Max(1, Math.Ceiling((now - proximityDue) / ProximityPeriod));
                var most = (Registers[3] & 0x800) != 0 ? 65535 : 4095;
                var value = Registers[8] = Math.Max(0, Math.Min(most, Unsigned(Proximity, 16)) - Registers[5]);
                var close = value > Registers[7];
                var away = value < Registers[6];
                proximityOutside = close && lastSide >= 0 || away && lastSide <= 0 ? proximityOutside + 1 : close || away ? 1 : 0;
                lastSide = close ? 1 : away ? -1 : 0;
                if(proximityOutside >= 1 + (Registers[3] >> 4 & 3))
                {
                    var kind = Registers[3] >> 8 & 3;
                    if(close && reported <= 0)
                    {
                        reported = 1;
                        if((kind & 1) != 0)
                        {
                            Flag(9);
                        }
                    }
                    else if(away && reported >= 0)
                    {
                        reported = -1;
                        if((kind & 2) != 0)
                        {
                            Flag(8);
                        }
                    }
                }
                Interrupt.Set(Registers[FlagRegister] == 0 && !LogicClose);
            }
            Plan();
        }

        /// <summary>The proximity value drives the pin itself, low while the object is close.</summary>
        protected abstract bool LogicOutput { get; }

        private bool LogicClose => LogicOutput && reported > 0;

        private void Flag(int bit)
        {
            Registers[FlagRegister] |= 1 << bit;
            Interrupt.Set(false);
        }

        private void Plan()
        {
            var due = Math.Min(lightDue, proximityDue);
            if(due == double.MaxValue)
            {
                StopSampling();
            }
            else
            {
                Single(Math.Max(0, due - Now));
            }
        }

        private double lightDue, proximityDue;
        private int lightOutside, proximityOutside, lastSide, reported;
    }

    /// <summary>
    /// Vishay VCNL4030X01 proximity and ambient light sensor, I2C 0x60. Beside the shared registers: 0B ambient light, 0C
    /// white, 0D INT_Flag, 0E ID (0080). 0.064 lx per count at 50 ms, halved with each longer time; ALS_HD and ALS_NS double it.
    /// <para>The setting of the proximity is the count itself, whatever LED current, duty and gain are set: the sheet has
    /// only curves. A proximity measurement takes T of 125 us by PS_IT and the duty ratio. Not modelled: sunlight protection.</para>
    /// </summary>
    [Chip("VCNL4030", 0x60)]
    public class VCNL4030 : VishayProximityChip
    {
        public VCNL4030(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("lx", 0, 16768)] public double Illuminance { get; set; } = 250.0;
        [Measures("counts", 0, 65535)] public double ProximityCounts { get; set; } = 10;

        protected override void PowerOn()
        {
            base.PowerOn();
            Registers[0] = 0x0101;
        }

        protected override double Light => Illuminance;
        protected override double Proximity => ProximityCounts;
        protected override int LightRegister => 0x0B;
        protected override int FlagRegister => 0x0D;
        protected override int Identity => 0x0080;
        protected override double LightPeriod => 0.05 * (1 << Step);
        protected override double LuxPerCount => 0.064 / (1 << Step) * ((Registers[0] & 0x10) != 0 ? 2 : 1) * ((Registers[0] & 0x200) != 0 ? 2 : 1);
        protected override double ProximityPeriod =>
            125e-6 * new[] { 1, 1.5, 2, 2.5, 3, 3.5, 4, 8 }[Registers[3] >> 1 & 7] * (40 << (Registers[3] >> 6 & 3));
        protected override bool WhiteChannel => (Registers[0] & 0x100) == 0;
        protected override bool LogicOutput => (Registers[4] & 2) != 0;

        private int Step => Math.Min(4, Registers[0] >> 5 & 7);
    }

    /// <summary>
    /// Vishay VCNL4040 proximity and ambient light sensor, I2C 0x60. Beside the shared registers: 09 ambient light, 0A white,
    /// 0B INT_Flag, 0C ID (0186). 0.1 lx per count at 80 ms, halved with each longer time.
    /// <para>The setting of the proximity is the count itself, whatever LED current, duty and pulses are set: the sheet has
    /// only curves. A proximity measurement takes T of 125 us by PS_IT and the duty ratio. Not modelled: sunlight protection.</para>
    /// </summary>
    [Chip("VCNL4040", 0x60)]
    public class VCNL4040 : VishayProximityChip
    {
        public VCNL4040(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("lx", 0, 6553)] public double Illuminance { get; set; } = 250.0;
        [Measures("counts", 0, 65535)] public double ProximityCounts { get; set; } = 10;

        protected override double Light => Illuminance;
        protected override double Proximity => ProximityCounts;
        protected override int LightRegister => 0x09;
        protected override int FlagRegister => 0x0B;
        protected override int Identity => 0x0186;
        protected override double LightPeriod => 0.08 * (1 << (Registers[0] >> 6 & 3));
        protected override double LuxPerCount => 0.1 / (1 << (Registers[0] >> 6 & 3));
        protected override double ProximityPeriod =>
            125e-6 * new[] { 1, 1.5, 2, 2.5, 3, 3.5, 4, 8 }[Registers[3] >> 1 & 7] * (40 << (Registers[3] >> 6 & 3));
        protected override bool WhiteChannel => (Registers[4] & 0x8000) == 0;
        protected override bool LogicOutput => (Registers[4] & 0x4000) != 0;
    }

    /// <summary>
    /// Vishay VCNL4200 long distance proximity and ambient light sensor, I2C 0x51. Beside the shared registers: 09 ambient
    /// light, 0A white, 0D INT_Flag, 0E ID (1058). 0.024 lx per count at 50 ms, halved with each longer time.
    /// <para>The setting of the proximity is the count itself, whatever LED current, duty and pulses are set: the sheet has
    /// only curves. A proximity measurement takes T of 30 us by PS_IT and the duty ratio. Not modelled: sunlight protection,
    /// the interrupt of the white channel.</para>
    /// </summary>
    [Chip("VCNL4200", 0x51)]
    public class VCNL4200 : VishayProximityChip
    {
        public VCNL4200(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("lx", 0, 1573)] public double Illuminance { get; set; } = 250.0;
        [Measures("counts", 0, 65535)] public double ProximityCounts { get; set; } = 10;

        protected override void PowerOn()
        {
            base.PowerOn();
            Registers[0] = 0x0101;
        }

        protected override double Light => Illuminance;
        protected override double Proximity => ProximityCounts;
        protected override int LightRegister => 0x09;
        protected override int FlagRegister => 0x0D;
        protected override int Identity => 0x1058;
        protected override double LightPeriod => 0.05 * (1 << (Registers[0] >> 6 & 3));
        protected override double LuxPerCount => 0.024 / (1 << (Registers[0] >> 6 & 3));
        protected override double ProximityPeriod =>
            30e-6 * new[] { 1, 1.5, 2, 4, 8, 9, 9, 9 }[Registers[3] >> 1 & 7] * (160 << (Registers[3] >> 6 & 3));
        protected override bool WhiteChannel => true;
        protected override bool LogicOutput => (Registers[4] & 0x2000) != 0;
    }
}
