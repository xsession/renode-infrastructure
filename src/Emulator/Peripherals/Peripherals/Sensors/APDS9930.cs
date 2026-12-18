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
    /// Broadcom (Avago) APDS-9930 ambient light and proximity sensor, I2C 0x39. <c>variant: "APDS9931"</c> reads the ID 0x30
    /// instead of 0x39.
    /// <list type="bullet">
    /// <item>Every access starts with a command byte: bit 7 set, bits 6..5 the kind (00 the same register again, 01 the next
    /// ones, 11 a special function), bits 4..0 the register. Special functions 0x05, 0x06, 0x07 clear the proximity, the
    /// ALS or both interrupts (bytes 0xE5, 0xE6, 0xE7).</item>
    /// <item>00 ENABLE (PON 0, AEN 1, PEN 2, WEN 3, AIEN 4, PIEN 5, SAI 6), 01 ATIME, 02 PTIME, 03 WTIME (reset 0xFF; 2.73 ms
    /// × (256 - n)), 04..07 ALS thresholds, 08..0B proximity thresholds (low byte first), 0C PERS, 0D CONFIG (WLONG 1:
    /// wait × 12), 0E PPULSE, 0F CONTROL (PDRIVE 7..6, PDIODE 5..4, PGAIN 3..2, AGAIN 1..0 = 1, 8, 16, 120 ×), 12 ID, 13
    /// STATUS (AVALID 0, PVALID 1, AINT 4, PINT 5), 14..15 CH0, 16..17 CH1, 18..19 PDATA (low byte first), 1E POFFSET.</item>
    /// <item>With PON and AEN or PEN the chip cycles: proximity (PTIME), wait (with WEN), ALS (ATIME). The ALS counts follow
    /// the data sheet's formula solved for CH0: Lux = max(CH0 - 1.862 CH1, 0.746 CH0 - 1.291 CH1) × 0.49 × 52 / (ALSIT ×
    /// AGAIN), CH1 = <see cref="InfraredRatio"/> × CH0, both limited to 1024 × (256 - ATIME) and 65535.
    /// <see cref="Proximity"/> is PDATA (10 bits).</item>
    /// <item>CH0 outside AILT..AIHT for APERS cycles sets AINT, PDATA outside PILT..PIHT for PPERS cycles sets PINT (PERS: APERS
    /// 3..0 = every cycle, 1, 2, 3, then 5, 10 .. 60; PPERS 7..4 = every cycle, 1 .. 15). <see cref="SensorChip.Interrupt"/>
    /// is INT, active low, for AINT with AIEN or PINT with PIEN; the special functions clear them.</item>
    /// </list>
    /// Not modelled: the proximity pulse train and LED (PDATA is set directly, PPULSE, PDRIVE, PGAIN, PDIODE and POFFSET do
    /// not change it), the time of the pulses in a cycle, AGL (CONFIG bit 2), SAI (sleep after an interrupt), the saturation
    /// bit. The ALS data are latched when CH0's low byte is read in the real chip; here they only change at the end of a
    /// cycle, which has the same effect for reads in order.
    /// </summary>
    [Chip("APDS9930", 0x39)]
    public class APDS9930 : RegisterChip
    {
        public APDS9930(IMachine machine, string variant = "APDS9930") : base(machine)
        {
            identity = variant.ToUpperInvariant() == "APDS9931" ? 0x30 : 0x39;
            Reset();
        }

        [Measures("lx", 0, 60000)] public double Illuminance { get; set; } = 300;
        [Measures("counts", 0, 1023)] public double Proximity { get; set; } = 0;

        /// <summary>CH1 (infrared) over CH0 (visible and infrared), the light's colour: 0.3 here, below 1 / 1.862.</summary>
        public double InfraredRatio { get; set; } = 0.3;

        protected override bool InterruptUsed => true;

        public override void Reset()
        {
            alsFaults = proximityFaults = 0;
            increment = false;
            base.Reset();
        }

        protected override void PowerOn()
        {
            Registers[ATime] = 0xFF;
            Registers[PTime] = 0xFF;
            Registers[WTime] = 0xFF;
            Registers[Id] = (byte)identity;
            ShowPin();
        }

        protected override int Address(byte first)
        {
            if((first & 0x80) == 0)
            {
                this.Log(LogLevel.Warning, "Byte 0x{0:X2} without the command bit ignored", first);
                return Unused;
            }
            var kind = first >> 5 & 3;
            if(kind == 3)
            {
                switch(first & 0x1F)
                {
                case 0x05: Put(Status, 5, false); break;
                case 0x06: Put(Status, 4, false); break;
                case 0x07: Put(Status, 4, false); Put(Status, 5, false); break;
                default: this.Log(LogLevel.Warning, "Special function 0x{0:X2} is not known", first & 0x1F); break;
                }
                ShowPin();
                return Unused;
            }
            if(kind == 2)
            {
                this.Log(LogLevel.Warning, "Reserved command kind in 0x{0:X2}", first);
            }
            increment = kind == 1;
            return first & 0x1F;
        }

        protected override int Next(int register) => increment && register < 0x1F ? register + 1 : register;

        protected override byte ReadRegister(int register) => register == Unused ? (byte)0 : Registers[register];

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case Id:
            case Status:
            case 0x14: case 0x15: case 0x16: case 0x17: case 0x18: case 0x19:
            case Unused:
                return;
            case Enable:
                Registers[Enable] = (byte)(value & 0x7F);
                Start();
                ShowPin();
                return;
            case ATime: case PTime: case WTime: case Config:
                Registers[register] = value;
                if(Converting)
                {
                    Start();
                }
                return;
            default:
                Registers[register] = value;
                return;
            }
        }

        protected override void Sample()
        {
            if(Bit(Enable, 1))
            {
                var steps = 256 - Registers[ATime];
                var full = Math.Min(65535, 1024 * steps);
                var gain = Gains[Registers[Control] & 3];
                var perCount = 0.49 * 52 / (2.73 * steps * gain);
                var ratio = Math.Max(0, InfraredRatio);
                var share = Math.Max(1 - 1.862 * ratio, 0.746 - 1.291 * ratio);
                var ch0 = share > 0 ? Illuminance / perCount / share : 0;
                var c0 = Clamp(ch0, 0, full);
                var c1 = Clamp(ch0 * ratio, 0, full);
                Little(0x14, c0);
                Little(0x16, c1);
                Put(Status, 0, true);
                var outside = c0 < (Registers[0x04] | Registers[0x05] << 8) || c0 > (Registers[0x06] | Registers[0x07] << 8);
                alsFaults = outside ? alsFaults + 1 : 0;
                var apers = Registers[Pers] & 0x0F;
                var needed = apers <= 3 ? Math.Max(1, apers) : 5 * (apers - 3);
                if(apers == 0 || alsFaults >= needed)
                {
                    Put(Status, 4, true);
                }
            }
            if(Bit(Enable, 2))
            {
                var p = Clamp(Proximity, 0, 1023);
                Little(0x18, p);
                Put(Status, 1, true);
                var outside = p < (Registers[0x08] | Registers[0x09] << 8) || p > (Registers[0x0A] | Registers[0x0B] << 8);
                proximityFaults = outside ? proximityFaults + 1 : 0;
                var ppers = Registers[Pers] >> 4;
                if(ppers == 0 || proximityFaults >= ppers)
                {
                    Put(Status, 5, true);
                }
            }
            ShowPin();
        }

        private void Start()
        {
            var enable = Registers[Enable];
            if((enable & 1) == 0 || (enable & 6) == 0)
            {
                StopSampling();
                return;
            }
            var cycle = 0.0;
            if((enable & 4) != 0)
            {
                cycle += Step * (256 - Registers[PTime]);
            }
            if((enable & 8) != 0)
            {
                cycle += Step * (256 - Registers[WTime]) * (Bit(Config, 1) ? 12 : 1);
            }
            if((enable & 2) != 0)
            {
                cycle += Step * (256 - Registers[ATime]);
            }
            Continuous(cycle);
        }

        private void ShowPin()
        {
            var active = Bit(Status, 4) && Bit(Enable, 4) || Bit(Status, 5) && Bit(Enable, 5);
            Interrupt.Set(!active);
        }

        private readonly int identity;
        private bool increment;
        private int alsFaults, proximityFaults;

        private const int Enable = 0x00;
        private const int ATime = 0x01;
        private const int PTime = 0x02;
        private const int WTime = 0x03;
        private const int Pers = 0x0C;
        private const int Config = 0x0D;
        private const int Control = 0x0F;
        private const int Id = 0x12;
        private const int Status = 0x13;
        private const int Unused = 0xFF;
        private const double Step = 0.00273;

        private static readonly int[] Gains = { 1, 8, 16, 120 };
    }
}
