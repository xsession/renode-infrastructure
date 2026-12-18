//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// MagnTek MT6701 magnetic angle encoder, 14 bits, I2C 0x06 and SSI. Data sheet rev 0.1, S-LABc MT6701 library,
    /// SimpleFOCDrivers MagneticSensorMT6701SSI:
    /// <list type="bullet">
    /// <item>I2C: 03 angle bits 13..6, 04 bits 5..0 in its bits 7..2. EEPROM fields at the S-LABc library's addresses (25,
    /// 29, 30-34, 38, 3E-40) are storage; 09 = 0xB3 then 0A = 0x05 programs them (kept as written).</item>
    /// <item>SSI over SPI (CSN low starts a frame of 24 clocks): D13..D0, Mg3..Mg0 (Mg1..0: 1 field too strong, 2 too weak;
    /// Mg2 push button; Mg3 loss of track), CRC6 (x^6 + x + 1, over the 18 bits). The chip changes DO on the rising edge;
    /// a host in SPI mode 2 (clock idles high, SimpleFOC) samples one edge before the first bit is out, so the bytes here
    /// carry one leading 0 before D13 and the frame's bits after it.</item>
    /// </list>
    /// Angle = D × 360 / 16384. Not found in the sources opened: the CRC's start value (0 here). The ABZ, UVW, PWM and
    /// analog outputs, zero and direction settings are not applied to the angle (the S-LABc fields are only storage).
    /// </summary>
    [Chip("MT6701", 0x06)]
    public class MT6701 : RegisterChip
    {
        public MT6701(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("deg", 0, 360)] public double Angle { get; set; }

        /// <summary>Mg3..Mg0 of the SSI frame.</summary>
        public int Status { get; set; }

        public override byte Transmit(byte data)
        {
            if(ssiBits == 0)
            {
                var raw = Raw;
                var payload = raw << 4 | Status & 0x0F;
                var frame = (long)payload << 6 | Crc6(payload);
                ssi = frame << 7;                                      // 24 bits after one leading 0, in 32 bits
            }
            var answer = (byte)(ssi >> 24 - ssiBits);
            ssiBits += 8;
            return answer;
        }

        public override void FinishTransmission()
        {
            ssiBits = 0;
            base.FinishTransmission();
        }

        protected override void PowerOn()
        {
            ssiBits = 0;
        }

        protected override byte ReadRegister(int register)
        {
            switch(register)
            {
            case 0x03:
                return (byte)(Raw >> 6);
            case 0x04:
                return (byte)((Raw & 0x3F) << 2);
            default:
                return Registers[register];
            }
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register != 0x03 && register != 0x04)
            {
                Registers[register] = value;
            }
        }

        protected override void Sample()
        {
        }

        private int Raw => (int)System.Math.Round((Angle % 360 + 360) % 360 / 360 * 16384) & 0x3FFF;

        private static int Crc6(int data)
        {
            var crc = 0;
            for(var bit = 17; bit >= 0; bit--)
            {
                var top = (crc >> 5 & 1) ^ (data >> bit & 1);
                crc = crc << 1 & 0x3F;
                if(top != 0)
                {
                    crc ^= 0x03;
                }
            }
            return crc;
        }

        private long ssi;
        private int ssiBits;
    }
}
