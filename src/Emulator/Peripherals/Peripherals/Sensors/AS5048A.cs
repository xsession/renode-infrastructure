//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// ams AS5048A magnetic angle encoder, 14 bits, SPI (CPOL 0, data sampled on the falling edge; 16-bit frames, CSn high after
    /// each). Data sheet v1-11, SimpleFOC MagneticSensorSPI (AS5048_SPI):
    /// <list type="bullet">
    /// <item>A command frame: bit 15 even parity, bit 14 read, bits 13..0 the address. The answer to a read comes in the next
    /// frame: bit 15 parity, bit 14 EF (error flag), bits 13..0 the data. After a write command, the next frame is the data
    /// (parity, 0, 14 bits) and the frame after it answers with the register's old content... here: its new content.</item>
    /// <item>0000 NOP (answers 0), 0001 Clear Error Flag (answers bit 2 parity error, bit 1 invalid command, bit 0 framing
    /// error, and clears them and EF), 0003 programming control, 0016/0017 OTP zero position (bits 13..6 and 5..0), 3FFD
    /// diagnostics (COF 9, OCF 8, set after power-up, COMP high/low 11/10) and AGC (7..0), 3FFE magnitude, 3FFF angle
    /// (with the zero position subtracted).</item>
    /// </list>
    /// A frame with wrong parity sets EF and the parity error flag; a read of an address not listed sets the command-invalid
    /// flag. The AGC value and magnitude are <see cref="Agc"/> and <see cref="Magnitude"/>; OTP burning is not modelled
    /// (the zero registers are writable and stay until reset). That a write's next answer shows the old content, which the data
    /// sheet's frame diagram suggests, is not modelled.
    /// </summary>
    [Chip("AS5048A", 0)]
    public class AS5048A : SensorChip
    {
        public AS5048A(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("deg", 0, 360)] public double Angle { get; set; }

        public int Agc { get; set; } = 128;
        public int Magnitude { get; set; } = 4000;

        public override void Write(byte[] data)
        {
        }

        public override byte[] Read(int count = 1) => new byte[count];

        public override byte Transmit(byte data)
        {
            byte answer;
            if(bytes == 0)
            {
                incoming = data;
                answer = (byte)(outgoing >> 8);
            }
            else if(bytes == 1)
            {
                incoming = incoming << 8 | data;
                answer = (byte)outgoing;
            }
            else
            {
                answer = 0;
            }
            bytes++;
            return answer;
        }

        public override void FinishTransmission()
        {
            if(bytes == 2)
            {
                Frame(incoming);
            }
            else if(bytes != 0)
            {
                errors |= 1;                                            // framing error
                outgoing = WithParity(1 << 14);
            }
            bytes = 0;
        }

        protected override void PowerOn()
        {
            bytes = incoming = 0;
            errors = 0;
            zeroHigh = zeroLow = programming = 0;
            writeTo = -1;
            outgoing = 0;
        }

        protected override void Sample()
        {
        }

        private void Frame(int frame)
        {
            if(Parity(frame & 0x7FFF) != (frame >> 15 & 1))
            {
                errors |= 4;
                outgoing = WithParity(1 << 14);
                writeTo = -1;
                return;
            }
            if(writeTo >= 0)
            {
                var value = frame & 0x3FFF;
                switch(writeTo)
                {
                case 0x0003: programming = value & 0x49; break;
                case 0x0016: zeroHigh = value & 0xFF; break;
                case 0x0017: zeroLow = value & 0x3F; break;
                }
                outgoing = WithParity(Error | Register(writeTo));
                writeTo = -1;
                return;
            }
            var address = frame & 0x3FFF;
            if((frame & 0x4000) == 0)
            {
                if(address == 0x0003 || address == 0x0016 || address == 0x0017)
                {
                    writeTo = address;
                }
                outgoing = address == 0 ? 0 : WithParity(Error);
                return;
            }
            switch(address)
            {
            case 0x0000:
                outgoing = 0;
                break;
            case 0x0001:
                var flags = errors;
                errors = 0;
                outgoing = WithParity(flags);
                break;
            case 0x0003:
            case 0x0016:
            case 0x0017:
            case 0x3FFD:
            case 0x3FFE:
            case 0x3FFF:
                outgoing = WithParity(Error | Register(address));
                break;
            default:
                errors |= 2;
                outgoing = WithParity(1 << 14);
                break;
            }
        }

        private int Register(int address)
        {
            switch(address)
            {
            case 0x0003: return programming;
            case 0x0016: return zeroHigh;
            case 0x0017: return zeroLow;
            case 0x3FFD: return 0x0100 | Agc & 0xFF;
            case 0x3FFE: return Magnitude & 0x3FFF;
            case 0x3FFF:
                var raw = (int)System.Math.Round((Angle % 360 + 360) % 360 / 360 * 16384) & 0x3FFF;
                return raw - (zeroHigh << 6 | zeroLow) & 0x3FFF;
            default: return 0;
            }
        }

        private int Error => errors != 0 ? 1 << 14 : 0;

        private static int Parity(int value)
        {
            var p = 0;
            for(; value != 0; value >>= 1)
            {
                p ^= value & 1;
            }
            return p;
        }

        private static int WithParity(int value) => value | Parity(value & 0x7FFF) << 15;

        private int bytes, incoming, outgoing, errors, zeroHigh, zeroLow, programming, writeTo;
    }
}
