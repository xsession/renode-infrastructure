//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// MAX7219 / MAX7221 LED display driver, a chain of <paramref name="devices"/> (8x8 matrix modules or 8-digit
    /// 7-segment displays). Bit-banged (LedControl): inputs 0 DIN, 1 CLK, 2 LOAD/CS; 16-bit frames shift in MSB
    /// first on CLK rising, the first frame sent ends in the last device of the chain, and LOAD rising latches
    /// each device's frame. Or as an SPI slave (bytes while selected; the chip select rising ends it).
    /// Registers: 1-8 digits/rows, 9 decode mode (Code B), A intensity, B scan limit, C shutdown (1 = normal),
    /// F display test. <see cref="Matrix"/> renders device n as 8 rows of '#'/'.', <see cref="Digits"/> as
    /// 7-segment text.
    /// </summary>
    public class MAX7219 : IGPIOReceiver, ISPIPeripheral
    {
        public MAX7219(IMachine machine, int devices = 1)
        {
            this.devices = devices;
            regs = new byte[devices, 16];
            Reset();
        }

        public int Devices => devices;

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            shift.Clear();
            spiBytes.Clear();
            din = clk = load = false;
        }

        public bool Shutdown(int device) => (regs[device, 0xC] & 1) == 0;

        public int Intensity(int device) => regs[device, 0xA] & 0x0F;

        public byte Register(int device, int register) => regs[device, register & 15];

        /// <summary>Device n as 8 rows (digit registers 1-8) of '#' and '.', bit 7 first.</summary>
        public string Matrix(int device)
        {
            var sb = new StringBuilder();
            for(var r = 1; r <= 8; r++)
            {
                var v = Visible(device, r);
                for(var b = 7; b >= 0; b--)
                {
                    sb.Append(((v >> b) & 1) != 0 ? '#' : '.');
                }
                sb.Append('\n');
            }
            return sb.ToString();
        }

        /// <summary>Device n as 7-segment text, digit 7 (leftmost) first.</summary>
        public string Digits(int device)
        {
            var sb = new StringBuilder();
            var limit = regs[device, 0xB] & 7;
            for(var d = limit; d >= 0; d--)
            {
                var v = Visible(device, d + 1);
                var decode = ((regs[device, 9] >> d) & 1) != 0;
                if(decode)
                {
                    sb.Append("0123456789-EHLP "[v & 0x0F]);
                }
                else
                {
                    var idx = Array.IndexOf(Seg, (byte)(v & 0x7F));
                    sb.Append(idx >= 0 ? SegChars[idx] : '?');
                }
                if((v & 0x80) != 0)
                {
                    sb.Append('.');
                }
            }
            return sb.ToString();
        }

        public void OnGPIO(int number, bool value)
        {
            switch(number)
            {
            case 0: din = value; break;
            case 1:
                if(value && !clk)
                {
                    shift.Add(din);
                    if(shift.Count > 16 * devices)
                    {
                        shift.RemoveAt(0);
                    }
                }
                clk = value;
                break;
            case 2:
                if(value && !load)
                {
                    LatchBits();
                }
                else if(!value && load)
                {
                    shift.Clear();
                }
                load = value;
                break;
            default: break;
            }
        }

        public byte Transmit(byte data)
        {
            spiBytes.Add(data);
            return 0;
        }

        public void FinishTransmission()
        {
            var bits = new List<bool>();
            foreach(var b in spiBytes)
            {
                for(var i = 7; i >= 0; i--)
                {
                    bits.Add(((b >> i) & 1) != 0);
                }
            }
            spiBytes.Clear();
            shift.Clear();
            shift.AddRange(bits.Skip(Math.Max(0, bits.Count - 16 * devices)));
            LatchBits();
        }

        // the last 16 bits shifted in belong to the first device (nearest DIN)
        private void LatchBits()
        {
            var n = shift.Count / 16;
            for(var k = 0; k < n && k < devices; k++)
            {
                var offset = shift.Count - 16 * (k + 1);
                var word = 0;
                for(var i = 0; i < 16; i++)
                {
                    word = (word << 1) | (shift[offset + i] ? 1 : 0);
                }
                var reg = (word >> 8) & 0x0F;
                if(reg != 0)
                {
                    regs[k, reg] = (byte)word;
                }
            }
            shift.Clear();
        }

        private byte Visible(int device, int digit)
        {
            if((regs[device, 0xF] & 1) != 0)
            {
                return 0xFF;
            }
            if(Shutdown(device) || digit - 1 > (regs[device, 0xB] & 7))
            {
                return 0;
            }
            return regs[device, digit];
        }

        // segment byte DP A B C D E F G (bit 7..0) of the no-decode mode
        private static readonly byte[] Seg = { 0x7E, 0x30, 0x6D, 0x79, 0x33, 0x5B, 0x5F, 0x70, 0x7F, 0x7B, 0x77, 0x1F, 0x4E, 0x3D, 0x4F, 0x47, 0x01, 0x00, 0x37, 0x0E, 0x67 };
        private const string SegChars = "0123456789AbCdEF- HLP";

        private readonly int devices;
        private readonly byte[,] regs;
        private readonly List<bool> shift = new List<bool>();
        private readonly List<byte> spiBytes = new List<byte>();
        private bool din, clk, load;
    }
}
