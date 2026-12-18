//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Microchip MCP4451 (and the 7-bit MCP4431, <c>bits</c> 7) quad volatile I2C digital potentiometer, I2C
    /// 0x2C-0x2F ("0101 1" + A1 A0). The I2C protocol, command byte and volatile register map are those of the family
    /// data sheet MCP444X/446X (DS22265A, 2010; the nonvolatile siblings - the volatile MCP443X/445X data sheet could not
    /// be fetched here):
    /// <list type="bullet">
    /// <item>Command byte (7.1, figure 7-1): AD3-AD0 (address), C1 C0 (00 write, 01 increment, 10 decrement, 11 read),
    /// D9 D8 (the data's top bits). A write sends the command byte and a data byte D7-D0 (wiper = D8:D0); several
    /// commands may follow in one transfer (continuous). Increment / decrement are one byte and move a wiper one step,
    /// not past 0 or full scale (256 for 8-bit, 128 for 7-bit). Values above full scale are clamped to full scale
    /// (assumed: the data sheet's handling of 257..3FFh was not checked).</item>
    /// <item>Volatile addresses (table 4-1): 00h wiper 0, 01h wiper 1, 06h wiper 2, 07h wiper 3, 04h TCON0, 0Ah TCON1
    /// (read/write, no inc/dec), 05h STATUS (read only). TCON (register 4-2): 4 bits per pot, RxHW (0 = forced to the
    /// shutdown configuration), RxA, RxW, RxB (1 = terminal connected); POR 1FFh. Wipers at POR: mid-scale (80h,
    /// 7-bit 40h; MCP433X/435X DS22242A table, the volatile SPI sibling). STATUS reads 180h (D8:D7 forced to 1, no
    /// WiperLock or EEPROM in the volatile part - an assumption).</item>
    /// <item>Read (7.5, figure 7-4): the device returns the 9 bits of the last address given in a valid command byte
    /// (00h after POR) as a high byte (0000 000 D8) and a low byte; continuous reads repeat it.</item>
    /// </list>
    /// Output: each pot is a divider between terminal A (<c>va</c> volts) and B (<c>vb</c>): VW = VB + (VA - VB) ·
    /// N / full scale (the 75 Ω wiper resistance and the load are neglected). A disconnected A or B leaves the wiper at
    /// the other terminal's voltage; a disconnected wiper, both ends open or RxHW = 0 (shutdown: A open, W tied to B)
    /// gives VB. With <c>adc</c> and <c>channel0..3</c> (-1 = not wired) the wiper voltages go to analog inputs.
    /// <see cref="Wiper"/>(n), <see cref="WiperVoltage"/>(n), <see cref="Resistance"/>(n) (R_WB), <see cref="Tcon0"/>,
    /// <see cref="Tcon1"/>, <see cref="Commands"/>.
    /// </summary>
    public class MCP4451 : II2CPeripheral
    {
        public MCP4451(IMachine machine, int bits = 8, double rab = 10000, double va = 5.0, double vb = 0.0,
            IAnalogInputs adc = null, int channel0 = -1, int channel1 = -1, int channel2 = -1, int channel3 = -1)
        {
            if(bits != 7 && bits != 8)
            {
                throw new ConstructionException("MCP4451: bits is 7 (MCP4431) or 8 (MCP4451)");
            }
            fullScale = 1 << bits;
            Rab = rab;
            Va = va;
            Vb = vb;
            this.adc = adc;
            channels = new[] { channel0, channel1, channel2, channel3 };
            Reset();
        }

        public double Rab { get; set; }
        public double Va { get; set; }
        public double Vb { get; set; }
        public int Commands { get; private set; }
        public int Tcon0 => tcon[0];
        public int Tcon1 => tcon[1];

        public int Wiper(int pot) => wiper[pot & 3];

        public double Resistance(int pot) => Rab * wiper[pot & 3] / fullScale;

        public double WiperVoltage(int pot)
        {
            pot &= 3;
            var t = (tcon[pot / 2] >> (4 * (pot % 2))) & 0xF;
            bool hw = (t & 8) != 0, a = (t & 4) != 0, w = (t & 2) != 0, b = (t & 1) != 0;
            if(!hw || !w || (!a && !b))
            {
                return Vb;
            }
            if(!a)
            {
                return Vb;
            }
            if(!b)
            {
                return Va;
            }
            return Vb + (Va - Vb) * wiper[pot] / fullScale;
        }

        public void Reset()
        {
            for(var i = 0; i < 4; i++)
            {
                wiper[i] = fullScale / 2;
            }
            tcon[0] = tcon[1] = 0x1FF;
            pointer = 0;
            Commands = 0;
            Drive();
        }

        public void Write(byte[] data)
        {
            var i = 0;
            while(i < data.Length)
            {
                var cmd = data[i++];
                var address = cmd >> 4;
                var op = (cmd >> 2) & 3;
                var pot = PotOf(address);
                var isTcon = address == 0x04 || address == 0x0A;
                if(pot < 0 && !isTcon && address != 0x05)
                {
                    return;                     // not a volatile address: NACK, the rest of the transfer is ignored
                }
                switch(op)
                {
                case 0:
                    if(i >= data.Length || address == 0x05)
                    {
                        return;
                    }
                    var value = ((cmd & 1) << 8) | data[i++];
                    if(pot >= 0)
                    {
                        wiper[pot] = Math.Min(value, fullScale);
                    }
                    else
                    {
                        tcon[address == 0x04 ? 0 : 1] = value | 0x100;
                    }
                    break;
                case 1:
                case 2:
                    if(pot < 0)
                    {
                        return;
                    }
                    wiper[pot] = Math.Max(0, Math.Min(fullScale, wiper[pot] + (op == 1 ? 1 : -1)));
                    break;
                case 3:
                    break;
                }
                pointer = address;
                Commands++;
            }
            Drive();
        }

        public byte[] Read(int count = 1)
        {
            var value = ValueAt(pointer);
            var result = new byte[count];
            for(var k = 0; k < count; k++)
            {
                result[k] = (byte)(readHigh ? (value >> 8) & 1 : value & 0xFF);
                readHigh = !readHigh;
            }
            return result;
        }

        public void FinishTransmission()
        {
            readHigh = true;
        }

        private int ValueAt(int address)
        {
            var pot = PotOf(address);
            if(pot >= 0)
            {
                return wiper[pot];
            }
            switch(address)
            {
            case 0x04: return tcon[0];
            case 0x0A: return tcon[1];
            case 0x05: return 0x180;
            default: return 0;
            }
        }

        private static int PotOf(int address)
        {
            switch(address)
            {
            case 0x00: return 0;
            case 0x01: return 1;
            case 0x06: return 2;
            case 0x07: return 3;
            default: return -1;
            }
        }

        private void Drive()
        {
            if(adc == null)
            {
                return;
            }
            for(var p = 0; p < 4; p++)
            {
                if(channels[p] >= 0)
                {
                    adc.SetVoltage(channels[p], WiperVoltage(p));
                }
            }
        }

        private readonly int fullScale;
        private readonly IAnalogInputs adc;
        private readonly int[] channels;
        private readonly int[] wiper = new int[4];
        private readonly int[] tcon = new int[2];
        private int pointer;
        private bool readHigh = true;
    }
}
