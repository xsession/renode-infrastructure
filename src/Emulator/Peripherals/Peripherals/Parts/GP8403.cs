//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Guestgood GP8403 dual 12-bit I2C DAC with 0-5 V / 0-10 V outputs (DFRobot DFR0971 "2-Channel I2C 0-10V DAC",
    /// Adafruit 6516; I2C 0x58-0x5F by the A2..A0 jumpers). The maker's data sheet is a scanned image; the protocol
    /// is taken from the driver people use, DFRobot_GP8403 (MIT, DFRobot 2021: OUTPUT_RANGE = 0x01,
    /// GP8302_CONFIG_CURRENT_REG = 0x02, eOutputRange5V = 0x00, eOutputRange10V = 0x11, address 0x58) and the facts
    /// quoted from the data sheet in the Adafruit guide (12-bit codes 0x000-0xFFF, VOUT = DATA / 0xFFF x full scale):
    /// <list type="bullet">
    /// <item>Write register 0x01, one byte: 0x00 = 0-5 V, 0x11 = 0-10 V range (both channels). Other values are
    /// ignored here (not defined by the sources).</item>
    /// <item>Write register 0x02: channel 0 data, low byte then high byte, the 12-bit code left aligned (code &lt;&lt; 4,
    /// the low 4 bits of the low byte are ignored); register 0x04: channel 1. Further pairs after the first continue
    /// with the next channel (the driver's "both channels" write sends register 0x02 and two pairs).</item>
    /// <item>The "store to non-volatile memory" sequence is a bit-banged pattern that is not an I2C transfer and is not
    /// modelled; power-up range and codes are constructor arguments (<c>range10V</c>, both codes 0) - the sources do
    /// not give the power-up state.</item>
    /// </list>
    /// <see cref="Voltage0"/>/<see cref="Voltage1"/>, <see cref="Code0"/>/<see cref="Code1"/>, <see cref="FullScale"/>,
    /// <see cref="Writes"/>. With <c>adc</c> and a channel (-1 = not wired) the output divided by <c>divider</c>
    /// (e.g. 2 for a 10 V output into a 5 V ADC through a 1:1 divider) goes to that analog input.
    /// </summary>
    public class GP8403 : II2CPeripheral
    {
        public GP8403(IMachine machine, bool range10V = false, IAnalogInputs adc = null, int channel0 = -1, int channel1 = -1,
            double divider = 1.0)
        {
            rangeDefault = range10V;
            this.adc = adc;
            channels = new[] { channel0, channel1 };
            Divider = divider;
            Reset();
        }

        public double FullScale => range10 ? 10.0 : 5.0;
        public int Code0 => codes[0];
        public int Code1 => codes[1];
        public double Voltage0 => FullScale * codes[0] / 0xFFF;
        public double Voltage1 => FullScale * codes[1] / 0xFFF;
        public double Divider { get; set; }
        public int Writes { get; private set; }

        public void Reset()
        {
            range10 = rangeDefault;
            codes[0] = codes[1] = 0;
            Writes = 0;
            Drive();
        }

        public void Write(byte[] data)
        {
            if(data.Length < 2)
            {
                return;
            }
            switch(data[0])
            {
            case 0x01:
                if(data[1] == 0x00 || data[1] == 0x11)
                {
                    range10 = data[1] == 0x11;
                }
                break;
            case 0x02:
            case 0x04:
                var ch = data[0] == 0x02 ? 0 : 1;
                for(var i = 1; i + 1 < data.Length && ch < 2; i += 2, ch++)
                {
                    codes[ch] = ((data[i + 1] << 8) | data[i]) >> 4;
                    Writes++;
                }
                break;
            }
            Drive();
        }

        public byte[] Read(int count = 1)
        {
            return new byte[count];
        }

        public void FinishTransmission()
        {
        }

        private void Drive()
        {
            if(adc == null)
            {
                return;
            }
            if(channels[0] >= 0)
            {
                adc.SetVoltage(channels[0], Voltage0 / Divider);
            }
            if(channels[1] >= 0)
            {
                adc.SetVoltage(channels[1], Voltage1 / Divider);
            }
        }

        private readonly IAnalogInputs adc;
        private readonly int[] channels;
        private readonly bool rangeDefault;
        private readonly int[] codes = new int[2];
        private bool range10;
    }
}
