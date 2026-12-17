//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// TI DAC8565: four 16-bit voltage outputs on SPI (mode 1), SYNC being the chip select.
    /// <list type="bullet">
    /// <item>A word of 24 bits, high bit first: bits 21, 20 how to load (00 into the buffer, 01 buffer and output, 10 buffer then all outputs
    /// from their buffers, 11 all: from the buffers, or with bit 18 the word's data), bits 18, 17 the channel A to D, bit 16 power-down
    /// with the mode in bits 15, 14 (01 1 kOhm, 10 100 kOhm, 11 open), 16 bits of data.</item>
    /// <item>It acts at the 24th clock; more bytes are ignored, SYNC rising earlier drops the word.</item>
    /// <item>01 2000, 01 0000, 01 1000: the internal 2.5 V reference off, automatic (off while all outputs are powered down), always on.</item>
    /// <item>GPIO inputs: 0 LDAC (a rising edge loads all outputs), 1 ENABLE (high: the serial port is ignored), 2 RST (low: all to zero
    /// scale, or midscale with RSTSEL), 3 RSTSEL (high: the data are two's complement).</item>
    /// </list>
    /// <see cref="VoltageA"/> to <see cref="VoltageD"/> are the outputs, 0 V when powered down; with the internal reference off,
    /// <see cref="Reference"/> is the voltage at VREFH (VREFL at ground). Not modelled: settling, the output's load, glitches.
    /// </summary>
    public class DAC8565 : ISPIPeripheral, IGPIOReceiver
    {
        public DAC8565(IMachine machine, bool rstsel = false)
        {
            this.rstsel = rstsel;
            Reset();
        }

        public double Reference { get; set; } = 2.5;
        public double VoltageA => Voltage(0);
        public double VoltageB => Voltage(1);
        public double VoltageC => Voltage(2);
        public double VoltageD => Voltage(3);
        /// <summary>The power-down mode of a channel: 0 on, 1 1 kOhm, 2 100 kOhm, 3 open.</summary>
        public int PowerDown(int channel) => mode[channel & 3];
        public int Code(int channel) => output[channel & 3];
        public bool InternalReference => referenceMode == 2 || referenceMode == 0 && Array.Exists(mode, m => m == 0);

        public void Reset()
        {
            var start = rstsel ? 0x8000 : 0;
            for(var i = 0; i < 4; i++)
            {
                buffer[i] = output[i] = start;
                bufferMode[i] = mode[i] = 0;
            }
            referenceMode = 0;
            FinishTransmission();
        }

        public byte Transmit(byte data)
        {
            if(enableHigh || resetLow)
            {
                return 0;
            }
            if(count < 3)
            {
                word = word << 8 | data;
                if(++count == 3)
                {
                    Execute(word);
                }
            }
            return 0;
        }

        public void FinishTransmission()
        {
            if(count > 0 && count < 3)
            {
                this.Log(LogLevel.Debug, "SYNC rose after {0} of 24 bits: the word is dropped", count * 8);
            }
            count = 0;
            word = 0;
        }

        public void OnGPIO(int number, bool value)
        {
            switch(number)
            {
            case 0:
                if(value && !ldac)
                {
                    LoadAll();
                }
                ldac = value;
                break;
            case 1:
                enableHigh = value;
                break;
            case 2:
                if(!value && !resetLow)
                {
                    Reset();
                }
                resetLow = !value;
                break;
            case 3:
                rstsel = value;
                break;
            }
        }

        private void Execute(int value)
        {
            int load = value >> 20 & 3, channel = value >> 17 & 3, data = value & 0xFFFF;
            var down = (value & 0x10000) != 0;
            if(down && load == 0 && channel == 0 && (data & 0xC000) == 0)
            {
                referenceMode = (data & 0x2000) != 0 ? 1 : (data & 0x1000) != 0 ? 2 : 0;
                return;
            }
            var code = rstsel ? data ^ 0x8000 : data;
            var how = down ? data >> 14 & 3 : 0;
            if(load == 3)
            {
                if((value & 0x40000) != 0)
                {
                    for(var i = 0; i < 4; i++)
                    {
                        Store(i, down, code, how);
                    }
                }
                LoadAll();
                return;
            }
            Store(channel, down, code, how);
            if(load == 1)
            {
                output[channel] = buffer[channel];
                mode[channel] = bufferMode[channel];
            }
            else if(load == 2)
            {
                LoadAll();
            }
        }

        private void Store(int channel, bool down, int code, int how)
        {
            if(!down)
            {
                buffer[channel] = code;
            }
            bufferMode[channel] = how;
        }

        private void LoadAll()
        {
            Array.Copy(buffer, output, 4);
            Array.Copy(bufferMode, mode, 4);
        }

        private double Voltage(int channel)
        {
            if(mode[channel] != 0)
            {
                return 0;
            }
            return (InternalReference ? 2.5 : Reference) * output[channel] / 65536;
        }

        private readonly int[] buffer = new int[4], output = new int[4], bufferMode = new int[4], mode = new int[4];
        private int count, word, referenceMode;
        private bool rstsel, ldac, enableHigh, resetLow;
    }
}
