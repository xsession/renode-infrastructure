//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Microchip dual SPI voltage-output DACs: MCP4902/4912/4922 (8/10/12 bit, external VREFA/VREFB; data sheet
    /// DS22250A, 2010) and MCP4802/4812/4822 (8/10/12 bit, internal 2.048 V reference; data sheet DS20002249B,
    /// 2010-2015). Constructor <c>chip</c> picks the part.
    /// <list type="bullet">
    /// <item>Write command (section 5.2, registers 5-1..5-3): 16 bits, MSB first, clocked in on SCK rising edges in
    /// SPI mode 0,0 or 1,1 while CS is low: bit 15 A/B (1 = DACB), bit 14 BUF (MCP49x2: VREF input buffer; MCP48x2:
    /// don't care), bit 13 GA (1 = 1x, 0 = 2x), bit 12 SHDN (0 = shut the selected channel down), bits 11-0 data,
    /// left aligned (10-bit: D9-D0 in bits 11-2, 8-bit: D7-D0 in bits 11-4). Clocks after the 16th are ignored; if CS
    /// rises before 16 clocks the write is aborted (<see cref="Aborted"/>). The device cannot be read (SDO is not
    /// driven: 0xFF is returned).</item>
    /// <item>The word goes to the selected channel's input register at the CS rise; LDAC (GPIO input 0) low moves
    /// both input registers to the outputs (3.5: "when this pin is low, both VOUTA and VOUTB are updated"; tied low
    /// = update at the CS rise). <c>ldac</c> is the level of an unwired LDAC (false = tied to VSS, as most
    /// breakouts do).</item>
    /// <item>VOUT = G · VREF · D / 2^n (register 5-1). The output is limited to the supply (<c>vdd</c>); the 10 mV /
    /// VDD-40 mV swing limits of the electrical tables are not modelled. MCP48x2: VREF = 2.048 V (internal).</item>
    /// <item>Shutdown: the SHDN bit (per channel, latched with the output registers) or the SHDN pin (GPIO input 1,
    /// low = both channels; unwired = <c>shdn</c>, high): the output is switched to a 500 kΩ load to ground (4.0),
    /// shown here as 0 V. Leaving shutdown restores the last output value (a new write with SHDN = 1).</item>
    /// </list>
    /// The outputs go to an <see cref="IAnalogInputs"/> (<c>adc</c>, <c>channelA</c>/<c>channelB</c>, -1 = not
    /// wired). For tests: <see cref="CodeA"/>/<see cref="CodeB"/>, <see cref="VoltageA"/>/<see cref="VoltageB"/>,
    /// <see cref="Writes"/>, <see cref="Aborted"/>, <see cref="Updates"/> (LDAC transfers).
    /// </summary>
    public class MCP4922 : ISPIPeripheral, IGPIOReceiver
    {
        public MCP4922(IMachine machine, string chip = "MCP4922", IAnalogInputs adc = null, int channelA = -1, int channelB = -1,
            double vrefA = 5.0, double vrefB = 5.0, double vdd = 5.0, bool ldac = false, bool shdn = true)
        {
            Chip = chip.ToUpperInvariant();
            switch(Chip)
            {
            case "MCP4902": bits = 8; internalRef = false; break;
            case "MCP4912": bits = 10; internalRef = false; break;
            case "MCP4922": bits = 12; internalRef = false; break;
            case "MCP4802": bits = 8; internalRef = true; break;
            case "MCP4812": bits = 10; internalRef = true; break;
            case "MCP4822": bits = 12; internalRef = true; break;
            default:
                throw new ConstructionException("MCP4922: chip is MCP4902, MCP4912, MCP4922, MCP4802, MCP4812 or MCP4822");
            }
            this.adc = adc;
            channels = new[] { channelA, channelB };
            VrefA = vrefA;
            VrefB = vrefB;
            Vdd = vdd;
            ldacDefault = ldac;
            shdnDefault = shdn;
            Reset();
        }

        public string Chip { get; }
        public double VrefA { get; set; }
        public double VrefB { get; set; }
        public double Vdd { get; set; }

        public int CodeA => output[0].Code;
        public int CodeB => output[1].Code;
        public int GainA => output[0].Gain;
        public int GainB => output[1].Gain;
        public bool ShutdownA => output[0].Shutdown || !shdnPin;
        public bool ShutdownB => output[1].Shutdown || !shdnPin;
        public double VoltageA => Voltage(0);
        public double VoltageB => Voltage(1);
        public int Writes { get; private set; }
        public int Aborted { get; private set; }
        public int Updates { get; private set; }

        public void Reset()
        {
            // POR (4.2.3): the DACs are held in reset (shut down) until a write command arrives
            for(var i = 0; i < 2; i++)
            {
                input[i] = new Register { Shutdown = true, Gain = 2 };
                output[i] = input[i];
            }
            received.Clear();
            ldacPin = ldacDefault;
            shdnPin = shdnDefault;
            Writes = Aborted = Updates = 0;
            Drive();
        }

        public byte Transmit(byte data)
        {
            if(received.Count < 2)
            {
                received.Add(data);
            }
            return 0xFF;
        }

        public void FinishTransmission()
        {
            if(received.Count < 2)
            {
                if(received.Count > 0)
                {
                    Aborted++;
                }
                received.Clear();
                return;
            }
            var word = received[0] << 8 | received[1];
            received.Clear();
            var ch = (word >> 15) & 1;
            var data = (word & 0xFFF) >> (12 - bits);
            input[ch] = new Register { Code = data, Gain = (word & 0x2000) != 0 ? 1 : 2, Shutdown = (word & 0x1000) == 0 };
            Writes++;
            if(!ldacPin)
            {
                Transfer();
            }
        }

        public void OnGPIO(int number, bool value)
        {
            switch(number)
            {
            case 0:
                var falling = ldacPin && !value;
                ldacPin = value;
                if(falling)
                {
                    Transfer();
                }
                break;
            case 1:
                shdnPin = value;
                Drive();
                break;
            }
        }

        private void Transfer()
        {
            output[0] = input[0];
            output[1] = input[1];
            Updates++;
            Drive();
        }

        private double Voltage(int ch)
        {
            var r = output[ch];
            if(r.Shutdown || !shdnPin)
            {
                return 0;
            }
            var vref = internalRef ? 2.048 : ch == 0 ? VrefA : VrefB;
            return Math.Min(Vdd, r.Gain * vref * r.Code / (1 << bits));
        }

        private void Drive()
        {
            for(var ch = 0; ch < 2; ch++)
            {
                if(adc != null && channels[ch] >= 0)
                {
                    adc.SetVoltage(channels[ch], Voltage(ch));
                }
            }
        }

        private struct Register
        {
            public int Code;
            public int Gain;
            public bool Shutdown;
        }

        private readonly IAnalogInputs adc;
        private readonly int[] channels;
        private readonly int bits;
        private readonly bool internalRef, ldacDefault, shdnDefault;
        private readonly Register[] input = new Register[2], output = new Register[2];
        private readonly List<byte> received = new List<byte>();
        private bool ldacPin, shdnPin;
    }
}
