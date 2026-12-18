//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>A device that obeys I2C general-call commands (second byte after address 0x00), see <see cref="I2CGeneralCall"/>.</summary>
    public interface IGeneralCallTarget
    {
        void GeneralCall(byte command);
    }

    /// <summary>
    /// The I2C general-call address (0x00): register it at the controller's address 0 and give it to the devices that
    /// answer general calls (their <c>generalCall</c> parameter); every byte written to address 0 is passed to each.
    /// </summary>
    public class I2CGeneralCall : II2CPeripheral
    {
        public void Attach(IGeneralCallTarget target)
        {
            targets.Add(target);
        }

        public int Calls { get; private set; }

        public void Reset()
        {
            Calls = 0;
        }

        public void Write(byte[] data)
        {
            foreach(var b in data)
            {
                Calls++;
                foreach(var t in targets)
                {
                    t.GeneralCall(b);
                }
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = 0xFF;
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        private readonly List<IGeneralCallTarget> targets = new List<IGeneralCallTarget>();
    }

    /// <summary>
    /// Microchip MCP4728 quad 12-bit DAC with EEPROM (I2C 1100 A2 A1 A0 = 0x60-0x67, factory 000; the address is the
    /// registration and <c>addressBits</c> the A2..A0 the chip reports). From the data sheet DS22187E:
    /// <list type="bullet">
    /// <item>Per channel A-D: input register and EEPROM, each with VREF (0 = VDD, 1 = internal 2.048 V), PD1 PD0
    /// (00 normal, 01/10/11 = 1 k / 100 k / 500 k to ground), GX (gain 1/2, only with the internal reference) and the
    /// 12-bit code; and the output register (what V_OUT shows). V_OUT = 2.048 V x code / 4096 x gain, or VDD x code /
    /// 4096; 0 V in power-down. Factory EEPROM: VREF = 1, PD 00, GX 0, code 0 (table 4-2).</item>
    /// <item>Fast write (C2 C1 = 00): pairs "0 0 PD1 PD0 D11-D8", "D7-D0" for channels A, B, C, D in turn (VREF and GX
    /// unchanged, UDAC not used).</item>
    /// <item>Multi-write (01000 DAC1 DAC0 UDAC): 3-byte groups "01000 DAC1 DAC0 UDAC", "VREF PD1 PD0 GX D11-D8",
    /// "D7-D0", any channel each; input registers only. Sequential write (01010 DAC1 DAC0 UDAC, then 2-byte groups from
    /// that channel to D, at most 10 bytes) and single write (01011 DAC1 DAC0 UDAC + 2 bytes): input registers and
    /// EEPROM; the EEPROM write starts after the last byte and takes <see cref="EepromWriteTime"/> (25 ms typical,
    /// 50 ms max), RDY/BSY reads 0 meanwhile (also the RDY/BSY GPIO output 0, open drain, low while busy).</item>
    /// <item>Write VREF (100x VA VB VC VD), power-down (101x PDA1 PDA0 PDB1 PDB0, PDC1 PDC0 PDD1 PDD0 xxxx) and gain
    /// (110x GA GB GC GD): input registers, outputs updated at once.</item>
    /// <item>Output update (table 4-5): LDAC low = every channel's output follows its input register after each
    /// write; LDAC high and UDAC 0 = the written channel; LDAC going high-to-low copies all four; general call software
    /// update (0x08) copies all four; general call reset (0x06) and power-on load the EEPROM into input and output
    /// registers; general call wake-up (0x09) clears the PD bits.</item>
    /// <item>Read: 24 bytes, per channel 3 bytes of the input register then 3 bytes of EEPROM, first byte "RDY/BSY POR
    /// DAC1 DAC0 0 A2 A1 A0", then "VREF PD1 PD0 GX D11-D8", "D7-D0".</item>
    /// </list>
    /// LDAC is GPIO input 0 (unconnected = low: the Adafruit breakout ties it low; set <c>ldac: true</c> for a pin that
    /// idles high). Analog outputs: <see cref="Voltage"/> per channel, and with <c>adc</c> + <c>channelA..D</c> (-1 = not
    /// wired) the voltages go to those ADC inputs. Not modelled: the write-address-bits command (011) and the general
    /// call read-address command (0x0C), which need LDAC timed against the I2C clock (they are logged and ignored);
    /// EEPROM-writing commands while busy are ignored (assumed: the data sheet does not say what happens).
    /// </summary>
    public class MCP4728 : II2CPeripheral, IGeneralCallTarget, INumberedGPIOOutput, IGPIOReceiver
    {
        public MCP4728(IMachine machine, double vdd = 5.0, int addressBits = 0, I2CGeneralCall generalCall = null,
            IAnalogInputs adc = null, int channelA = -1, int channelB = -1, int channelC = -1, int channelD = -1, bool ldac = false)
        {
            this.machine = machine;
            Vdd = vdd;
            AddressBits = addressBits & 7;
            this.adc = adc;
            adcChannels = new[] { channelA, channelB, channelC, channelD };
            ldacIdle = ldac;
            Connections = new Dictionary<int, IGPIO> { { 0, new GPIO() } };
            for(var c = 0; c < 4; c++)
            {
                eeprom[c] = new Channel { Vref = 1 };
            }
            generalCall?.Attach(this);
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public double Vdd { get; set; }

        public int AddressBits { get; }

        public double EepromWriteTime { get; set; } = 0.025;

        public bool Busy { get; private set; }

        public bool Ldac => ldacLevel;

        public int EepromWrites { get; private set; }

        /// <summary>Output voltage of channel 0-3 (A-D).</summary>
        public double Voltage(int channel)
        {
            if(channel < 0 || channel > 3)
            {
                return 0;
            }
            var o = output[channel];
            if(o.PowerDown != 0)
            {
                return 0;
            }
            var reference = o.Vref == 1 ? 2.048 * (o.Gain == 1 ? 2 : 1) : Vdd;
            return Math.Min(Vdd, reference * o.Code / 4096.0);
        }

        public int Code(int channel) => channel >= 0 && channel < 4 ? output[channel].Code : -1;

        public int InputCode(int channel) => channel >= 0 && channel < 4 ? input[channel].Code : -1;

        public int EepromCode(int channel) => channel >= 0 && channel < 4 ? eeprom[channel].Code : -1;

        /// <summary>Channel configuration as text, e.g. "VREF=1 PD=0 GX=1 CODE=2048" (output register).</summary>
        public string Config(int channel)
        {
            if(channel < 0 || channel > 3)
            {
                return "";
            }
            var o = output[channel];
            return $"VREF={o.Vref} PD={o.PowerDown} GX={o.Gain} CODE={o.Code}";
        }

        public void Reset()
        {
            Busy = false;
            ldacLevel = ldacIdle;
            readIndex = 0;
            LoadEeprom();
            Connections[0].Set(true);
        }

        public void GeneralCall(byte command)
        {
            switch(command)
            {
            case 0x06:
                LoadEeprom();
                break;
            case 0x09:
                for(var c = 0; c < 4; c++)
                {
                    input[c].PowerDown = 0;
                    output[c].PowerDown = 0;
                }
                UpdateOutputs();
                break;
            case 0x08:
                for(var c = 0; c < 4; c++)
                {
                    output[c] = input[c];
                }
                UpdateOutputs();
                break;
            case 0x0C:
                this.Log(LogLevel.Warning, "general call read address bits: not modelled");
                break;
            }
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0)
            {
                return;
            }
            if(ldacLevel && !value)
            {
                for(var c = 0; c < 4; c++)
                {
                    output[c] = input[c];
                }
                UpdateOutputs();
            }
            ldacLevel = value;
        }

        public void Write(byte[] data)
        {
            readIndex = 0;
            if(data.Length == 0)
            {
                return;
            }
            var first = data[0];
            if((first & 0xC0) == 0x00)
            {
                FastWrite(data);
            }
            else if((first & 0xF8) == 0x40)
            {
                MultiWrite(data);
            }
            else if((first & 0xF8) == 0x50)
            {
                SequentialWrite(data);
            }
            else if((first & 0xF8) == 0x58)
            {
                SingleWrite(data);
            }
            else if((first & 0xE0) == 0x60)
            {
                this.Log(LogLevel.Warning, "write I2C address bits: not modelled (needs LDAC timed to the clock)");
            }
            else if((first & 0xE0) == 0x80)
            {
                for(var c = 0; c < 4; c++)
                {
                    input[c].Vref = (first >> (3 - c)) & 1;
                }
                AllOutputs();
            }
            else if((first & 0xE0) == 0xA0)
            {
                if(data.Length >= 2)
                {
                    var bits = (first & 0x0F) << 4 | data[1] >> 4;
                    for(var c = 0; c < 4; c++)
                    {
                        input[c].PowerDown = (bits >> (6 - 2 * c)) & 3;
                    }
                    AllOutputs();
                }
            }
            else if((first & 0xE0) == 0xC0)
            {
                for(var c = 0; c < 4; c++)
                {
                    input[c].Gain = (first >> (3 - c)) & 1;
                }
                AllOutputs();
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                var k = readIndex % 24;
                var channel = k / 6;
                var ee = (k % 6) >= 3;
                var reg = ee ? eeprom[channel] : input[channel];
                switch(k % 3)
                {
                case 0:
                    r[i] = (byte)((Busy ? 0 : 0x80) | 0x40 | channel << 4 | AddressBits);
                    break;
                case 1:
                    r[i] = (byte)(reg.Vref << 7 | reg.PowerDown << 5 | reg.Gain << 4 | (reg.Code >> 8));
                    break;
                default:
                    r[i] = (byte)reg.Code;
                    break;
                }
                readIndex++;
            }
            return r;
        }

        public void FinishTransmission()
        {
            readIndex = 0;
        }

        private void FastWrite(byte[] d)
        {
            for(var i = 0; i + 1 < d.Length && i / 2 < 4; i += 2)
            {
                var c = i / 2;
                input[c].PowerDown = (d[i] >> 4) & 3;
                input[c].Code = (d[i] & 0x0F) << 8 | d[i + 1];
                if(!ldacLevel)
                {
                    output[c] = input[c];
                }
            }
            UpdateOutputs();
        }

        private void MultiWrite(byte[] d)
        {
            for(var i = 0; i + 2 < d.Length; i += 3)
            {
                var c = (d[i] >> 1) & 3;
                SetInput(c, d[i + 1], d[i + 2]);
                Upload(c, (d[i] & 1) == 0);
            }
            UpdateOutputs();
        }

        private void SequentialWrite(byte[] d)
        {
            var start = (d[0] >> 1) & 3;
            var udac = (d[0] & 1) == 0;
            var written = new List<int>();
            for(int i = 1, c = start; i + 1 < d.Length && i < 10 && c < 4; i += 2, c++)
            {
                SetInput(c, d[i], d[i + 1]);
                Upload(c, udac);
                written.Add(c);
            }
            UpdateOutputs();
            StartEepromWrite(written);
        }

        private void SingleWrite(byte[] d)
        {
            if(d.Length < 3)
            {
                return;
            }
            var c = (d[0] >> 1) & 3;
            SetInput(c, d[1], d[2]);
            Upload(c, (d[0] & 1) == 0);
            UpdateOutputs();
            StartEepromWrite(new List<int> { c });
        }

        private void SetInput(int c, byte config, byte low)
        {
            input[c].Vref = config >> 7;
            input[c].PowerDown = (config >> 5) & 3;
            input[c].Gain = (config >> 4) & 1;
            input[c].Code = (config & 0x0F) << 8 | low;
        }

        private void Upload(int c, bool udac)
        {
            if(!ldacLevel)
            {
                for(var k = 0; k < 4; k++)
                {
                    output[k] = input[k];
                }
            }
            else if(udac)
            {
                output[c] = input[c];
            }
        }

        private void AllOutputs()
        {
            for(var c = 0; c < 4; c++)
            {
                output[c] = input[c];
            }
            UpdateOutputs();
        }

        private void StartEepromWrite(List<int> channels)
        {
            if(Busy)
            {
                this.Log(LogLevel.Warning, "EEPROM write while busy: ignored");
                return;
            }
            Busy = true;
            Connections[0].Set(false);
            var values = new List<(int, Channel)>();
            foreach(var c in channels)
            {
                values.Add((c, input[c]));
            }
            PartTime.After(machine, EepromWriteTime, () =>
            {
                foreach(var (c, v) in values)
                {
                    eeprom[c] = v;
                }
                EepromWrites++;
                Busy = false;
                Connections[0].Set(true);
            });
        }

        private void LoadEeprom()
        {
            for(var c = 0; c < 4; c++)
            {
                input[c] = eeprom[c];
                output[c] = eeprom[c];
            }
            UpdateOutputs();
        }

        private void UpdateOutputs()
        {
            if(adc == null)
            {
                return;
            }
            for(var c = 0; c < 4; c++)
            {
                if(adcChannels[c] >= 0)
                {
                    adc.SetVoltage(adcChannels[c], Voltage(c));
                }
            }
        }

        private struct Channel
        {
            public int Vref;
            public int PowerDown;
            public int Gain;
            public int Code;
        }

        private readonly IMachine machine;
        private readonly IAnalogInputs adc;
        private readonly int[] adcChannels;
        private readonly bool ldacIdle;
        private readonly Channel[] input = new Channel[4], output = new Channel[4], eeprom = new Channel[4];
        private bool ldacLevel;
        private int readIndex;
    }
}
