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
    /// <summary>
    /// Microchip MCP4725 12-bit DAC with EEPROM (I2C 0x60-0x67: device code 1100, A2/A1 set at the factory - A0 parts
    /// 0x60/0x61, A1 0x62/0x63 (Adafruit's default 0x62), A2 0x64/0x65 - and the A0 pin). From the data sheet DS22039D:
    /// <list type="bullet">
    /// <item>Fast mode write (C2 C1 = 00): 2 bytes "0 0 PD1 PD0 D11-D8", "D7-D0"; repeated pairs update the DAC again.</item>
    /// <item>Write DAC register (C2 C1 C0 = 010) and write DAC register + EEPROM (011): 3 bytes "C2 C1 C0 x x PD1 PD0 x",
    /// "D11-D4", "D3-D0 x x x x"; repeated 3-byte groups update again; partial groups are ignored; 1xx is reserved
    /// (ignored). An EEPROM write takes <see cref="EepromWriteTime"/> (25 ms typical); RDY/BSY reads 0 meanwhile and
    /// every write command is ignored.</item>
    /// <item>Read: 5 bytes (repeated): status "RDY/BSY POR x x x PD1 PD0 x", DAC "D11-D4", "D3-D0 0000", EEPROM
    /// "x PD1 PD0 x D11-D8", "D7-D0".</item>
    /// <item>V_OUT = VDD * code / 4096 (VDD is the reference). PD1 PD0 = 01/10/11: power-down, the output is switched
    /// to 1 k / 100 k / 500 k to ground (so 0 V). Reset (POR, Renode machine reset or <see cref="GeneralCallReset"/>)
    /// loads the DAC register and PD bits from the EEPROM, which keeps its contents (factory default 0x800, PD 00 =
    /// mid-scale). <see cref="GeneralCallWakeUp"/> clears the PD bits.</item>
    /// </list>
    /// Analog output: <see cref="Voltage"/>, and with <c>adc</c>/<c>channel</c> the voltage is written to that ADC input
    /// (any <see cref="IAnalogInputs"/>, like <see cref="AnalogSensor"/>). For tests, the codes written since reset are
    /// summarised (<see cref="Writes"/>, <see cref="MinCode"/>, <see cref="MaxCode"/>, <see cref="MaxStep"/>,
    /// <see cref="MaxVoltage"/>, <see cref="RecentCodes"/>).
    /// Assumed (the data sheet does not define it): the POR status bit reads 1 while powered; the I2C general call
    /// (address 0) is not routed by Renode buses, so the general-call commands are monitor methods here.
    /// </summary>
    public class MCP4725 : II2CPeripheral
    {
        public MCP4725(IMachine machine, IAnalogInputs adc = null, int channel = 0, double vdd = 5.0, int eepromCode = 0x800, int eepromPowerDown = 0)
        {
            this.machine = machine;
            this.adc = adc;
            this.channel = channel;
            Vdd = vdd;
            EepromCode = eepromCode & 0xFFF;
            EepromPowerDown = eepromPowerDown & 3;
            Reset();
        }

        public double Vdd
        {
            get => vdd;
            set
            {
                vdd = value;
                UpdateOutput();
            }
        }

        /// <summary>EEPROM write time in seconds (data sheet: 25 ms typical, 50 ms max).</summary>
        public double EepromWriteTime { get; set; } = 0.025;

        /// <summary>The DAC register code (0-4095).</summary>
        public int Code { get; private set; }

        /// <summary>The DAC register's power-down bits PD1 PD0 (0 = normal).</summary>
        public int PowerDown { get; private set; }

        public int EepromCode { get; private set; }

        public int EepromPowerDown { get; private set; }

        public bool EepromBusy { get; private set; }

        /// <summary>The output voltage (0 V in power-down).</summary>
        public double Voltage { get; private set; }

        /// <summary>The resistor from V_OUT to ground in power-down (ohms), 0 in normal mode.</summary>
        public double PowerDownResistance => PowerDown == 1 ? 1e3 : PowerDown == 2 ? 100e3 : PowerDown == 3 ? 500e3 : 0;

        public int Writes { get; private set; }

        public int EepromWrites { get; private set; }

        public int MinCode { get; private set; }

        public int MaxCode { get; private set; }

        /// <summary>The largest change of the DAC code between two consecutive writes.</summary>
        public int MaxStep { get; private set; }

        public double MaxVoltage { get; private set; }

        /// <summary>The last (up to) 16 codes written, oldest first.</summary>
        public string RecentCodes => string.Join(",", recent);

        public void ClearStats()
        {
            Writes = EepromWrites = 0;
            MinCode = int.MaxValue;
            MaxCode = -1;
            MaxStep = 0;
            MaxVoltage = 0;
            lastWritten = -1;
            recent.Clear();
        }

        public void Reset()
        {
            generation++;
            EepromBusy = false;
            Code = EepromCode;
            PowerDown = EepromPowerDown;
            pending.Clear();
            readIndex = 0;
            ClearStats();
            UpdateOutput();
        }

        /// <summary>I2C general call reset (0x00, 0x06): like a POR, the DAC is loaded from the EEPROM.</summary>
        public void GeneralCallReset()
        {
            Reset();
        }

        /// <summary>I2C general call wake-up (0x00, 0x09): the power-down bits are cleared.</summary>
        public void GeneralCallWakeUp()
        {
            PowerDown = 0;
            UpdateOutput();
        }

        public void Write(byte[] data)
        {
            readIndex = 0;
            pending.AddRange(data);
            while(pending.Count > 0)
            {
                var fast = (pending[0] & 0xC0) == 0;
                var size = fast ? 2 : 3;
                if(pending.Count < size)
                {
                    break;
                }
                var group = pending.GetRange(0, size).ToArray();
                pending.RemoveRange(0, size);
                Execute(group, fast);
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                switch(readIndex % 5)
                {
                case 0: r[i] = (byte)((EepromBusy ? 0 : 0x80) | 0x40 | (PowerDown << 1)); break;
                case 1: r[i] = (byte)(Code >> 4); break;
                case 2: r[i] = (byte)((Code & 0xF) << 4); break;
                case 3: r[i] = (byte)((EepromPowerDown << 5) | (EepromCode >> 8)); break;
                default: r[i] = (byte)(EepromCode & 0xFF); break;
                }
                readIndex++;
            }
            return r;
        }

        public void FinishTransmission()
        {
            pending.Clear();    // a partial command is ignored
            readIndex = 0;
        }

        private void Execute(byte[] g, bool fast)
        {
            if(EepromBusy)
            {
                this.Log(LogLevel.Debug, "write ignored: EEPROM write in progress");
                return;
            }
            int code, pd;
            if(fast)
            {
                pd = (g[0] >> 4) & 3;
                code = ((g[0] & 0x0F) << 8) | g[1];
            }
            else
            {
                var c = g[0] >> 5;
                if(c != 2 && c != 3)
                {
                    this.Log(LogLevel.Debug, "reserved command {0} ignored", c);
                    return;
                }
                pd = (g[0] >> 1) & 3;
                code = (g[1] << 4) | (g[2] >> 4);
                if(c == 3)
                {
                    EepromCode = code;
                    EepromPowerDown = pd;
                    EepromWrites++;
                    EepromBusy = true;
                    var gen = generation;
                    PartTime.After(machine, EepromWriteTime, () =>
                    {
                        if(gen == generation)
                        {
                            EepromBusy = false;
                        }
                    });
                }
            }
            Code = code;
            PowerDown = pd;
            Writes++;
            MinCode = Math.Min(MinCode, code);
            MaxCode = Math.Max(MaxCode, code);
            if(lastWritten >= 0)
            {
                MaxStep = Math.Max(MaxStep, Math.Abs(code - lastWritten));
            }
            lastWritten = code;
            recent.Enqueue(code);
            while(recent.Count > 16)
            {
                recent.Dequeue();
            }
            UpdateOutput();
            MaxVoltage = Math.Max(MaxVoltage, Voltage);
        }

        private void UpdateOutput()
        {
            Voltage = PowerDown == 0 ? vdd * Code / 4096.0 : 0.0;
            adc?.SetVoltage(channel, Voltage);
        }

        private readonly IMachine machine;
        private readonly IAnalogInputs adc;
        private readonly int channel;
        private readonly List<byte> pending = new List<byte>();
        private readonly Queue<int> recent = new Queue<int>();
        private double vdd;
        private int readIndex;
        private int lastWritten;
        private int generation;
    }
}
