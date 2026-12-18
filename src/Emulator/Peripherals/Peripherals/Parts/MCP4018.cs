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
    /// Microchip MCP4017/MCP4018/MCP4019 7-bit single I2C digital potentiometer with volatile memory (data sheet
    /// DS22147A, 2009), I2C address 0x2F ("0101111", no address pins; general call is not answered).
    /// <list type="bullet">
    /// <item>Write (5.4.1): every data byte after the address sets the wiper (the MSb is a don't care); read
    /// (5.4.2): every byte read returns the wiper (MSb 0).</item>
    /// <item>128 steps (0-127), 127 resistors; POR/BOR wiper 3Fh. MCP4018: potentiometer with terminal B tied to
    /// VSS inside, A and W on pins; MCP4017/MCP4019: rheostat (W and B / A and B).</item>
    /// <item>R_WB = RAB · D / 127 (equation 8-1); the wiper voltage with A at <c>va</c> volts is VA · D / 127 (the
    /// 75 Ω wiper resistance and the load are neglected). With <c>adc</c>/<c>channel</c> it goes to an analog input.</item>
    /// </list>
    /// <see cref="Wiper"/>, <see cref="Resistance"/>, <see cref="WiperVoltage"/>, <see cref="Writes"/>.
    /// </summary>
    public class MCP4018 : II2CPeripheral
    {
        public MCP4018(IMachine machine, double rab = 10000, double va = 5.0, IAnalogInputs adc = null, int channel = -1)
        {
            Rab = rab;
            Va = va;
            this.adc = adc;
            this.channel = channel;
            Reset();
        }

        public double Rab { get; set; }
        public double Va { get; set; }
        public int Wiper { get; private set; }
        public int Writes { get; private set; }
        public double Resistance => Rab * Wiper / 127.0;
        public double WiperVoltage => Va * Wiper / 127.0;

        public void Reset()
        {
            Wiper = 0x3F;
            Writes = 0;
            Drive();
        }

        public void Write(byte[] data)
        {
            foreach(var b in data)
            {
                Wiper = b & 0x7F;
                Writes++;
            }
            Drive();
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = (byte)Wiper;
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        private void Drive()
        {
            if(adc != null && channel >= 0)
            {
                adc.SetVoltage(channel, WiperVoltage);
            }
        }

        private readonly IAnalogInputs adc;
        private readonly int channel;
    }
}
