//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Sensors;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// TI TSC2007 4-wire resistive touch screen controller on I2C (address 1001 0 A1 A0: 0x48-0x4B; data sheet SBAS405A).
    /// The host writes one command byte: C3-C0 the function (table 3: 0000 TEMP0, 0010 AUX, 0100 TEMP1, 1000/1001/1010
    /// activate the X, Y or Y+/X- drivers without a conversion, 1011 setup, 1100 X, 1101 Y, 1110 Z1, 1111 Z2), PD1-PD0
    /// the power-down mode after it, M (bit 1) 8-bit mode. A read gives the result: 12 bits as D11-D4, then D3-D0 in the
    /// high nibble of the second byte (8-bit mode: one byte D7-D0).
    /// <list type="bullet">
    /// <item>Positions are ratiometric to VDD: X = 4096 x <see cref="X"/> / 100, Y likewise. Z1 and Z2 follow the plates:
    /// with x = <see cref="PlateX"/> x X / 100 and y = <see cref="PlateY"/> x (1 - Y / 100), Z1 = 4096 x / (x + R + y) and
    /// Z2 = 4096 (x + R) / (x + R + y), so that equation 1, R = Rx-plate X / 4096 (Z2 / Z1 - 1), gives back
    /// <see cref="TouchResistance"/> R.</item>
    /// <item>TEMP0 converts the first diode: 580 mV at 25 degC, -2.1 mV/degC; TEMP1 the second, (T + 273) / 2.573 mV above
    /// it (equation 4); AUX <see cref="Auxiliary"/> volts; all against VDD (<see cref="Supply"/>).</item>
    /// <item>PENIRQ (<see cref="SensorChip.Interrupt"/>, low active) is low while the panel is touched and the last command
    /// had PD0 = 0; the driver-activation commands force it low; with PD0 = 1 it stays high (pen interrupt off).</item>
    /// </list>
    /// Not stated in the data sheet, chosen here: with no touch X and Y read 4095 and Z1 0, Z2 4095 (Adafruit's library
    /// takes 4095 as "no touch"); the conversion time (100 us at 12 bits) is not modelled - a read right after the command
    /// gets the result; the setup command's filter and pull-up bits are stored only.
    /// </summary>
    public class TSC2007 : SensorChip
    {
        public TSC2007(IMachine machine) : base(machine)
        {
            Reset();
        }

        /// <summary>Touch position across the X plate, percent.</summary>
        public double X { get; set; } = 50;
        /// <summary>Touch position across the Y plate, percent.</summary>
        public double Y { get; set; } = 50;
        public double TouchResistance { get; set; } = 300;
        public double Temperature { get; set; } = 25;
        public double Auxiliary { get; set; } = 1;
        public double PlateX { get; set; } = 400;
        public double PlateY { get; set; } = 300;
        public double Supply { get; set; } = 3.3;

        public bool Touched
        {
            get => touched;
            set
            {
                touched = value;
                SetPin();
            }
        }

        /// <summary>Touch at X, Y in percent of the plates.</summary>
        public void Touch(double x, double y)
        {
            X = x;
            Y = y;
            Touched = true;
        }

        public void Release()
        {
            Touched = false;
        }

        /// <summary>The setup bits of the last setup command (filter bypass bit 1, 90 kOhm pull-up bit 0).</summary>
        public int Setup { get; private set; }

        /// <summary>Command bytes received.</summary>
        public int Commands { get; private set; }

        public override void Write(byte[] data)
        {
            foreach(var command in data)
            {
                Command(command);
            }
        }

        public override byte[] Read(int count = 1)
        {
            // the bus may fetch the answer one byte per call: the byte position runs on until the transfer ends
            var answer = new byte[count];
            for(var i = 0; i < count; i++, readIndex++)
            {
                if(eightBit)
                {
                    answer[i] = readIndex == 0 ? (byte)(result >> 4) : (byte)0;
                }
                else
                {
                    answer[i] = readIndex == 0 ? (byte)(result >> 4) : readIndex == 1 ? (byte)((result & 0xF) << 4) : (byte)0;
                }
            }
            return answer;
        }

        public override void FinishTransmission()
        {
            base.FinishTransmission();
            readIndex = 0;
        }

        protected virtual void Command(byte command)
        {
            Commands++;
            readIndex = 0;
            var function = command >> 4;
            if(function == 0xB)
            {
                Setup = command & 3;
                return;
            }
            pd = command >> 2 & 3;
            eightBit = (command & 2) != 0;
            forcedLow = function >= 8 && function <= 0xA;
            result = Convert(function);
            SetPin();
        }

        /// <summary>The 12-bit result of a converter function, or the last result for one without a conversion.</summary>
        protected int Convert(int function)
        {
            double x = PlateX * X / 100, y = PlateY * (1 - Y / 100);
            double fraction;
            switch(function)
            {
            case 0x0: fraction = Diode / Supply; break;
            case 0x2: fraction = Auxiliary / Supply; break;
            case 0x4: fraction = (Diode + (Temperature + 273) / 2.573 / 1000) / Supply; break;
            case 0xC: if(!touched) { return 4095; } fraction = X / 100; break;
            case 0xD: if(!touched) { return 4095; } fraction = Y / 100; break;
            case 0xE: fraction = touched ? x / (x + TouchResistance + y) : 0; break;
            case 0xF: fraction = touched ? (x + TouchResistance) / (x + TouchResistance + y) : 1; break;
            default:
                return result;
            }
            return Clamp(fraction * 4096, 0, 4095);
        }

        protected override void PowerOn()
        {
            pd = 0;
            eightBit = false;
            forcedLow = false;
            result = 0;
            Setup = 0;
            Commands = 0;
            SetPin();
        }

        protected override void Sample()
        {
        }

        protected void SetPin()
        {
            Interrupt.Set(!(forcedLow || (touched && (pd & 1) == 0)));
        }

        private double Diode => 0.580 - 0.0021 * (Temperature - 25);

        protected int pd, result;
        protected bool eightBit, forcedLow;
        protected int readIndex;
        private bool touched;
    }
}
