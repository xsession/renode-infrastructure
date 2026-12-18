//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Renesas (Intersil/Xicor) X9C102 / X9C103 / X9C104 / X9C503 digitally controlled potentiometer (1 k / 10 k /
    /// 100 k / 50 k; data sheet FN8222 rev 4.00, 2019), as on the common "X9C103S module". GPIO inputs: 0 = INC,
    /// 1 = U/D, 2 = CS.
    /// <list type="bullet">
    /// <item>99 resistors, 100 wiper positions (0 = at VL, 99 = at VH). With CS low, every falling edge of INC moves
    /// the wiper one position, up when U/D is high, down when low (mode selection table); it does not wrap at the
    /// ends.</item>
    /// <item>CS rising while INC is high stores the position in the non-volatile memory (the store takes tCPH = 20 ms;
    /// <see cref="Stores"/> counts them); CS rising with INC low returns to standby without a store. At power-up
    /// (Renode reset) the wiper is recalled from the memory, which keeps its value across resets; its factory content
    /// is not given by the data sheet: <c>stored</c> (default 0).</item>
    /// <item>VW = VL + (VH - VL) · position / 99 (<c>vh</c>, <c>vl</c>; the 40 Ω wiper resistance and the load are
    /// neglected); R_WL = R_TOTAL · position / 99. With <c>adc</c>/<c>channel</c> VW goes to an analog input.</item>
    /// </list>
    /// The timing minima (tDI 2.9 µs U/D to INC setup, tIL/tIH 1 µs) are not checked. <see cref="Position"/>,
    /// <see cref="Stored"/>, <see cref="Stores"/>, <see cref="WiperVoltage"/>, <see cref="ResistanceWL"/>.
    /// </summary>
    public class X9C : IGPIOReceiver
    {
        public X9C(IMachine machine, string chip = "X9C103", int stored = 0, double vh = 5.0, double vl = 0.0,
            IAnalogInputs adc = null, int channel = -1)
        {
            switch(chip.ToUpperInvariant())
            {
            case "X9C102": Total = 1e3; break;
            case "X9C103": Total = 10e3; break;
            case "X9C104": Total = 100e3; break;
            case "X9C503": Total = 50e3; break;
            default: throw new ConstructionException("X9C: chip is X9C102, X9C103, X9C104 or X9C503");
            }
            if(stored < 0 || stored > 99)
            {
                throw new ConstructionException("X9C: stored is 0..99");
            }
            Stored = stored;
            Vh = vh;
            Vl = vl;
            this.adc = adc;
            this.channel = channel;
            Reset();
        }

        public double Total { get; }
        public double Vh { get; set; }
        public double Vl { get; set; }
        public int Position { get; private set; }
        public int Stored { get; private set; }
        public int Stores { get; private set; }
        public int Steps { get; private set; }
        public double WiperVoltage => Vl + (Vh - Vl) * Position / 99.0;
        public double ResistanceWL => Total * Position / 99.0;

        public void Reset()
        {
            Position = Stored;
            inc = true;
            up = false;
            cs = true;
            Steps = 0;
            Drive();
        }

        public void OnGPIO(int number, bool value)
        {
            switch(number)
            {
            case 0:
                if(inc && !value && !cs)
                {
                    Position = Math.Max(0, Math.Min(99, Position + (up ? 1 : -1)));
                    Steps++;
                    Drive();
                }
                inc = value;
                break;
            case 1:
                up = value;
                break;
            case 2:
                if(!cs && value && inc)
                {
                    Stored = Position;
                    Stores++;
                }
                cs = value;
                break;
            }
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
        private bool inc, up, cs;
    }
}
