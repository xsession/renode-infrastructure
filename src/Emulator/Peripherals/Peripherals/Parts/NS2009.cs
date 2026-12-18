//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Nsiway NS2009 4-wire resistive touch screen controller on I2C (address 1001 0 0 A0: 0x48 / 0x49; NS2009 data sheet
    /// V1.1, tables 3, 5 and 6), the TSC2007's relative on cheap 2.4 / 2.8 inch TFT boards. The command byte is
    /// C3 C2 C1 C0 x PD0 M x: with C3 = 1, C1 C0 select X (00), Y (01), Z1 (10) or Z2 (11), C2 the driver mode (0 long
    /// driver, 1 short driver with automatic power-down); with C3 = 0 nothing is converted (the NS2009 has no
    /// temperature, AUX or setup functions). PD0 = 0 enables PENIRQ (low while touched), PD0 = 1 keeps the ADC on with
    /// PENIRQ disabled; PENIRQ is low during X, Y and Z measurements (section 11.7). M = 1 selects 8 bits. Reads give
    /// 12 bits as two bytes with four trailing zero bits, as the <see cref="TSC2007"/> (whose plate model this uses).
    /// Not stated in the data sheet: what X and Y read with no touch (4095 here, as for the TSC2007 model).
    /// </summary>
    public class NS2009 : TSC2007
    {
        public NS2009(IMachine machine) : base(machine)
        {
        }

        protected override void Command(byte command)
        {
            if((command & 0x80) == 0)
            {
                return;
            }
            // X, Y, Z1, Z2 in the TSC2007's numbering (C, D, E, F)
            var function = 0xC | (command >> 4 & 3);
            pd = command & 0x04;
            pd >>= 2;
            eightBit = (command & 2) != 0;
            forcedLow = false;
            readIndex = 0;
            result = Convert(function);
            SetPin();
        }
    }
}
