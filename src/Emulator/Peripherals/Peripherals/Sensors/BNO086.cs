//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// CEVA BNO086 sensor hub, I2C 0x4A or 0x4B: the BNO085's successor with the same SHTP transport and SH-2 reports (CEVA
    /// BNO08X data sheet, which covers both; SparkFun BNO086 boards use the BNO08x Arduino libraries unchanged). This is
    /// <see cref="BNO08x"/> under the BNO086's name, with the same subset of SH-2: advertisement, reset, product ID, Set/Get
    /// Feature and the motion reports listed there. Not modelled beyond that subset: FRS, calibration, tare, batching,
    /// activity and step reports, SPI and UART-RVC. The product ID's part number and version that a BNO086 reports were not
    /// found in the sources opened; it answers what <see cref="BNO08x"/> answers.
    /// </summary>
    [Chip("BNO086", 0x4A)]
    public class BNO086 : BNO08x
    {
        public BNO086(IMachine machine) : base(machine)
        {
        }
    }
}
