//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Aosong AHT21 humidity and temperature sensor, I2C 0x38. Its data sheet (V1.0, 2021) gives the AHT20's protocol: AC 33 00
    /// measures in 80 ms, the answer is the status, 20 bits of humidity, 20 bits of temperature and a CRC-8 (0x31 from 0xFF),
    /// BA resets; after power-on the status is checked for (status &amp; 0x18) == 0x18, which <see cref="AHT20"/> gives. The
    /// AHT21's sheet does not mention the AHT20's 0xBE initialisation; drivers send it or 0xE1, both are accepted.
    /// The vendor routine that rewrites 1B, 1C and 1E when the status is wrong is not described in the sheet: those
    /// commands are accepted and change nothing.
    /// </summary>
    [Chip("AHT21", 0x38)]
    public class AHT21 : AHT20
    {
        public AHT21(IMachine machine) : base(machine)
        {
        }
    }
}
