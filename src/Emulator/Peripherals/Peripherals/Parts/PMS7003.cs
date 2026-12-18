//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Plantower PMS7003 laser particulate sensor: the same serial protocol as the <see cref="PMS5003"/> (this class adds
    /// nothing to it). The drivers treat both as one "PMSx003" protocol (PyPMS; ESPHome's pmsx003 component uses one type
    /// for both and calls data word 13 reserved, as the PMS5003 manual does): 9600 8N1, frame 42 4D, length 00 1C, thirteen
    /// big-endian words (PM1.0/2.5/10 CF=1, PM1.0/2.5/10 atmospheric, the six particle counts, reserved) and the 16-bit sum;
    /// host commands E2 (passive read), E1 (passive/active), E4 (sleep/wake); active output every 2.3 s in the stable
    /// mode (PMS7003 manual V2.5, as quoted by search results; 200-800 ms in its fast mode, not modelled). The PMS7003
    /// differs in its package: a 2x5 1.27 mm header (pins 1-2 VCC 5 V, 3-4 GND, 5 RESET, 7 RX, 9 TX, 10 SET) and a smaller
    /// fan; SET and RESET are GPIO inputs 0 and 1 here as on the PMS5003.
    /// Not modelled, as on the PMS5003: answers to E1/E4 (a third-party Rust driver expects 8-byte acknowledgements; the
    /// PMS7003 manual could not be read to confirm them), the fast output mode.
    /// </summary>
    public class PMS7003 : PMS5003
    {
        public PMS7003(IMachine machine, IUART uart = null) : base(machine, uart)
        {
        }
    }
}
