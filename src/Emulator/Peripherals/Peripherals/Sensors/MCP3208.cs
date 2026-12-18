//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Microchip MCP3208 (and MCP3204), 12-bit successive-approximation ADC with 8 (4) inputs on SPI, modes 0,0 and 1,1: the
    /// MCP3008's frame with 12 bits (data sheet DS21298E, sections 4 and 5, tables 5-1 and 5-2, figures 5-1, 5-2 and 6-1).
    /// <list type="bullet">
    /// <item>The first clock with CS low and DIN high is the start bit (leading zeros allowed); then SGL/DIFF, D2, D1, D0
    /// (D2 is "don't care" on the MCP3204). Single-ended CH0..CH7, or the pseudo-differential pairs CH0/CH1 .. CH6/CH7 with D0
    /// telling which input is IN+.</item>
    /// <item>The sample starts on the 4th rising edge after the start bit and ends on the falling edge of the 5th; DOUT is high
    /// impedance until the null bit (0), then B11..B0 MSB first, then while CS stays low B1..B11 LSB first, then zeros.</item>
    /// <item>Code = 4096 · VIN / VREF (equation 4-1), 0 to 4095; IN+ at or below IN- gives 0.</item>
    /// </list>
    /// Everything else, and what is chosen and not modelled, is as in <see cref="MCP3008"/>, whose frame logic this class uses.
    /// </summary>
    [Chip("MCP3208", 0)]
    [Chip("MCP3204", 0, "inputs=4")]
    public class MCP3208 : MCP3008
    {
        public MCP3208(IMachine machine, int inputs = 8, double reference = 5.0) : base(machine, inputs, reference, 12)
        {
        }
    }
}
