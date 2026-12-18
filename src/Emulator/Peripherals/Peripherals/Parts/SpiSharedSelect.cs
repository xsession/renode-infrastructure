//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Several SPI devices on one chip-select line (MCP23S17s told apart by their hardware address bits, daisy-chained
    /// parts): register it at the controller's chip select and the devices at it (any number: 0, 1, 2 ...). Every
    /// byte goes to every device; the byte returned is the AND of their answers, as on a MISO line with a pull-up where
    /// a device that does not drive it answers 0xFF.
    /// </summary>
    public class SpiSharedSelect : SimpleContainer<ISPIPeripheral>, ISPIPeripheral
    {
        public SpiSharedSelect(IMachine machine) : base(machine)
        {
        }

        public override void Reset()
        {
        }

        public byte Transmit(byte data)
        {
            byte result = 0xFF;
            foreach(var d in ChildCollection.OrderBy(c => c.Key).Select(c => c.Value).ToList())
            {
                result &= d.Transmit(data);
            }
            return result;
        }

        public void FinishTransmission()
        {
            foreach(var d in ChildCollection.Values.ToList())
            {
                d.FinishTransmission();
            }
        }
    }
}
