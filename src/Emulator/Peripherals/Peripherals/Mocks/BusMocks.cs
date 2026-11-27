//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Mocks
{
    /// <summary>
    /// An I2C device that keeps the bytes of the last multi-byte write and plays them back on reads, from
    /// <c>readOffset</c> on (a register-address byte and a length byte, say). A one-byte write only selects the
    /// start (a register address) and keeps the stored bytes. It stands in for a board running a buffer-echo
    /// slave program.
    /// </summary>
    public class I2CBufferDevice : II2CPeripheral
    {
        public I2CBufferDevice(int readOffset = 0)
        {
            this.readOffset = readOffset;
        }

        public void Reset()
        {
            stored = new byte[0];
            position = readOffset;
        }

        public void Write(byte[] data)
        {
            if(data.Length > 1)
            {
                stored = data;
            }
            position = readOffset;
        }

        public byte[] Read(int count = 1)
        {
            var result = new byte[count];
            for(var i = 0; i < count; i++)
            {
                result[i] = position < stored.Length ? stored[position] : (byte)0;
                position++;
            }
            return result;
        }

        public void FinishTransmission()
        {
            position = readOffset;
        }

        private byte[] stored = new byte[0];
        private int position;
        private readonly int readOffset;
    }

    /// <summary>An SPI device that answers every byte with the byte it received.</summary>
    public class SPILoopbackDevice : ISPIPeripheral
    {
        public byte Transmit(byte data) => data;

        public void FinishTransmission()
        {
        }

        public void Reset()
        {
        }
    }
}
