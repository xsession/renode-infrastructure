//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System.IO;

using Antmicro.Renode.Peripherals.Memory;

namespace Antmicro.Renode.Peripherals.SPI
{
    /// <summary>
    /// Macronix MX25L (MX25L12833F on the Arduino GIGA R1) behind an STM32H7 QUADSPI: the MX25R model, with the 1-4-4
    /// quad read (0xEB/0xEC) taking the mode byte and the dummy byte the QUADSPI model sends (an SFDP-driven driver such as
    /// mbed's QSPIFBlockDevice programs one alternate byte and 4 dummy cycles for it). <see cref="SaveImage"/> and
    /// <see cref="LoadImage"/> keep the contents in a file (the Wi-Fi firmware partition WiFiFirmwareUpdater writes).
    /// </summary>
    public class Macronix_MX25L : Macronix_MX25R
    {
        public Macronix_MX25L(MappedMemory underlyingMemory) : base(underlyingMemory)
        {
        }

        /// <summary>Write the whole flash contents to a file (e.g. after WiFiFirmwareUpdater ran).</summary>
        public void SaveImage(string path)
        {
            File.WriteAllBytes(path, UnderlyingMemory.ReadBytes(0, (int)UnderlyingMemory.Size));
        }

        /// <summary>Load flash contents from a file saved with <see cref="SaveImage"/>.</summary>
        public void LoadImage(string path)
        {
            var data = File.ReadAllBytes(path);
            UnderlyingMemory.WriteBytes(0, data, 0, (int)System.Math.Min(data.Length, UnderlyingMemory.Size));
        }

        protected override int GetDummyBytes(Commands command)
        {
            switch(command)
            {
            case Commands.QuadInputOutputFastRead:
            case Commands.QuadInputOutputFastRead4byte:
                return 2;
            default:
                return base.GetDummyBytes(command);
            }
        }
    }
}
