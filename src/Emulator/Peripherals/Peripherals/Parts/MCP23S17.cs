//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Microchip MCP23S17 (16-bit) / MCP23S08 (<c>chip: "MCP23S08"</c>, 8-bit): the SPI versions of
    /// <see cref="MCP23017"/> / MCP23008, whose registers, pins, interrupts and IOCON modes they share (this class only
    /// adds the SPI framing). From DS20001952C (MCP23017/MCP23S17) sections 3.2.3, 3.3.2 and the IOCON register:
    /// <list type="bullet">
    /// <item>CS low, then the opcode 0100 A2 A1 A0 R/W (MCP23S08: 0100 0 A1 A0 R/W), the register address, then data
    /// bytes (written, or clocked out for a read); the address pointer moves as on the I2C part (IOCON.SEQOP, BANK);
    /// raising CS ends the operation. Modes 0,0 and 1,1 (the model does not look at the clock phase).</item>
    /// <item>IOCON.HAEN (bit 3) = 1: the opcode's address bits must match the A2..A0 pins (<c>hardwareAddress</c>);
    /// HAEN = 0 (POR): "the device's hardware address is A2 = A1 = A0 = 0". With <c>errataA2: true</c> the
    /// MCP23S17 rev. A silicon errata is reproduced: with HAEN = 0 and the A2 pin high the device answers to 1xx
    /// (the Adafruit library sends its HAEN write to both 000 and its own address for this reason).</item>
    /// <item>A device that is not addressed does not drive SO: <see cref="Transmit"/> returns 0xFF then (so several
    /// devices on one chip select, see <see cref="SpiSharedSelect"/>, can be AND-ed like a pulled-up MISO line).</item>
    /// </list>
    /// </summary>
    public class MCP23S17 : MCP23017, ISPIPeripheral
    {
        public MCP23S17(IMachine machine, string chip = "MCP23S17", int hardwareAddress = 0, bool errataA2 = false)
            : base(machine, chip, "MCP23S17", "MCP23S08")
        {
            HardwareAddress = hardwareAddress & (Ports > 1 ? 7 : 3);
            ErrataA2 = errataA2;
        }

        /// <summary>The A2..A0 pin levels (MCP23S08: A1 A0).</summary>
        public int HardwareAddress { get; }

        public bool ErrataA2 { get; set; }

        public bool HardwareAddressEnabled => (IoconValue & 0x08) != 0;

        /// <summary>SPI operations addressed to this device (opcode matched).</summary>
        public int Operations { get; private set; }

        public override void Reset()
        {
            base.Reset();
            index = 0;
            addressed = false;
        }

        public byte Transmit(byte data)
        {
            var i = index++;
            if(i == 0)
            {
                addressed = Matches(data);
                read = (data & 1) != 0;
                if(addressed)
                {
                    Operations++;
                }
                return 0xFF;
            }
            if(!addressed)
            {
                return 0xFF;
            }
            if(i == 1)
            {
                spiPointer = data;
                return 0xFF;
            }
            if(read)
            {
                var value = ReadRegister(spiPointer);
                spiPointer = NextPointer(spiPointer);
                return value;
            }
            WriteRegister(spiPointer, data);
            spiPointer = NextPointer(spiPointer);
            return 0xFF;
        }

        public void FinishTransmission()
        {
            index = 0;
            addressed = false;
        }

        private bool Matches(byte opcode)
        {
            if((opcode >> 4) != 0x4 || (Ports == 1 && (opcode & 0x08) != 0))
            {
                return false;
            }
            var bits = (opcode >> 1) & 7;
            if(HardwareAddressEnabled)
            {
                return bits == HardwareAddress;
            }
            if(ErrataA2 && Ports > 1 && (HardwareAddress & 4) != 0)
            {
                return (bits & 4) != 0;
            }
            return bits == 0;
        }

        private int index;
        private bool addressed, read;
        private byte spiPointer;
    }
}
