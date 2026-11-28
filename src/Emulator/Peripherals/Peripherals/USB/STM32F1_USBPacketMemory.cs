//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Memory;

namespace Antmicro.Renode.Peripherals.USB
{
    /// <summary>
    /// The CPU view of the STM32F1/F3 USB packet memory (RM0008 §23.5.3: "2 x 16 bits / word" access scheme): each
    /// 16-bit word of the 512-byte packet buffer sits at a 32-bit aligned address, so CPU offset 4n (+1) is packet
    /// memory byte 2n (+1). The packet memory itself is <c>memory</c>, the linear buffer <see cref="STM32_USB"/>
    /// reads and writes (USB buffer descriptor addresses are linear).
    /// </summary>
    [AllowedTranslations(AllowedTranslation.ByteToWord)]
    public class STM32F1_USBPacketMemory : IDoubleWordPeripheral, IWordPeripheral, IKnownSize
    {
        public STM32F1_USBPacketMemory(IMachine machine, ArrayMemory memory)
        {
            this.memory = memory;
        }

        public void Reset()
        {
        }

        public long Size => 0x400;

        public ushort ReadWord(long offset)
        {
            return (ushort)(offset % 4 < 2 ? memory.ReadWord(Linear(offset)) : 0);
        }

        public void WriteWord(long offset, ushort value)
        {
            if(offset % 4 < 2)
            {
                memory.WriteWord(Linear(offset), value);
            }
        }

        public uint ReadDoubleWord(long offset)
        {
            return ReadWord(offset & ~3L);
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            WriteWord(offset & ~3L, (ushort)value);
        }

        private static long Linear(long offset) => (offset / 4) * 2 + (offset % 2);

        private readonly ArrayMemory memory;
    }
}
