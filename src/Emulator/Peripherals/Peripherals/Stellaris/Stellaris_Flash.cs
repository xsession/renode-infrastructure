//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Memory;

namespace Antmicro.Renode.Peripherals.Memory
{
    /// <summary>
    /// On-chip flash of the TI Stellaris LM3S family: executable memory that the core can read but not write. A
    /// store from the CPU is ignored, as on the chip, where only the flash controller (FMA / FMD / FMC) programs it;
    /// loading a program (ELF, binary) still fills it. It reads erased (0xFF) where nothing was loaded.
    /// </summary>
    public class Stellaris_Flash : ArrayMemory
    {
        public Stellaris_Flash(IMachine machine, ulong size = 0x40000) : base(size, 0xFF)
        {
            this.machine = machine;
        }

        public override void WriteByte(long offset, byte value)
        {
            if(FromCpu(offset))
            {
                return;
            }
            base.WriteByte(offset, value);
        }

        public override void WriteWord(long offset, ushort value)
        {
            if(FromCpu(offset))
            {
                return;
            }
            base.WriteWord(offset, value);
        }

        public override void WriteDoubleWord(long offset, uint value)
        {
            if(FromCpu(offset))
            {
                return;
            }
            base.WriteDoubleWord(offset, value);
        }

        public override void WriteQuadWord(long offset, ulong value)
        {
            if(FromCpu(offset))
            {
                return;
            }
            base.WriteQuadWord(offset, value);
        }

        /// <summary>The flash controller programs a word (bits can only be cleared).</summary>
        public void Program(long offset, uint value)
        {
            base.WriteDoubleWord(offset, ReadDoubleWord(offset) & value);
        }

        /// <summary>The flash controller erases <paramref name="length"/> bytes from <paramref name="offset"/>.</summary>
        public void Erase(long offset, long length)
        {
            for(var i = offset; i < offset + length && i < Size; i += 4)
            {
                base.WriteDoubleWord(i, 0xFFFFFFFF);
            }
        }

        private bool FromCpu(long offset)
        {
            if(machine.SystemBus.TryGetCurrentCPU(out var _))
            {
                this.Log(LogLevel.Debug, "CPU store to flash at 0x{0:X} ignored", offset);
                return true;
            }
            return false;
        }

        private readonly IMachine machine;
    }
}
