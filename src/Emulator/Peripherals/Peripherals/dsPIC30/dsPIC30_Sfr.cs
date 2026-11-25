//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>
    /// Base of the dsPIC30F SFR blocks: 16-bit registers with byte access. Byte writes are merged
    /// into the word by the peripheral (no read side effects), as in the device.
    /// </summary>
    /// <summary>What peripherals need from a dsPIC system model (dsPIC30F or dsPIC33F): Fcy, power state, module disable.</summary>
    public interface IdsPIC_System : IPeripheral
    {
        ulong CpuFrequency { get; }
        dsPIC30_PowerState PowerState { get; }
        event System.Action<ulong> ClockChanged;
        event System.Action<dsPIC30_PowerState> PowerChanged;
        bool ModuleDisabled(int bit);
    }

    public abstract class dsPIC30_Sfr : IWordPeripheral, IBytePeripheral, IKnownSize
    {
        protected dsPIC30_Sfr(IMachine machine, long size)
        {
            this.machine = machine;
            Size = size;
        }

        public long Size { get; }

        /// <summary>Peripheral module disable: the system control and the module's bit (PMD1 0-15, PMD2 16-31).
        /// While the bit is set the module reads 0 and ignores writes.</summary>
        public IdsPIC_System Pmd { get; set; }
        public int PmdBit { get; set; } = -1;

        public ushort ReadWord(long offset)
        {
            return Disabled ? (ushort)0 : Read(offset & ~1L);
        }

        public void WriteWord(long offset, ushort value)
        {
            if(!Disabled)
            {
                Write(offset & ~1L, value, 0xFFFF);
            }
        }

        public byte ReadByte(long offset)
        {
            return Disabled ? (byte)0 : (byte)(Read(offset & ~1L) >> (int)(8 * (offset & 1)));
        }

        public void WriteByte(long offset, byte value)
        {
            if(Disabled)
            {
                return;
            }
            var shift = (int)(8 * (offset & 1));
            Write(offset & ~1L, (ushort)(value << shift), (ushort)(0xFF << shift));
        }

        protected bool Disabled => Pmd != null && PmdBit >= 0 && Pmd.ModuleDisabled(PmdBit);

        public abstract void Reset();

        /// <summary>Read the word at even <paramref name="offset"/>.</summary>
        protected abstract ushort Read(long offset);

        /// <summary>Write the bits of <paramref name="mask"/> (0xFFFF, 0x00FF or 0xFF00).</summary>
        protected abstract void Write(long offset, ushort value, ushort mask);

        /// <summary>Bring virtual time up to the executing instruction (timers read mid-block would lag
        /// by up to a time quantum). Only acts on the CPU thread.</summary>
        internal static void SyncTime(IMachine machine)
        {
            if(machine.SystemBus.TryGetCurrentCPU(out var cpu) && cpu is BaseCPU b && b.OnPossessedThread)
            {
                b.SyncTime();
            }
        }

        protected static ushort Merge(ushort old, ushort value, ushort mask)
        {
            return (ushort)((old & ~mask) | (value & mask));
        }

        protected static bool Bit(ushort value, int bit) => (value & (1 << bit)) != 0;

        protected readonly IMachine machine;
    }
}
