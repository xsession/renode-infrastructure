//
// Copyright (c) 2010-2026 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Miscellaneous;

namespace Antmicro.Renode.Peripherals.DMA
{
    // MPC5200 BestComm (SmartDMA) register block (MBAR + 0x1200).
    //
    // The registers are stored so the Linux bestcomm driver and U-Boot can set up the task
    // table, and the task interrupt registers work: IntPend (write 1 to clear), IntMask (1 =
    // masked). Inputs 0..15 raise the pending bit of that task; IRQ is the summary line that
    // goes to peripheral interrupt 0 of the interrupt controller, where Linux decodes the task
    // from IntPend. The microcoded task engine itself is not executed.
    [GPIO(NumberOfInputs = 16)]
    public sealed class MPC5200_BestComm : MPC5200_RegisterBlock, IGPIOReceiver
    {
        public MPC5200_BestComm(IMachine machine) : base(machine, 0x100)
        {
            IRQ = new GPIO();
            Reset();
        }

        public override void Reset()
        {
            registers = new uint[0x100 / 4];
            registers[IntMaskIndex] = 0xFFFFFFFF;
            UpdateInterrupt();
        }

        public void OnGPIO(int number, bool value)
        {
            if(value)
            {
                registers[IntPendIndex] |= 1u << number;
                UpdateInterrupt();
            }
        }

        public GPIO IRQ { get; }

        public uint PendingTasks => registers[IntPendIndex];

        protected override uint ReadRegister(long offset, uint mask)
        {
            return registers[offset / 4];
        }

        protected override void WriteRegister(long offset, uint value, uint mask)
        {
            var index = offset / 4;
            if(index == IntPendIndex)
            {
                registers[index] &= ~(value & mask);
            }
            else
            {
                registers[index] = Merge(registers[index], value, mask);
            }
            UpdateInterrupt();
        }

        private void UpdateInterrupt()
        {
            IRQ.Set((registers[IntPendIndex] & ~registers[IntMaskIndex]) != 0);
        }

        private uint[] registers;

        private const int IntPendIndex = 0x14 / 4;
        private const int IntMaskIndex = 0x18 / 4;
    }
}
