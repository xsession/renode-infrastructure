//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Miscellaneous;

namespace Antmicro.Renode.Peripherals.Nordic
{
    /// <summary>
    /// Common frame of an nRF52 peripheral: a 4 KB register page with TASKS_* (0x000-0x0FF, write 1 to trigger),
    /// EVENTS_* (0x100-0x1FF, the interrupt of INTEN bit n is the event at 0x100 + 4n), SHORTS (0x200),
    /// INTEN/INTENSET/INTENCLR (0x300/0x304/0x308) and plain storage for the configuration registers.
    /// Events are published to PPI through <see cref="INRFEventProvider"/>.
    /// </summary>
    public abstract class NRF52_Base : IDoubleWordPeripheral, IKnownSize, INRFEventProvider
    {
        protected NRF52_Base(IMachine machine)
        {
            this.machine = machine;
            sysbus = machine.GetSystemBus(this);
            IRQ = new GPIO();
        }

        public virtual void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            ResetValues();
            UpdateInterrupt();
        }

        public uint ReadDoubleWord(long offset)
        {
            offset &= 0xFFC;
            if(offset == IntenSet || offset == IntenClr)
            {
                return regs[Inten / 4];
            }
            if(TryRead(offset, out var value))
            {
                return value;
            }
            return regs[offset / 4];
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            offset &= 0xFFC;
            if(offset < 0x100)
            {
                if((value & 1) != 0)
                {
                    OnTask(offset);
                }
                return;
            }
            if(offset < 0x200)
            {
                regs[offset / 4] = value & 1;
                UpdateInterrupt();
                return;
            }
            switch(offset)
            {
            case Inten:
                regs[Inten / 4] = value;
                UpdateInterrupt();
                return;
            case IntenSet:
                regs[Inten / 4] |= value;
                UpdateInterrupt();
                return;
            case IntenClr:
                regs[Inten / 4] &= ~value;
                UpdateInterrupt();
                return;
            }
            var old = regs[offset / 4];
            regs[offset / 4] = value;
            OnWrite(offset, old, value);
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        public event Action<uint> EventTriggered;

        /// <summary>Set the event at <paramref name="offset"/>, publish it to PPI and apply the SHORTS for it.</summary>
        protected void RaiseEvent(long offset)
        {
            regs[offset / 4] = 1;
            EventTriggered?.Invoke((uint)offset);
            UpdateInterrupt();
            OnShorts(offset);
        }

        protected virtual void OnShorts(long eventOffset)
        {
        }

        protected virtual void OnTask(long offset)
        {
        }

        protected virtual void OnWrite(long offset, uint oldValue, uint value)
        {
        }

        protected virtual bool TryRead(long offset, out uint value)
        {
            value = 0;
            return false;
        }

        protected virtual void ResetValues()
        {
        }

        protected void UpdateInterrupt()
        {
            var inten = regs[Inten / 4];
            var irq = false;
            for(var i = 0; i < 32 && !irq; i++)
            {
                irq = (inten & (1u << i)) != 0 && regs[(0x100 / 4) + i] != 0;
            }
            IRQ.Set(irq);
        }

        protected bool Short(int bit) => (regs[0x200 / 4] & (1u << bit)) != 0;

        protected uint R(long offset) => regs[offset / 4];

        protected void W(long offset, uint value) => regs[offset / 4] = value;

        protected readonly IMachine machine;
        protected readonly IBusController sysbus;
        protected readonly uint[] regs = new uint[0x400];

        protected const long Inten = 0x300;
        protected const long IntenSet = 0x304;
        protected const long IntenClr = 0x308;
        protected const long Enable = 0x500;
    }
}
