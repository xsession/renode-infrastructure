//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.IRQControllers
{
    /// <summary>
    /// Interrupt controller of the AM335x (SPRUH73, chapter 6) and the other TI Cortex-A8 parts: 128 level inputs, a
    /// mask, a priority and IRQ/FIQ routing each. SIR gives the number of the interrupt being served; the next one is
    /// presented after NEWIRQAGR / NEWFIQAGR is written to CONTROL.
    /// </summary>
    public class AM335X_INTC : IDoubleWordPeripheral, IIRQController, IKnownSize
    {
        public AM335X_INTC(IMachine machine)
        {
            IRQ = new GPIO();
            FIQ = new GPIO();
            Reset();
        }

        public void Reset()
        {
            for(var i = 0; i < Sources; i++)
            {
                software[i] = false;
                masked[i] = true;
                line[i] = 0;
            }
            threshold = 0xFF;
            servedIrq = servedFiq = Spurious;
            Update();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= Sources)
            {
                this.Log(LogLevel.Error, "there is no interrupt {0}", number);
                return;
            }
            level[number] = value;
            Update();
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset >= 0x100 && offset < 0x100 + 4 * Sources)
            {
                return line[(offset - 0x100) / 4];
            }
            if(offset >= 0x80 && offset < 0x100)
            {
                var bank = (int)(offset - 0x80) / 0x20;
                switch(offset & 0x1F)
                {
                case 0x00: return Bits(bank, n => level[n]);
                case 0x04: return Bits(bank, n => masked[n]);
                case 0x10: return Bits(bank, n => software[n]);
                case 0x18: return Bits(bank, n => Pending(n) && !Fast(n));
                case 0x1C: return Bits(bank, n => Pending(n) && Fast(n));
                }
                return 0;
            }
            switch(offset)
            {
            case 0x00: return 0x50;                     // revision
            case 0x14: return 1;                        // SYSSTATUS: reset done
            case 0x40: return servedIrq;
            case 0x44: return servedFiq;
            case 0x60: return Priority(servedIrq);
            case 0x64: return Priority(servedFiq);
            case 0x68: return threshold;
            case 0x10: case 0x48: case 0x4C: case 0x50: return 0;
            }
            this.LogUnhandledRead(offset);
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset >= 0x100 && offset < 0x100 + 4 * Sources)
            {
                line[(offset - 0x100) / 4] = value & 0xFD;
            }
            else if(offset >= 0x80 && offset < 0x100)
            {
                var bank = (int)(offset - 0x80) / 0x20;
                for(var i = 0; i < 32; i++)
                {
                    var bit = (value & (1u << i)) != 0;
                    var n = bank * 32 + i;
                    switch(offset & 0x1F)
                    {
                    case 0x04: masked[n] = bit; break;
                    case 0x08: masked[n] &= !bit; break;
                    case 0x0C: masked[n] |= bit; break;
                    case 0x10: software[n] |= bit; break;
                    case 0x14: software[n] &= !bit; break;
                    }
                }
            }
            else
            {
                switch(offset)
                {
                case 0x10:
                    if((value & 2) != 0)
                    {
                        Reset();
                    }
                    break;
                case 0x48:
                    if((value & 1) != 0)
                    {
                        servedIrq = Spurious;
                    }
                    if((value & 2) != 0)
                    {
                        servedFiq = Spurious;
                    }
                    break;
                case 0x68: threshold = value & 0xFF; break;
                case 0x4C: case 0x50: break;
                default: this.LogUnhandledWrite(offset, value); return;
                }
            }
            Update();
        }

        public GPIO IRQ { get; }

        public GPIO FIQ { get; }

        public long Size => 0x1000;

        private void Update()
        {
            servedIrq = Serve(servedIrq, false);
            servedFiq = Serve(servedFiq, true);
            IRQ.Set(servedIrq != Spurious);
            FIQ.Set(servedFiq != Spurious);
        }

        /// <summary>The interrupt to present: the one already being served while it is still asserted, or the most urgent.</summary>
        private uint Serve(uint current, bool fast)
        {
            if(current != Spurious && Pending((int)current) && Fast((int)current) == fast)
            {
                return current;
            }
            var best = Spurious;
            for(var i = 0; i < Sources; i++)
            {
                if(Pending(i) && Fast(i) == fast && (threshold == 0xFF || Priority((uint)i) < threshold)
                    && (best == Spurious || Priority((uint)i) < Priority(best)))
                {
                    best = (uint)i;
                }
            }
            return best;
        }

        private bool Pending(int number) => (level[number] || software[number]) && !masked[number];

        private bool Fast(int number) => (line[number] & 1) != 0;

        private uint Priority(uint number) => number == Spurious ? 0 : line[number] >> 2;

        private static uint Bits(int bank, System.Func<int, bool> state)
        {
            var result = 0u;
            for(var i = 0; i < 32; i++)
            {
                if(state(bank * 32 + i))
                {
                    result |= 1u << i;
                }
            }
            return result;
        }

        private uint threshold;
        private uint servedIrq;
        private uint servedFiq;

        private readonly bool[] level = new bool[Sources];
        private readonly bool[] software = new bool[Sources];
        private readonly bool[] masked = new bool[Sources];
        private readonly uint[] line = new uint[Sources];

        private const int Sources = 128;
        private const uint Spurious = 0xFFFFFF80;
    }
}
