//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.GPIOPort;

namespace Antmicro.Renode.Peripherals.IRQControllers
{
    /// <summary>
    /// SAMD21 External Interrupt Controller (0x40001800): CTRL (+0x00: SWRST, ENABLE), STATUS (+0x01: SYNCBUSY never
    /// set), NMICTRL, NMIFLAG, EVCTRL (+0x04), INTENCLR/INTENSET (+0x08/+0x0C), INTFLAG (+0x10), WAKEUP (+0x14),
    /// CONFIG0/CONFIG1 (+0x18/+0x1C: SENSE none/rise/fall/both/high/low and FILTEN per EXTINT). It watches the
    /// input pins of <paramref name="portA"/> and <paramref name="portB"/>; pin PXn drives EXTINT[n mod 16]
    /// (PA27, PA28, PA30, PA31 and the other datasheet exceptions are mapped as in table 7-1). GPIO output: the
    /// EIC interrupt (IRQ 4).
    /// </summary>
    public class SAMD21_EIC : IBytePeripheral, IWordPeripheral, IDoubleWordPeripheral, IKnownSize
    {
        public SAMD21_EIC(IMachine machine, SAMD21_GPIO portA, SAMD21_GPIO portB = null)
        {
            IRQ = new GPIO();
            portA.InputChanged += (pin, level) => OnPin(Extint(0, pin), level);
            if(portB != null)
            {
                portB.InputChanged += (pin, level) => OnPin(Extint(1, pin), level);
            }
            Reset();
        }

        public long Size => 0x20;

        public GPIO IRQ { get; }

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            Array.Clear(levels, 0, levels.Length);
            IRQ.Unset();
        }

        public byte ReadByte(long offset) => offset >= 0 && offset < regs.Length ? regs[offset] : (byte)0;

        public void WriteByte(long offset, byte value)
        {
            if(offset < 0 || offset >= regs.Length)
            {
                return;
            }
            if(offset >= 0x08 && offset < 0x0C)
            {
                regs[offset + 4] &= (byte)~value;       // INTENCLR
            }
            else if(offset >= 0x0C && offset < 0x10)
            {
                regs[offset] |= value;                  // INTENSET
            }
            else if(offset >= 0x10 && offset < 0x14)
            {
                regs[offset] &= (byte)~value;           // INTFLAG: write 1 to clear
            }
            else if(offset == 0x00 && (value & 1) != 0)
            {
                Array.Clear(regs, 0, regs.Length);     // SWRST
            }
            else
            {
                regs[offset] = value;
            }
            LevelInterrupts();
            Update();
        }

        public ushort ReadWord(long offset) => (ushort)(ReadByte(offset) | ReadByte(offset + 1) << 8);

        public void WriteWord(long offset, ushort value)
        {
            WriteByte(offset, (byte)value);
            WriteByte(offset + 1, (byte)(value >> 8));
        }

        public uint ReadDoubleWord(long offset) => (uint)(ReadWord(offset) | ReadWord(offset + 2) << 16);

        public void WriteDoubleWord(long offset, uint value)
        {
            // flag and enable registers: one write, so that set/clear masks apply to all bytes together
            WriteWord(offset, (ushort)value);
            WriteWord(offset + 2, (ushort)(value >> 16));
        }

        private static readonly Dictionary<(int, int), int> Exceptions = new Dictionary<(int, int), int>
        {
            { (0, 27), 15 }, { (0, 28), 8 }, { (0, 30), 10 }, { (0, 31), 11 },
        };

        private static int Extint(int port, int pin)
        {
            return Exceptions.TryGetValue((port, pin), out var e) ? e : pin % 16;
        }

        private int Sense(int n)
        {
            var config = (uint)(regs[0x18 + 4 * (n / 8)] | regs[0x19 + 4 * (n / 8)] << 8 | regs[0x1A + 4 * (n / 8)] << 16 | regs[0x1B + 4 * (n / 8)] << 24);
            return (int)((config >> (4 * (n % 8))) & 7);
        }

        private void OnPin(int n, bool level)
        {
            var old = !level;     // the port reports changes only
            levels[n] = level;
            if((regs[0] & 0x02) == 0)
            {
                return;     // disabled
            }
            var fire = false;
            switch(Sense(n))
            {
            case 1: fire = !old && level; break;
            case 2: fire = old && !level; break;
            case 3: fire = old != level; break;
            default: break;
            }
            if(fire)
            {
                SetFlag(n);
            }
            LevelInterrupts();
            Update();
        }

        private void LevelInterrupts()
        {
            if((regs[0] & 0x02) == 0)
            {
                return;
            }
            for(var n = 0; n < 16; n++)
            {
                var s = Sense(n);
                if((s == 4 && levels[n]) || (s == 5 && !levels[n]))
                {
                    SetFlag(n);
                }
            }
        }

        private void SetFlag(int n)
        {
            regs[0x10 + n / 8] |= (byte)(1 << (n % 8));
        }

        private void Update()
        {
            var pending = ((regs[0x10] & regs[0x0C]) | (regs[0x11] & regs[0x0D])) != 0;
            IRQ.Set(pending);
        }

        private readonly byte[] regs = new byte[0x20];
        private readonly bool[] levels = new bool[16];
    }
}
