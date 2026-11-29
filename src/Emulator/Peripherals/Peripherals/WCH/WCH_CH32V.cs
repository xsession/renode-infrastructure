//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.WCH
{
    /// <summary>
    /// The QingKe PFIC (programmable fast interrupt controller) of the WCH CH32V00x/CH32V20x/30x, at 0xE000E000.
    /// GPIO input n is interrupt n of the vector table (12 SysTick, 14 software, 16.. the peripherals); a pending,
    /// enabled interrupt raises the core's machine external interrupt. QingKe's mtvec mode 3 means a table of handler
    /// addresses, which plain RISC-V cores do not have: where the core lands in the table after a trap, this model
    /// loads the handler's address from the table (entry n for interrupt n, entry 3, HardFault, for exceptions) into the PC. It also gives the core
    /// QingKe's own CSRs (INTSYSCR 0x804, CORECFGR 0xBC0, GINTENR 0x800) as plain registers, and sets mie.MEIE when
    /// software enables an interrupt, as WCH startup code only sets mstatus.MIE.
    /// Registers: ISR 0x00 (enabled), IPR 0x20 (pending), ITHRESDR 0x40, CFGR 0x48 (KEYCODE 0xBEEF + SYSRESET),
    /// GISR 0x4C, VTFIDR 0x50 and VTFADDR 0x60-0x6C (stored), IENR 0x100, IRER 0x180, IPSR 0x200, IPRR 0x280, IACTR
    /// 0x300, IPRIOR 0x400 (a byte per interrupt), SCTLR 0xD10.
    /// </summary>
    public class WCH_PFIC : IDoubleWordPeripheral, IBytePeripheral, IGPIOReceiver, IKnownSize, INumberedGPIOOutput
    {
        public WCH_PFIC(IMachine machine, RiscV32 cpu, bool addressTable = true)
        {
            this.machine = machine;
            this.cpu = cpu;
            this.addressTable = addressTable;
            Connections = new Dictionary<int, IGPIO> { { 0, IRQ } };
            cpu.RegisterCSR(0x804, () => intsyscr, v => intsyscr = (uint)v, "intsyscr");
            cpu.RegisterCSR(0xBC0, () => corecfgr, v => corecfgr = (uint)v, "corecfgr");
            cpu.RegisterCSR(0x800, () => (cpu.MSTATUS.RawValue >> 3) & 1, v => { }, "gintenr");
            cpu.AddHookAtInterruptBegin(OnTrap);
            Reset();
        }

        public GPIO IRQ { get; } = new GPIO();

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public long Size => 0x1000;

        public void Reset()
        {
            Array.Clear(enabled, 0, enabled.Length);
            Array.Clear(latched, 0, latched.Length);
            Array.Clear(level, 0, level.Length);
            Array.Clear(active, 0, active.Length);
            Array.Clear(priority, 0, priority.Length);
            threshold = 0;
            sctlr = 0;
            Array.Clear(vtf, 0, vtf.Length);
            IRQ.Unset();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= Sources)
            {
                return;
            }
            if(value && !level[number])
            {
                latched[number] = true;             // an edge sets the pending bit; a held line keeps it pending
            }
            level[number] = value;
            Update();
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset >= 0x400 && offset < 0x400 + Sources)
            {
                var v = 0u;
                for(var i = 0; i < 4; i++)
                {
                    v |= (uint)priority[offset - 0x400 + i] << (8 * i);
                }
                return v;
            }
            var word = (int)((offset & 0x1F) / 4);
            switch(offset & ~0x1FL)
            {
            case 0x000:
                return word < 4 ? Bits(enabled, word) : 0;
            case 0x020:
                return word < 4 ? Bits(Pending, word) : 0;
            case 0x100:
                return word < 4 ? Bits(enabled, word) : 0;
            case 0x300:
                return word < 4 ? Bits(active, word) : 0;
            }
            switch(offset)
            {
            case 0x40:
                return threshold;
            case 0x4C:                              // GISR: nesting state, any active, any pending
                return (Any(active) ? 1u << 8 : 0) | (Any(Pending) ? 1u << 9 : 0);
            case 0x50:
                return vtfIds;
            case 0x60: case 0x64: case 0x68: case 0x6C:
                return vtf[(offset - 0x60) / 4];
            case 0xD10:
                return sctlr;
            }
            this.Log(LogLevel.Noisy, "unhandled read at 0x{0:X}", offset);
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset >= 0x400 && offset < 0x400 + Sources)
            {
                for(var i = 0; i < 4; i++)
                {
                    priority[offset - 0x400 + i] = (byte)(value >> (8 * i));
                }
                return;
            }
            var word = (int)((offset & 0x1F) / 4);
            switch(offset & ~0x1FL)
            {
            case 0x100:
                SetBits(enabled, word, value, true);
                if(value != 0 && (cpu.MIE.RawValue & 0x800) == 0)
                {
                    cpu.MIE = RegisterValue.Create(cpu.MIE.RawValue | 0x800, 32);
                }
                Update();
                return;
            case 0x180:
                SetBits(enabled, word, value, false);
                Update();
                return;
            case 0x200:
                SetBits(latched, word, value, true);
                Update();
                return;
            case 0x280:
                SetBits(latched, word, value, false);
                Update();
                return;
            }
            switch(offset)
            {
            case 0x40:
                threshold = value & 0xFF;
                return;
            case 0x48:
                if((value >> 16) == 0xBEEF && (value & 0x80) != 0)
                {
                    this.Log(LogLevel.Info, "system reset requested");
                    machine.RequestReset();
                }
                return;
            case 0x50:
                vtfIds = value;
                return;
            case 0x60: case 0x64: case 0x68: case 0x6C:
                vtf[(offset - 0x60) / 4] = value;
                return;
            case 0xD10:
                sctlr = value;
                if((value & 0x80000000) != 0)
                {
                    machine.RequestReset();
                }
                return;
            }
            this.Log(LogLevel.Noisy, "unhandled write 0x{0:X} at 0x{1:X}", value, offset);
        }

        public byte ReadByte(long offset) => (byte)(ReadDoubleWord(offset & ~3L) >> (int)(8 * (offset & 3)));

        public void WriteByte(long offset, byte value)
        {
            if(offset >= 0x400 && offset < 0x400 + Sources)
            {
                priority[offset - 0x400] = value;
                return;
            }
            WriteDoubleWord(offset & ~3L, (uint)value << (int)(8 * (offset & 3)));
        }

        private bool[] Pending
        {
            get
            {
                var p = new bool[Sources];
                for(var i = 0; i < Sources; i++)
                {
                    p[i] = latched[i] || level[i];
                }
                return p;
            }
        }

        /// <summary>The interrupt to serve: the pending, enabled one with the highest priority (lowest number).</summary>
        private int Next()
        {
            var best = -1;
            for(var i = 0; i < Sources; i++)
            {
                if((latched[i] || level[i]) && (enabled[i] || i == 2) && !active[i]
                   && (best < 0 || priority[i] < priority[best]))
                {
                    best = i;
                }
            }
            return best;
        }

        private void Update()
        {
            IRQ.Set(Next() >= 0);
        }

        /// <summary>
        /// At a trap the core heads for the table (an exception: its start; the external interrupt: entry 11, as
        /// plain vectored RISC-V would). This notes which entry QingKe would use and, through an address hook on the
        /// slot the core lands on, loads that entry's handler address into the PC there.
        /// </summary>
        private void OnTrap(ulong exceptionIndex)
        {
            var interrupt = (exceptionIndex & 0x8000000000000000UL) != 0 || (exceptionIndex & 0x80000000UL) != 0;
            var cause = exceptionIndex & 0x3FF;
            var mtvec = cpu.MTVEC.RawValue;
            if(!addressTable || (mtvec & 1) == 0 || (interrupt && cause != 11))
            {
                return;
            }
            var table = mtvec & ~3UL;
            if(interrupt)
            {
                var vector = Next();
                if(vector < 0)
                {
                    return;
                }
                latched[vector] = false;            // taking it clears the pending bit
                Update();
                Redirect(table + 4 * 11, vector);
            }
            else
            {
                Redirect(table, 3);                 // HardFault
            }
        }

        private void Redirect(ulong landing, int vector)
        {
            pendingVector = vector;
            if(hooked.Add(landing))
            {
                cpu.AddHook(landing, (_, address) =>
                {
                    if(pendingVector < 0)
                    {
                        return;                     // reached by a jump or at reset, not by a trap
                    }
                    var table = cpu.MTVEC.RawValue & ~3UL;
                    var handler = machine.SystemBus.ReadDoubleWord(table + 4 * (ulong)pendingVector, context: cpu);
                    this.Log(LogLevel.Noisy, "vector {0} -> 0x{1:X}", pendingVector, handler);
                    pendingVector = -1;
                    cpu.PC = handler;
                });
            }
        }

        private static uint Bits(bool[] array, int word)
        {
            var v = 0u;
            for(var i = 0; i < 32; i++)
            {
                if(array[word * 32 + i])
                {
                    v |= 1u << i;
                }
            }
            return v;
        }

        private static void SetBits(bool[] array, int word, uint mask, bool state)
        {
            if(word >= 4)
            {
                return;
            }
            for(var i = 0; i < 32; i++)
            {
                if((mask & (1u << i)) != 0)
                {
                    array[word * 32 + i] = state;
                }
            }
        }

        private static bool Any(bool[] array) => Array.IndexOf(array, true) >= 0;

        private const int Sources = 128;

        private readonly IMachine machine;
        private readonly RiscV32 cpu;
        private readonly bool addressTable;
        private readonly bool[] enabled = new bool[Sources];
        private readonly bool[] latched = new bool[Sources];
        private readonly bool[] level = new bool[Sources];
        private readonly bool[] active = new bool[Sources];
        private readonly byte[] priority = new byte[Sources];
        private readonly uint[] vtf = new uint[4];
        private uint threshold, sctlr, vtfIds, intsyscr, corecfgr;
        private int pendingVector = -1;
        private readonly HashSet<ulong> hooked = new HashSet<ulong>();
    }

    /// <summary>
    /// The QingKe V2/V4 system timer (STK) at 0xE000F000: CTLR 0x00 (STE enable, STIE interrupt, STCLK HCLK or
    /// HCLK/8, STRE reload at the compare value, INIT reloads the counter, SWIE software interrupt), SR 0x04 (CNTIF),
    /// CNTL/CNTH 0x08/0x0C (the up counter), CMPLR/CMPHR 0x10/0x14. IRQ is the PFIC's SysTick (12); SWI its
    /// software interrupt (14). Counting up, it sets CNTIF when the counter reaches the compare value and, with STRE,
    /// starts again from 0.
    /// </summary>
    public class WCH_SysTick : IDoubleWordPeripheral, IKnownSize
    {
        public WCH_SysTick(IMachine machine, long frequency = 48000000)
        {
            timer = new LimitTimer(machine.ClockSource, (ulong)frequency, this, "stk", uint.MaxValue, Direction.Ascending,
                enabled: false, eventEnabled: true, workMode: WorkMode.Periodic);
            timer.LimitReached += () =>
            {
                cntif = true;                           // the counter starts again from 0 (STRE or not)
                UpdateIrq();
            };
            Reset();
        }

        public GPIO IRQ { get; } = new GPIO();

        public GPIO SWI { get; } = new GPIO();

        public long Size => 0x100;

        public void Reset()
        {
            ctlr = 0;
            compare = 0;
            cntif = false;
            timer.Reset();
            timer.Enabled = false;
            IRQ.Unset();
            SWI.Unset();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x00:
                return ctlr;
            case 0x04:
                return cntif ? 1u : 0u;
            case 0x08:
                return (uint)timer.Value;
            case 0x0C:
                return 0;
            case 0x10:
                return (uint)compare;
            case 0x14:
                return 0;
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00:
                ctlr = value & ~InitBit;
                if((value & InitBit) != 0)
                {
                    timer.Value = 0;
                }
                timer.Divider = (value & Stclk) != 0 ? 1u : 8u;
                Configure();
                timer.Enabled = (value & Ste) != 0;
                SWI.Set((value & 0x80000000u) != 0);
                UpdateIrq();
                break;
            case 0x04:
                cntif = (value & 1) != 0 && cntif;
                UpdateIrq();
                break;
            case 0x08:
                timer.Value = value;
                break;
            case 0x10:
                compare = value;
                Configure();
                break;
            }
        }

        private void Configure()
        {
            // the timer counts 0..limit; with STRE the limit is the compare value, without it the counter wraps
            var limit = compare == 0 ? uint.MaxValue : compare;
            if(timer.Limit != limit)
            {
                var value = timer.Value;
                timer.Limit = limit;
                timer.Value = Math.Min(value, limit);
            }
        }

        private void UpdateIrq()
        {
            IRQ.Set(cntif && (ctlr & Stie) != 0);
        }

        private const uint Ste = 1, Stie = 2, Stclk = 4, Stre = 8, InitBit = 0x20;

        private readonly LimitTimer timer;
        private uint ctlr;
        private ulong compare;
        private bool cntif;
    }

    /// <summary>
    /// The CH32V00x/20x/30x reset and clock control at 0x40021000: CTLR 0x00 (HSION/HSIRDY, HSEON/HSERDY, CSSON,
    /// PLLON/PLLRDY: a clock is ready as soon as it is switched on), CFGR0 0x04 (SWS follows SW), INTR 0x08,
    /// APB2PRSTR 0x0C, APB1PRSTR 0x10, AHBPCENR 0x14, APB2PCENR 0x18, APB1PCENR 0x1C, BDCTLR 0x20 (LSERDY follows LSEON),
    /// RSTSCKR 0x24 (LSIRDY follows LSION; reset flags: power-on).
    /// </summary>
    public class WCH_RCC : IDoubleWordPeripheral, IKnownSize
    {
        public WCH_RCC(IMachine machine)
        {
            Reset();
        }

        public long Size => 0x400;

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[0] = 0x00000083;                   // HSION, HSIRDY, HSITRIM 16
            regs[0x14 / 4] = 0x14;                  // AHBPCENR: SRAM, flash
            regs[0x24 / 4] = 0x0C000000;            // RSTSCKR: PORRSTF, PINRSTF
        }

        public uint ReadDoubleWord(long offset)
        {
            var i = offset / 4;
            if(i >= regs.Length)
            {
                return 0;
            }
            var v = regs[i];
            switch(offset)
            {
            case 0x00:
                v = (v & ~0x02020002u) | ((v & 1) << 1) | ((v & 0x10000) << 1) | ((v & 0x01000000) << 1);
                break;
            case 0x04:
                v = (v & ~0xCu) | ((v & 3) << 2);
                break;
            case 0x20:
                v = (v & ~2u) | ((v & 1) << 1);
                break;
            case 0x24:
                v = (v & ~2u) | ((v & 1) << 1);
                break;
            }
            return v;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            var i = offset / 4;
            if(i >= regs.Length)
            {
                return;
            }
            if(offset == 0x24 && (value & 0x01000000) != 0)
            {
                value &= 0x00FFFFFF;                    // RMVF clears the reset flags
            }
            regs[i] = value;
        }

        private readonly uint[] regs = new uint[0x40];
    }
}
