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
using Antmicro.Renode.Peripherals.Memory;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Nordic
{
    /// <summary>
    /// nRF52840 NVMC (non-volatile memory controller) for a <see cref="MappedMemory"/> flash and UICR.
    /// CONFIG selects read-only (0), write (WEN = 1), erase (EEN = 2) or partial erase (PEEN = 4).
    /// ERASEPAGE / ERASEPCR1 / ERASEPCR0 erase one 4 KB page, ERASEALL erases flash and UICR, ERASEUICR the UICR,
    /// ERASEPAGEPARTIAL erases a page in ERASEPAGEPARTIALCFG-millisecond steps (the page is erased once 85 ms
    /// have accumulated). READY / READYNEXT drop for the datasheet operation time (page erase 85 ms, erase all
    /// 173 ms, scaled by <see cref="TimeScale"/>) and the CPU keeps running, as when executing from RAM.
    /// The flash contents are written by the CPU directly; with CONFIG.WEN clear such writes are not blocked
    /// (MappedMemory has no write hook), and a write does not AND with the old contents the way flash cells do.
    /// ICACHECNF is kept; IHIT and IMISS read 0. The ACL block (0x800, sharing this page) keeps its eight regions
    /// (ADDR, SIZE, PERM; write-once until reset) but does not block accesses.
    /// </summary>
    public class NRF52840_NVMC : IDoubleWordPeripheral, IKnownSize
    {
        public NRF52840_NVMC(IMachine machine, MappedMemory flash, MappedMemory uicr = null, uint pageSize = 0x1000, bool eraseUicrAtStart = true)
        {
            this.machine = machine;
            this.flash = flash;
            this.uicr = uicr;
            this.pageSize = pageSize;
            // the UICR is non-volatile: it starts erased and keeps its contents across resets
            if(uicr != null && eraseUicrAtStart)
            {
                Fill(uicr, 0, uicr.Size);
            }
            Reset();
        }

        public void Reset()
        {
            config = 0;
            icachecnf = 0;
            busyUntil = TimeInterval.Empty;
            partialCfg = 0x0A;
            Array.Clear(acl, 0, acl.Length);
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset & 0xFFC)
            {
            case 0x400:
            case 0x408:
                return Busy ? 0u : 1u;
            case 0x504:
                return config;
            case 0x51C:
                return partialCfg;
            case 0x540:
                return icachecnf;
            case 0x548:
            case 0x54C:
                return 0;
            }
            if((offset & 0xFFC) >= 0x800 && (offset & 0xFFC) < 0x880)
            {
                return acl[((offset & 0xFFC) - 0x800) / 4];
            }
            this.Log(LogLevel.Warning, "Read from unhandled offset 0x{0:X}", offset);
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset & 0xFFC)
            {
            case 0x504:
                config = value & 7;
                return;
            case 0x508: // ERASEPAGE / ERASEPCR1
            case 0x510: // ERASEPCR0
                if(config != 2)
                {
                    this.Log(LogLevel.Warning, "ERASEPAGE 0x{0:X} without CONFIG.EEN", value);
                    return;
                }
                ErasePage(value);
                Delay(85000);
                return;
            case 0x50C:
                if((value & 1) != 0 && config == 2)
                {
                    Fill(flash, 0, flash.Size);
                    if(uicr != null)
                    {
                        Fill(uicr, 0, uicr.Size);
                    }
                    Delay(173000);
                }
                return;
            case 0x514:
                if((value & 1) != 0 && config == 2 && uicr != null)
                {
                    Fill(uicr, 0, uicr.Size);
                    Delay(85000);
                }
                return;
            case 0x518:
                if(config != 4)
                {
                    this.Log(LogLevel.Warning, "ERASEPAGEPARTIAL 0x{0:X} without CONFIG.PEEN", value);
                    return;
                }
                var page = (value / pageSize) * pageSize;
                partialDone = (page == partialPage) ? partialDone + partialCfg : partialCfg;
                partialPage = page;
                if(partialDone >= 85)
                {
                    ErasePage(page);
                    partialDone = 0;
                    partialPage = uint.MaxValue;
                }
                Delay((ulong)partialCfg * 1000);
                return;
            case 0x51C:
                partialCfg = value & 0x7F;
                return;
            case 0x540:
                icachecnf = value & 0x101;
                return;
            case 0x548:
            case 0x54C:
                return;
            }
            if((offset & 0xFFC) >= 0x800 && (offset & 0xFFC) < 0x880)
            {
                // ACL[n].ADDR / SIZE / PERM: write-once until reset, as on the chip
                var i = ((offset & 0xFFC) - 0x800) / 4;
                if(acl[i] == 0)
                {
                    acl[i] = value;
                }
                return;
            }
            this.Log(LogLevel.Warning, "Write 0x{0:X} to unhandled offset 0x{1:X}", value, offset);
        }

        /// <summary>Scale of the erase times (1 = datasheet times, 0 = instantaneous).</summary>
        public double TimeScale { get; set; } = 1.0;

        public long Size => 0x1000;

        private bool Busy => busyUntil != TimeInterval.Empty && machine.ElapsedVirtualTime.TimeElapsed < busyUntil;

        private void Delay(ulong microseconds)
        {
            if(TimeScale <= 0)
            {
                return;
            }
            busyUntil = machine.ElapsedVirtualTime.TimeElapsed + TimeInterval.FromMicroseconds((ulong)(microseconds * TimeScale));
        }

        private void ErasePage(uint address)
        {
            if(uicr != null && address >= 0x10001000 && address < 0x10002000)
            {
                Fill(uicr, 0, uicr.Size);
                return;
            }
            var page = (long)(address / pageSize) * pageSize;
            if(page >= flash.Size)
            {
                this.Log(LogLevel.Warning, "Erase of page 0x{0:X} outside the flash", address);
                return;
            }
            Fill(flash, page, pageSize);
        }

        private static void Fill(MappedMemory memory, long offset, long length)
        {
            var ff = new byte[length];
            for(var i = 0; i < ff.Length; i++)
            {
                ff[i] = 0xFF;
            }
            memory.WriteBytes(offset, ff, 0, ff.Length);
        }

        private uint config;
        private uint icachecnf;
        private uint partialCfg;
        private uint partialPage = uint.MaxValue;
        private uint partialDone;
        private TimeInterval busyUntil;
        private readonly uint[] acl = new uint[32];

        private readonly IMachine machine;
        private readonly MappedMemory flash;
        private readonly MappedMemory uicr;
        private readonly uint pageSize;
    }
}
