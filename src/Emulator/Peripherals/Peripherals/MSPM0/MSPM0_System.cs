//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.MSPM0
{
    /// <summary>
    /// Factory constants (0x41C40000, read only): TRACEID, DEVICEID (PARTNUM, MANUFACTURER 0x17,
    /// bit 0 set), USERID (PART, VARIANT), SRAMFLASH (main flash and SRAM size in KB, one bank),
    /// BSL pin words (erased), PLL start-up words, TEMP_SENSE0 (ADC code of the temperature
    /// sensor at 30 C, <c>tempSense0</c>) and BOOTCRC. Real devices hold per-unit trims; these
    /// values are nominal.
    /// </summary>
    public class MSPM0_FactoryRegion : IDoubleWordPeripheral, IKnownSize
    {
        public MSPM0_FactoryRegion(IMachine machine, int partNumber = 0xBB88, int userPart = 0xAE2D, int variant = 0xC7,
            int flashKB = 128, int sramKB = 32, int tempSense0 = 0x6F0, uint traceId = 0x12345678)
        {
            words[0x00 / 4] = traceId;
            words[0x04 / 4] = ((uint)partNumber << 12) | (0x17u << 1) | 1u;
            words[0x08 / 4] = 0x80000000u | (1u << 28) | ((uint)variant << 16) | (uint)userPart;
            words[0x0C / 4] = 0xFFFFFFFF;
            words[0x10 / 4] = 0xFFFFFFFF;
            words[0x14 / 4] = 0xFFFFFFFF;
            words[0x18 / 4] = ((uint)sramKB << 16) | (uint)flashKB;
            words[0x3C / 4] = (uint)tempSense0;
            words[0x7C / 4] = 0;
        }

        public long Size => 0x80;

        public void Reset()
        {
        }

        public uint ReadDoubleWord(long offset)
        {
            return offset >= 0 && offset < 0x80 ? words[offset / 4] : 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            this.Log(LogLevel.Warning, "write to the factory region ignored (0x{0:X})", offset);
        }

        private readonly uint[] words = new uint[0x20];
    }

    /// <summary>
    /// Small register blocks with standard event registers: WUC (generic event subscribers
    /// FSUB_0/1 forwarded as CPU interrupts EVENT SUB PORT0/1 on outputs SUB0/SUB1), DEBUGSS
    /// (mailbox TXD/RXD registers, storage only), WWDT stand-ins etc. Unlisted registers keep
    /// their written values.
    /// </summary>
    public class MSPM0_Simple : MSPM0_Peripheral
    {
        public MSPM0_Simple(IMachine machine, long size = 0x2000, int powerDomain = 0) : base(machine, size, powerDomain)
        {
            SUB0 = new GPIO();
            SUB1 = new GPIO();
            Reset();
        }

        public GPIO SUB0 { get; }
        public GPIO SUB1 { get; }

        public override void OnSubscribedEvent(int port)
        {
            (port == 0 ? SUB0 : SUB1).Blink();
        }

        protected override void ResetRegisters()
        {
            storage.Clear();
        }

        protected override uint ReadRegister(long offset)
        {
            return storage.TryGetValue(offset, out var v) ? v : 0;
        }

        protected override void WriteRegister(long offset, uint value)
        {
            storage[offset] = value;
        }

        private readonly System.Collections.Generic.Dictionary<long, uint> storage = new System.Collections.Generic.Dictionary<long, uint>();
    }
}
