//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Nordic
{
    /// <summary>
    /// nRF52840 FICR (factory information, read-only): CODEPAGESIZE/CODESIZE, DEVICEID, ER/IR, DEVICEADDRTYPE/
    /// DEVICEADDR, INFO (PART 0x52840, VARIANT, PACKAGE, RAM, FLASH), the PRODTEST/errata identification words at
    /// 0x130/0x134 read by the nrfx start-up code (nRF52840, latest revision, so no errata work-arounds are
    /// applied), the TEMP calibration words and the NFC tag header. Unlisted words read 0xFFFFFFFF, as unprogrammed
    /// factory words do. <see cref="DeviceId"/> and <see cref="DeviceAddress"/> can be set per machine.
    /// </summary>
    public class NRF52840_FICR : IDoubleWordPeripheral, IKnownSize
    {
        public NRF52840_FICR(IMachine machine, ulong deviceId = 0x0123456789ABCDEF, ulong deviceAddress = 0xC0FFEE123456, string package = "QIAA")
        {
            DeviceId = deviceId;
            DeviceAddress = deviceAddress;
            this.package = package;
        }

        public void Reset()
        {
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x010: return 0x1000;           // CODEPAGESIZE
            case 0x014: return 256;              // CODESIZE (pages)
            case 0x060: return (uint)DeviceId;
            case 0x064: return (uint)(DeviceId >> 32);
            case 0x0A0: return 1;                // DEVICEADDRTYPE: random static
            case 0x0A4: return (uint)DeviceAddress;
            case 0x0A8: return (uint)(DeviceAddress >> 32) | 0xFFFF0000;
            case 0x100: return 0x52840;          // INFO.PART
            case 0x104: return 0x41414430;       // INFO.VARIANT "AAD0"
            case 0x108: return package == "CKAA" ? 0x2005u : 0x2004u; // INFO.PACKAGE QI / CK
            case 0x10C: return 256;              // INFO.RAM (KB)
            case 0x110: return 1024;             // INFO.FLASH (KB)
            case 0x130: return 0x08;             // errata identification: nRF52840
            case 0x134: return 0x05;             // revision
            case 0x404: return 0x326;            // TEMP.A0
            case 0x408: return 0x348;
            case 0x40C: return 0x3AA;
            case 0x410: return 0x40E;
            case 0x414: return 0x4BD;
            case 0x418: return 0x5A3;
            case 0x41C: return 0x3FEF;           // TEMP.B0
            case 0x420: return 0x3FBE;
            case 0x424: return 0x3FBE;
            case 0x428: return 0x0012;
            case 0x42C: return 0x0124;
            case 0x430: return 0x027C;
            case 0x434: return 0xE2;             // TEMP.T0
            case 0x438: return 0x00;
            case 0x43C: return 0x19;
            case 0x440: return 0x3C;
            case 0x444: return 0x50;
            case 0x450: return 0x5F | ((uint)(DeviceId & 0xFFFFFF) << 8); // NFC.TAGHEADER0
            case 0x454: return (uint)(DeviceId >> 24);
            case 0x458: return 0;
            case 0x45C: return 0;
            }
            if(offset >= 0x080 && offset < 0x0A0)
            {
                // ER (0x80-0x8F) and IR (0x90-0x9F) keys derived from the device ID
                return (uint)(DeviceId * (ulong)(offset + 0x9E3779B9)) ^ (uint)offset;
            }
            return 0xFFFFFFFF;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            this.Log(LogLevel.Warning, "Write to the read-only FICR at 0x{0:X}", offset);
        }

        public ulong DeviceId { get; set; }

        public ulong DeviceAddress { get; set; }

        public long Size => 0x1000;

        private readonly string package;
    }
}
