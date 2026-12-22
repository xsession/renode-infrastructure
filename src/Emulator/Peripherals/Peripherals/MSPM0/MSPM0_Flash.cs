//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Memory;

namespace Antmicro.Renode.Peripherals.MSPM0
{
    /// <summary>
    /// FLASHCTL (SLAU846 / SLAU893 chapter 6, 0x400CD000): the NVM command interface acting on the
    /// MAIN flash (<c>flash</c>, at address 0) and the NONMAIN sector (<c>nonmain</c>, 0x41C00000).
    /// Commands (CMDTYPE, started by CMDEXEC = 1, complete at once):
    ///  * PROGRAM (SIZE 0-3: 1, 2, 4 or 8 flash words of 64 bits; CMDDATA0-15, CMDBYTEN bits 0-7 per
    ///    data byte, bit 8 the ECC byte). Flash bits only go from 1 to 0 (the new value is ANDed);
    ///    with CMDCTL.DATAVEREN a 0 to 1 attempt fails (FAILINVDATA) without programming.
    ///  * ERASE (SIZE 4 = sector of <c>sectorSize</c> bytes, 5 = whole MAIN bank, protected sectors kept).
    ///  * READVERIFY (data bytes and ECC against CMDDATA/expected ECC, FAILVERIFY), BLANKVERIFY (one
    ///    flash word all ones), CLEARSTATUS.
    /// STATCMD: CMDDONE, CMDPASS and the failure flags (FAILWEPROT, FAILVERIFY, FAILILLADDR,
    /// FAILINVDATA). CPU_INT DONE (bit 0) at the end of every command. After program and erase
    /// the dynamic write protection registers return to all ones (protected), CMDDATA to all ones
    /// and CMDBYTEN to 0.
    /// Dynamic protection: CMDWEPROTA one bit per sector 0-31, CMDWEPROTB one bit per 8 sectors
    /// (sectors 32-255; the TRM numbers the bits from sector 0, so bits 4+, while DriverLib on
    /// single-bank parts numbers them from sector 32: a sector is writable when either bit is
    /// clear), CMDWEPROTNM for the NONMAIN sector. On parts without CMDWEPROTA (<c>hasProtA</c>
    /// false, FLASHCTL_SYS_WEPROTAWIDTH 0) CMDWEPROTB covers sectors from 0.
    /// ECC: the F021 SEC-DED code over the 64-bit word and its word address (bits 21:3), as TI's
    /// flash API (Fapi_calculateEcc). Words programmed with a mismatching ECC (ECCGENOVR, CMDDATAECCn)
    /// are corrected: the CPU view (<c>flash</c>) holds the corrected data, the uncorrected view
    /// (<see cref="MSPM0_FlashWindow"/>) the stored bits, and a CPU read of the word sets
    /// SYSCTL SYSSTATUS.FLASHSEC (single error) or FLASHDED and the FLASHDED NMI (double error).
    /// GBLINFO/BANKxINFO describe one bank of <c>flash.Size / sectorSize</c> sectors.
    /// <c>hasEcc: false</c> is for the devices without flash ECC (MSPM0C110x, L11xx, L13xx): a word is its 64 data
    /// bits, nothing is checked.
    /// Not modelled: multi-bank swap, CMDWEPROTC, ADDRXLATEOVR, margin modes and program timing.
    /// </summary>
    public class MSPM0_FLASHCTL : MSPM0_Peripheral
    {
        public MSPM0_FLASHCTL(IMachine machine, MappedMemory flash, MappedMemory nonmain = null, MSPM0_SYSCTL sysctl = null,
            int sectorSize = 1024, bool hasProtA = true, ulong nonmainAddress = 0x41C00000, bool hasEcc = true) : base(machine, 0x2000, 1)
        {
            this.flash = flash;
            this.nonmain = nonmain;
            this.sysctl = sysctl;
            this.sectorSize = sectorSize;
            this.hasProtA = hasProtA;
            this.nonmainAddress = nonmainAddress;
            this.hasEcc = hasEcc;
            Reset();
        }

        /// <summary>The F021 flash ECC of a 64-bit word at <paramref name="address"/>.</summary>
        public static byte CalculateEcc(ulong address, ulong data)
        {
            var a = (uint)(address >> 3) & 0x7FFFF;
            var v = 0;
            for(var i = 0; i < 8; i++)
            {
                v |= (Parity(data & DataSyndrome[i]) ^ Parity(a & AddrSyndrome[i])) << i;
            }
            return (byte)(v ^ 0xFC);
        }

        /// <summary>ECC byte stored for the flash word containing <paramref name="address"/> (system address).</summary>
        public byte StoredEcc(ulong address)
        {
            address &= ~7UL;
            if(eccOverride.TryGetValue(address, out var e))
            {
                return e;
            }
            var data = RawWord(address);
            return data == ulong.MaxValue ? (byte)0xFF : CalculateEcc(address, data);
        }

        /// <summary>The stored (uncorrected) 64-bit word at <paramref name="address"/>.</summary>
        public ulong RawWord(ulong address)
        {
            address &= ~7UL;
            if(rawOverride.TryGetValue(address, out var raw))
            {
                return raw;
            }
            return Mapped(address) ? ReadWord64(address) : ulong.MaxValue;
        }

        protected override void ResetRegisters()
        {
            cmdType = cmdCtl = cmdAddr = cmdByten = 0;
            statCmd = 0;
            cfgCmd = 0x72;
            cfgPcnt = 0;
            for(var i = 0; i < cmdData.Length; i++)
            {
                cmdData[i] = 0xFFFFFFFF;
            }
            for(var i = 0; i < cmdEcc.Length; i++)
            {
                cmdEcc[i] = 0xFF;
            }
            Protect();
        }

        protected override uint ReadRegister(long offset)
        {
            if(offset >= 0x1130 && offset < 0x1170)
            {
                return cmdData[(offset - 0x1130) / 4];
            }
            if(offset >= 0x11B0 && offset < 0x11D0)
            {
                return cmdEcc[(offset - 0x11B0) / 4];
            }
            switch(offset)
            {
            case 0x10FC: return 0x2C101000;     // DESC (module id, version)
            case 0x1100: return 0;
            case 0x1104: return cmdType;
            case 0x1108: return cmdCtl;
            case 0x1120: return cmdAddr;
            case 0x1124: return cmdByten;
            case 0x11D0: return protA;
            case 0x11D4: return protB;
            case 0x1210: return protNM;
            case 0x13B0: return cfgCmd;
            case 0x13B4: return cfgPcnt;
            case 0x13D0: return statCmd;
            case 0x13D8: return 0;
            case 0x13DC: return 0;
            case 0x13F0: return (uint)sectorSize | (1u << 16);              // SECTORSIZE, NUMBANKS 1
            case 0x13F4: return 0x40 | (hasEcc ? 8u << 8 : 0);                           // 64 data bits, 8 ECC bits
            case 0x13F8: return 0;
            case 0x1400: return (uint)(flash.Size / sectorSize);            // BANK0 MAINSIZE
            case 0x1404: return nonmain != null ? 1u : 0u;                 // NONMAINSIZE
            default: return 0;
            }
        }

        protected override void WriteRegister(long offset, uint value)
        {
            if(offset >= 0x1130 && offset < 0x1170)
            {
                cmdData[(offset - 0x1130) / 4] = value;
                return;
            }
            if(offset >= 0x11B0 && offset < 0x11D0)
            {
                cmdEcc[(offset - 0x11B0) / 4] = value & 0xFF;
                return;
            }
            switch(offset)
            {
            case 0x1100:
                if((value & 1) != 0)
                {
                    Execute();
                }
                break;
            case 0x1104: cmdType = value & 0x77; break;
            case 0x1108: cmdCtl = value & 0x0023FE1F; break;
            case 0x1120: cmdAddr = value; break;
            case 0x1124: cmdByten = value & 0x3FFFF; break;
            case 0x11D0: protA = value; break;
            case 0x11D4: protB = value; break;
            case 0x1210: protNM = value; break;
            case 0x13B0: cfgCmd = value & 0x7F; break;
            case 0x13B4: cfgPcnt = value & 0xFFF1; break;
            }
        }

        private void Execute()
        {
            var command = cmdType & 7;
            var size = (cmdType >> 4) & 7;
            statCmd = 0;
            uint fail = 0;
            switch(command)
            {
            case 0:
                break;
            case 1:
                fail = Program(size);
                break;
            case 2:
                fail = Erase(size);
                break;
            case 3:
                fail = ReadVerify(size);
                break;
            case 5:
                break;
            case 6:
                fail = BlankVerify();
                break;
            default:
                fail = 1u << 12;    // FAILMISC
                break;
            }
            this.Log(LogLevel.Debug, "command {0} size {1} at 0x{2:X}: {3}", command, size, cmdAddr, fail == 0 ? "pass" : "fail 0x" + fail.ToString("X"));
            statCmd = 1 | (fail == 0 ? 2u : 0u) | fail;
            if(command == 1 || command == 2)
            {
                Protect();
                for(var i = 0; i < cmdData.Length; i++)
                {
                    cmdData[i] = 0xFFFFFFFF;
                }
                cmdByten = 0;
            }
            SetRaw(0, 1);   // DONE
        }

        private uint Program(uint size)
        {
            if(size > 3)
            {
                return 1u << 6;
            }
            var words = 1 << (int)size;
            var start = (ulong)cmdAddr & ~((ulong)words * 8 - 1);
            for(var w = 0; w < words; w++)
            {
                var addr = start + (ulong)w * 8;
                if(!Mapped(addr))
                {
                    return 1u << 6;     // FAILILLADDR
                }
                if(Protected(addr))
                {
                    return 1u << 4;     // FAILWEPROT
                }
            }
            for(var w = 0; w < words; w++)
            {
                var addr = start + (ulong)w * 8;
                // single word programs always use CMDDATA0/1; multi-word ones take them by position
                var idx = words == 1 ? 0 : w;
                var newData = cmdData[2 * idx] | ((ulong)cmdData[2 * idx + 1] << 32);
                var mask = 0UL;
                for(var b = 0; b < 8; b++)
                {
                    if((cmdByten & (1u << b)) != 0)
                    {
                        mask |= 0xFFUL << (8 * b);
                    }
                }
                var old = RawWord(addr);
                var oldEcc = StoredEcc(addr);
                var programmed = newData | ~mask;
                if((cmdCtl & (1u << 21)) != 0 && (~old & programmed & mask) != 0)
                {
                    return 1u << 8;     // FAILINVDATA
                }
                var data = old & programmed;
                var ecc = oldEcc;
                if((cmdByten & (1u << 8)) != 0)
                {
                    var given = (cmdCtl & (1u << 17)) != 0 ? (byte)cmdEcc[idx] : CalculateEcc(addr, data);
                    ecc = (byte)(oldEcc & given);
                }
                Store(addr, data, ecc);
            }
            return 0;
        }

        private uint Erase(uint size)
        {
            var addr = (ulong)cmdAddr;
            if(size == 5)
            {
                for(var s = 0UL; s < (ulong)flash.Size; s += (ulong)sectorSize)
                {
                    if(!Protected(s))
                    {
                        EraseSector(s);
                    }
                }
                return 0;
            }
            if(size != 4 || !Mapped(addr))
            {
                return 1u << 6;
            }
            var sector = addr & ~((ulong)sectorSize - 1);
            if(Protected(sector))
            {
                return 1u << 4;
            }
            EraseSector(sector);
            return 0;
        }

        private uint ReadVerify(uint size)
        {
            if(size > 3)
            {
                return 1u << 6;
            }
            var words = 1 << (int)size;
            var start = (ulong)cmdAddr & ~((ulong)words * 8 - 1);
            for(var w = 0; w < words; w++)
            {
                var addr = start + (ulong)w * 8;
                if(!Mapped(addr))
                {
                    return 1u << 6;
                }
                var idx = words == 1 ? 0 : w;
                var expected = cmdData[2 * idx] | ((ulong)cmdData[2 * idx + 1] << 32);
                var mask = 0UL;
                for(var b = 0; b < 8; b++)
                {
                    if((cmdByten & (1u << b)) != 0)
                    {
                        mask |= 0xFFUL << (8 * b);
                    }
                }
                var stored = RawWord(addr);
                if(((stored ^ expected) & mask) != 0)
                {
                    return 1u << 5;
                }
                if((cmdByten & (1u << 8)) != 0)
                {
                    var full = (stored & ~mask) | (expected & mask);
                    var eccExpected = (cmdCtl & (1u << 17)) != 0 ? (byte)cmdEcc[idx] : CalculateEcc(addr, full);
                    if(hasEcc && eccExpected != StoredEcc(addr))
                    {
                        return 1u << 5;
                    }
                }
            }
            return 0;
        }

        private uint BlankVerify()
        {
            var addr = (ulong)cmdAddr & ~7UL;
            if(!Mapped(addr))
            {
                return 1u << 6;
            }
            return RawWord(addr) == ulong.MaxValue && StoredEcc(addr) == 0xFF ? 0 : 1u << 5;
        }

        private void Store(ulong addr, ulong data, byte ecc)
        {
            ClearWordState(addr);
            var expected = data == ulong.MaxValue ? (byte)0xFF : CalculateEcc(addr, data);
            var corrected = data;
            var error = 0;      // 0 none, 1 single, 2 double
            if(hasEcc && ecc != expected)
            {
                eccOverride[addr] = ecc;
                var syndrome = (byte)(ecc ^ CalculateEcc(addr, data));
                var bit = SyndromeToDataBit(syndrome);
                if(bit >= 0)
                {
                    corrected = data ^ (1UL << bit);
                    error = 1;
                }
                else if((syndrome & (syndrome - 1)) == 0)
                {
                    error = 1;      // the error is in the ECC byte itself
                }
                else
                {
                    error = 2;
                }
            }
            if(corrected != data)
            {
                rawOverride[addr] = data;
            }
            WriteWord64(addr, corrected);
            if(error != 0)
            {
                var ded = error == 2;
                BusHookDelegate hook = (cpu, a, width, value) => EccErrorRead(ded);
                hooks[addr] = hook;
                machine.SystemBus.AddWatchpointHook(addr, SysbusAccessWidth.DoubleWord | SysbusAccessWidth.Word | SysbusAccessWidth.Byte, Access.Read, hook);
                machine.SystemBus.AddWatchpointHook(addr + 4, SysbusAccessWidth.DoubleWord | SysbusAccessWidth.Word | SysbusAccessWidth.Byte, Access.Read, hook);
            }
        }

        private void EccErrorRead(bool ded)
        {
            this.Log(LogLevel.Debug, "flash ECC {0} error read", ded ? "double" : "single");
            sysctl?.FlashEccError(ded);
        }

        private void EraseSector(ulong sector)
        {
            for(var a = sector; a < sector + (ulong)sectorSize; a += 8)
            {
                ClearWordState(a);
                WriteWord64(a, ulong.MaxValue);
            }
        }

        private void ClearWordState(ulong addr)
        {
            eccOverride.Remove(addr);
            rawOverride.Remove(addr);
            if(hooks.TryGetValue(addr, out var hook))
            {
                machine.SystemBus.RemoveWatchpointHook(addr, hook);
                machine.SystemBus.RemoveWatchpointHook(addr + 4, hook);
                hooks.Remove(addr);
            }
        }

        private bool Mapped(ulong addr)
        {
            return addr < (ulong)flash.Size || (nonmain != null && addr >= nonmainAddress && addr < nonmainAddress + (ulong)nonmain.Size);
        }

        private bool Protected(ulong addr)
        {
            if(addr >= nonmainAddress)
            {
                return (protNM & (1u << (int)(((addr - nonmainAddress) / (ulong)sectorSize) % 32))) != 0;
            }
            var sector = (int)(addr / (ulong)sectorSize);
            if(hasProtA && sector < 32)
            {
                return (protA & (1u << sector)) != 0;
            }
            if(!hasProtA)
            {
                return sector / 8 >= 32 || (protB & (1u << (sector / 8))) != 0;
            }
            if(sector >= 256)
            {
                return true;
            }
            var trmBit = (protB & (1u << (sector / 8))) != 0;
            var dlBit = (protB & (1u << ((sector - 32) / 8))) != 0;
            return trmBit && dlBit;
        }

        private void Protect()
        {
            protA = protB = protNM = 0xFFFFFFFF;
        }

        private ulong ReadWord64(ulong addr)
        {
            var mem = addr >= nonmainAddress ? nonmain : flash;
            var off = (long)(addr >= nonmainAddress ? addr - nonmainAddress : addr);
            return mem.ReadDoubleWord(off) | ((ulong)mem.ReadDoubleWord(off + 4) << 32);
        }

        private void WriteWord64(ulong addr, ulong value)
        {
            var mem = addr >= nonmainAddress ? nonmain : flash;
            var off = (long)(addr >= nonmainAddress ? addr - nonmainAddress : addr);
            mem.WriteDoubleWord(off, (uint)value);
            mem.WriteDoubleWord(off + 4, (uint)(value >> 32));
        }

        private static int SyndromeToDataBit(byte syndrome)
        {
            for(var j = 0; j < 64; j++)
            {
                var column = 0;
                for(var i = 0; i < 8; i++)
                {
                    column |= (int)((DataSyndrome[i] >> j) & 1) << i;
                }
                if(column == syndrome)
                {
                    return j;
                }
            }
            return -1;
        }

        private static int Parity(ulong x)
        {
            x ^= x >> 32;
            x ^= x >> 16;
            x ^= x >> 8;
            x ^= x >> 4;
            x ^= x >> 2;
            x ^= x >> 1;
            return (int)(x & 1);
        }

        // F021 flash ECC syndrome tables (TI Flash API guide, ECC calculation algorithm)
        private static readonly uint[] AddrSyndrome = { 0x554ea, 0x0bad1, 0x2a9b5, 0x6a78d, 0x19f83, 0x07f80, 0x7ff80, 0x0007f };
        private static readonly ulong[] DataSyndrome =
        {
            0xb4d1b4d14b2e4b2e, 0x1557155715571557, 0xa699a699a699a699, 0x38e338e338e338e3,
            0xc0fcc0fcc0fcc0fc, 0xff00ff00ff00ff00, 0xff0000ffff0000ff, 0x00ffff00ff0000ff
        };

        private readonly MappedMemory flash, nonmain;
        private readonly MSPM0_SYSCTL sysctl;
        private readonly int sectorSize;
        private readonly bool hasProtA;
        private readonly ulong nonmainAddress;
        private readonly uint[] cmdData = new uint[16];
        private readonly bool hasEcc;
        private readonly uint[] cmdEcc = new uint[8];
        private readonly Dictionary<ulong, byte> eccOverride = new Dictionary<ulong, byte>();
        private readonly Dictionary<ulong, ulong> rawOverride = new Dictionary<ulong, ulong>();
        private readonly Dictionary<ulong, BusHookDelegate> hooks = new Dictionary<ulong, BusHookDelegate>();
        private uint cmdType, cmdCtl, cmdAddr, cmdByten, statCmd, cfgCmd, cfgPcnt, protA, protB, protNM;
    }

    /// <summary>
    /// Read-only flash views of <see cref="MSPM0_FLASHCTL"/>: <c>kind</c> "uncorrected" (the stored
    /// bits of MAIN flash, 0x00400000 on MSPM0G) or "ecc" (the ECC byte of each 64-bit word in the
    /// low byte of the word, 0x41800000).
    /// </summary>
    public class MSPM0_FlashWindow : IDoubleWordPeripheral, IWordPeripheral, IBytePeripheral, IKnownSize
    {
        public MSPM0_FlashWindow(MSPM0_FLASHCTL flashctl, string kind = "uncorrected", long size = 0x20000)
        {
            this.flashctl = flashctl;
            ecc = kind == "ecc";
            Size = size;
        }

        public long Size { get; }

        public void Reset()
        {
        }

        public uint ReadDoubleWord(long offset)
        {
            if(ecc)
            {
                return (offset & 7) == 0 ? flashctl.StoredEcc((ulong)offset) : 0u;
            }
            return (uint)(flashctl.RawWord((ulong)offset) >> (int)(8 * (offset & 4)));
        }

        public ushort ReadWord(long offset) => (ushort)(ReadDoubleWord(offset & ~3L) >> (int)(8 * (offset & 2)));
        public byte ReadByte(long offset) => (byte)(ReadDoubleWord(offset & ~3L) >> (int)(8 * (offset & 3)));

        public void WriteDoubleWord(long offset, uint value)
        {
        }

        public void WriteWord(long offset, ushort value)
        {
        }

        public void WriteByte(long offset, byte value)
        {
        }

        private readonly MSPM0_FLASHCTL flashctl;
        private readonly bool ecc;
    }
}
