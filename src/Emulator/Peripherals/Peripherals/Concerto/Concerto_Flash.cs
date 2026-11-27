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

namespace Antmicro.Renode.Peripherals.Concerto
{
    /// <summary>
    /// F021 flash module controller (FMC) of one Concerto subsystem: M3 at 0x400FA000, C28 at word 0x4000
    /// (SPRUH22 5.4; the state-machine registers are described only by the F021 Flash API headers,
    /// <c>Registers_Concerto_*.h</c>). One model serves both: offsets are bus bytes (C28: 2 × word offset), and
    /// a C28 16-bit access is half of a 32-bit register (the low half at the lower address).
    /// <list type="bullet">
    /// <item>Register storage for the read-control, ECC, power and pump registers. FBPRDY (0x44) is derived:
    /// BANKRDY while FBFALLBACK (0x40) bits 1:0 select a non-sleep bank power mode, PUMPRDY while FPAC1 (0x48)
    /// PMPPWR is set (so software that powers the flash down sees FBPRDY = 0).</item>
    /// <item>FCFG_BANK (0x400) reads one 144-bit bank (128 data + 16 ECC bits), as the Flash API expects.</item>
    /// <item>The flash state machine registers 0x204–0x2C4 accept writes only while FSM_WR_ENA (0x288) is 5.
    /// FSM_EXECUTE (0x2B4) = 0x15 runs FSM_COMMAND (0x20C) at FADDR (0x110, the bus byte address: the C28 Flash
    /// API writes 2 × the word address) at once (FMSTAT.BUSY is never seen set):
    /// program data (2) ANDs the 16 bytes of FWPWRITE0–3 (0x120, in bus byte order) into the 16-byte-aligned
    /// flash line, erase sector (6) sets the sector
    /// holding FADDR to 0xFF, erase bank (8) the whole bank, clear status (0x10) clears FMSTAT. A sector whose
    /// FBSE (0x34) bit is clear is not changed and sets FMSTAT.CSTAT. FWPWRITE reads 0xFF.. again after each
    /// command. Addresses outside the bank (the ECC and OTP spaces) are accepted and ignored. ECC is not
    /// computed.</item>
    /// </list>
    /// The sectors (bus bytes from <c>flashBase</c>, the same on both cores): 4 × 16 KB, 6 × 64 KB, 4 × 16 KB
    /// (sectors N..A on the M3; 8 K / 32 K words on the C28). Program/erase times are not modelled.
    /// <c>addressUnit</c> is the number of bus bytes per FADDR unit (1 on both cores).
    /// </summary>
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord)]
    public class Concerto_FlashController : IDoubleWordPeripheral, IWordPeripheral, IKnownSize
    {
        public Concerto_FlashController(IMachine machine, ICPU cpu, long flashBase, long flashSize = 0x80000, long size = 0x800,
                                        int addressUnit = 1)
        {
            this.machine = machine;
            this.cpu = cpu;
            this.flashBase = (ulong)flashBase;
            this.flashSize = (ulong)flashSize;
            this.addressUnit = addressUnit;
            Size = size;
            Reset();
        }

        public long Size { get; }

        public void Reset()
        {
            values.Clear();
            values[FcfgBank] = 0x901;
            ClearWriteBuffer();
        }

        public uint ReadDoubleWord(long offset)
        {
            offset &= ~3L;
            switch(offset)
            {
            case Fbprdy:
                return ((Get(Fbfallback) & 3) != 0 ? 1u : 0) | ((Get(Fpac1) & 1) != 0 ? 0x8000u : 0);
            case FmStat:
                return fmstat;
            default:
                return Get(offset);
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            offset &= ~3L;
            if(offset >= FsmFirst && offset <= FsmLast && offset != FsmWrEna && (Get(FsmWrEna) & 7) != 5)
            {
                this.Log(LogLevel.Debug, "FSM register 0x{0:X} written while FSM_WR_ENA is locked; ignored", offset);
                return;
            }
            switch(offset)
            {
            case Fbprdy:
            case FmStat:
            case FcfgBank:
                return;
            case FsmExecute:
                values[offset] = value;
                if((value & 0x1F) == 0x15)
                {
                    Execute();
                }
                return;
            default:
                values[offset] = value;
                return;
            }
        }

        public ushort ReadWord(long offset)
        {
            var v = ReadDoubleWord(offset & ~3L);
            return (ushort)((offset & 2) != 0 ? v >> 16 : v);
        }

        public void WriteWord(long offset, ushort value)
        {
            var reg = offset & ~3L;
            var shift = (offset & 2) != 0 ? 16 : 0;
            var old = reg == FsmExecute ? 0 : Get(reg);
            WriteDoubleWord(reg, (old & ~(0xFFFFu << shift)) | ((uint)value << shift));
        }

        private void Execute()
        {
            var command = Get(FsmCommand) & 0x3F;
            var address = (ulong)Get(Faddr) * (ulong)addressUnit;      // bus address of FADDR
            var inBank = address >= flashBase && address < flashBase + flashSize;
            switch(command)
            {
            case 0x02:  // program data
                if(inBank)
                {
                    var line = (address - flashBase) & ~15UL;
                    if(SectorEnabled(line))
                    {
                        for(var i = 0; i < 16; i++)
                        {
                            // FWPWRITE0-3 hold the line as it lies on the bus (byte i of the line at offset 0x120 + i)
                            var data = (byte)(Get(Fwpwrite0 + 4 * (i / 4)) >> (8 * (i % 4)));
                            var a = flashBase + line + (ulong)i;
                            machine.SystemBus.WriteByte(a, (byte)(machine.SystemBus.ReadByte(a, cpu) & data), cpu);
                        }
                    }
                }
                ClearWriteBuffer();
                break;
            case 0x06:  // erase sector
                if(inBank)
                {
                    var off = address - flashBase;
                    if(SectorEnabled(off))
                    {
                        var (start, length) = Sector(off);
                        Fill(start, length);
                    }
                }
                break;
            case 0x08:  // erase bank
                if(inBank)
                {
                    Fill(0, flashSize);
                }
                break;
            case 0x10:  // clear status
                fmstat = 0;
                break;
            default:
                this.Log(LogLevel.Debug, "FSM command 0x{0:X} at 0x{1:X}: no effect", command, address);
                break;
            }
        }

        private bool SectorEnabled(ulong offset)
        {
            var index = SectorIndex(offset);
            if(index < 16 && (Get(Fbse) & (1u << index)) == 0)
            {
                fmstat |= 0x10;     // CSTAT: command failed
                this.Log(LogLevel.Warning, "sector {0} is not enabled in FBSE: program/erase ignored", index);
                return false;
            }
            return true;
        }

        private int SectorIndex(ulong offset)
        {
            var start = 0UL;
            for(var i = 0; i < SectorSizes.Length; i++)
            {
                if(offset < start + SectorSizes[i])
                {
                    return i;
                }
                start += SectorSizes[i];
            }
            return SectorSizes.Length;
        }

        private (ulong, ulong) Sector(ulong offset)
        {
            var start = 0UL;
            foreach(var size in SectorSizes)
            {
                if(offset < start + size)
                {
                    return (start, size);
                }
                start += size;
            }
            return (offset & ~0x3FFFUL, 0x4000);
        }

        private void Fill(ulong start, ulong length)
        {
            var ff = new byte[length];
            for(var i = 0UL; i < length; i++)
            {
                ff[i] = 0xFF;
            }
            machine.SystemBus.WriteBytes(ff, flashBase + start, context: cpu);
        }

        private void ClearWriteBuffer()
        {
            for(var i = 0; i < 9; i++)
            {
                values[Fwpwrite0 + 4 * i] = 0xFFFFFFFF;     // FWPWRITE0-7, FWPWRITE_ECC
            }
        }

        private uint Get(long offset) => values.TryGetValue(offset, out var v) ? v : 0;

        private static readonly ulong[] SectorSizes =
        {
            0x4000, 0x4000, 0x4000, 0x4000, 0x10000, 0x10000, 0x10000, 0x10000, 0x10000, 0x10000, 0x4000, 0x4000, 0x4000, 0x4000
        };

        private const long Fbse = 0x34, Fbfallback = 0x40, Fbprdy = 0x44, Fpac1 = 0x48, FmStat = 0x54, Faddr = 0x110,
            Fwpwrite0 = 0x120, FsmFirst = 0x204, FsmCommand = 0x20C, FsmWrEna = 0x288, FsmExecute = 0x2B4,
            FsmLast = 0x2C4, FcfgBank = 0x400;

        private readonly Dictionary<long, uint> values = new Dictionary<long, uint>();
        private readonly IMachine machine;
        private readonly ICPU cpu;
        private readonly ulong flashBase, flashSize;
        private readonly int addressUnit;
        private uint fmstat;
    }
}
