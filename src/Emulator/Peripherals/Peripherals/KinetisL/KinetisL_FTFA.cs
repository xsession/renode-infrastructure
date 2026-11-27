//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Memory;

namespace Antmicro.Renode.Peripherals.MTD
{
    /// <summary>
    /// Flash memory module (FTFA) of the Kinetis L family (KL05 RM chapter 27). Writing 1 to FSTAT.CCIF launches
    /// the command in FCCOB0-B, and it completes at once (CCIF set again, CCIE raises <c>IRQ</c>). Commands:
    /// <list type="bullet">
    /// <item>Read 1s Section (0x01), Program Check (0x02), Read Resource (0x03).</item>
    /// <item>Program Longword (0x06): FCCOB4-7 = bytes 3..0 of the little-endian word, bits only go 1 to 0.</item>
    /// <item>Erase Flash Sector (0x09), Read 1s All Blocks (0x40), Erase All Blocks (0x44).</item>
    /// <item>Read Once / Program Once (0x41/0x43) on 16 four-byte records, and Verify Backdoor Access Key (0x45).</item>
    /// </list>
    /// FPROT0-3, FSEC and FOPT load from the flash configuration field (0x408-0x40F). Programming or erasing a
    /// protected region sets FPVIOL, a bad address, alignment or command sets ACCERR, and a verify that finds
    /// programmed bits sets MGSTAT0.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.WordToByte | AllowedTranslation.DoubleWordToByte)]
    public class KinetisL_FTFA : BasicBytePeripheral, IKnownSize
    {
        public KinetisL_FTFA(IMachine machine, MappedMemory flash, int sectorSize = 1024) : base(machine)
        {
            this.flash = flash;
            this.sectorSize = sectorSize;
            IRQ = new GPIO();
            DefineRegisters();
        }

        public override void Reset()
        {
            base.Reset();
            protectionLoaded = false;
            IRQ.Unset();
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        private long FlashSize => flash.Size;

        private void LoadConfiguration()
        {
            if(protectionLoaded)
            {
                return;
            }
            // the flash configuration field is read at reset; the ELF is loaded after the machine is built, so it is
            // read at the first access instead
            // 0x408 holds FPROT3 ... 0x40B FPROT0; protection[n] is FPROTn
            for(var i = 0; i < 4; i++)
            {
                protection[3 - i] = flash.ReadByte(0x408 + i);
            }
            protectionLoaded = true;
        }

        private bool IsProtected(long address)
        {
            LoadConfiguration();
            // 32 regions; FPROT3 bit 0 is the lowest region; a 0 bit protects it
            var region = (int)(address * 32 / FlashSize);
            var register = 3 - region / 8;
            return (protection[register] & (1 << (region % 8))) == 0;
        }

        private void Launch()
        {
            var command = fccob[0];
            var address = ((long)fccob[1] << 16) | ((long)fccob[2] << 8) | fccob[3];
            accessError.Value = false;
            protectionViolation.Value = false;
            margin.Value = false;
            switch(command)
            {
            case 0x01: // Read 1s Section: FCCOB4-5 longwords from the address
            {
                var count = (fccob[4] << 8) | fccob[5];
                if(!CheckRange(address, count * 4L, 4))
                {
                    break;
                }
                margin.Value = !AllErased(address, count * 4L);
                break;
            }
            case 0x02: // Program Check: the longword at the address equals FCCOB8-B
            {
                if(!CheckRange(address, 4, 4))
                {
                    break;
                }
                margin.Value = flash.ReadDoubleWord(address) != Word(8);
                break;
            }
            case 0x03: // Read Resource: nothing beyond the version ID (0)
                fccob[4] = fccob[5] = fccob[6] = fccob[7] = 0;
                break;
            case 0x06: // Program Longword
            {
                if(!CheckRange(address, 4, 4))
                {
                    break;
                }
                if(IsProtected(address))
                {
                    protectionViolation.Value = true;
                    break;
                }
                var value = Word(4);
                var programmed = flash.ReadDoubleWord(address) & value;
                flash.WriteDoubleWord(address, programmed);
                margin.Value = programmed != value;
                this.Log(LogLevel.Debug, "Programmed 0x{0:X8} at 0x{1:X}", value, address);
                break;
            }
            case 0x09: // Erase Flash Sector
            {
                var sector = address - address % sectorSize;
                if(!CheckRange(address, 4, 4))
                {
                    break;
                }
                if(IsProtected(sector))
                {
                    protectionViolation.Value = true;
                    break;
                }
                Erase(sector, sectorSize);
                this.Log(LogLevel.Debug, "Erased the sector at 0x{0:X}", sector);
                break;
            }
            case 0x40: // Read 1s All Blocks
                margin.Value = !AllErased(0, FlashSize);
                break;
            case 0x41: // Read Once: record FCCOB1 into FCCOB4-7
                if(fccob[1] >= 16)
                {
                    accessError.Value = true;
                    break;
                }
                Array.Copy(programOnce, fccob[1] * 4, fccob, 4, 4);
                break;
            case 0x43: // Program Once: a record can be written once
                if(fccob[1] >= 16)
                {
                    accessError.Value = true;
                    break;
                }
                if(programOnceWritten[fccob[1]])
                {
                    accessError.Value = true;
                    break;
                }
                Array.Copy(fccob, 4, programOnce, fccob[1] * 4, 4);
                programOnceWritten[fccob[1]] = true;
                break;
            case 0x44: // Erase All Blocks (fails if any region is protected)
                for(var region = 0L; region < FlashSize; region += FlashSize / 32)
                {
                    if(IsProtected(region))
                    {
                        protectionViolation.Value = true;
                    }
                }
                if(!protectionViolation.Value)
                {
                    Erase(0, FlashSize);
                    protectionLoaded = false;
                }
                break;
            case 0x45: // Verify Backdoor Access Key: the key is FCCOB4-B; backdoor access is not enabled here
                accessError.Value = true;
                break;
            default:
                this.Log(LogLevel.Warning, "Unknown flash command 0x{0:X2}", command);
                accessError.Value = true;
                break;
            }
            UpdateInterrupt();
        }

        private bool CheckRange(long address, long length, int alignment)
        {
            if(address % alignment != 0 || address < 0 || address + length > FlashSize)
            {
                accessError.Value = true;
                return false;
            }
            return true;
        }

        private uint Word(int first)
        {
            // FCCOB4 (8) is byte 3 of the longword, FCCOB7 (B) byte 0
            return (uint)((fccob[first] << 24) | (fccob[first + 1] << 16) | (fccob[first + 2] << 8) | fccob[first + 3]);
        }

        private bool AllErased(long address, long length)
        {
            for(var offset = 0L; offset < length; offset += 4)
            {
                if(flash.ReadDoubleWord(address + offset) != 0xFFFFFFFF)
                {
                    return false;
                }
            }
            return true;
        }

        private void Erase(long address, long length)
        {
            for(var offset = 0L; offset < length; offset += 4)
            {
                flash.WriteDoubleWord(address + offset, 0xFFFFFFFF);
            }
        }

        private void UpdateInterrupt()
        {
            IRQ.Set(completeInterruptEnable.Value);
        }

        protected override void DefineRegisters()
        {
            Registers.Status.Define(this, 0x80)
                .WithFlag(0, out margin, FieldMode.Read, name: "MGSTAT0")
                .WithReservedBits(1, 3)
                .WithFlag(4, out protectionViolation, FieldMode.Read | FieldMode.WriteOneToClear, name: "FPVIOL")
                .WithFlag(5, out accessError, FieldMode.Read | FieldMode.WriteOneToClear, name: "ACCERR")
                .WithFlag(6, FieldMode.Read | FieldMode.WriteOneToClear, name: "RDCOLERR")
                // commands complete at once: CCIF reads 1; writing 1 launches the command in FCCOB
                .WithFlag(7, valueProviderCallback: _ => true, writeCallback: (_, val) =>
                {
                    if(val)
                    {
                        if(accessError.Value || protectionViolation.Value)
                        {
                            this.Log(LogLevel.Warning, "Command launched with ACCERR/FPVIOL set: ignored");
                            return;
                        }
                        Launch();
                    }
                }, name: "CCIF");
            Registers.Configuration.Define(this)
                .WithReservedBits(0, 4)
                .WithFlag(4, name: "ERSSUSP")
                .WithFlag(5, FieldMode.Read, valueProviderCallback: _ => false, name: "ERSAREQ")
                .WithFlag(6, name: "RDCOLLIE")
                .WithFlag(7, out completeInterruptEnable, writeCallback: (_, __) => UpdateInterrupt(), name: "CCIE");
            Registers.Security.Define(this)
                .WithValueField(0, 8, FieldMode.Read, valueProviderCallback: _ => flash.ReadByte(0x40C), name: "FSEC");
            Registers.Options.Define(this)
                .WithValueField(0, 8, FieldMode.Read, valueProviderCallback: _ => flash.ReadByte(0x40D), name: "FOPT");
            // FCCOB3..0 at 0x4..0x7, FCCOB7..4 at 0x8..0xB, FCCOBB..8 at 0xC..0xF (big-endian groups)
            for(var offset = 0x4; offset <= 0xF; offset++)
            {
                var index = (offset & ~3) - 4 + (3 - (offset & 3));
                RegistersCollection.DefineRegister(offset)
                    .WithValueField(0, 8, valueProviderCallback: _ => fccob[index], writeCallback: (_, val) => fccob[index] = (byte)val, name: "FCCOB" + index.ToString("X"));
            }
            for(var i = 0; i < 4; i++)
            {
                var register = i;
                // FPROT3..0 at 0x10..0x13; bits can only be set (unprotected regions protected) until a reset
                RegistersCollection.DefineRegister(0x10 + register)
                    .WithValueField(0, 8, valueProviderCallback: _ =>
                    {
                        LoadConfiguration();
                        return protection[3 - register];
                    }, writeCallback: (_, val) =>
                    {
                        LoadConfiguration();
                        protection[3 - register] &= (byte)val;
                    }, name: "FPROT" + (3 - register));
            }
        }

        private bool protectionLoaded;
        private readonly byte[] protection = new byte[4];
        private readonly byte[] fccob = new byte[12];
        private readonly byte[] programOnce = new byte[64];
        private readonly bool[] programOnceWritten = new bool[16];

        private IFlagRegisterField margin;
        private IFlagRegisterField protectionViolation;
        private IFlagRegisterField accessError;
        private IFlagRegisterField completeInterruptEnable;

        private readonly MappedMemory flash;
        private readonly int sectorSize;

        private enum Registers
        {
            Status = 0x0,
            Configuration = 0x1,
            Security = 0x2,
            Options = 0x3,
        }
    }
}
