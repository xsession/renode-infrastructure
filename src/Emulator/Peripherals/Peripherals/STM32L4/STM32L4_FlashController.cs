//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Memory;

namespace Antmicro.Renode.Peripherals.STM32
{
    /// <summary>
    /// STM32L4/L4+ flash interface (RM0351 §3): ACR, KEYR/OPTKEYR unlock sequences (CR.LOCK/OPTLOCK), SR flags
    /// (EOP, PROGERR, WRPERR, PGAERR, PGSERR, OPTVERR; BSY is never seen), CR page erase (PER + PNB + BKER), mass
    /// erase (MER1/MER2), programming (PG: the double-words go straight to the flash memory), fast programming
    /// (FSTPG), OBL_LAUNCH (a system reset) and the option bytes (OPTR, PCROP, WRP areas), which keep the values the
    /// software programmed with OPTSTRT. Erasing fills with 0xFF; <c>pageSize</c> and <c>dualBank</c> (BKER
    /// selects the second half of <c>flash</c>) describe the device: 2 KB pages, dual bank for 1 MB parts.
    /// </summary>
    public class STM32L4_FlashController : BasicDoubleWordPeripheral, IKnownSize
    {
        public STM32L4_FlashController(IMachine machine, MappedMemory flash, int pageSize = 0x800, bool dualBank = true,
            uint optionBytes = 0xFFEFF8AA) : base(machine)
        {
            this.flash = flash;
            this.pageSize = pageSize;
            this.dualBank = dualBank;
            defaultOptionBytes = optionBytes;
            DefineRegisters();
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            keyStage = optionKeyStage = 0;
        }

        public long Size => 0x400;

        private long BankSize => dualBank ? flash.Size / 2 : flash.Size;

        private void Erase(long offset, long length)
        {
            this.Log(LogLevel.Debug, "Erasing 0x{0:X} bytes at flash offset 0x{1:X}", length, offset);
            flash.WriteBytes(offset, Enumerable.Repeat((byte)0xFF, (int)length).ToArray(), 0, (int)length);
        }

        private void Start()
        {
            if(lockBit.Value)
            {
                this.Log(LogLevel.Warning, "STRT with the flash locked");
                programmingSequenceError.Value = true;
                return;
            }
            if(pageErase.Value)
            {
                var bank = bankErase.Value ? 1 : 0;
                Erase(bank * BankSize + (long)pageNumber.Value * pageSize, pageSize);
            }
            if(massErase1.Value)
            {
                Erase(0, BankSize);
            }
            if(massErase2.Value && dualBank)
            {
                Erase(BankSize, BankSize);
            }
            endOfOperation.Value = true;
        }

        private void DefineRegisters()
        {
            Registers.AccessControl.Define(this, 0x600)
                .WithValueField(0, 3, name: "LATENCY")
                .WithReservedBits(3, 5)
                .WithFlag(8, name: "PRFTEN")
                .WithFlag(9, name: "ICEN")
                .WithFlag(10, name: "DCEN")
                .WithFlag(11, name: "ICRST")
                .WithFlag(12, name: "DCRST")
                .WithFlag(13, name: "RUN_PD")
                .WithFlag(14, name: "SLEEP_PD")
                .WithReservedBits(15, 17);
            Registers.PowerDownKey.Define(this)
                .WithValueField(0, 32, FieldMode.Write, name: "PDKEYR");
            Registers.Key.Define(this)
                .WithValueField(0, 32, FieldMode.Write, writeCallback: (_, val) =>
                {
                    if(keyStage == 0 && val == 0x45670123)
                    {
                        keyStage = 1;
                    }
                    else if(keyStage == 1 && val == 0xCDEF89AB)
                    {
                        lockBit.Value = false;
                        keyStage = 0;
                    }
                    else
                    {
                        keyStage = 0;
                        lockBit.Value = true;
                        this.Log(LogLevel.Warning, "Wrong flash key 0x{0:X}", val);
                    }
                }, name: "KEYR");
            Registers.OptionKey.Define(this)
                .WithValueField(0, 32, FieldMode.Write, writeCallback: (_, val) =>
                {
                    if(optionKeyStage == 0 && val == 0x08192A3B)
                    {
                        optionKeyStage = 1;
                    }
                    else if(optionKeyStage == 1 && val == 0x4C5D6E7F)
                    {
                        optionLock.Value = false;
                        optionKeyStage = 0;
                    }
                    else
                    {
                        optionKeyStage = 0;
                    }
                }, name: "OPTKEYR");
            Registers.Status.Define(this)
                .WithFlag(0, out endOfOperation, FieldMode.Read | FieldMode.WriteOneToClear, name: "EOP")
                .WithFlag(1, FieldMode.Read | FieldMode.WriteOneToClear, name: "OPERR")
                .WithReservedBits(2, 1)
                .WithFlag(3, FieldMode.Read | FieldMode.WriteOneToClear, name: "PROGERR")
                .WithFlag(4, FieldMode.Read | FieldMode.WriteOneToClear, name: "WRPERR")
                .WithFlag(5, FieldMode.Read | FieldMode.WriteOneToClear, name: "PGAERR")
                .WithFlag(6, FieldMode.Read | FieldMode.WriteOneToClear, name: "SIZERR")
                .WithFlag(7, out programmingSequenceError, FieldMode.Read | FieldMode.WriteOneToClear, name: "PGSERR")
                .WithFlag(8, FieldMode.Read | FieldMode.WriteOneToClear, name: "MISERR")
                .WithFlag(9, FieldMode.Read | FieldMode.WriteOneToClear, name: "FASTERR")
                .WithReservedBits(10, 4)
                .WithFlag(14, FieldMode.Read | FieldMode.WriteOneToClear, name: "RDERR")
                .WithFlag(15, FieldMode.Read | FieldMode.WriteOneToClear, name: "OPTVERR")
                .WithFlag(16, FieldMode.Read, valueProviderCallback: _ => false, name: "BSY")
                .WithReservedBits(17, 15);
            Registers.Control.Define(this, 0xC0000000)
                .WithFlag(0, name: "PG")
                .WithFlag(1, out pageErase, name: "PER")
                .WithFlag(2, out massErase1, name: "MER1")
                .WithValueField(3, 8, out pageNumber, name: "PNB")
                .WithFlag(11, out bankErase, name: "BKER")
                .WithReservedBits(12, 3)
                .WithFlag(15, out massErase2, name: "MER2")
                .WithFlag(16, FieldMode.Read | FieldMode.Set, writeCallback: (_, val) => { if(val) { Start(); } },
                    valueProviderCallback: _ => false, name: "STRT")
                .WithFlag(17, FieldMode.Read | FieldMode.Set, writeCallback: (_, val) =>
                {
                    if(val && !optionLock.Value)
                    {
                        endOfOperation.Value = true; // the option byte registers already hold the new values
                    }
                }, valueProviderCallback: _ => false, name: "OPTSTRT")
                .WithFlag(18, name: "FSTPG")
                .WithReservedBits(19, 5)
                .WithFlag(24, name: "EOPIE")
                .WithFlag(25, name: "ERRIE")
                .WithFlag(26, name: "RDERRIE")
                .WithFlag(27, FieldMode.Read | FieldMode.Set, writeCallback: (_, val) =>
                {
                    if(val)
                    {
                        this.Log(LogLevel.Info, "OBL_LAUNCH: option bytes reloaded, system reset");
                        machine.RequestReset();
                    }
                }, valueProviderCallback: _ => false, name: "OBL_LAUNCH")
                .WithReservedBits(28, 2)
                .WithFlag(30, out optionLock, FieldMode.Read | FieldMode.Set, name: "OPTLOCK")
                .WithFlag(31, out lockBit, FieldMode.Read | FieldMode.Set, writeCallback: (_, val) =>
                {
                    if(val)
                    {
                        optionLock.Value = true;
                    }
                }, name: "LOCK");
            Registers.EccRegister.Define(this).WithValueField(0, 32, name: "ECCR");
            // option bytes: kept across resets of this peripheral (they are flash), so they do not reset with it
            Registers.Option.Define(this, defaultOptionBytes).WithValueField(0, 32, name: "OPTR");
            Registers.PcropStart1.Define(this, 0xFFFF0000).WithValueField(0, 32, name: "PCROP1SR");
            Registers.PcropEnd1.Define(this, 0x0FFF0000).WithValueField(0, 32, name: "PCROP1ER");
            Registers.WrpArea1A.Define(this, 0xFF00FFFF).WithValueField(0, 32, name: "WRP1AR");
            Registers.WrpArea1B.Define(this, 0xFF00FFFF).WithValueField(0, 32, name: "WRP1BR");
            Registers.PcropStart2.Define(this, 0xFFFF0000).WithValueField(0, 32, name: "PCROP2SR");
            Registers.PcropEnd2.Define(this, 0xFFFF0000).WithValueField(0, 32, name: "PCROP2ER");
            Registers.WrpArea2A.Define(this, 0xFF00FFFF).WithValueField(0, 32, name: "WRP2AR");
            Registers.WrpArea2B.Define(this, 0xFF00FFFF).WithValueField(0, 32, name: "WRP2BR");
        }

        private readonly MappedMemory flash;
        private readonly int pageSize;
        private readonly bool dualBank;
        private readonly uint defaultOptionBytes;
        private int keyStage;
        private int optionKeyStage;
        private IFlagRegisterField lockBit, optionLock, pageErase, massErase1, massErase2, bankErase, endOfOperation,
            programmingSequenceError;
        private IValueRegisterField pageNumber;

        private enum Registers
        {
            AccessControl = 0x00,
            PowerDownKey = 0x04,
            Key = 0x08,
            OptionKey = 0x0C,
            Status = 0x10,
            Control = 0x14,
            EccRegister = 0x18,
            Option = 0x20,
            PcropStart1 = 0x24,
            PcropEnd1 = 0x28,
            WrpArea1A = 0x2C,
            WrpArea1B = 0x30,
            PcropStart2 = 0x44,
            PcropEnd2 = 0x48,
            WrpArea2A = 0x4C,
            WrpArea2B = 0x50,
        }
    }
}
