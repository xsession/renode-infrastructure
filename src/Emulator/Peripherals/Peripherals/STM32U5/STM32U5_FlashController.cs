//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Memory;

namespace Antmicro.Renode.Peripherals.STM32
{
    /// <summary>
    /// STM32U5 embedded flash interface (RM0456 §7), non-secure and secure register sets: ACR, NSKEYR/SECKEYR and
    /// OPTKEYR unlock sequences, NSSR/SECSR (EOP and error flags, BSY never seen), NSCR/SECCR page erase
    /// (PER + PNB + BKER), bank mass erase (MER1/MER2), programming (PG: the quad-words go straight to the flash
    /// memory), OPTSTRT, OBL_LAUNCH (a system reset) and the option bytes (OPTR, boot addresses, WRP areas,
    /// kept as programmed). Erasing fills with 0xFF; <c>pageSize</c> 8 KB, two banks of half <c>flash</c>.
    /// </summary>
    public class STM32U5_FlashController : BasicDoubleWordPeripheral, IKnownSize
    {
        public STM32U5_FlashController(IMachine machine, MappedMemory flash, int pageSize = 0x2000) : base(machine)
        {
            this.flash = flash;
            this.pageSize = pageSize;
            DefineRegisters();
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            nsKey = secKey = optKey = 0;
        }

        public long Size => 0x400;

        private long BankSize => flash.Size / 2;

        private void Erase(long offset, long length)
        {
            this.Log(LogLevel.Debug, "Erasing 0x{0:X} bytes at flash offset 0x{1:X}", length, offset);
            flash.WriteBytes(offset, Enumerable.Repeat((byte)0xFF, (int)length).ToArray(), 0, (int)length);
        }

        private void DefineControl(Registers reg, Registers status, string prefix)
        {
            IFlagRegisterField lockBit = null, per = null, mer1 = null, mer2 = null, bker = null, eop = null;
            IValueRegisterField pnb = null;
            status.Define(this)
                .WithFlag(0, out eop, FieldMode.Read | FieldMode.WriteOneToClear, name: "EOP")
                .WithFlag(1, FieldMode.Read | FieldMode.WriteOneToClear, name: "OPERR")
                .WithReservedBits(2, 1)
                .WithFlag(3, FieldMode.Read | FieldMode.WriteOneToClear, name: "PROGERR")
                .WithFlag(4, FieldMode.Read | FieldMode.WriteOneToClear, name: "WRPERR")
                .WithFlag(5, FieldMode.Read | FieldMode.WriteOneToClear, name: "PGAERR")
                .WithFlag(6, FieldMode.Read | FieldMode.WriteOneToClear, name: "SIZERR")
                .WithFlag(7, FieldMode.Read | FieldMode.WriteOneToClear, name: "PGSERR")
                .WithReservedBits(8, 5)
                .WithFlag(13, FieldMode.Read | FieldMode.WriteOneToClear, name: "OPTWERR")
                .WithReservedBits(14, 2)
                .WithFlag(16, FieldMode.Read, valueProviderCallback: _ => false, name: "BSY")
                .WithFlag(17, FieldMode.Read, valueProviderCallback: _ => false, name: "WDW")
                .WithReservedBits(18, 14);
            reg.Define(this, 0x80000000)
                .WithFlag(0, name: "PG")
                .WithFlag(1, out per, name: "PER")
                .WithFlag(2, out mer1, name: "MER1")
                .WithValueField(3, 7, out pnb, name: "PNB")
                .WithReservedBits(10, 1)
                .WithFlag(11, out bker, name: "BKER")
                .WithReservedBits(12, 2)
                .WithFlag(14, name: "BWR")
                .WithFlag(15, out mer2, name: "MER2")
                .WithFlag(16, FieldMode.Read | FieldMode.Set, valueProviderCallback: _ => false, writeCallback: (_, val) =>
                {
                    if(!val)
                    {
                        return;
                    }
                    if(lockBit.Value)
                    {
                        this.Log(LogLevel.Warning, "{0} STRT with the flash locked", prefix);
                        return;
                    }
                    if(per.Value)
                    {
                        Erase((bker.Value ? BankSize : 0) + (long)pnb.Value * pageSize, pageSize);
                    }
                    if(mer1.Value)
                    {
                        Erase(0, BankSize);
                    }
                    if(mer2.Value)
                    {
                        Erase(BankSize, BankSize);
                    }
                    eop.Value = true;
                }, name: "STRT")
                .WithFlag(17, FieldMode.Read | FieldMode.Set, valueProviderCallback: _ => false, writeCallback: (_, val) =>
                {
                    if(val)
                    {
                        eop.Value = true;
                    }
                }, name: "OPTSTRT")
                .WithReservedBits(18, 6)
                .WithFlag(24, name: "EOPIE")
                .WithFlag(25, name: "ERRIE")
                .WithReservedBits(26, 1)
                .WithFlag(27, FieldMode.Read | FieldMode.Set, valueProviderCallback: _ => false, writeCallback: (_, val) =>
                {
                    if(val)
                    {
                        machine.RequestReset();
                    }
                }, name: "OBL_LAUNCH")
                .WithReservedBits(28, 1)
                .WithFlag(29, name: "INV")
                .WithFlag(30, out optionLock, FieldMode.Read | FieldMode.Set, name: "OPTLOCK")
                .WithFlag(31, out lockBit, FieldMode.Read | FieldMode.Set, name: "LOCK");
            if(reg == Registers.NonSecureControl)
            {
                nsLock = lockBit;
            }
            else
            {
                secLock = lockBit;
            }
        }

        private void DefineRegisters()
        {
            Registers.AccessControl.Define(this).WithValueField(0, 32, name: "ACR");
            Registers.NonSecureKey.Define(this).WithValueField(0, 32, FieldMode.Write, writeCallback: (_, val) =>
                Unlock(ref nsKey, (uint)val, nsLock), name: "NSKEYR");
            Registers.SecureKey.Define(this).WithValueField(0, 32, FieldMode.Write, writeCallback: (_, val) =>
                Unlock(ref secKey, (uint)val, secLock), name: "SECKEYR");
            Registers.OptionKey.Define(this).WithValueField(0, 32, FieldMode.Write, writeCallback: (_, val) =>
            {
                if(optKey == 0 && val == 0x08192A3B)
                {
                    optKey = 1;
                }
                else if(optKey == 1 && val == 0x4C5D6E7F)
                {
                    optionLock.Value = false;
                    optKey = 0;
                }
                else
                {
                    optKey = 0;
                }
            }, name: "OPTKEYR");
            Registers.PowerDownKey1.Define(this).WithValueField(0, 32, FieldMode.Write, name: "PDKEY1R");
            Registers.PowerDownKey2.Define(this).WithValueField(0, 32, FieldMode.Write, name: "PDKEY2R");
            DefineControl(Registers.NonSecureControl, Registers.NonSecureStatus, "NS");
            DefineControl(Registers.SecureControl, Registers.SecureStatus, "SEC");
            Registers.Ecc.Define(this).WithValueField(0, 32, name: "ECCR");
            Registers.OperationStatus.Define(this).WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => 0, name: "OPSR");
            // option bytes: TZEN = 0 (TrustZone off), the values a fresh part has
            Registers.Option.Define(this, 0x1FEFF8AA).WithValueField(0, 32, name: "OPTR");
            for(long offset = 0x44; offset <= 0x7C; offset += 4)
            {
                var reset = offset >= 0x58 && offset <= 0x64 ? 0xFF00FFFFu : 0x0800007Fu;
                RegistersCollection.AddRegister(offset, new DoubleWordRegister(this, reset).WithValueField(0, 32, name: "OB 0x" + offset.ToString("X")));
            }
            for(long offset = 0x80; offset <= 0xE4; offset += 4)
            {
                RegistersCollection.AddRegister(offset, new DoubleWordRegister(this).WithValueField(0, 32, name: "FLASH 0x" + offset.ToString("X")));
            }
        }

        private void Unlock(ref int stage, uint value, IFlagRegisterField lockBit)
        {
            if(stage == 0 && value == 0x45670123)
            {
                stage = 1;
            }
            else if(stage == 1 && value == 0xCDEF89AB)
            {
                lockBit.Value = false;
                stage = 0;
            }
            else
            {
                stage = 0;
                lockBit.Value = true;
            }
        }

        private readonly MappedMemory flash;
        private readonly int pageSize;
        private int nsKey, secKey, optKey;
        private IFlagRegisterField nsLock, secLock, optionLock;

        private enum Registers
        {
            AccessControl = 0x00,
            NonSecureKey = 0x08,
            SecureKey = 0x0C,
            OptionKey = 0x10,
            PowerDownKey1 = 0x18,
            PowerDownKey2 = 0x1C,
            NonSecureStatus = 0x20,
            SecureStatus = 0x24,
            NonSecureControl = 0x28,
            SecureControl = 0x2C,
            Ecc = 0x30,
            OperationStatus = 0x34,
            Option = 0x40,
        }
    }

    /// <summary>
    /// STM32 instruction/data cache control (ICACHE, DCACHE; RM0456 §8-9): CR (EN, CACHEINV, WAYSEL/HSIZE), SR
    /// (BUSYF, BSYENDF set as soon as an invalidation or command is requested, ERRF), IER, FCR, the monitors and
    /// the region configuration (kept). Caching itself is not modelled.
    /// </summary>
    public class STM32_Cache : BasicDoubleWordPeripheral, IKnownSize
    {
        public STM32_Cache(IMachine machine) : base(machine)
        {
            Registers.Control.Define(this, 0x4)
                .WithFlag(0, name: "EN")
                .WithFlag(1, FieldMode.Read | FieldMode.Set, valueProviderCallback: _ => false, writeCallback: (_, val) =>
                {
                    if(val)
                    {
                        busyEnd.Value = true;
                    }
                }, name: "CACHEINV")
                .WithValueField(2, 6, name: "WAYSEL/HSIZE/STARTCMD")
                .WithFlag(16, FieldMode.Read | FieldMode.Set, valueProviderCallback: _ => false, writeCallback: (_, val) =>
                {
                    if(val)
                    {
                        commandEnd.Value = true;
                    }
                }, name: "STARTCMD")
                .WithValueField(17, 15, name: "monitor control");
            Registers.Status.Define(this, 0x1)
                .WithFlag(0, FieldMode.Read, valueProviderCallback: _ => false, name: "BUSYF")
                .WithFlag(1, out busyEnd, FieldMode.Read, name: "BSYENDF")
                .WithFlag(2, FieldMode.Read, valueProviderCallback: _ => false, name: "ERRF")
                .WithFlag(3, FieldMode.Read, valueProviderCallback: _ => false, name: "BUSYCMDF")
                .WithFlag(4, out commandEnd, FieldMode.Read, name: "CMDENDF")
                .WithReservedBits(5, 27);
            Registers.InterruptEnable.Define(this).WithValueField(0, 32, name: "IER");
            Registers.FlagClear.Define(this)
                .WithReservedBits(0, 1)
                .WithFlag(1, FieldMode.WriteOneToClear, writeCallback: (_, val) => { if(val) { busyEnd.Value = false; } }, name: "CBSYENDF")
                .WithFlag(2, FieldMode.WriteOneToClear, name: "CERRF")
                .WithReservedBits(3, 1)
                .WithFlag(4, FieldMode.WriteOneToClear, writeCallback: (_, val) => { if(val) { commandEnd.Value = false; } }, name: "CCMDENDF")
                .WithReservedBits(5, 27);
            for(long offset = 0x10; offset <= 0x2C; offset += 4)
            {
                RegistersCollection.AddRegister(offset, new DoubleWordRegister(this).WithValueField(0, 32, name: "monitor/command 0x" + offset.ToString("X")));
            }
        }

        public long Size => 0x400;

        private readonly IFlagRegisterField busyEnd;
        private readonly IFlagRegisterField commandEnd;

        private enum Registers
        {
            Control = 0x00,
            Status = 0x04,
            InterruptEnable = 0x08,
            FlagClear = 0x0C,
        }
    }
}
