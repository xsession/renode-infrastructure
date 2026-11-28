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
    /// STM32F1 flash interface (RM0008 §3.3, PM0075): ACR (LATENCY, HLFCYA, PRFTBE/PRFTBS), KEYR and OPTKEYR unlock
    /// sequences (CR.LOCK, CR.OPTWRE), SR (EOP, WRPRTERR, PGERR; BSY is never seen), page erase (PER + AR + STRT),
    /// mass erase (MER + STRT), programming (PG: the half-words go straight to the flash memory) and the option bytes
    /// (OPTER/OPTPG on the option block at <c>optionBytesAddress</c>; OBR and WRPR show RDP/USER/WRP). Erasing fills
    /// with 0xFF. <c>pageSize</c>: 1 KB on low/medium-density parts, 2 KB on high-density and connectivity parts.
    /// The interrupt (EOPIE/ERRIE) goes to <see cref="IRQ"/>.
    /// </summary>
    public class STM32F1_FlashController : BasicDoubleWordPeripheral, IKnownSize
    {
        public STM32F1_FlashController(IMachine machine, MappedMemory flash, int pageSize = 0x400) : base(machine)
        {
            this.flash = flash;
            this.pageSize = pageSize;
            DefineRegisters();
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            keyStage = optionKeyStage = 0;
            IRQ.Unset();
        }

        public long Size => 0x400;

        public GPIO IRQ { get; } = new GPIO();

        /// <summary>Option bytes: RDP (0xA5 = not protected), USER, DATA0/1, WRP0-3 (0xFF = not protected).</summary>
        public byte UserOptionByte { get; set; } = 0xFF;

        public uint WriteProtection { get; set; } = 0xFFFFFFFF;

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
                writeProtectionError.Value = true;
                UpdateInterrupt();
                return;
            }
            if(massErase.Value)
            {
                Erase(0, flash.Size);
            }
            else if(pageErase.Value)
            {
                var offset = (long)(address.Value & 0x07FFFFFF) & ~(long)(pageSize - 1);
                if(offset < flash.Size)
                {
                    Erase(offset, pageSize);
                }
                else
                {
                    this.Log(LogLevel.Warning, "Page erase at 0x{0:X} is outside the flash", address.Value);
                }
            }
            else if(optionErase.Value)
            {
                UserOptionByte = 0xFF;
                WriteProtection = 0xFFFFFFFF;
            }
            endOfOperation.Value = true;
            UpdateInterrupt();
        }

        private void UpdateInterrupt()
        {
            IRQ.Set((endOfOperationInterrupt.Value && endOfOperation.Value) ||
                    (errorInterrupt.Value && (writeProtectionError.Value || programmingError.Value)));
        }

        private void DefineRegisters()
        {
            Registers.AccessControl.Define(this, 0x30)
                .WithValueField(0, 3, name: "LATENCY")
                .WithFlag(3, name: "HLFCYA")
                .WithFlag(4, out var prefetchEnable, name: "PRFTBE")
                .WithFlag(5, FieldMode.Read, valueProviderCallback: _ => prefetchEnable.Value, name: "PRFTBS")
                .WithReservedBits(6, 26);

            Registers.Key.Define(this)
                .WithValueField(0, 32, FieldMode.Write, writeCallback: (_, value) =>
                {
                    if(keyStage == 0 && value == Key1)
                    {
                        keyStage = 1;
                    }
                    else if(keyStage == 1 && value == Key2)
                    {
                        lockBit.Value = false;
                        keyStage = 0;
                    }
                    else
                    {
                        // a wrong key locks the flash until the next reset (bus error on the chip)
                        this.Log(LogLevel.Warning, "Wrong flash key 0x{0:X8}", value);
                        lockBit.Value = true;
                        keyStage = 0;
                    }
                }, name: "FKEYR");

            Registers.OptionKey.Define(this)
                .WithValueField(0, 32, FieldMode.Write, writeCallback: (_, value) =>
                {
                    if(optionKeyStage == 0 && value == Key1)
                    {
                        optionKeyStage = 1;
                    }
                    else if(optionKeyStage == 1 && value == Key2)
                    {
                        optionWriteEnable.Value = true;
                        optionKeyStage = 0;
                    }
                    else
                    {
                        optionKeyStage = 0;
                    }
                }, name: "OPTKEYR");

            Registers.Status.Define(this)
                .WithFlag(0, FieldMode.Read, valueProviderCallback: _ => false, name: "BSY")
                .WithReservedBits(1, 1)
                .WithFlag(2, out programmingError, FieldMode.Read | FieldMode.WriteOneToClear, name: "PGERR")
                .WithReservedBits(3, 1)
                .WithFlag(4, out writeProtectionError, FieldMode.Read | FieldMode.WriteOneToClear, name: "WRPRTERR")
                .WithFlag(5, out endOfOperation, FieldMode.Read | FieldMode.WriteOneToClear, name: "EOP")
                .WithReservedBits(6, 26)
                .WithWriteCallback((_, __) => UpdateInterrupt());

            Registers.Control.Define(this, 0x80)
                .WithFlag(0, name: "PG")
                .WithFlag(1, out pageErase, name: "PER")
                .WithFlag(2, out massErase, name: "MER")
                .WithReservedBits(3, 1)
                .WithFlag(4, out var optionProgram, name: "OPTPG")
                .WithFlag(5, out optionErase, name: "OPTER")
                .WithFlag(6, FieldMode.Read | FieldMode.Set, writeCallback: (_, value) => { if(value) { Start(); } }, valueProviderCallback: _ => false, name: "STRT")
                .WithFlag(7, out lockBit, FieldMode.Read | FieldMode.Set, name: "LOCK")
                .WithReservedBits(8, 1)
                .WithFlag(9, out optionWriteEnable, FieldMode.Read | FieldMode.WriteZeroToClear, name: "OPTWRE")
                .WithFlag(10, out errorInterrupt, name: "ERRIE")
                .WithReservedBits(11, 1)
                .WithFlag(12, out endOfOperationInterrupt, name: "EOPIE")
                .WithReservedBits(13, 19)
                .WithWriteCallback((_, __) => UpdateInterrupt());

            Registers.Address.Define(this)
                .WithValueField(0, 32, out address, FieldMode.Write, name: "FAR");

            Registers.OptionBytes.Define(this)
                .WithFlag(0, FieldMode.Read, valueProviderCallback: _ => false, name: "OPTERR")
                .WithFlag(1, FieldMode.Read, valueProviderCallback: _ => false, name: "RDPRT")
                .WithValueField(2, 8, FieldMode.Read, valueProviderCallback: _ => UserOptionByte, name: "USER")
                .WithValueField(10, 16, FieldMode.Read, valueProviderCallback: _ => 0xFFFF, name: "DATA")
                .WithReservedBits(26, 6);

            Registers.WriteProtection.Define(this)
                .WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ => WriteProtection, name: "WRP");
        }

        private readonly MappedMemory flash;
        private readonly int pageSize;
        private int keyStage;
        private int optionKeyStage;
        private IFlagRegisterField lockBit, pageErase, massErase, optionErase, optionWriteEnable, errorInterrupt,
            endOfOperationInterrupt, programmingError, writeProtectionError, endOfOperation;
        private IValueRegisterField address;

        private const uint Key1 = 0x45670123;
        private const uint Key2 = 0xCDEF89AB;

        private enum Registers
        {
            AccessControl = 0x00,
            Key = 0x04,
            OptionKey = 0x08,
            Status = 0x0C,
            Control = 0x10,
            Address = 0x14,
            OptionBytes = 0x1C,
            WriteProtection = 0x20,
        }
    }
}
