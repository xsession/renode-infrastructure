//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Hynitron CST816D capacitive touch controller: the CST816S's register map, I2C address 0x15 and behaviour (see
    /// <see cref="CST816S"/>), with its own chip ID: register A7 (ChipID) reads 0xB6 (CST816S 0xB4, CST816T 0xB5, CST716
    /// 0x20 - the IDs Lewis He's SensorLib TouchDrvCST816 tells the chips apart by). SensorLib drives the CST816S, CST816T,
    /// CST816D and CST820 the same way (touch record from register 01, DisAutoSleep FE, deep sleep A5 = 03); no
    /// Hynitron document for the CST816D was found, so any other difference (gesture set, low-power registers) is not
    /// modelled.
    /// </summary>
    public class CST816D : CST816S
    {
        public CST816D(IMachine machine) : base(machine)
        {
        }

        protected override byte ReadRegister(int register) => register == 0xA7 ? ChipIdD : base.ReadRegister(register);

        private const byte ChipIdD = 0xB6;
    }
}
