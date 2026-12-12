//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Peripherals.CPU.Registers;
using Antmicro.Renode.Utilities.Binding;

namespace Antmicro.Renode.Peripherals.CPU
{
    public partial class CPU32
    {
        public override void SetRegister(int register, RegisterValue value)
        {
            if(!mapping.ContainsKey((CPU32Registers)register))
            {
                throw new RecoverableException($"Wrong register index: {register}");
            }
            SetRegisterValue32(register, checked((uint)value));
        }

        public override RegisterValue GetRegister(int register)
        {
            if(!mapping.TryGetValue((CPU32Registers)register, out var r))
            {
                throw new RecoverableException($"Wrong register index: {register}");
            }
            return RegisterValue.Create(GetRegisterValue32(register), (uint)r.Width);
        }

        public override IEnumerable<CPURegister> GetRegisters()
        {
            return mapping.Values.OrderBy(x => x.Index);
        }

        [Register]
        public override RegisterValue PC
        {
            get => GetRegisterValue32((int)CPU32Registers.PC);
            set => SetRegisterValue32((int)CPU32Registers.PC, value);
        }

        [Register]
        public RegisterValue SR
        {
            get => GetRegisterValue32((int)CPU32Registers.SR);
            set => SetRegisterValue32((int)CPU32Registers.SR, value);
        }

        [Register]
        public RegisterValue SP
        {
            get => GetRegisterValue32((int)CPU32Registers.A7);
            set => SetRegisterValue32((int)CPU32Registers.A7, value);
        }

        [Register]
        public RegisterValue VBR
        {
            get => GetRegisterValue32((int)CPU32Registers.VBR);
            set => SetRegisterValue32((int)CPU32Registers.VBR, value);
        }

        protected override void InitializeRegisters() { }

#pragma warning disable 649
        [Import(Name = "tlib_set_register_value_32")]
        protected System.Action<int, uint> SetRegisterValue32;

        [Import(Name = "tlib_get_register_value_32")]
        protected System.Func<int, uint> GetRegisterValue32;
#pragma warning restore 649

        private static readonly Dictionary<CPU32Registers, CPURegister> mapping = new Dictionary<CPU32Registers, CPURegister>
        {
            { CPU32Registers.D0, new CPURegister(0, 32, isGeneral: true, isReadonly: false, aliases: new[] { "D0" }) },
            { CPU32Registers.D1, new CPURegister(1, 32, isGeneral: true, isReadonly: false, aliases: new[] { "D1" }) },
            { CPU32Registers.D2, new CPURegister(2, 32, isGeneral: true, isReadonly: false, aliases: new[] { "D2" }) },
            { CPU32Registers.D3, new CPURegister(3, 32, isGeneral: true, isReadonly: false, aliases: new[] { "D3" }) },
            { CPU32Registers.D4, new CPURegister(4, 32, isGeneral: true, isReadonly: false, aliases: new[] { "D4" }) },
            { CPU32Registers.D5, new CPURegister(5, 32, isGeneral: true, isReadonly: false, aliases: new[] { "D5" }) },
            { CPU32Registers.D6, new CPURegister(6, 32, isGeneral: true, isReadonly: false, aliases: new[] { "D6" }) },
            { CPU32Registers.D7, new CPURegister(7, 32, isGeneral: true, isReadonly: false, aliases: new[] { "D7" }) },
            { CPU32Registers.A0, new CPURegister(8, 32, isGeneral: true, isReadonly: false, aliases: new[] { "A0" }) },
            { CPU32Registers.A1, new CPURegister(9, 32, isGeneral: true, isReadonly: false, aliases: new[] { "A1" }) },
            { CPU32Registers.A2, new CPURegister(10, 32, isGeneral: true, isReadonly: false, aliases: new[] { "A2" }) },
            { CPU32Registers.A3, new CPURegister(11, 32, isGeneral: true, isReadonly: false, aliases: new[] { "A3" }) },
            { CPU32Registers.A4, new CPURegister(12, 32, isGeneral: true, isReadonly: false, aliases: new[] { "A4" }) },
            { CPU32Registers.A5, new CPURegister(13, 32, isGeneral: true, isReadonly: false, aliases: new[] { "A5" }) },
            { CPU32Registers.A6, new CPURegister(14, 32, isGeneral: true, isReadonly: false, aliases: new[] { "A6" }) },
            { CPU32Registers.A7, new CPURegister(15, 32, isGeneral: true, isReadonly: false, aliases: new[] { "A7", "SP" }) },
            { CPU32Registers.SR, new CPURegister(16, 16, isGeneral: false, isReadonly: false, aliases: new[] { "SR" }) },
            { CPU32Registers.PC, new CPURegister(17, 32, isGeneral: false, isReadonly: false, aliases: new[] { "PC" }) },
            { CPU32Registers.USP, new CPURegister(18, 32, isGeneral: false, isReadonly: false, aliases: new[] { "USP" }) },
            { CPU32Registers.SSP, new CPURegister(19, 32, isGeneral: false, isReadonly: false, aliases: new[] { "SSP" }) },
            { CPU32Registers.VBR, new CPURegister(20, 32, isGeneral: false, isReadonly: false, aliases: new[] { "VBR" }) },
            { CPU32Registers.SFC, new CPURegister(21, 32, isGeneral: false, isReadonly: false, aliases: new[] { "SFC" }) },
            { CPU32Registers.DFC, new CPURegister(22, 32, isGeneral: false, isReadonly: false, aliases: new[] { "DFC" }) },
        };
    }

    /// <summary>Register indices (tlib/arch/m68k/cpu_registers.h): GDB's m68k order (d0-d7, a0-a7, ps, pc), then the
    /// supervisor registers. A7 is the active stack pointer; USP and SSP are the user and supervisor ones.</summary>
    public enum CPU32Registers
    {
        D0 = 0,
        D1 = 1,
        D2 = 2,
        D3 = 3,
        D4 = 4,
        D5 = 5,
        D6 = 6,
        D7 = 7,
        A0 = 8,
        A1 = 9,
        A2 = 10,
        A3 = 11,
        A4 = 12,
        A5 = 13,
        A6 = 14,
        A7 = 15,
        SR = 16,
        PC = 17,
        USP = 18,
        SSP = 19,
        VBR = 20,
        SFC = 21,
        DFC = 22,
    }
}
