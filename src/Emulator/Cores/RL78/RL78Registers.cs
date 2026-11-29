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
    public partial class RL78
    {
        public override void SetRegister(int register, RegisterValue value)
        {
            if(!mapping.ContainsKey((RL78Registers)register))
            {
                throw new RecoverableException($"Wrong register index: {register}");
            }
            SetRegisterValue32(register, checked((uint)value));
        }

        public override RegisterValue GetRegister(int register)
        {
            if(!mapping.TryGetValue((RL78Registers)register, out var r))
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
            get => GetRegisterValue32((int)RL78Registers.PC);
            set => SetRegisterValue32((int)RL78Registers.PC, value);
        }

        protected override void InitializeRegisters() { }

#pragma warning disable 649
        [Import(Name = "tlib_set_register_value_32")]
        protected System.Action<int, uint> SetRegisterValue32;

        [Import(Name = "tlib_get_register_value_32")]
        protected System.Func<int, uint> GetRegisterValue32;
#pragma warning restore 649

        private static readonly Dictionary<RL78Registers, CPURegister> mapping = new Dictionary<RL78Registers, CPURegister>
        {
            { RL78Registers.PC,  new CPURegister(0, 32, isGeneral: false, isReadonly: false, aliases: new[] { "PC" }) },
            { RL78Registers.SP,  new CPURegister(1, 16, isGeneral: false, isReadonly: false, aliases: new[] { "SP" }) },
            { RL78Registers.PSW, new CPURegister(2, 8, isGeneral: false, isReadonly: false, aliases: new[] { "PSW" }) },
            { RL78Registers.CS,  new CPURegister(3, 8, isGeneral: false, isReadonly: false, aliases: new[] { "CS" }) },
            { RL78Registers.ES,  new CPURegister(4, 8, isGeneral: false, isReadonly: false, aliases: new[] { "ES" }) },
            { RL78Registers.PMC, new CPURegister(5, 8, isGeneral: false, isReadonly: false, aliases: new[] { "PMC" }) },
            { RL78Registers.MEM, new CPURegister(6, 8, isGeneral: false, isReadonly: false, aliases: new[] { "MEM" }) },
            { RL78Registers.AX,  new CPURegister(7, 16, isGeneral: true, isReadonly: false, aliases: new[] { "AX" }) },
            { RL78Registers.BC,  new CPURegister(8, 16, isGeneral: true, isReadonly: false, aliases: new[] { "BC" }) },
            { RL78Registers.DE,  new CPURegister(9, 16, isGeneral: true, isReadonly: false, aliases: new[] { "DE" }) },
            { RL78Registers.HL,  new CPURegister(10, 16, isGeneral: true, isReadonly: false, aliases: new[] { "HL" }) },
        };
    }

    /// <summary>Register indices (tlib/arch/rl78/cpu_registers.h); AX..HL are the current bank's.</summary>
    public enum RL78Registers
    {
        PC = 0,
        SP = 1,
        PSW = 2,
        CS = 3,
        ES = 4,
        PMC = 5,
        MEM = 6,
        AX = 7,
        BC = 8,
        DE = 9,
        HL = 10
    }
}
