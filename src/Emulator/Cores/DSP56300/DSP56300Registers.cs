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
    public partial class DSP56300
    {
        public override void SetRegister(int register, RegisterValue value)
        {
            if(!mapping.ContainsKey((DSP56300Registers)register))
            {
                throw new RecoverableException($"Wrong register index: {register}");
            }
            SetRegisterValue32(register, checked((uint)value));
        }

        public override RegisterValue GetRegister(int register)
        {
            if(!mapping.TryGetValue((DSP56300Registers)register, out var r))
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
            get => GetRegisterValue32((int)DSP56300Registers.PC);
            set => SetRegisterValue32((int)DSP56300Registers.PC, value);
        }

        /// <summary>The program counter as a P word address (PC is the bus address, 4 x WPC).</summary>
        public uint WPC
        {
            get => GetRegisterValue32((int)DSP56300Registers.WPC);
            set => SetRegisterValue32((int)DSP56300Registers.WPC, value);
        }

        protected override void InitializeRegisters() { }

#pragma warning disable 649
        [Import(Name = "tlib_set_register_value_32")]
        protected System.Action<int, uint> SetRegisterValue32;

        [Import(Name = "tlib_get_register_value_32")]
        protected System.Func<int, uint> GetRegisterValue32;
#pragma warning restore 649

        private static readonly Dictionary<DSP56300Registers, CPURegister> mapping = new Dictionary<DSP56300Registers, CPURegister>
        {
            { DSP56300Registers.PC, new CPURegister(0, 32, isGeneral: false, isReadonly: false, aliases: new[] { "PC" }) },
            { DSP56300Registers.WPC, new CPURegister(1, 24, isGeneral: false, isReadonly: false, aliases: new[] { "WPC" }) },
            { DSP56300Registers.SR, new CPURegister(2, 24, isGeneral: false, isReadonly: false, aliases: new[] { "SR" }) },
            { DSP56300Registers.OMR, new CPURegister(3, 24, isGeneral: false, isReadonly: false, aliases: new[] { "OMR" }) },
            { DSP56300Registers.SP, new CPURegister(4, 24, isGeneral: false, isReadonly: false, aliases: new[] { "SP" }) },
            { DSP56300Registers.SC, new CPURegister(5, 24, isGeneral: false, isReadonly: false, aliases: new[] { "SC" }) },
            { DSP56300Registers.SZ, new CPURegister(6, 24, isGeneral: false, isReadonly: false, aliases: new[] { "SZ" }) },
            { DSP56300Registers.LA, new CPURegister(7, 24, isGeneral: false, isReadonly: false, aliases: new[] { "LA" }) },
            { DSP56300Registers.LC, new CPURegister(8, 24, isGeneral: false, isReadonly: false, aliases: new[] { "LC" }) },
            { DSP56300Registers.VBA, new CPURegister(9, 24, isGeneral: false, isReadonly: false, aliases: new[] { "VBA" }) },
            { DSP56300Registers.EP, new CPURegister(10, 24, isGeneral: false, isReadonly: false, aliases: new[] { "EP" }) },
            { DSP56300Registers.X0, new CPURegister(11, 24, isGeneral: true, isReadonly: false, aliases: new[] { "X0" }) },
            { DSP56300Registers.X1, new CPURegister(12, 24, isGeneral: true, isReadonly: false, aliases: new[] { "X1" }) },
            { DSP56300Registers.Y0, new CPURegister(13, 24, isGeneral: true, isReadonly: false, aliases: new[] { "Y0" }) },
            { DSP56300Registers.Y1, new CPURegister(14, 24, isGeneral: true, isReadonly: false, aliases: new[] { "Y1" }) },
            { DSP56300Registers.A2, new CPURegister(15, 24, isGeneral: true, isReadonly: false, aliases: new[] { "A2" }) },
            { DSP56300Registers.A1, new CPURegister(16, 24, isGeneral: true, isReadonly: false, aliases: new[] { "A1" }) },
            { DSP56300Registers.A0, new CPURegister(17, 24, isGeneral: true, isReadonly: false, aliases: new[] { "A0" }) },
            { DSP56300Registers.B2, new CPURegister(18, 24, isGeneral: true, isReadonly: false, aliases: new[] { "B2" }) },
            { DSP56300Registers.B1, new CPURegister(19, 24, isGeneral: true, isReadonly: false, aliases: new[] { "B1" }) },
            { DSP56300Registers.B0, new CPURegister(20, 24, isGeneral: true, isReadonly: false, aliases: new[] { "B0" }) },
            { DSP56300Registers.R0, new CPURegister(21, 24, isGeneral: true, isReadonly: false, aliases: new[] { "R0" }) },
            { DSP56300Registers.R1, new CPURegister(22, 24, isGeneral: true, isReadonly: false, aliases: new[] { "R1" }) },
            { DSP56300Registers.R2, new CPURegister(23, 24, isGeneral: true, isReadonly: false, aliases: new[] { "R2" }) },
            { DSP56300Registers.R3, new CPURegister(24, 24, isGeneral: true, isReadonly: false, aliases: new[] { "R3" }) },
            { DSP56300Registers.R4, new CPURegister(25, 24, isGeneral: true, isReadonly: false, aliases: new[] { "R4" }) },
            { DSP56300Registers.R5, new CPURegister(26, 24, isGeneral: true, isReadonly: false, aliases: new[] { "R5" }) },
            { DSP56300Registers.R6, new CPURegister(27, 24, isGeneral: true, isReadonly: false, aliases: new[] { "R6" }) },
            { DSP56300Registers.R7, new CPURegister(28, 24, isGeneral: true, isReadonly: false, aliases: new[] { "R7" }) },
            { DSP56300Registers.N0, new CPURegister(29, 24, isGeneral: true, isReadonly: false, aliases: new[] { "N0" }) },
            { DSP56300Registers.N1, new CPURegister(30, 24, isGeneral: true, isReadonly: false, aliases: new[] { "N1" }) },
            { DSP56300Registers.N2, new CPURegister(31, 24, isGeneral: true, isReadonly: false, aliases: new[] { "N2" }) },
            { DSP56300Registers.N3, new CPURegister(32, 24, isGeneral: true, isReadonly: false, aliases: new[] { "N3" }) },
            { DSP56300Registers.N4, new CPURegister(33, 24, isGeneral: true, isReadonly: false, aliases: new[] { "N4" }) },
            { DSP56300Registers.N5, new CPURegister(34, 24, isGeneral: true, isReadonly: false, aliases: new[] { "N5" }) },
            { DSP56300Registers.N6, new CPURegister(35, 24, isGeneral: true, isReadonly: false, aliases: new[] { "N6" }) },
            { DSP56300Registers.N7, new CPURegister(36, 24, isGeneral: true, isReadonly: false, aliases: new[] { "N7" }) },
            { DSP56300Registers.M0, new CPURegister(37, 24, isGeneral: false, isReadonly: false, aliases: new[] { "M0" }) },
            { DSP56300Registers.M1, new CPURegister(38, 24, isGeneral: false, isReadonly: false, aliases: new[] { "M1" }) },
            { DSP56300Registers.M2, new CPURegister(39, 24, isGeneral: false, isReadonly: false, aliases: new[] { "M2" }) },
            { DSP56300Registers.M3, new CPURegister(40, 24, isGeneral: false, isReadonly: false, aliases: new[] { "M3" }) },
            { DSP56300Registers.M4, new CPURegister(41, 24, isGeneral: false, isReadonly: false, aliases: new[] { "M4" }) },
            { DSP56300Registers.M5, new CPURegister(42, 24, isGeneral: false, isReadonly: false, aliases: new[] { "M5" }) },
            { DSP56300Registers.M6, new CPURegister(43, 24, isGeneral: false, isReadonly: false, aliases: new[] { "M6" }) },
            { DSP56300Registers.M7, new CPURegister(44, 24, isGeneral: false, isReadonly: false, aliases: new[] { "M7" }) },
            { DSP56300Registers.SSH, new CPURegister(45, 24, isGeneral: false, isReadonly: false, aliases: new[] { "SSH" }) },
            { DSP56300Registers.SSL, new CPURegister(46, 24, isGeneral: false, isReadonly: false, aliases: new[] { "SSL" }) },
        };
    }

    /// <summary>Register indices (tlib/arch/dsp56300/cpu_registers.h). PC is the bus address (4 x WPC); SSH/SSL are
    /// the top of the system stack (reading them here does not pop).</summary>
    public enum DSP56300Registers
    {
        PC = 0,
        WPC = 1,
        SR = 2,
        OMR = 3,
        SP = 4,
        SC = 5,
        SZ = 6,
        LA = 7,
        LC = 8,
        VBA = 9,
        EP = 10,
        X0 = 11,
        X1 = 12,
        Y0 = 13,
        Y1 = 14,
        A2 = 15,
        A1 = 16,
        A0 = 17,
        B2 = 18,
        B1 = 19,
        B0 = 20,
        R0 = 21,
        R1 = 22,
        R2 = 23,
        R3 = 24,
        R4 = 25,
        R5 = 26,
        R6 = 27,
        R7 = 28,
        N0 = 29,
        N1 = 30,
        N2 = 31,
        N3 = 32,
        N4 = 33,
        N5 = 34,
        N6 = 35,
        N7 = 36,
        M0 = 37,
        M1 = 38,
        M2 = 39,
        M3 = 40,
        M4 = 41,
        M5 = 42,
        M6 = 43,
        M7 = 44,
        SSH = 45,
        SSL = 46,
    }
}
