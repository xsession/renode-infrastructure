// Register mapping for the C28x (C2000) core
#pragma warning disable IDE0005
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Peripherals.CPU.Registers;
using Antmicro.Renode.Utilities.Binding;
#pragma warning restore IDE0005

namespace Antmicro.Renode.Peripherals.CPU
{
    public partial class C2000
    {
        public override void SetRegister(int register, RegisterValue value)
        {
            if(!mapping.TryGetValue((C2000Registers)register, out var r))
            {
                throw new RecoverableException($"Wrong register index: {register}");
            }
            SetRegisterValue32(r.Index, checked((uint)value));
        }

        public override RegisterValue GetRegister(int register)
        {
            if(!mapping.TryGetValue((C2000Registers)register, out var r))
            {
                throw new RecoverableException($"Wrong register index: {register}");
            }
            return RegisterValue.Create(GetRegisterValue32(r.Index), (uint)r.Width);
        }

        public override IEnumerable<CPURegister> GetRegisters()
        {
            return mapping.Values.OrderBy(x => x.Index);
        }

        [Register]
        public override RegisterValue PC
        {
            get => GetRegisterValue32((int)C2000Registers.PC);
            set
            {
                SetRegisterValue32((int)C2000Registers.PC, value);
                AfterPCSet(value);
            }
        }

        protected override void InitializeRegisters() { }
        private void AfterPCSet(uint value) { }

#pragma warning disable 649
        [Import(Name = "tlib_set_register_value_32")]
        protected Action<int, uint> SetRegisterValue32;

        [Import(Name = "tlib_get_register_value_32")]
        protected Func<int, uint> GetRegisterValue32;
#pragma warning restore 649

        private static readonly Dictionary<C2000Registers, CPURegister> mapping =
            new Dictionary<C2000Registers, CPURegister>
        {
            { C2000Registers.XAR0,   new CPURegister( 0, 32, isGeneral: true, isReadonly: false, aliases: new[] { "XAR0" }) },
            { C2000Registers.XAR1,   new CPURegister( 1, 32, isGeneral: true, isReadonly: false, aliases: new[] { "XAR1" }) },
            { C2000Registers.XAR2,   new CPURegister( 2, 32, isGeneral: true, isReadonly: false, aliases: new[] { "XAR2" }) },
            { C2000Registers.XAR3,   new CPURegister( 3, 32, isGeneral: true, isReadonly: false, aliases: new[] { "XAR3" }) },
            { C2000Registers.XAR4,   new CPURegister( 4, 32, isGeneral: true, isReadonly: false, aliases: new[] { "XAR4" }) },
            { C2000Registers.XAR5,   new CPURegister( 5, 32, isGeneral: true, isReadonly: false, aliases: new[] { "XAR5" }) },
            { C2000Registers.XAR6,   new CPURegister( 6, 32, isGeneral: true, isReadonly: false, aliases: new[] { "XAR6" }) },
            { C2000Registers.XAR7,   new CPURegister( 7, 32, isGeneral: true, isReadonly: false, aliases: new[] { "XAR7" }) },
            { C2000Registers.ACC,    new CPURegister( 8, 32, isGeneral: true, isReadonly: false, aliases: new[] { "ACC" }) },
            { C2000Registers.P,      new CPURegister( 9, 32, isGeneral: true, isReadonly: false, aliases: new[] { "P" }) },
            { C2000Registers.XT,     new CPURegister(10, 32, isGeneral: true, isReadonly: false, aliases: new[] { "XT" }) },
            { C2000Registers.SP,     new CPURegister(11, 16, isGeneral: true, isReadonly: false, aliases: new[] { "SP" }) },
            { C2000Registers.DP,     new CPURegister(12, 16, isGeneral: true, isReadonly: false, aliases: new[] { "DP" }) },
            { C2000Registers.ST0,    new CPURegister(13, 16, isGeneral: true, isReadonly: false, aliases: new[] { "ST0" }) },
            { C2000Registers.ST1,    new CPURegister(14, 16, isGeneral: true, isReadonly: false, aliases: new[] { "ST1" }) },
            { C2000Registers.IER,    new CPURegister(15, 16, isGeneral: true, isReadonly: false, aliases: new[] { "IER" }) },
            { C2000Registers.IFR,    new CPURegister(16, 16, isGeneral: true, isReadonly: false, aliases: new[] { "IFR" }) },
            { C2000Registers.DBGIER, new CPURegister(17, 16, isGeneral: true, isReadonly: false, aliases: new[] { "DBGIER" }) },
            { C2000Registers.PC,     new CPURegister(18, 32, isGeneral: true, isReadonly: false, aliases: new[] { "PC" }) },
            { C2000Registers.RPC,    new CPURegister(19, 32, isGeneral: true, isReadonly: false, aliases: new[] { "RPC" }) },
            { C2000Registers.R0H,    new CPURegister(20, 32, isGeneral: true, isReadonly: false, aliases: new[] { "R0H" }) },
            { C2000Registers.R1H,    new CPURegister(21, 32, isGeneral: true, isReadonly: false, aliases: new[] { "R1H" }) },
            { C2000Registers.R2H,    new CPURegister(22, 32, isGeneral: true, isReadonly: false, aliases: new[] { "R2H" }) },
            { C2000Registers.R3H,    new CPURegister(23, 32, isGeneral: true, isReadonly: false, aliases: new[] { "R3H" }) },
            { C2000Registers.R4H,    new CPURegister(24, 32, isGeneral: true, isReadonly: false, aliases: new[] { "R4H" }) },
            { C2000Registers.R5H,    new CPURegister(25, 32, isGeneral: true, isReadonly: false, aliases: new[] { "R5H" }) },
            { C2000Registers.R6H,    new CPURegister(26, 32, isGeneral: true, isReadonly: false, aliases: new[] { "R6H" }) },
            { C2000Registers.R7H,    new CPURegister(27, 32, isGeneral: true, isReadonly: false, aliases: new[] { "R7H" }) },
            { C2000Registers.STF,    new CPURegister(28, 32, isGeneral: true, isReadonly: false, aliases: new[] { "STF" }) },
            { C2000Registers.RB,     new CPURegister(29, 32, isGeneral: true, isReadonly: false, aliases: new[] { "RB" }) },
            { C2000Registers.VR0,    new CPURegister(30, 32, isGeneral: false, isReadonly: false, aliases: new[] { "VR0" }) },
            { C2000Registers.VR1,    new CPURegister(31, 32, isGeneral: false, isReadonly: false, aliases: new[] { "VR1" }) },
            { C2000Registers.VR2,    new CPURegister(32, 32, isGeneral: false, isReadonly: false, aliases: new[] { "VR2" }) },
            { C2000Registers.VR3,    new CPURegister(33, 32, isGeneral: false, isReadonly: false, aliases: new[] { "VR3" }) },
            { C2000Registers.VR4,    new CPURegister(34, 32, isGeneral: false, isReadonly: false, aliases: new[] { "VR4" }) },
            { C2000Registers.VR5,    new CPURegister(35, 32, isGeneral: false, isReadonly: false, aliases: new[] { "VR5" }) },
            { C2000Registers.VR6,    new CPURegister(36, 32, isGeneral: false, isReadonly: false, aliases: new[] { "VR6" }) },
            { C2000Registers.VR7,    new CPURegister(37, 32, isGeneral: false, isReadonly: false, aliases: new[] { "VR7" }) },
            { C2000Registers.VR8,    new CPURegister(38, 32, isGeneral: false, isReadonly: false, aliases: new[] { "VR8" }) },
            { C2000Registers.VSTATUS, new CPURegister(39, 32, isGeneral: false, isReadonly: false, aliases: new[] { "VSTATUS" }) },
            { C2000Registers.VCRC,   new CPURegister(40, 32, isGeneral: false, isReadonly: false, aliases: new[] { "VCRC" }) },
            { C2000Registers.VT0,    new CPURegister(41, 32, isGeneral: false, isReadonly: false, aliases: new[] { "VT0" }) },
            { C2000Registers.VT1,    new CPURegister(42, 32, isGeneral: false, isReadonly: false, aliases: new[] { "VT1" }) },
            { C2000Registers.WPC,    new CPURegister(43, 32, isGeneral: false, isReadonly: false, aliases: new[] { "WPC" }) },
        };
    }

    /// <summary>Register indices (tlib/arch/c2000/cpu_registers.h). PC is the bus address, WPC the word address.</summary>
    public enum C2000Registers
    {
        XAR0 = 0,
        XAR1 = 1,
        XAR2 = 2,
        XAR3 = 3,
        XAR4 = 4,
        XAR5 = 5,
        XAR6 = 6,
        XAR7 = 7,
        ACC = 8,
        P = 9,
        XT = 10,
        SP = 11,
        DP = 12,
        ST0 = 13,
        ST1 = 14,
        IER = 15,
        IFR = 16,
        DBGIER = 17,
        PC = 18,
        RPC = 19,
        R0H = 20,
        R1H = 21,
        R2H = 22,
        R3H = 23,
        R4H = 24,
        R5H = 25,
        R6H = 26,
        R7H = 27,
        STF = 28,
        RB = 29,
        VR0 = 30,
        VR1 = 31,
        VR2 = 32,
        VR3 = 33,
        VR4 = 34,
        VR5 = 35,
        VR6 = 36,
        VR7 = 37,
        VR8 = 38,
        VSTATUS = 39,
        VCRC = 40,
        VT0 = 41,
        VT1 = 42,
        WPC = 43
    }
}
