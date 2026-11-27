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

namespace Antmicro.Renode.Peripherals.Analog
{
    /// <summary>
    /// High-speed comparator with its 6-bit DAC, as in the Kinetis L family (KL05 RM chapter 29).
    /// <list type="bullet">
    /// <item>MUXCR.PSEL/MSEL pick the plus and minus inputs among IN0-IN7 (KL05 RM table 3-34): IN0-IN2 are pins
    /// (<see cref="SetInputVoltage"/>), IN3 is the 12-bit DAC0 output (<c>dac</c>), IN6 the 1.0 V bandgap and IN7
    /// the 6-bit DAC (DACCR: Vin × (VOSEL + 1) / 64 while DACEN).</item>
    /// <item>CR1.EN enables the comparison, INV inverts it, and COUT follows at once (the filter and hysteresis
    /// settings are kept, without effect).</item>
    /// <item>Output edges set CFR/CFF. IER/IEF raise <c>IRQ</c>, or with SCR.DMAEN a <c>DmaRequest</c> pulse.</item>
    /// <item><c>Output</c> is the CMP0_OUT pin level.</item>
    /// </list>
    /// </summary>
    [AllowedTranslations(AllowedTranslation.WordToByte | AllowedTranslation.DoubleWordToByte)]
    public class KinetisL_CMP : BasicBytePeripheral, IKnownSize
    {
        public KinetisL_CMP(IMachine machine, KinetisL_DAC dac = null, double referenceVoltage = 3.3) : base(machine)
        {
            this.dac = dac;
            this.referenceVoltage = referenceVoltage;
            IRQ = new GPIO();
            DmaRequest = new GPIO();
            Output = new GPIO();
            if(dac != null)
            {
                dac.OutputChanged += Evaluate;
            }
            DefineRegisters();
        }

        public override void Reset()
        {
            base.Reset();
            output = false;
            IRQ.Unset();
            Output.Unset();
        }

        /// <summary>Sets the voltage on input pin IN0-IN3 (IN3 only when no DAC is attached).</summary>
        public void SetInputVoltage(int input, double voltage)
        {
            if(input < 0 || input >= inputVoltages.Length)
            {
                throw new ArgumentOutOfRangeException(nameof(input));
            }
            inputVoltages[input] = voltage;
            Evaluate();
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        public GPIO DmaRequest { get; }

        public GPIO Output { get; }

        public double DacVoltage => dacEnable.Value ? referenceVoltage * (dacLevel.Value + 1) / 64.0 : 0;

        private double InputVoltage(ulong input)
        {
            switch(input)
            {
            case 3:
                return dac != null ? dac.OutputVoltage : inputVoltages[3];
            case 6:
                return 1.0;
            case 7:
                return DacVoltage;
            case 4:
            case 5:
                return 0;
            default:
                return inputVoltages[input];
            }
        }

        private void Evaluate()
        {
            if(!enable.Value)
            {
                return;
            }
            var compare = InputVoltage(plusSelect.Value) > InputVoltage(minusSelect.Value);
            var level = compare ^ invert.Value;
            if(level != output)
            {
                output = level;
                if(level)
                {
                    risingFlag.Value = true;
                }
                else
                {
                    fallingFlag.Value = true;
                }
                this.Log(LogLevel.Debug, "COUT {0}", level);
                var edgeEnabled = (risingEnable.Value && level) || (fallingEnable.Value && !level);
                if(edgeEnabled && dmaEnable.Value)
                {
                    DmaRequest.Blink();
                }
            }
            Output.Set(output && outputEnable.Value);
            UpdateInterrupt();
        }

        private void UpdateInterrupt()
        {
            IRQ.Set(!dmaEnable.Value && ((risingEnable.Value && risingFlag.Value) || (fallingEnable.Value && fallingFlag.Value)));
        }

        protected override void DefineRegisters()
        {
            Registers.Control0.Define(this)
                .WithValueField(0, 2, name: "HYSTCTR")
                .WithReservedBits(2, 2)
                .WithValueField(4, 3, name: "FILTER_CNT")
                .WithReservedBits(7, 1);
            Registers.Control1.Define(this)
                .WithFlag(0, out enable, name: "EN")
                .WithFlag(1, out outputEnable, name: "OPE")
                .WithFlag(2, name: "COS")
                .WithFlag(3, out invert, name: "INV")
                .WithFlag(4, name: "PMODE")
                .WithFlag(5, name: "TRIGM")
                .WithFlag(6, name: "WE")
                .WithFlag(7, name: "SE")
                .WithWriteCallback((_, __) => Evaluate());
            Registers.FilterPeriod.Define(this)
                .WithValueField(0, 8, name: "FILT_PER");
            Registers.StatusControl.Define(this)
                .WithFlag(0, FieldMode.Read, valueProviderCallback: _ => output, name: "COUT")
                .WithFlag(1, out fallingFlag, FieldMode.Read | FieldMode.WriteOneToClear, name: "CFF")
                .WithFlag(2, out risingFlag, FieldMode.Read | FieldMode.WriteOneToClear, name: "CFR")
                .WithFlag(3, out fallingEnable, name: "IEF")
                .WithFlag(4, out risingEnable, name: "IER")
                .WithReservedBits(5, 1)
                .WithFlag(6, out dmaEnable, name: "DMAEN")
                .WithReservedBits(7, 1)
                .WithWriteCallback((_, __) => UpdateInterrupt());
            Registers.DacControl.Define(this)
                .WithValueField(0, 6, out dacLevel, name: "VOSEL")
                .WithFlag(6, name: "VRSEL")
                .WithFlag(7, out dacEnable, name: "DACEN")
                .WithWriteCallback((_, __) => Evaluate());
            Registers.MuxControl.Define(this)
                .WithValueField(0, 3, out minusSelect, name: "MSEL")
                .WithValueField(3, 3, out plusSelect, name: "PSEL")
                .WithReservedBits(6, 1)
                .WithFlag(7, name: "PSTM")
                .WithWriteCallback((_, __) => Evaluate());
        }

        private bool output;
        private readonly double[] inputVoltages = new double[4];

        private IFlagRegisterField enable;
        private IFlagRegisterField outputEnable;
        private IFlagRegisterField invert;
        private IFlagRegisterField fallingFlag;
        private IFlagRegisterField risingFlag;
        private IFlagRegisterField fallingEnable;
        private IFlagRegisterField risingEnable;
        private IFlagRegisterField dmaEnable;
        private IValueRegisterField dacLevel;
        private IFlagRegisterField dacEnable;
        private IValueRegisterField minusSelect;
        private IValueRegisterField plusSelect;

        private readonly KinetisL_DAC dac;
        private readonly double referenceVoltage;

        private enum Registers
        {
            Control0 = 0x0,
            Control1 = 0x1,
            FilterPeriod = 0x2,
            StatusControl = 0x3,
            DacControl = 0x4,
            MuxControl = 0x5,
        }
    }
}
