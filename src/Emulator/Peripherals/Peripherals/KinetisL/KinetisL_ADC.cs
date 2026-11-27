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

namespace Antmicro.Renode.Peripherals.Analog
{
    /// <summary>
    /// 12-bit SAR ADC of the Kinetis L family (KL05 RM chapter 28), software-triggered: a write to SC1A (or SC1B)
    /// with ADCH below 31 converts that channel at once (COCO, R), 8/10/12-bit (CFG1.MODE; the reserved MODE 3
    /// gives the 16-bit format of the larger Kinetis ADCs), single-ended,
    /// continuous mode (SC3.ADCO) re-converting on each R read, hardware averaging (no effect on a constant
    /// input) and calibration (SC3.CAL completes at once, CALF = 0). Channel voltages come from
    /// <see cref="SetChannelVoltage"/>; channel 23 can read the DAC output (<c>dac</c>), 26 is the temperature
    /// sensor (716 mV at 25 °C), 27 the 1.0 V bandgap, 29/30 VREFH/VREFL. AIEN raises <c>IRQ</c>.
    /// </summary>
    public class KinetisL_ADC : BasicDoubleWordPeripheral, IKnownSize
    {
        public KinetisL_ADC(IMachine machine, double referenceVoltage = 3.3, KinetisL_DAC dac = null) : base(machine)
        {
            this.referenceVoltage = referenceVoltage;
            this.dac = dac;
            IRQ = new GPIO();
            DmaRequest = new GPIO();
            DefineRegisters();
        }

        public override void Reset()
        {
            base.Reset();
            Array.Clear(results, 0, results.Length);
            Array.Clear(complete, 0, complete.Length);
            IRQ.Unset();
        }

        /// <summary>Sets the voltage (in volts) on an external channel (0-23).</summary>
        public void SetChannelVoltage(int channel, double voltage)
        {
            if(channel < 0 || channel >= channelVoltages.Length)
            {
                throw new ArgumentOutOfRangeException(nameof(channel));
            }
            channelVoltages[channel] = voltage;
        }

        public double GetChannelVoltage(int channel) => channel >= 0 && channel < channelVoltages.Length ? channelVoltages[channel] : 0;

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        /// <summary>DMA request (SC2.DMAEN): a level while a conversion result waits.</summary>
        public GPIO DmaRequest { get; }

        private double ChannelVoltage(int channel)
        {
            switch(channel)
            {
            case 23:
                return dac != null ? dac.OutputVoltage : channelVoltages[23];
            case 26:
                return 0.716;
            case 27:
                return 1.0;
            case 29:
                return referenceVoltage;
            case 30:
                return 0;
            default:
                return channel < channelVoltages.Length ? channelVoltages[channel] : 0;
            }
        }

        private int ResolutionBits
        {
            get
            {
                switch(mode.Value)
                {
                case 1:
                    return 12;
                case 2:
                    return 10;
                case 3:
                    // reserved on the KL05 (12-bit ADC); it is the 16-bit mode of the Kinetis ADC this one derives
                    // from, and the Mbed KLXX HAL selects it: results come in that 16-bit format
                    return 16;
                default:
                    return 8;
                }
            }
        }

        private void Convert(int index)
        {
            var channel = (int)channelSelect[index].Value;
            if(channel == 31)
            {
                return;
            }
            var full = (1 << ResolutionBits) - 1;
            var value = Math.Round(Math.Max(0, Math.Min(ChannelVoltage(channel), referenceVoltage)) / referenceVoltage * full);
            results[index] = (uint)value;
            complete[index] = true;
            this.Log(LogLevel.Noisy, "SC1{0}: channel {1} = {2}", index == 0 ? "A" : "B", channel, results[index]);
            UpdateInterrupt();
        }

        private void UpdateInterrupt()
        {
            IRQ.Set((complete[0] && interruptEnable[0].Value) || (complete[1] && interruptEnable[1].Value));
            DmaRequest.Set(dmaEnable.Value && (complete[0] || complete[1]));
        }

        private void DefineRegisters()
        {
            for(var i = 0; i < 2; i++)
            {
                var index = i;
                RegistersCollection.DefineRegister(4 * index, 0x1F)
                    .WithValueField(0, 5, out channelSelect[index], name: "ADCH")
                    .WithFlag(5, name: "DIFF")
                    .WithFlag(6, out interruptEnable[index], name: "AIEN")
                    .WithFlag(7, FieldMode.Read, valueProviderCallback: _ => complete[index], name: "COCO")
                    .WithReservedBits(8, 24)
                    .WithWriteCallback((_, __) =>
                    {
                        complete[index] = false;
                        // SC1A starts a conversion in software-trigger mode; SC1B only with a hardware trigger
                        if(index == 0 && !hardwareTrigger.Value)
                        {
                            Convert(index);
                        }
                        UpdateInterrupt();
                    });
                RegistersCollection.DefineRegister(0x10 + 4 * index)
                    .WithValueField(0, 16, FieldMode.Read, valueProviderCallback: _ =>
                    {
                        var value = results[index];
                        complete[index] = false;
                        if(continuous.Value && index == 0)
                        {
                            Convert(index);
                        }
                        UpdateInterrupt();
                        return value;
                    }, name: "D")
                    .WithReservedBits(16, 16);
            }
            Registers.Configuration1.Define(this)
                .WithValueField(0, 2, name: "ADICLK")
                .WithValueField(2, 2, out mode, name: "MODE")
                .WithFlag(4, name: "ADLSMP")
                .WithValueField(5, 2, name: "ADIV")
                .WithFlag(7, name: "ADLPC")
                .WithReservedBits(8, 24);
            Registers.Configuration2.Define(this)
                .WithValueField(0, 2, name: "ADLSTS")
                .WithFlag(2, name: "ADHSC")
                .WithFlag(3, name: "ADACKEN")
                .WithFlag(4, name: "MUXSEL")
                .WithReservedBits(5, 27);
            Registers.CompareValue1.Define(this)
                .WithValueField(0, 16, name: "CV1")
                .WithReservedBits(16, 16);
            Registers.CompareValue2.Define(this)
                .WithValueField(0, 16, name: "CV2")
                .WithReservedBits(16, 16);
            Registers.StatusControl2.Define(this)
                .WithValueField(0, 2, name: "REFSEL")
                .WithFlag(2, out dmaEnable, writeCallback: (_, __) => UpdateInterrupt(), name: "DMAEN")
                .WithFlag(3, name: "ACREN")
                .WithFlag(4, name: "ACFGT")
                .WithFlag(5, name: "ACFE")
                .WithFlag(6, out hardwareTrigger, name: "ADTRG")
                .WithFlag(7, FieldMode.Read, valueProviderCallback: _ => false, name: "ADACT")
                .WithReservedBits(8, 24);
            Registers.StatusControl3.Define(this)
                .WithValueField(0, 2, name: "AVGS")
                .WithFlag(2, name: "AVGE")
                .WithFlag(3, out continuous, name: "ADCO")
                .WithReservedBits(4, 2)
                .WithFlag(6, FieldMode.Read | FieldMode.WriteOneToClear, name: "CALF")
                .WithFlag(7, valueProviderCallback: _ => false, writeCallback: (_, val) =>
                {
                    if(val)
                    {
                        // calibration completes at once and succeeds; it ends with COCO set in SC1A
                        complete[0] = true;
                        UpdateInterrupt();
                    }
                }, name: "CAL")
                .WithReservedBits(8, 24);
            Registers.Offset.Define(this, 0x00000004)
                .WithValueField(0, 16, name: "OFS")
                .WithReservedBits(16, 16);
            Registers.PlusGain.Define(this, 0x00008200)
                .WithValueField(0, 16, name: "PG")
                .WithReservedBits(16, 16);
            var calibrationDefaults = new uint[] { 0x0A, 0x00, 0x200, 0x100, 0x80, 0x40, 0x20 };
            for(var i = 0; i < calibrationDefaults.Length; i++)
            {
                RegistersCollection.DefineRegister(0x34 + 4 * i, calibrationDefaults[i])
                    .WithValueField(0, 32, name: "CLP" + i);
            }
        }

        private readonly uint[] results = new uint[2];
        private readonly bool[] complete = new bool[2];
        private readonly IValueRegisterField[] channelSelect = new IValueRegisterField[2];
        private readonly IFlagRegisterField[] interruptEnable = new IFlagRegisterField[2];
        private readonly double[] channelVoltages = new double[24];

        private IValueRegisterField mode;
        private IFlagRegisterField hardwareTrigger;
        private IFlagRegisterField continuous;
        private IFlagRegisterField dmaEnable;

        private readonly double referenceVoltage;
        private readonly KinetisL_DAC dac;

        private enum Registers
        {
            Configuration1 = 0x08,
            Configuration2 = 0x0C,
            CompareValue1 = 0x18,
            CompareValue2 = 0x1C,
            StatusControl2 = 0x20,
            StatusControl3 = 0x24,
            Offset = 0x28,
            PlusGain = 0x2C,
        }
    }
}
