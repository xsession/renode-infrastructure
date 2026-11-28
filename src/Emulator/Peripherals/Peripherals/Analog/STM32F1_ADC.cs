//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Sensor;
using Antmicro.Renode.Time;
using Antmicro.Renode.Utilities.RESD;

namespace Antmicro.Renode.Peripherals.Analog
{
    /// <summary>
    /// STM32F1 (and F2/F4-like "ADC1/2/3" without the CCR block) 12-bit ADC, RM0008 §11: ADON power-up and start
    /// (writing ADON=1 again, or SWSTART with EXTSEL = SWSTART), calibration (CAL/RSTCAL complete at once),
    /// regular sequence (SQR1-3, L) with scan and continuous modes, discontinuous mode, injected sequence (JSQR,
    /// JL) by JSWSTART or after the regular group (JAUTO), DR alignment, JOFRx offsets, the analog watchdog
    /// (HTR/LTR, single channel or all, regular/injected), EOC/JEOC/AWD flags and interrupts, the DMA request after
    /// each regular conversion, and external triggers: inputs 0-7 are the regular EXTSEL sources, 8-15 the injected
    /// JEXTSEL ones (rising edge, with EXTTRIG/JEXTTRIG). A conversion takes (sampling time + 12.5) ADC clock cycles
    /// (<c>adcClock</c>, default 12 MHz). Channels 0-15 take voltages through <c>SetVoltage microvolts channel</c>
    /// (IADC); 16 is the temperature sensor (<see cref="Temperature"/>, V25 = 1.43 V, 4.3 mV/°C) and 17 VREFINT
    /// (1.20 V), both read only with TSVREFE.
    /// With <c>f4</c> the STM32F2/F4 layout (RM0383 §11) applies instead: CR2 holds EXTSEL[3:0]/EXTEN and
    /// JEXTSEL[3:0]/JEXTEN (inputs 0-15 regular, 16-31 injected, rising edge), SWSTART/JSWSTART start the groups,
    /// EOCS picks EOC after each conversion or after the sequence, CR1 RES sets 12/10/8/6-bit results, SR has OVR,
    /// sampling times are 3..480 cycles, and the common block (CSR/CCR/CDR at 0x300 of ADC1) holds TSVREFE; the
    /// temperature sensor (channels 16 and 18, V25 = 0.76 V, 2.5 mV/°C) and VREFINT (channel 17, 1.21 V).
    /// </summary>
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord | AllowedTranslation.WordToDoubleWord)]
    public class STM32F1_ADC : BasicDoubleWordPeripheral, IKnownSize, IADC, IGPIOReceiver
    {
        public STM32F1_ADC(IMachine machine, double referenceVoltage = 3.3, ulong adcClock = 12000000, bool f4 = false) : base(machine)
        {
            this.f4 = f4;
            this.referenceVoltage = referenceVoltage;
            AdcClock = adcClock;
            ADCContainer = new SimpleContainerHelper<IRESDSampleSource<VoltageSample>>(machine, this);
            this.RegisterDefaultChildren(machine);
            DefineRegisters();
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            busy = false;
            commonTemperatureSensorEnable = false;
            regularIndex = injectedIndex = 0;
            IRQ.Unset();
            DmaRequest.Unset();
        }

        public long Size => 0x400;

        public GPIO IRQ { get; } = new GPIO();

        public GPIO DmaRequest { get; } = new GPIO();

        public ulong AdcClock { get; set; }

        public decimal Temperature { get; set; } = 25.0m;

        public int ADCChannelCount => 16;

        public SimpleContainerHelper<IRESDSampleSource<VoltageSample>> ADCContainer { get; }

        public void OnGPIO(int number, bool value)
        {
            if(!value)
            {
                return;
            }
            if(f4)
            {
                if(number < 16 && externalEdge.Value != 0 && (int)externalSelect.Value == number && adOn.Value)
                {
                    StartRegular();
                }
                else if(number >= 16 && injectedExternalEdge.Value != 0 && (int)injectedExternalSelect.Value == number - 16 && adOn.Value)
                {
                    StartInjected();
                }
                return;
            }
            if(number < 8)
            {
                if(externalTrigger.Value && (int)externalSelect.Value == number && adOn.Value)
                {
                    StartRegular();
                }
            }
            else if(number < 16)
            {
                if(injectedExternalTrigger.Value && (int)injectedExternalSelect.Value == number - 8 && adOn.Value)
                {
                    StartInjected();
                }
            }
        }

        private double ChannelVolts(int channel)
        {
            if(f4 && (channel == 16 || channel == 18))
            {
                return commonTemperatureSensorEnable ? 0.76 + ((double)Temperature - 25.0) * 0.0025 : 0.0;
            }
            if(f4 && channel == 17)
            {
                return commonTemperatureSensorEnable ? 1.21 : 0.0;
            }
            if(channel == 16)
            {
                return temperatureSensorEnable.Value ? 1.43 + ((double)Temperature - 25.0) * 0.0043 : 0.0;
            }
            if(channel == 17)
            {
                return temperatureSensorEnable.Value ? 1.20 : 0.0;
            }
            if(channel < ADCChannelCount && ADCContainer.TryGetByAddress(channel, out var source))
            {
                return source.Sample.Voltage / 1e6;
            }
            return 0.0;
        }

        private ushort Convert(int channel)
        {
            var volts = ChannelVolts(channel);
            var raw = (int)Math.Round(volts / referenceVoltage * 4095);
            raw = Math.Max(0, Math.Min(4095, raw));
            return (ushort)(raw >> (2 * (int)resolution.Value));
        }

        private ulong SamplingCycles(int channel)
        {
            // SMPx: 1.5, 7.5, 13.5, 28.5, 41.5, 55.5, 71.5, 239.5 cycles
            var code = channel < 10 ? (sampleTime2.Value >> (3 * channel)) & 7 : (sampleTime1.Value >> (3 * (channel - 10))) & 7;
            return f4 ? new ulong[] { 3, 15, 28, 56, 84, 112, 144, 480 }[code] : new ulong[] { 2, 8, 14, 29, 42, 56, 72, 240 }[code];
        }

        private TimeInterval ConversionTime(int channel)
        {
            var cycles = SamplingCycles(channel) + 12;
            return TimeInterval.FromMicroseconds(Math.Max(1, cycles * 1000000 / Math.Max(1UL, AdcClock)));
        }

        private int RegularChannel(int rank)
        {
            // SQR3: ranks 1-6, SQR2: 7-12, SQR1: 13-16
            if(rank < 6)
            {
                return (int)((sequence3.Value >> (5 * rank)) & 0x1F);
            }
            if(rank < 12)
            {
                return (int)((sequence2.Value >> (5 * (rank - 6))) & 0x1F);
            }
            return (int)((sequence1.Value >> (5 * (rank - 12))) & 0x1F);
        }

        private int InjectedChannel(int index)
        {
            // JSQR: JL+1 conversions use JSQ(4-JL) .. JSQ4
            var length = (int)injectedLength.Value + 1;
            var slot = 4 - length + index;
            return (int)((injectedSequence.Value >> (5 * slot)) & 0x1F);
        }

        private void StartRegular()
        {
            if(busy)
            {
                return;
            }
            regularIndex = 0;
            discontinuousCount = 0;
            ScheduleRegular();
        }

        private void ScheduleRegular()
        {
            busy = true;
            start.Value = true;
            var channel = RegularChannel(regularIndex);
            machine.ScheduleAction(ConversionTime(channel), _ => FinishRegular(channel));
        }

        private void FinishRegular(int channel)
        {
            if(!adOn.Value)
            {
                busy = false;
                return;
            }
            var value = Convert(channel);
            if(f4 && endOfConversion.Value && !dmaEnable.Value)
            {
                // the previous result was not read before this one
                overrun.Value = true;
            }
            data.Value = alignLeft.Value ? (uint)(value << (4 + 2 * (int)resolution.Value)) : value;
            var lastOfSequence = regularIndex + 1 >= (int)regularLength.Value + 1 || !(scanMode.Value || discontinuousMode.Value);
            if(!f4 || endOfConversionSelection.Value || lastOfSequence)
            {
                endOfConversion.Value = true;
            }
            CheckWatchdog(channel, value, injected: false);
            // the ADC interrupt (EOC) is raised with the DMA request: raise it first, so a higher-priority ADC
            // handler runs before the DMA transfer-complete handler
            UpdateInterrupts();
            if(dmaEnable.Value)
            {
                DmaRequest.Blink();
            }
            var length = (int)regularLength.Value + 1;
            regularIndex++;
            discontinuousCount++;
            var sequenceDone = regularIndex >= length;
            if(sequenceDone)
            {
                regularIndex = 0;
                if(injectedAuto.Value)
                {
                    busy = false;
                    StartInjected();
                    return;
                }
            }
            if(discontinuousMode.Value)
            {
                // a trigger converts DISCNUM+1 channels of the sequence
                if(!sequenceDone && discontinuousCount < (int)discontinuousNumber.Value + 1)
                {
                    ScheduleRegular();
                    return;
                }
                discontinuousCount = 0;
                busy = false;
                return;
            }
            if(!sequenceDone && scanMode.Value)
            {
                ScheduleRegular();
                return;
            }
            if(continuous.Value)
            {
                ScheduleRegular();
                return;
            }
            busy = false;
        }

        private void StartInjected()
        {
            injectedIndex = 0;
            injectedStart.Value = true;
            ScheduleInjected();
        }

        private void ScheduleInjected()
        {
            var channel = InjectedChannel(injectedIndex);
            machine.ScheduleAction(ConversionTime(channel), _ =>
            {
                if(!adOn.Value)
                {
                    return;
                }
                var value = Convert(channel);
                var offset = (int)injectedOffsets[injectedIndex].Value;
                var result = Math.Max(-4096, Math.Min(4095, value - offset));
                injectedData[injectedIndex] = alignLeft.Value ? (uint)((short)(result << 3)) & 0xFFFF : (uint)result & 0xFFFF;
                CheckWatchdog(channel, value, injected: true);
                injectedIndex++;
                if(injectedIndex < (int)injectedLength.Value + 1 && scanMode.Value)
                {
                    ScheduleInjected();
                    return;
                }
                injectedEndOfConversion.Value = true;
                endOfConversion.Value = true;
                UpdateInterrupts();
            });
        }

        private void CheckWatchdog(int channel, ushort value, bool injected)
        {
            var enabled = injected ? injectedWatchdogEnable.Value : regularWatchdogEnable.Value;
            if(!enabled || (watchdogSingle.Value && (int)watchdogChannel.Value != channel))
            {
                return;
            }
            if(value > highThreshold.Value || value < lowThreshold.Value)
            {
                analogWatchdog.Value = true;
            }
        }

        private void UpdateInterrupts()
        {
            IRQ.Set((endOfConversion.Value && endOfConversionInterrupt.Value)
                    || (overrun.Value && overrunInterrupt.Value)
                    || (injectedEndOfConversion.Value && injectedEndOfConversionInterrupt.Value)
                    || (analogWatchdog.Value && analogWatchdogInterrupt.Value));
        }

        private void DefineRegisters()
        {
            Registers.Status.Define(this)
                .WithFlag(0, out analogWatchdog, FieldMode.Read | FieldMode.WriteZeroToClear, name: "AWD")
                .WithFlag(1, out endOfConversion, FieldMode.Read | FieldMode.WriteZeroToClear, name: "EOC")
                .WithFlag(2, out injectedEndOfConversion, FieldMode.Read | FieldMode.WriteZeroToClear, name: "JEOC")
                .WithFlag(3, out injectedStart, FieldMode.Read | FieldMode.WriteZeroToClear, name: "JSTRT")
                .WithFlag(4, out start, FieldMode.Read | FieldMode.WriteZeroToClear, name: "STRT")
                .WithFlag(5, out overrun, FieldMode.Read | FieldMode.WriteZeroToClear, name: "OVR")
                .WithReservedBits(6, 26)
                .WithWriteCallback((_, __) => UpdateInterrupts());

            Registers.Control1.Define(this)
                .WithValueField(0, 5, out watchdogChannel, name: "AWDCH")
                .WithFlag(5, out endOfConversionInterrupt, name: "EOCIE")
                .WithFlag(6, out analogWatchdogInterrupt, name: "AWDIE")
                .WithFlag(7, out injectedEndOfConversionInterrupt, name: "JEOCIE")
                .WithFlag(8, out scanMode, name: "SCAN")
                .WithFlag(9, out watchdogSingle, name: "AWDSGL")
                .WithFlag(10, out injectedAuto, name: "JAUTO")
                .WithFlag(11, out discontinuousMode, name: "DISCEN")
                .WithFlag(12, name: "JDISCEN")
                .WithValueField(13, 3, out discontinuousNumber, name: "DISCNUM")
                .WithValueField(16, 4, name: "DUALMOD")
                .WithReservedBits(20, 2)
                .WithFlag(22, out injectedWatchdogEnable, name: "JAWDEN")
                .WithFlag(23, out regularWatchdogEnable, name: "AWDEN")
                .WithValueField(24, 2, out resolution, name: "RES")
                .WithFlag(26, out overrunInterrupt, name: "OVRIE")
                .WithReservedBits(27, 5)
                .WithWriteCallback((_, __) => UpdateInterrupts());

            if(f4)
            {
                Registers.Control2.Define(this)
                    .WithFlag(0, out adOn, name: "ADON")
                    .WithFlag(1, out continuous, name: "CONT")
                    .WithReservedBits(2, 6)
                    .WithFlag(8, out dmaEnable, name: "DMA")
                    .WithFlag(9, name: "DDS")
                    .WithFlag(10, out endOfConversionSelection, name: "EOCS")
                    .WithFlag(11, out alignLeft, name: "ALIGN")
                    .WithReservedBits(12, 4)
                    .WithValueField(16, 4, out injectedExternalSelect, name: "JEXTSEL")
                    .WithValueField(20, 2, out injectedExternalEdge, name: "JEXTEN")
                    .WithFlag(22, FieldMode.Read | FieldMode.Set, writeCallback: (_, value) =>
                    {
                        if(value && adOn.Value)
                        {
                            StartInjected();
                        }
                    }, valueProviderCallback: _ => false, name: "JSWSTART")
                    .WithReservedBits(23, 1)
                    .WithValueField(24, 4, out externalSelect, name: "EXTSEL")
                    .WithValueField(28, 2, out externalEdge, name: "EXTEN")
                    .WithFlag(30, FieldMode.Read | FieldMode.Set, writeCallback: (_, value) =>
                    {
                        if(value && adOn.Value)
                        {
                            StartRegular();
                        }
                    }, valueProviderCallback: _ => false, name: "SWSTART")
                    .WithReservedBits(31, 1);

                // common block (ADC1 + 0x300): CSR mirrors ADC1's flags, CCR holds ADCPRE and TSVREFE
                Registers.CommonStatus.Define(this)
                    .WithValueField(0, 6, FieldMode.Read, valueProviderCallback: _ => RegistersCollection.Read((long)Registers.Status) & 0x3F, name: "ADC1 flags")
                    .WithReservedBits(6, 26);
                Registers.CommonControl.Define(this)
                    .WithReservedBits(0, 16)
                    .WithValueField(16, 2, name: "ADCPRE")
                    .WithReservedBits(18, 4)
                    .WithFlag(22, name: "VBATE")
                    .WithFlag(23, writeCallback: (_, value) => commonTemperatureSensorEnable = value,
                        valueProviderCallback: _ => commonTemperatureSensorEnable, name: "TSVREFE")
                    .WithReservedBits(24, 8);
                Registers.CommonData.Define(this).WithValueField(0, 32, FieldMode.Read, name: "CDR");
            }
            else
            {
                Registers.Control2.Define(this)
                    .WithFlag(0, out adOn, writeCallback: (previous, value) =>
                    {
                        // ADON written to 1 while already on starts a regular conversion
                        if(previous && value && !externalTrigger.Value)
                        {
                            StartRegular();
                        }
                        else if(previous && value && externalTrigger.Value && externalSelect.Value == 7)
                        {
                            StartRegular();
                        }
                    }, name: "ADON")
                    .WithFlag(1, out continuous, name: "CONT")
                    .WithFlag(2, FieldMode.Read | FieldMode.Set, valueProviderCallback: _ => false, name: "CAL")
                    .WithFlag(3, FieldMode.Read | FieldMode.Set, valueProviderCallback: _ => false, name: "RSTCAL")
                    .WithReservedBits(4, 4)
                    .WithFlag(8, out dmaEnable, name: "DMA")
                    .WithReservedBits(9, 2)
                    .WithFlag(11, out alignLeft, name: "ALIGN")
                    .WithValueField(12, 3, out injectedExternalSelect, name: "JEXTSEL")
                    .WithFlag(15, out injectedExternalTrigger, name: "JEXTTRIG")
                    .WithReservedBits(16, 1)
                    .WithValueField(17, 3, out externalSelect, name: "EXTSEL")
                    .WithFlag(20, out externalTrigger, name: "EXTTRIG")
                    .WithFlag(21, FieldMode.Read | FieldMode.Set, writeCallback: (_, value) =>
                    {
                        if(value && adOn.Value && injectedExternalSelect.Value == 7)
                        {
                            StartInjected();
                        }
                    }, valueProviderCallback: _ => false, name: "JSWSTART")
                    .WithFlag(22, FieldMode.Read | FieldMode.Set, writeCallback: (_, value) =>
                    {
                        if(value && adOn.Value && externalSelect.Value == 7)
                        {
                            StartRegular();
                        }
                    }, valueProviderCallback: _ => false, name: "SWSTART")
                    .WithFlag(23, out temperatureSensorEnable, name: "TSVREFE")
                    .WithReservedBits(24, 8);
            }

            Registers.SampleTime1.Define(this).WithValueField(0, 24, out sampleTime1, name: "SMP10-17").WithReservedBits(24, 8);
            Registers.SampleTime2.Define(this).WithValueField(0, 30, out sampleTime2, name: "SMP0-9").WithReservedBits(30, 2);
            for(var i = 0; i < 4; i++)
            {
                ((Registers)((int)Registers.InjectedOffset1 + 4 * i)).Define(this)
                    .WithValueField(0, 12, out injectedOffsets[i], name: $"JOFFSET{i + 1}")
                    .WithReservedBits(12, 20);
            }
            Registers.HighThreshold.Define(this, 0xFFF).WithValueField(0, 12, out highThreshold, name: "HT").WithReservedBits(12, 20);
            Registers.LowThreshold.Define(this).WithValueField(0, 12, out lowThreshold, name: "LT").WithReservedBits(12, 20);
            Registers.RegularSequence1.Define(this)
                .WithValueField(0, 20, out sequence1, name: "SQ13-16")
                .WithValueField(20, 4, out regularLength, name: "L")
                .WithReservedBits(24, 8);
            Registers.RegularSequence2.Define(this).WithValueField(0, 30, out sequence2, name: "SQ7-12").WithReservedBits(30, 2);
            Registers.RegularSequence3.Define(this).WithValueField(0, 30, out sequence3, name: "SQ1-6").WithReservedBits(30, 2);
            Registers.InjectedSequence.Define(this)
                .WithValueField(0, 20, out injectedSequence, name: "JSQ1-4")
                .WithValueField(20, 2, out injectedLength, name: "JL")
                .WithReservedBits(22, 10);
            for(var i = 0; i < 4; i++)
            {
                var index = i;
                ((Registers)((int)Registers.InjectedData1 + 4 * i)).Define(this)
                    .WithValueField(0, 16, FieldMode.Read, valueProviderCallback: _ => injectedData[index], name: $"JDATA{index + 1}")
                    .WithReservedBits(16, 16);
            }
            Registers.RegularData.Define(this)
                .WithValueField(0, 16, out data, FieldMode.Read, readCallback: (_, __) =>
                {
                    // reading DR clears EOC
                    endOfConversion.Value = false;
                    UpdateInterrupts();
                }, name: "DATA")
                .WithValueField(16, 16, FieldMode.Read, valueProviderCallback: _ => 0, name: "ADC2DATA");
        }

        private readonly double referenceVoltage;
        private readonly bool f4;
        private bool commonTemperatureSensorEnable;
        private readonly IValueRegisterField[] injectedOffsets = new IValueRegisterField[4];
        private readonly uint[] injectedData = new uint[4];
        private bool busy;
        private int regularIndex;
        private int injectedIndex;
        private int discontinuousCount;
        private IFlagRegisterField analogWatchdog, endOfConversion, injectedEndOfConversion, injectedStart, start,
            endOfConversionInterrupt, analogWatchdogInterrupt, injectedEndOfConversionInterrupt, scanMode, watchdogSingle,
            injectedAuto, discontinuousMode, injectedWatchdogEnable, regularWatchdogEnable, adOn, continuous, dmaEnable,
            alignLeft, injectedExternalTrigger, externalTrigger, temperatureSensorEnable, overrun, overrunInterrupt,
            endOfConversionSelection;
        private IValueRegisterField watchdogChannel, discontinuousNumber, injectedExternalSelect, externalSelect, sampleTime1,
            sampleTime2, highThreshold, lowThreshold, sequence1, sequence2, sequence3, regularLength, injectedSequence,
            injectedLength, data, resolution, externalEdge, injectedExternalEdge;

        private enum Registers
        {
            Status = 0x00,
            Control1 = 0x04,
            Control2 = 0x08,
            SampleTime1 = 0x0C,
            SampleTime2 = 0x10,
            InjectedOffset1 = 0x14,
            HighThreshold = 0x24,
            LowThreshold = 0x28,
            RegularSequence1 = 0x2C,
            RegularSequence2 = 0x30,
            RegularSequence3 = 0x34,
            InjectedSequence = 0x38,
            InjectedData1 = 0x3C,
            RegularData = 0x4C,
            CommonStatus = 0x300,
            CommonControl = 0x304,
            CommonData = 0x308,
        }
    }
}
