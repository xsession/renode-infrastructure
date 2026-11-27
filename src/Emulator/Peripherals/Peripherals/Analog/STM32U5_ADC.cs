//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.DMA;

namespace Antmicro.Renode.Peripherals.Analog
{
    /// <summary>
    /// STM32U5 ADC1/ADC2 (14-bit successive-approximation ADC, RM0456 chapter 33): the register map of the H7 ADC
    /// with RES = 14/12/10/8 bits, the voltage regulator (CR.ADVREGEN, ISR.LDORDY), calibration, channel
    /// preselection (PCSEL) and 20 channels.
    /// </summary>
    public class STM32U5_ADC : STM32_ADC_Common
    {
        public STM32U5_ADC(IMachine machine, double referenceVoltage, uint externalEventFrequency, int dmaChannel = 0, IDMA dmaPeripheral = null)
            : base(
                machine,
                referenceVoltage,
                externalEventFrequency,
                dmaChannel,
                dmaPeripheral,
                watchdogCount: 3,
                hasCalibration: true,
                channelCount: 20,
                hasPrescaler: true,
                hasVbatPin: false,
                hasChannelSelect: false,
                hasChannelSequence: true,
                hasPowerRegister: false,
                hasOffset: true,
                hasDifferentialMode: true,
                samplingTime: SamplingTime.PerChannel,
                dualMode: false,
                hasLinearityCalibration: false,
                hasChannelInjection: true,
                hasSeparateThresholdRegisters: false,
                resolutionRange: ResolutionRange.Bits8_14,
                hasChannelPreselection: true,
                hasScanDirection: false
            )
        { }
    }
}
