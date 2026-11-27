//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.DMA;

namespace Antmicro.Renode.Peripherals.STM32
{
    /// <summary>
    /// STM32L47x/L48x DMA request mapping (RM0351 tables 44 and 45): a peripheral's DMA request reaches the DMA1 or
    /// DMA2 channel whose CSELR selection (C<i>x</i>S) names that peripheral. Connect each request to the input
    /// numbered after the source (<see cref="Source"/>), e.g. <c>usart2: TransmitDmaRequest -> dmaRouter@6</c>; the
    /// router forwards it to the first channel that selects it.
    /// </summary>
    public class STM32L4_DMARequestRouter : IGPIOReceiver
    {
        public STM32L4_DMARequestRouter(IMachine machine, STM32G0DMA dma1, STM32G0DMA dma2)
        {
            dmas = new[] { dma1, dma2 };
        }

        public void Reset()
        {
        }

        public void OnGPIO(int number, bool value)
        {
            if(!Map.TryGetValue((Source)number, out var routes))
            {
                this.Log(LogLevel.Warning, "Unknown DMA request source {0}", number);
                return;
            }
            foreach(var (controller, channel, selection) in routes)
            {
                var dma = dmas[controller - 1];
                var cselr = dma.ReadDoubleWord(ChannelSelectionOffset);
                if(((cselr >> ((channel - 1) * 4)) & 0xF) == selection)
                {
                    dma.OnGPIO(channel, value);
                    return;
                }
            }
            if(value)
            {
                this.Log(LogLevel.Debug, "{0} request: no DMA channel selects it", (Source)number);
            }
        }

        public enum Source
        {
            ADC1 = 0,
            ADC2 = 1,
            ADC3 = 2,
            SPI1_RX = 3,
            SPI1_TX = 4,
            SPI2_RX = 5,
            SPI2_TX = 6,
            SPI3_RX = 7,
            SPI3_TX = 8,
            USART1_TX = 9,
            USART1_RX = 10,
            USART2_TX = 11,
            USART2_RX = 12,
            USART3_TX = 13,
            USART3_RX = 14,
            UART4_TX = 15,
            UART4_RX = 16,
            UART5_TX = 17,
            UART5_RX = 18,
            LPUART1_TX = 19,
            LPUART1_RX = 20,
            I2C1_TX = 21,
            I2C1_RX = 22,
            I2C2_TX = 23,
            I2C2_RX = 24,
            I2C3_TX = 25,
            I2C3_RX = 26,
            TIM1_UP = 27,
            TIM1_CH1 = 28,
            TIM1_CH2 = 29,
            TIM1_CH3 = 30,
            TIM1_CH4 = 31,
            TIM2_UP = 32,
            TIM2_CH1 = 33,
            TIM2_CH2 = 34,
            TIM2_CH3 = 35,
            TIM2_CH4 = 36,
            TIM3_UP = 37,
            TIM3_CH1 = 38,
            TIM3_CH3 = 39,
            TIM3_CH4 = 40,
            TIM4_UP = 41,
            TIM4_CH1 = 42,
            TIM4_CH2 = 43,
            TIM4_CH3 = 44,
            TIM5_UP = 45,
            TIM5_CH1 = 46,
            TIM5_CH2 = 47,
            TIM5_CH3 = 48,
            TIM5_CH4 = 49,
            TIM6_UP_DAC1 = 50,
            TIM7_UP_DAC2 = 51,
            TIM8_UP = 52,
            TIM8_CH1 = 53,
            TIM8_CH2 = 54,
            TIM8_CH3 = 55,
            TIM8_CH4 = 56,
            TIM15_UP = 57,
            TIM15_CH1 = 58,
            TIM16_UP = 59,
            TIM16_CH1 = 60,
            TIM17_UP = 61,
            TIM17_CH1 = 62,
            QUADSPI = 63,
            SDMMC1 = 64,
            SWPMI1_RX = 65,
            SWPMI1_TX = 66,
        }

        private const long ChannelSelectionOffset = 0xA8;

        // (DMA 1/2, channel 1-7, CSELR selection) for each source, in the order a request is looked up
        private static readonly Dictionary<Source, (int, int, uint)[]> Map = new Dictionary<Source, (int, int, uint)[]>
        {
            { Source.ADC1, new[] { (1, 1, 0u), (2, 3, 0u) } },
            { Source.ADC2, new[] { (1, 2, 0u), (2, 4, 0u) } },
            { Source.ADC3, new[] { (1, 3, 0u), (2, 5, 0u) } },
            { Source.SPI1_RX, new[] { (1, 2, 1u), (2, 3, 4u) } },
            { Source.SPI1_TX, new[] { (1, 3, 1u), (2, 4, 4u) } },
            { Source.SPI2_RX, new[] { (1, 4, 1u) } },
            { Source.SPI2_TX, new[] { (1, 5, 1u) } },
            { Source.SPI3_RX, new[] { (2, 1, 3u) } },
            { Source.SPI3_TX, new[] { (2, 2, 3u) } },
            { Source.USART1_TX, new[] { (1, 4, 2u), (2, 6, 2u) } },
            { Source.USART1_RX, new[] { (1, 5, 2u), (2, 7, 2u) } },
            { Source.USART2_TX, new[] { (1, 7, 2u) } },
            { Source.USART2_RX, new[] { (1, 6, 2u) } },
            { Source.USART3_TX, new[] { (1, 2, 2u) } },
            { Source.USART3_RX, new[] { (1, 3, 2u) } },
            { Source.UART4_TX, new[] { (2, 3, 2u) } },
            { Source.UART4_RX, new[] { (2, 5, 2u) } },
            { Source.UART5_TX, new[] { (2, 1, 2u) } },
            { Source.UART5_RX, new[] { (2, 2, 2u) } },
            { Source.LPUART1_TX, new[] { (2, 6, 4u) } },
            { Source.LPUART1_RX, new[] { (2, 7, 4u) } },
            { Source.I2C1_TX, new[] { (1, 6, 3u), (2, 7, 5u) } },
            { Source.I2C1_RX, new[] { (1, 7, 3u), (2, 6, 5u) } },
            { Source.I2C2_TX, new[] { (1, 4, 3u) } },
            { Source.I2C2_RX, new[] { (1, 5, 3u) } },
            { Source.I2C3_TX, new[] { (1, 2, 3u) } },
            { Source.I2C3_RX, new[] { (1, 3, 3u) } },
            { Source.TIM1_UP, new[] { (1, 6, 7u) } },
            { Source.TIM1_CH1, new[] { (1, 2, 7u) } },
            { Source.TIM1_CH2, new[] { (1, 3, 7u) } },
            { Source.TIM1_CH3, new[] { (1, 7, 7u) } },
            { Source.TIM1_CH4, new[] { (1, 4, 7u) } },
            { Source.TIM2_UP, new[] { (1, 2, 4u) } },
            { Source.TIM2_CH1, new[] { (1, 5, 4u) } },
            { Source.TIM2_CH2, new[] { (1, 7, 4u) } },
            { Source.TIM2_CH3, new[] { (1, 1, 4u) } },
            { Source.TIM2_CH4, new[] { (1, 7, 4u) } },
            { Source.TIM3_UP, new[] { (1, 3, 5u) } },
            { Source.TIM3_CH1, new[] { (1, 6, 5u) } },
            { Source.TIM3_CH3, new[] { (1, 2, 5u) } },
            { Source.TIM3_CH4, new[] { (1, 3, 5u) } },
            { Source.TIM4_UP, new[] { (1, 7, 6u) } },
            { Source.TIM4_CH1, new[] { (1, 1, 6u) } },
            { Source.TIM4_CH2, new[] { (1, 4, 6u) } },
            { Source.TIM4_CH3, new[] { (1, 5, 6u) } },
            { Source.TIM5_UP, new[] { (2, 2, 5u) } },
            { Source.TIM5_CH1, new[] { (2, 5, 5u) } },
            { Source.TIM5_CH2, new[] { (2, 4, 5u) } },
            { Source.TIM5_CH3, new[] { (2, 2, 5u) } },
            { Source.TIM5_CH4, new[] { (2, 1, 5u) } },
            { Source.TIM6_UP_DAC1, new[] { (1, 3, 6u), (2, 4, 3u) } },
            { Source.TIM7_UP_DAC2, new[] { (1, 4, 5u), (2, 5, 3u) } },
            { Source.TIM8_UP, new[] { (2, 1, 7u) } },
            { Source.TIM8_CH1, new[] { (2, 6, 7u) } },
            { Source.TIM8_CH2, new[] { (2, 7, 7u) } },
            { Source.TIM8_CH3, new[] { (2, 1, 7u) } },
            { Source.TIM8_CH4, new[] { (2, 2, 7u) } },
            { Source.TIM15_UP, new[] { (1, 5, 7u) } },
            { Source.TIM15_CH1, new[] { (1, 5, 7u) } },
            { Source.TIM16_UP, new[] { (1, 3, 4u), (1, 6, 4u) } },
            { Source.TIM16_CH1, new[] { (1, 3, 4u), (1, 6, 4u) } },
            { Source.TIM17_UP, new[] { (1, 1, 5u), (1, 7, 5u) } },
            { Source.TIM17_CH1, new[] { (1, 1, 5u), (1, 7, 5u) } },
            { Source.QUADSPI, new[] { (1, 5, 5u), (2, 7, 3u) } },
            { Source.SDMMC1, new[] { (2, 4, 7u), (2, 5, 7u) } },
            { Source.SWPMI1_RX, new[] { (2, 1, 4u) } },
            { Source.SWPMI1_TX, new[] { (2, 2, 4u) } },
        };

        private readonly STM32G0DMA[] dmas;
    }
}
