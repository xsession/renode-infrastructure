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
    /// STM32F4 (and F2/F7) DMA request mapping (RM0090 tables 42 and 43): a peripheral request reaches the DMA1 or
    /// DMA2 stream whose CHSEL selects that peripheral, preferring an enabled stream. Connect each request to the
    /// input numbered after the source (<see cref="Source"/>), e.g. <c>spi1: DMAReceive -> dmaRouter@0</c>.
    /// </summary>
    public class STM32F4_DMARequestRouter : IGPIOReceiver
    {
        public STM32F4_DMARequestRouter(IMachine machine, STM32DMA dma1, STM32DMA dma2)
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
            (int, int)? selected = null;
            foreach(var (controller, stream, channel) in routes)
            {
                var configuration = dmas[controller - 1].ReadDoubleWord(StreamConfiguration + StreamStep * stream);
                if(((configuration >> 25) & 0x7) != channel)
                {
                    continue;
                }
                if((configuration & 1) != 0)
                {
                    selected = (controller, stream);
                    break;
                }
                selected = selected ?? (controller, stream);
            }
            if(selected is (int c, int s))
            {
                dmas[c - 1].OnGPIO(s, value);
            }
            else if(value)
            {
                this.Log(LogLevel.Debug, "{0} request: no DMA stream selects it", (Source)number);
            }
        }

        public enum Source
        {
            SPI1_RX = 0,
            SPI1_TX = 1,
            SPI2_RX = 2,
            SPI2_TX = 3,
            SPI3_RX = 4,
            SPI3_TX = 5,
            USART1_RX = 6,
            USART1_TX = 7,
            USART2_RX = 8,
            USART2_TX = 9,
            USART3_RX = 10,
            USART3_TX = 11,
            UART4_RX = 12,
            UART4_TX = 13,
            UART5_RX = 14,
            UART5_TX = 15,
            USART6_RX = 16,
            USART6_TX = 17,
            I2C1_RX = 18,
            I2C1_TX = 19,
            I2C2_RX = 20,
            I2C2_TX = 21,
            I2C3_RX = 22,
            I2C3_TX = 23,
            ADC1 = 24,
            ADC2 = 25,
            ADC3 = 26,
            TIM1_UP = 27,
            TIM2_UP = 28,
            TIM3_UP = 29,
            TIM4_UP = 30,
            TIM5_UP = 31,
            TIM6_UP_DAC1 = 32,
            TIM7_UP_DAC2 = 33,
            TIM8_UP = 34,
            SDIO = 35,
        }

        private const long StreamConfiguration = 0x10;
        private const long StreamStep = 0x18;

        // (DMA 1/2, stream 0-7, channel 0-7)
        private static readonly Dictionary<Source, (int, int, int)[]> Map = new Dictionary<Source, (int, int, int)[]>
        {
            { Source.SPI1_RX, new[] { (2, 0, 3), (2, 2, 3) } },
            { Source.SPI1_TX, new[] { (2, 3, 3), (2, 5, 3) } },
            { Source.SPI2_RX, new[] { (1, 3, 0) } },
            { Source.SPI2_TX, new[] { (1, 4, 0) } },
            { Source.SPI3_RX, new[] { (1, 0, 0), (1, 2, 0) } },
            { Source.SPI3_TX, new[] { (1, 5, 0), (1, 7, 0) } },
            { Source.USART1_RX, new[] { (2, 2, 4), (2, 5, 4) } },
            { Source.USART1_TX, new[] { (2, 7, 4) } },
            // DMA1 stream 7 channel 6 is unused on the F405/F407 and carries USART2_RX on the F401/F411 (RM0383 table 27)
            { Source.USART2_RX, new[] { (1, 5, 4), (1, 7, 6) } },
            { Source.USART2_TX, new[] { (1, 6, 4) } },
            { Source.USART3_RX, new[] { (1, 1, 4) } },
            { Source.USART3_TX, new[] { (1, 3, 4), (1, 4, 7) } },
            { Source.UART4_RX, new[] { (1, 2, 4) } },
            { Source.UART4_TX, new[] { (1, 4, 4) } },
            { Source.UART5_RX, new[] { (1, 0, 4) } },
            { Source.UART5_TX, new[] { (1, 7, 4) } },
            { Source.USART6_RX, new[] { (2, 1, 5), (2, 2, 5) } },
            { Source.USART6_TX, new[] { (2, 6, 5), (2, 7, 5) } },
            { Source.I2C1_RX, new[] { (1, 0, 1), (1, 5, 1) } },
            { Source.I2C1_TX, new[] { (1, 6, 1), (1, 7, 1) } },
            { Source.I2C2_RX, new[] { (1, 2, 7), (1, 3, 7) } },
            { Source.I2C2_TX, new[] { (1, 7, 7) } },
            { Source.I2C3_RX, new[] { (1, 2, 3) } },
            { Source.I2C3_TX, new[] { (1, 4, 3) } },
            { Source.ADC1, new[] { (2, 0, 0), (2, 4, 0) } },
            { Source.ADC2, new[] { (2, 2, 1), (2, 3, 1) } },
            { Source.ADC3, new[] { (2, 0, 2), (2, 1, 2) } },
            { Source.TIM1_UP, new[] { (2, 5, 6) } },
            { Source.TIM2_UP, new[] { (1, 1, 3), (1, 7, 3) } },
            { Source.TIM3_UP, new[] { (1, 2, 5) } },
            { Source.TIM4_UP, new[] { (1, 6, 2) } },
            { Source.TIM5_UP, new[] { (1, 0, 6), (1, 6, 6) } },
            { Source.TIM6_UP_DAC1, new[] { (1, 1, 7), (1, 5, 7) } },
            { Source.TIM7_UP_DAC2, new[] { (1, 2, 1), (1, 4, 1), (1, 6, 7) } },
            { Source.TIM8_UP, new[] { (2, 1, 7) } },
            { Source.SDIO, new[] { (2, 3, 4), (2, 6, 4) } },
        };

        private readonly STM32DMA[] dmas;
    }
}
