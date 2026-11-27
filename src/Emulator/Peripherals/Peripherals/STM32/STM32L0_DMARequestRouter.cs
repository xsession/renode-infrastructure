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
    /// STM32L0x3 DMA request mapping (RM0367 table 51): a peripheral's DMA request reaches the DMA channel whose
    /// CSELR selection (C<i>x</i>S) names that peripheral. Connect each request to the input numbered after the
    /// source (<see cref="Source"/>), e.g. <c>usart1: TransmitDmaRequest -> dmaRouter@5</c>; the router forwards it
    /// to the channel that selects it.
    /// </summary>
    public class STM32L0_DMARequestRouter : IGPIOReceiver
    {
        public STM32L0_DMARequestRouter(IMachine machine, STM32G0DMA dma)
        {
            this.dma = dma;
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
            var cselr = dma.ReadDoubleWord(ChannelSelectionOffset);
            int target = 0;
            foreach(var (channel, selection) in routes)
            {
                // the first channel whose CSELR selection names the source (two channels selecting the same
                // request is a software error on the real chip as well)
                if(((cselr >> ((channel - 1) * 4)) & 0xF) == selection)
                {
                    target = channel;
                    break;
                }
            }
            if(target == 0)
            {
                if(value)
                {
                    this.Log(LogLevel.Debug, "{0} request: no DMA channel selects it", (Source)number);
                }
                return;
            }
            dma.OnGPIO(target, value);
        }

        public enum Source
        {
            ADC = 0,
            SPI1_RX = 1,
            SPI1_TX = 2,
            SPI2_RX = 3,
            SPI2_TX = 4,
            USART1_TX = 5,
            USART1_RX = 6,
            USART2_TX = 7,
            USART2_RX = 8,
            LPUART1_TX = 9,
            LPUART1_RX = 10,
            I2C1_TX = 11,
            I2C1_RX = 12,
            I2C2_TX = 13,
            I2C2_RX = 14,
            TIM2_UP = 15,
            TIM2_CH1 = 16,
            TIM2_CH2 = 17,
            TIM2_CH3 = 18,
            TIM2_CH4 = 19,
            TIM6_UP_DAC1 = 20,
        }

        private const long ChannelSelectionOffset = 0xA8;

        // (channel 1-7, CSELR selection) for each source
        private static readonly Dictionary<Source, (int, uint)[]> Map = new Dictionary<Source, (int, uint)[]>
        {
            { Source.ADC, new[] { (1, 0u), (2, 0u) } },
            { Source.SPI1_RX, new[] { (2, 1u) } },
            { Source.SPI1_TX, new[] { (3, 1u) } },
            { Source.SPI2_RX, new[] { (4, 2u), (6, 2u) } },
            { Source.SPI2_TX, new[] { (5, 2u), (7, 2u) } },
            { Source.USART1_TX, new[] { (2, 3u), (4, 3u) } },
            { Source.USART1_RX, new[] { (3, 3u), (5, 3u) } },
            { Source.USART2_TX, new[] { (4, 4u), (7, 4u) } },
            { Source.USART2_RX, new[] { (5, 4u), (6, 4u) } },
            { Source.LPUART1_TX, new[] { (2, 5u), (7, 5u) } },
            { Source.LPUART1_RX, new[] { (3, 5u), (6, 5u) } },
            { Source.I2C1_TX, new[] { (2, 6u), (6, 6u) } },
            { Source.I2C1_RX, new[] { (3, 6u), (7, 6u) } },
            { Source.I2C2_TX, new[] { (4, 7u) } },
            { Source.I2C2_RX, new[] { (5, 7u) } },
            { Source.TIM2_UP, new[] { (2, 8u) } },
            { Source.TIM2_CH1, new[] { (5, 8u) } },
            { Source.TIM2_CH2, new[] { (3, 8u), (7, 8u) } },
            { Source.TIM2_CH3, new[] { (1, 8u) } },
            { Source.TIM2_CH4, new[] { (4, 8u), (7, 8u) } },
            { Source.TIM6_UP_DAC1, new[] { (2, 9u) } },
        };

        private readonly STM32G0DMA dma;
    }
}
