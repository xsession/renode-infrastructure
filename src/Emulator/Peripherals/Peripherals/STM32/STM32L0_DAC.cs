//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.STM32
{
    /// <summary>
    /// STM32L0/L4 DAC (1 or 2 channels, the "DAC1" register map of RM0367/RM0351): CR (EN, BOFF, TEN, TSEL, WAVE
    /// noise/triangle with MAMP, DMAEN, DMAUDRIE), SWTRIGR, DHR12R/DHR12L/DHR8R per channel and the dual registers,
    /// DOR, SR (DMAUDR) and, on L4, MCR/SHSR/SHHR/SHRR (kept). Without a trigger (TEN = 0) DOR follows DHR one APB
    /// clock later (immediately here); with TEN the value moves on SWTRIG or on <see cref="Trigger"/> (wire a timer
    /// TRGO output to input n = TSEL). A trigger with DMAEN requests a DMA transfer on output <c>DMA1</c>/<c>DMA2</c>.
    /// Output voltage: <see cref="OutputVoltage"/> = DOR / 4095 × <see cref="Vref"/>; <c>Output1</c>/<c>Output2</c>
    /// carry it as a GPIO level (above Vref/2) for wiring into comparators that take a digital input.
    /// </summary>
    public class STM32L0_DAC : IDoubleWordPeripheral, IKnownSize, IGPIOReceiver
    {
        public STM32L0_DAC(IMachine machine, int channels = 1)
        {
            this.channels = channels;
            DMA1 = new GPIO();
            DMA2 = new GPIO();
            Output1 = new GPIO();
            Output2 = new GPIO();
            IRQ = new GPIO();
            Reset();
        }

        public void Reset()
        {
            cr = 0;
            Array.Clear(dhr, 0, 2);
            Array.Clear(dor, 0, 2);
            Array.Clear(lfsr, 0, 2);
            Array.Clear(triangle, 0, 2);
            sr = 0;
            mcr = shsr1 = shsr2 = 0;
            shhr = 0x00010001;
            shrr = 0x00010001;
            UpdateOutputs();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x00: return cr;
            case 0x08: return dhr[0] & 0xFFF;
            case 0x0C: return (dhr[0] & 0xFFF) << 4;
            case 0x10: return dhr[0] >> 4;
            case 0x14: return dhr[1] & 0xFFF;
            case 0x18: return (dhr[1] & 0xFFF) << 4;
            case 0x1C: return dhr[1] >> 4;
            case 0x20: return dhr[0] | (dhr[1] << 16);
            case 0x24: return (dhr[0] << 4) | (dhr[1] << 20);
            case 0x28: return (dhr[0] >> 4) | ((dhr[1] >> 4) << 8);
            case 0x2C: return dor[0];
            case 0x30: return dor[1];
            case 0x34: return sr;
            case 0x3C: return mcr;
            case 0x40: return shsr1;
            case 0x44: return shsr2;
            case 0x48: return shhr;
            case 0x4C: return shrr;
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00:
                cr = value;
                for(var c = 0; c < channels; c++)
                {
                    if(!Triggered(c))
                    {
                        dor[c] = dhr[c];
                    }
                }
                UpdateOutputs();
                return;
            case 0x04: // SWTRIGR
                for(var c = 0; c < channels; c++)
                {
                    if((value & (1u << c)) != 0 && Triggered(c) && TriggerSelect(c) == 7)
                    {
                        Convert(c);
                    }
                }
                return;
            case 0x08: Load(0, value & 0xFFF); return;
            case 0x0C: Load(0, (value >> 4) & 0xFFF); return;
            case 0x10: Load(0, (value & 0xFF) << 4); return;
            case 0x14: Load(1, value & 0xFFF); return;
            case 0x18: Load(1, (value >> 4) & 0xFFF); return;
            case 0x1C: Load(1, (value & 0xFF) << 4); return;
            case 0x20: Load(0, value & 0xFFF); Load(1, (value >> 16) & 0xFFF); return;
            case 0x24: Load(0, (value >> 4) & 0xFFF); Load(1, (value >> 20) & 0xFFF); return;
            case 0x28: Load(0, (value & 0xFF) << 4); Load(1, ((value >> 8) & 0xFF) << 4); return;
            case 0x34: sr &= ~(value & 0x20002000); UpdateIrq(); return;
            case 0x3C: mcr = value; return;
            case 0x40: shsr1 = value & 0x3FF; return;
            case 0x44: shsr2 = value & 0x3FF; return;
            case 0x48: shhr = value; return;
            case 0x4C: shrr = value; return;
            }
            this.Log(LogLevel.Warning, "Write 0x{0:X} to unhandled offset 0x{1:X}", value, offset);
        }

        /// <summary>External trigger input: input n is trigger source TSEL = n (timer TRGO, EXTI line 9).</summary>
        public void OnGPIO(int number, bool value)
        {
            if(!value)
            {
                return;
            }
            for(var c = 0; c < channels; c++)
            {
                if(Enabled(c) && Triggered(c) && TriggerSelect(c) == number)
                {
                    Convert(c);
                }
            }
        }

        /// <summary>Pulse a trigger source (TSEL value) from the monitor.</summary>
        public void Trigger(int source) => OnGPIO(source, true);

        public double Vref { get; set; } = 3.3;

        public double OutputVoltage(int channel) => Enabled(channel) ? dor[channel] / 4095.0 * Vref : 0;

        public long Size => 0x400;

        public GPIO DMA1 { get; }
        public GPIO DMA2 { get; }
        public GPIO Output1 { get; }
        public GPIO Output2 { get; }
        public GPIO IRQ { get; }

        private bool Enabled(int c) => (cr & (1u << (16 * c))) != 0;

        private bool Triggered(int c) => (cr & (1u << (16 * c + 2))) != 0;

        private int TriggerSelect(int c) => (int)((cr >> (16 * c + 3)) & 7);

        private void Load(int c, uint value)
        {
            if(c >= channels)
            {
                return;
            }
            dhr[c] = value;
            if(!Triggered(c))
            {
                dor[c] = value;
                UpdateOutputs();
            }
        }

        private void Convert(int c)
        {
            var wave = (cr >> (16 * c + 6)) & 3;
            var mamp = (int)((cr >> (16 * c + 8)) & 0xF);
            var mask = (1u << (mamp + 1)) - 1;
            uint add = 0;
            if(wave == 1)
            {
                // LFSR noise: x^12 + x^6 + x^4 + x + 1, initial 0xAAA
                if(lfsr[c] == 0)
                {
                    lfsr[c] = 0xAAA;
                }
                var bit = ((lfsr[c] >> 11) ^ (lfsr[c] >> 5) ^ (lfsr[c] >> 3) ^ lfsr[c]) & 1;
                lfsr[c] = ((lfsr[c] << 1) | bit) & 0xFFF;
                add = lfsr[c] & mask;
            }
            else if(wave >= 2)
            {
                // triangle counting up to MAMP then down
                triangle[c] = (triangle[c] + 1) % (2 * (mask + 1));
                add = triangle[c] <= mask ? triangle[c] : 2 * (mask + 1) - triangle[c] - 1;
            }
            dor[c] = Math.Min(0xFFFu, dhr[c] + add);
            UpdateOutputs();
            if((cr & (1u << (16 * c + 12))) != 0)
            {
                (c == 0 ? DMA1 : DMA2).Blink();
            }
        }

        private void UpdateOutputs()
        {
            Output1.Set(OutputVoltage(0) > Vref / 2);
            if(channels > 1)
            {
                Output2.Set(OutputVoltage(1) > Vref / 2);
            }
        }

        private void UpdateIrq()
        {
            IRQ.Set((sr & 0x2000) != 0 && (cr & 0x2000) != 0 || (sr & 0x20000000) != 0 && (cr & 0x20000000) != 0);
        }

        private uint cr;
        private uint sr;
        private uint mcr, shsr1, shsr2, shhr, shrr;
        private readonly uint[] dhr = new uint[2];
        private readonly uint[] dor = new uint[2];
        private readonly uint[] lfsr = new uint[2];
        private readonly uint[] triangle = new uint[2];
        private readonly int channels;
    }
}
