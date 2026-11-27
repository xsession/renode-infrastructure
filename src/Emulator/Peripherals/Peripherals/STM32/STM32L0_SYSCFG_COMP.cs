//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.STM32
{
    /// <summary>
    /// STM32L0 SYSCFG with COMP1/COMP2 (RM0367 §10, §15): CFGR1 (MEM_MODE, BOOT_MODE read-only), CFGR2, EXTICR1-4
    /// (stored; Renode's EXTI ORs the ports), COMP1_CSR, COMP2_CSR and CFGR3 (VREFINT/buffers; VREFINT_RDYF reads
    /// 1 once EN_VREFINT or a buffer is enabled, as after the start-up time).
    /// COMP1: PA1 against VREFINT, PA0, PA4 (DAC1) or PA5 (DAC2). COMP2: PA3/PB4/PB5/PB6/PB7/PA7 against VREFINT,
    /// PA2, PA4, PA5, VREFINT/4, /2, 3/4 or PB3; COMP1WM (window mode) gives COMP1 the plus input of COMP2. COMPxVALUE follows the inputs (with POLARITY); the outputs
    /// <c>Comp1Out</c>/<c>Comp2Out</c> go to EXTI lines 21/22. Inputs: <see cref="SetPinVoltage"/>("PA1", 1.0) or a
    /// DAC given as <c>dac</c> for PA4/PA5. LOCK makes a CSR read-only until reset.
    /// </summary>
    public class STM32L0_SYSCFG_COMP : IDoubleWordPeripheral, IKnownSize
    {
        public STM32L0_SYSCFG_COMP(IMachine machine, STM32L0_DAC dac = null, uint bootMode = 0)
        {
            this.dac = dac;
            this.bootMode = bootMode;
            Comp1Out = new GPIO();
            Comp2Out = new GPIO();
            Reset();
        }

        public void Reset()
        {
            cfgr1 = bootMode << 8;
            cfgr2 = 1;
            Array.Clear(exticr, 0, 4);
            csr1 = csr2 = 0;
            cfgr3 = 0;
            Evaluate();
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset == 0x18 || offset == 0x1C)
            {
                Evaluate(); // the DAC may have moved since the last write
            }
            switch(offset)
            {
            case 0x00: return cfgr1;
            case 0x04: return cfgr2;
            case 0x08: case 0x0C: case 0x10: case 0x14: return exticr[(offset - 8) / 4];
            case 0x18: return (csr1 & ~(1u << 30)) | (out1 ? 1u << 30 : 0);
            case 0x1C: return (csr2 & ~(1u << 30)) | (out2 ? 1u << 30 : 0);
            case 0x20: return cfgr3 | ((cfgr3 & 0x3301) != 0 ? 0x40000000u : 0) | ((cfgr3 & 1) != 0 ? 0x4000000u : 0);
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00: cfgr1 = (value & ~0x300u) | (bootMode << 8); return;
            case 0x04: cfgr2 = value; return;
            case 0x08: case 0x0C: case 0x10: case 0x14: exticr[(offset - 8) / 4] = value & 0xFFFF; return;
            case 0x18:
                if((csr1 & 0x80000000) == 0)
                {
                    csr1 = value & 0x8000B131;
                }
                Evaluate();
                return;
            case 0x1C:
                if((csr2 & 0x80000000) == 0)
                {
                    csr2 = value & 0x8000B7F9;
                }
                Evaluate();
                return;
            case 0x20:
                cfgr3 = value & 0x80003301;
                return;
            }
            this.Log(LogLevel.Warning, "Write 0x{0:X} to unhandled offset 0x{1:X}", value, offset);
        }

        /// <summary>Analog voltage on a pin ("PA1", "PB4", ...).</summary>
        public void SetPinVoltage(string pin, double volts)
        {
            pins[pin.ToUpperInvariant()] = volts;
            Evaluate();
        }

        public double Vrefint { get; set; } = 1.224;

        public bool Comp1Output => out1;

        public bool Comp2Output => out2;

        public GPIO Comp1Out { get; }

        public GPIO Comp2Out { get; }

        public long Size => 0x400;

        private double Pin(string name)
        {
            if(dac != null && (name == "PA4" || name == "PA5"))
            {
                return dac.OutputVoltage(name == "PA4" ? 0 : 1);
            }
            return pins.TryGetValue(name, out var v) ? v : 0.0;
        }

        private void Evaluate()
        {
            bool o1 = false, o2 = false;
            if((csr1 & 1) != 0)
            {
                string[] minus = { null, "PA0", "PA4", "PA5" };
                var sel = (csr1 >> 4) & 3;
                var vm = sel == 0 ? Vrefint : Pin(minus[sel]);
                // COMP1WM (window mode): the plus input of COMP1 is the one selected for COMP2
                var vp1 = (csr1 & 0x100) != 0 ? Pin(Comp2Plus[(csr2 >> 8) & 7]) : Pin("PA1");
                o1 = vp1 > vm;
                if((csr1 & 0x8000) != 0)
                {
                    o1 = !o1;
                }
            }
            if((csr2 & 1) != 0)
            {
                var vp = Pin(Comp2Plus[(csr2 >> 8) & 7]);
                double vm;
                switch((csr2 >> 4) & 7)
                {
                case 0: vm = Vrefint; break;
                case 1: vm = Pin("PA2"); break;
                case 2: vm = Pin("PA4"); break;
                case 3: vm = Pin("PA5"); break;
                case 4: vm = Vrefint / 4; break;
                case 5: vm = Vrefint / 2; break;
                case 6: vm = Vrefint * 3 / 4; break;
                default: vm = Pin("PB3"); break;
                }
                o2 = vp > vm;
                if((csr2 & 0x8000) != 0)
                {
                    o2 = !o2;
                }
            }
            out1 = o1;
            out2 = o2;
            Comp1Out.Set(o1);
            Comp2Out.Set(o2);
        }

        private static readonly string[] Comp2Plus = { "PA3", "PB4", "PB5", "PB6", "PB7", "PA7", "PA3", "PA3" };

        private readonly STM32L0_DAC dac;
        private readonly uint bootMode;
        private readonly uint[] exticr = new uint[4];
        private readonly Dictionary<string, double> pins = new Dictionary<string, double>();
        private uint cfgr1, cfgr2, csr1, csr2, cfgr3;
        private bool out1, out2;
    }
}
