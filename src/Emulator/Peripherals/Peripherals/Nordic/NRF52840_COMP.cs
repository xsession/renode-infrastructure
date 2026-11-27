//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Nordic
{
    /// <summary>
    /// nRF52840 COMP and LPCOMP, which share one instance (0x40013000, interrupt 19): ENABLE = 2 selects COMP,
    /// ENABLE = 1 LPCOMP.
    /// COMP: single-ended against REFSEL (internal 1.2/1.8/2.4 V, VDD, or the AIN chosen by EXTREFSEL) with the
    /// TH.THDOWN / THUP thresholds (VREF × (TH + 1) / 64), or differential (MODE.MAIN = 1: AIN PSEL against AIN
    /// EXTREFSEL, HYST adds 50 mV).
    /// LPCOMP: AIN PSEL against VDD × (REFSEL + 1) / 8 (REFSEL 0-6), VDD × (2n + 1) / 16 (REFSEL 8-14) or
    /// AIN0/AIN1 (REFSEL 7, EXTREFSEL); HYST adds 50 mV.
    /// START raises READY after the start-up time; the result then follows the inputs, every change raising UP
    /// or DOWN and CROSS. SAMPLE latches RESULT. All SHORTS are implemented. Inputs are set with
    /// <see cref="SetInputVoltage"/> (AIN0-7) and <see cref="Vdd"/>.
    /// </summary>
    public class NRF52840_COMP : NRF52_Base, IGPIOReceiver
    {
        public NRF52840_COMP(IMachine machine) : base(machine)
        {
            Reset();
        }

        /// <summary>A digital output wired to AIN <paramref name="number"/> (0-7): high is VDD, low is 0 V.</summary>
        public void OnGPIO(int number, bool value)
        {
            if(number >= 0 && number < 8)
            {
                SetInputVoltage(number, value ? Vdd : 0.0);
            }
        }

        public void SetInputVoltage(int ain, double volts)
        {
            inputs[ain] = volts;
            Evaluate();
        }

        public double Vdd
        {
            get => vdd;
            set
            {
                vdd = value;
                Evaluate();
            }
        }

        /// <summary>Current comparator output (true = above).</summary>
        public bool Output => result;

        public override void Reset()
        {
            running = false;
            result = false;
            latched = 0;
            token++;
            base.Reset();
        }

        protected override void ResetValues()
        {
            W(0x530, 0x2020);
        }

        protected override bool TryRead(long offset, out uint value)
        {
            if(offset == 0x400)
            {
                value = latched;
                return true;
            }
            value = 0;
            return false;
        }

        protected override void OnTask(long offset)
        {
            var en = R(Enable) & 3;
            if(en == 0)
            {
                return;
            }
            switch(offset)
            {
            case 0x0:
                if(running)
                {
                    return;
                }
                token++;
                var t = token;
                machine.ScheduleAction(TimeInterval.FromMicroseconds(en == 1 ? 140UL : 10UL), _ =>
                {
                    if(t != token)
                    {
                        return;
                    }
                    running = true;
                    result = Compare(false);
                    RaiseEvent(0x100);
                });
                break;
            case 0x4:
                running = false;
                token++;
                break;
            case 0x8:
                if(running)
                {
                    latched = result ? 1u : 0u;
                }
                break;
            }
        }

        protected override void OnShorts(long eventOffset)
        {
            switch(eventOffset)
            {
            case 0x100:
                if(Short(0)) { OnTask(0x8); }
                if(Short(1)) { OnTask(0x4); }
                break;
            case 0x104:
                if(Short(2)) { OnTask(0x4); }
                break;
            case 0x108:
                if(Short(3)) { OnTask(0x4); }
                break;
            case 0x10C:
                if(Short(4)) { OnTask(0x4); }
                break;
            }
        }

        protected override void OnWrite(long offset, uint oldValue, uint value)
        {
            Evaluate();
        }

        private void Evaluate()
        {
            if(!running)
            {
                return;
            }
            var now = Compare(result);
            if(now == result)
            {
                return;
            }
            result = now;
            RaiseEvent(now ? 0x108 : 0x104);
            RaiseEvent(0x10C);
        }

        private bool Compare(bool current)
        {
            var vin = inputs[R(0x504) & 7];
            var hysteresis = (R(0x538) & 1) != 0 ? 0.025 : 0.0;
            if((R(Enable) & 3) == 1)
            {
                var sel = R(0x508) & 0xF;
                double lpref;
                if(sel == 7)
                {
                    lpref = inputs[R(0x50C) & 1];
                }
                else if(sel < 7)
                {
                    lpref = vdd * (sel + 1) / 8.0;
                }
                else
                {
                    lpref = vdd * (2 * (sel - 8) + 1) / 16.0;
                }
                return current ? vin > lpref - hysteresis : vin > lpref + hysteresis;
            }
            if((R(0x534) & 0x100) != 0)
            {
                var vn = inputs[R(0x50C) & 7];
                return current ? vin > vn - hysteresis : vin > vn + hysteresis;
            }
            double[] internalRefs = { 1.2, 1.8, 2.4 };
            var refsel = R(0x508) & 7;
            var vref = refsel < 3 ? internalRefs[refsel] : refsel == 4 ? vdd : inputs[R(0x50C) & 7];
            var th = R(0x530);
            var down = vref * ((th & 0x3F) + 1) / 64.0;
            var up = vref * (((th >> 8) & 0x3F) + 1) / 64.0;
            return current ? vin > down : vin > up;
        }

        private bool running;
        private bool result;
        private uint latched;
        private int token;
        private double vdd = 3.0;

        private readonly double[] inputs = new double[8];
    }
}
