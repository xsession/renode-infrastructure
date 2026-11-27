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
    /// nRF52840 TEMP: START measures <see cref="Temperature"/> (°C) and raises DATARDY after 36 µs; TEMP holds the
    /// result in 0.25 °C steps (two's complement). A0-A5, B0-B5 and T0-T4 hold the calibration of the linear
    /// segments and are read/write as on the chip; the result is not corrected through them.
    /// </summary>
    public class NRF52840_TEMP : NRF52_Base
    {
        public NRF52840_TEMP(IMachine machine) : base(machine)
        {
            Reset();
        }

        /// <summary>Die temperature in °C.</summary>
        public double Temperature { get; set; } = 25.0;

        protected override void ResetValues()
        {
            uint[] a = { 0x326, 0x348, 0x3AA, 0x40E, 0x4BD, 0x5A3 };
            uint[] b = { 0x3FEF, 0x3FBE, 0x3FBE, 0x0012, 0x0124, 0x027C };
            uint[] t = { 0xE2, 0x00, 0x19, 0x3C, 0x50 };
            for(var i = 0; i < 6; i++)
            {
                W(0x520 + 4 * i, a[i]);
                W(0x540 + 4 * i, b[i]);
            }
            for(var i = 0; i < 5; i++)
            {
                W(0x560 + 4 * i, t[i]);
            }
        }

        protected override void OnTask(long offset)
        {
            switch(offset)
            {
            case 0x0:
                running = true;
                machine.ScheduleAction(TimeInterval.FromMicroseconds(36), _ =>
                {
                    if(!running)
                    {
                        return;
                    }
                    running = false;
                    W(0x508, (uint)(int)Math.Round(Temperature * 4));
                    RaiseEvent(0x100);
                });
                break;
            case 0x4:
                running = false;
                break;
            }
        }

        private bool running;
    }
}
