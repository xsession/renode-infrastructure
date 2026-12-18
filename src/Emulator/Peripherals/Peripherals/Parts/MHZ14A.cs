//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Winsen MH-Z14A NDIR CO2 module: the UART command set of the <see cref="MHZ19B"/> (9600 8N1; FF 01 86 read,
    /// 87 zero, 88 span, 79 ABC on/off, 99 detection range 2000/5000/10000; checksum 0xFF - sum + 1; MH-Z14A user's
    /// manual V1.4), the same PWM output (1004 ms cycle, 2 ms high start, 1000 ms x C / range, 2 ms low end) and HD
    /// zero calibration (held low 7 s), plus the analog output: Vo = 0.4 V + 1.6 V x C / range (default 0.4-2 V,
    /// Cppm = (Vo - 0.4) x range / 1.6, Chinese MH-Z14A manual), written to <paramref name="adc"/> channel
    /// <paramref name="channel"/> (refreshed every 0.1 s). The detection range after power-up is the <c>range</c>
    /// parameter (5000 ppm here; the manual lists 2000, 5000 and 10000 without saying which is set at delivery).
    /// Differences the manual gives but this model inherits unchanged from <see cref="MHZ19B"/> (its command handler is
    /// closed): the manual says 79, 99 (and the MH-Z14 manual 87/88) return nothing, the model answers them as the
    /// MH-Z19B model does; byte 4 of the 86 answer carries temperature + 40 (undocumented on the MH-Z14A); the
    /// undocumented 84/85/9B/9C/A0 commands answer as on the MH-Z19B. The 0-2.5 V second analog output of the older
    /// MH-Z14 is not modelled.
    /// </summary>
    public class MHZ14A : MHZ19B
    {
        public MHZ14A(IMachine machine, IUART uart = null, IAnalogInputs adc = null, int channel = 0, bool pwm = true, int range = 5000)
            : base(machine, uart, pwm, range)
        {
            this.machine = machine;
            this.adc = adc;
            this.channel = channel;
            Refresh();
        }

        /// <summary>The analog output voltage now.</summary>
        public double AnalogVoltage => 0.4 + 1.6 * Limited / Math.Max(1, Range);

        private void Refresh()
        {
            var v = AnalogVoltage;
            if(adc != null && v != lastVoltage)
            {
                adc.SetVoltage(channel, v);
                lastVoltage = v;
            }
            PartTime.After(machine, 0.1, Refresh);
        }

        private readonly IMachine machine;
        private readonly IAnalogInputs adc;
        private readonly int channel;
        private double lastVoltage = -1;
    }
}
