//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// 38 kHz IR receiver module (VS1838B, TSOP382xx) with a remote control: <see cref="Output"/> goes to the
    /// MCU pin's input, high when idle and low while a carrier burst is received. <see cref="SendNEC"/> sends an
    /// NEC frame (9 ms burst, 4.5 ms space, address, ~address, command, ~command LSB first: 562.5 µs burst,
    /// then 562.5 µs space for 0 or 1687.5 µs for 1, and a closing burst), <see cref="SendNECRepeat"/> the
    /// repeat code (9 ms, 2.25 ms, 562.5 µs) that a held key sends every 108 ms; <see cref="SendExtendedNEC"/>
    /// takes a 16-bit address.
    /// </summary>
    public class IRReceiver : IGPIOSender
    {
        public IRReceiver(IMachine machine)
        {
            this.machine = machine;
            Output = new GPIO();
            waveform = new PinWaveform(machine, Output);
            Output.Set(true);
        }

        public GPIO Output { get; }

        public void Reset()
        {
            waveform.Cancel();
            Output.Set(true);
        }

        public void SendNEC(int address, int command, int repeats = 0)
        {
            SendExtendedNEC((address & 0xFF) | ((~address & 0xFF) << 8), command, repeats);
        }

        public void SendExtendedNEC(int address, int command, int repeats = 0)
        {
            const double t = 562.5e-6;
            var s = new List<(double, bool)> { (9e-3, false), (4.5e-3, true) };
            var value = (uint)(address & 0xFFFF) | (uint)(command & 0xFF) << 16 | (uint)(~command & 0xFF) << 24;
            for(var i = 0; i < 32; i++)
            {
                s.Add((t, false));
                s.Add((((value >> i) & 1) != 0 ? 3 * t : t, true));
            }
            s.Add((t, false));
            var used = 9e-3 + 4.5e-3 + 32 * 2 * t + t;
            for(var i = 0; i < 32; i++)
            {
                used += ((value >> i) & 1) != 0 ? 2 * t : 0;
            }
            s.Add((Math.Max(t, 108e-3 - used), true));
            for(var r = 0; r < repeats; r++)
            {
                s.Add((9e-3, false));
                s.Add((2.25e-3, true));
                s.Add((t, false));
                s.Add((108e-3 - 9e-3 - 2.25e-3 - t, true));
            }
            waveform.Play(s);
        }

        public void SendNECRepeat()
        {
            const double t = 562.5e-6;
            waveform.Play(new List<(double, bool)> { (9e-3, false), (2.25e-3, true), (t, false), (1e-3, true) });
        }

        /// <summary>Send raw marks and spaces in microseconds, starting with a mark ("9000 4500 560 560 ...").</summary>
        public void SendRaw(string durations)
        {
            var s = new List<(double, bool)>();
            var mark = true;
            foreach(var x in durations.Split(new[] { ' ', ',' }, StringSplitOptions.RemoveEmptyEntries))
            {
                s.Add((double.Parse(x, System.Globalization.CultureInfo.InvariantCulture) * 1e-6, !mark));
                mark = !mark;
            }
            s.Add((1e-3, true));
            waveform.Play(s);
        }

        private readonly IMachine machine;
        private readonly PinWaveform waveform;
    }
}
