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
    /// MaxBotix LV-MaxSonar-EZ1 (MB1010) ultrasonic range finder, 6-254 inches with 1-inch resolution; the three outputs
    /// work at the same time:
    /// <list type="bullet">
    /// <item>AN: (Vcc/512) per inch, written to <c>adc</c> channel <c>channel</c> (optional) at the end of each reading.</item>
    /// <item><see cref="PW"/>: high for 147 us per inch (37.5 ms = 255 in when nothing is detected).</item>
    /// <item><see cref="TX"/>: "R" + three digits (inches, up to 255) + CR at 9600 8N1 in RS232 polarity with 0-Vcc levels
    /// (idle low, start bit high, data inverted: read it with an inverting receiver, e.g. SoftwareSerial with
    /// inverse_logic), in the last 4.7 ms of each 49 ms cycle.</item>
    /// <item>GPIO input 0 = RX: open or high = range continuously; low = stop after the current cycle; a high level of
    /// at least 20 us while stopped commands one reading.</item>
    /// </list>
    /// Timing: 250 ms after power-up the RX pin is accepted; the first cycle calibrates (49 ms) and the first reading takes
    /// about 100 ms more; then one reading every 49 ms. Targets closer than 6 in read 6 in.
    /// Source: MaxBotix LV-MaxSonar-EZ data sheet (pin functions, scalings, serial format and levels, timing, ranges).
    /// Not in the source, so chosen here: inches = distance rounded to the nearest inch, PW rising at the start of the
    /// cycle, the serial frame starting 4.7 ms before the cycle's end (its 5.2 ms run into the next cycle), the first
    /// reading at 350 ms after power-up, no target = beyond <see cref="MaxRange"/> (6.45 m); the BW pin (chaining
    /// pulse) and beam shape are not modelled.
    /// </summary>
    public class MB1010 : IGPIOReceiver
    {
        public MB1010(IMachine machine, IAnalogInputs adc = null, int channel = 0, double vcc = 5.0)
        {
            this.machine = machine;
            this.adc = adc;
            this.channel = channel;
            Vcc = vcc;
            PW = new GPIO();
            TX = new GPIO();
            pwWave = new PinWaveform(machine, PW);
            txWave = new PinWaveform(machine, TX);
            Reset();
        }

        public GPIO PW { get; }
        public GPIO TX { get; }
        public double Vcc { get; set; }

        /// <summary>Distance to the target, m.</summary>
        public double Distance { get; set; } = 1.0;
        public double MaxRange { get; set; } = 6.45;

        public int Readings { get; private set; }
        public int LastInches { get; private set; }

        public void Reset()
        {
            generation++;
            pwWave.Cancel();
            txWave.Cancel();
            PW.Unset();
            TX.Unset();
            Readings = 0;
            ranging = false;
            ready = false;
            var g = generation;
            PartTime.After(machine, 0.25, () =>
            {
                if(g != generation)
                {
                    return;
                }
                ready = true;
                if(rx)
                {
                    StartCycle(0.1);
                }
            });
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0 || value == rx)
            {
                return;
            }
            rx = value;
            if(value && ready && !ranging)
            {
                // held high for 20 us: a reading
                var g = generation;
                PartTime.After(machine, 20e-6, () =>
                {
                    if(g == generation && rx && !ranging)
                    {
                        StartCycle(0);
                    }
                });
            }
        }

        public int Inches()
        {
            if(Distance <= 0 || Distance > MaxRange)
            {
                return 255;
            }
            return Math.Max(6, Math.Min(254, (int)Math.Round(Distance / 0.0254)));
        }

        private void StartCycle(double extra)
        {
            ranging = true;
            var g = generation;
            PartTime.After(machine, extra, () =>
            {
                if(g != generation)
                {
                    return;
                }
                var inches = Inches();
                pwWave.Play(new[] { (inches * 147e-6, true), (1e-6, false) });
                PartTime.After(machine, Cycle - SerialWindow, () =>
                {
                    if(g != generation)
                    {
                        return;
                    }
                    LastInches = inches;
                    Readings++;
                    adc?.SetVoltage(channel, inches * Vcc / 512);
                    SendSerial($"R{Math.Min(inches, 255):000}\r");
                });
                PartTime.After(machine, Cycle, () =>
                {
                    if(g != generation)
                    {
                        return;
                    }
                    if(rx)
                    {
                        StartCycle(0);
                    }
                    else
                    {
                        ranging = false;
                    }
                });
            });
        }

        private void SendSerial(string text)
        {
            const double bit = 1.0 / 9600;
            var s = new List<(double, bool)>();
            foreach(var c in text)
            {
                s.Add((bit, true));                          // start bit (inverted)
                for(var i = 0; i < 8; i++)
                {
                    s.Add((bit, ((c >> i) & 1) == 0));       // data bits, inverted
                }
                s.Add((bit, false));                         // stop bit (inverted)
            }
            txWave.Play(s);
        }

        private const double Cycle = 0.049;
        private const double SerialWindow = 0.0047;

        private readonly IMachine machine;
        private readonly IAnalogInputs adc;
        private readonly int channel;
        private readonly PinWaveform pwWave, txWave;
        private bool rx = true, ranging, ready;
        private int generation;
    }
}
