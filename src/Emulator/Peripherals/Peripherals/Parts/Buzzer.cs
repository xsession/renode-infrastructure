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
    /// Buzzer on a digital pin (input 0: the MCU pin's push-pull output). Passive buzzer or speaker
    /// (<c>active: false</c>): it sounds while the pin toggles; <see cref="Frequency"/> is the tone measured from
    /// the last full periods (as Arduino's tone() makes it). Active buzzer: it sounds while the pin is high.
    /// <see cref="Notes"/> lists the tones played (frequency in Hz and duration in ms).
    /// </summary>
    public class Buzzer : IGPIOReceiver
    {
        public Buzzer(IMachine machine, bool active = false)
        {
            this.machine = machine;
            Active = active;
            Reset();
        }

        public bool Active { get; }

        public double Frequency
        {
            get
            {
                var now = PartTime.Now(machine);
                return !Active && lastRise >= 0 && now - lastRise < 3 * period && period > 0 ? 1 / period : 0;
            }
        }

        public bool Sounding => Active ? level : Frequency > 0;

        /// <summary>The notes played so far (a note still sounding is included).</summary>
        public string Notes
        {
            get
            {
                var all = new List<string>(notes);
                if(runPeriods >= 3)
                {
                    all.Add(string.Format(System.Globalization.CultureInfo.InvariantCulture, "{0:F0}Hz/{1:F0}ms", runFrequency, (runEnd - runStart) * 1e3));
                }
                return string.Join(" ", all);
            }
        }

        public void ClearNotes()
        {
            notes.Clear();
        }

        public void Reset()
        {
            lastRise = -1;
            period = 0;
            level = false;
            runFrequency = 0;
            runStart = -1;
            runEnd = -1;
            runPeriods = 0;
            notes.Clear();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0 || value == level)
            {
                return;
            }
            level = value;
            var now = PartTime.Now(machine);
            if(!value)
            {
                return;
            }
            if(lastRise >= 0)
            {
                var p = now - lastRise;
                if(p > 1.0 / 30)
                {
                    CloseRun();     // a gap: silence between notes
                }
                else
                {
                    period = p;
                    var f = 1 / p;
                    if(runPeriods > 0 && Math.Abs(f - runFrequency) <= runFrequency * 0.02)
                    {
                        runFrequency = (runFrequency * runPeriods + f) / (runPeriods + 1);
                        runPeriods++;
                        runEnd = now;
                    }
                    else
                    {
                        CloseRun();
                        runFrequency = f;
                        runPeriods = 1;
                        runStart = lastRise;
                        runEnd = now;
                    }
                }
            }
            lastRise = now;
        }

        // a note is a run of at least three periods of the same frequency
        private void CloseRun()
        {
            if(runPeriods >= 3)
            {
                notes.Add(string.Format(System.Globalization.CultureInfo.InvariantCulture, "{0:F0}Hz/{1:F0}ms", runFrequency, (runEnd - runStart) * 1e3));
            }
            runPeriods = 0;
            runFrequency = 0;
        }

        private readonly IMachine machine;
        private readonly List<string> notes = new List<string>();
        private double lastRise, period, runFrequency, runStart, runEnd;
        private int runPeriods;
        private bool level;
    }
}
