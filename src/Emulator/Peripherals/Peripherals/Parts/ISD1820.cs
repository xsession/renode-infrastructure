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
    /// Single-message voice record/playback chip as on the "ISD1820 voice recorder module". The ISD1820 sold on these
    /// modules is a clone of Nuvoton's ISD1800 series; the behaviour here is the ISD1800 data sheet's (rev. 1.0, Jan 15,
    /// 2016). GPIO inputs: 0 = REC, 1 = PLAYE, 2 = PLAYL, 3 = FT (all active high; the module's buttons and internal
    /// pull-downs keep them low when unwired). Output <see cref="RecLed"/> (RECLED, active low).
    /// <list type="bullet">
    /// <item>REC high: records while it stays high (up to the memory length), ends at REC low with an end-of-message
    /// (EOM) marker; REC takes precedence: going high during playback stops it and starts recording.</item>
    /// <item>PLAYE rising edge: plays until the EOM or the end of memory; PLAYE low does not stop it. PLAYL rising edge:
    /// plays until PLAYL goes low, the EOM or the end of memory.</item>
    /// <item>RECLED is low during a record cycle and pulses low "momentarily" when playback reaches the EOM or end of
    /// memory (the pulse width is not given: 20 ms here).</item>
    /// <item>Duration (table "Duration", I1810): 8 / 10 / 12 / 16 s at ROSC 80 / 100 / 120 / 160 kΩ (sample rates 8,
    /// 6.4, 5.3, 4 kHz); <c>duration</c> s (the ISD1820 modules' "20 s" rating is the clone vendors', not from this
    /// data sheet).</item>
    /// <item>FT high (with REC, PLAYE, PLAYL low): the microphone feeds the speaker (<see cref="FeedThrough"/>).</item>
    /// </list>
    /// The audio itself is not stored: <see cref="MessageLength"/> (s) is what was recorded, <see cref="Playing"/>,
    /// <see cref="Recording"/>, <see cref="PlayedSeconds"/> of the current/last playback, <see cref="Events"/>.
    /// The message is in flash: it survives a Renode reset (non-volatile), <c>message</c> sets one at start.
    /// </summary>
    public class ISD1820 : IGPIOReceiver
    {
        public ISD1820(IMachine machine, double duration = 10, double message = 0)
        {
            this.machine = machine;
            Duration = duration;
            MessageLength = Math.Min(message, duration);
            RecLed = new GPIO();
            Reset();
        }

        public GPIO RecLed { get; }
        public double Duration { get; }
        public double MessageLength { get; private set; }
        public bool Recording { get; private set; }
        public bool FeedThrough => ft && !rec && !playe && !playl;
        public string Events => string.Join(",", events);
        public int Plays { get; private set; }

        public bool Playing
        {
            get
            {
                Sync();
                return playing;
            }
        }

        public double PlayedSeconds
        {
            get
            {
                Sync();
                return playing ? PartTime.Now(machine) - playStart : lastPlayed;
            }
        }

        public void Reset()
        {
            rec = playe = playl = ft = false;
            Recording = playing = false;
            generation++;
            events.Clear();
            Plays = 0;
            lastPlayed = 0;
            RecLed.Set(true);
        }

        public void OnGPIO(int number, bool value)
        {
            Sync();
            var now = PartTime.Now(machine);
            switch(number)
            {
            case 0:
                if(value && !rec)
                {
                    StopPlay(now, "STOP");
                    Recording = true;
                    recStart = now;
                    RecLed.Set(false);
                    Log("REC");
                    var g = ++generation;
                    PartTime.After(machine, Duration, () =>
                    {
                        if(g == generation && Recording)
                        {
                            EndRecording(recStart + Duration);
                        }
                    });
                }
                else if(!value && rec && Recording)
                {
                    EndRecording(now);
                }
                rec = value;
                break;
            case 1:
                if(value && !playe && !rec)
                {
                    StartPlay(now, false);
                }
                playe = value;
                break;
            case 2:
                if(value && !playl && !rec)
                {
                    StartPlay(now, true);
                }
                else if(!value && playl && playing && levelPlay)
                {
                    StopPlay(now, "STOP");
                }
                playl = value;
                break;
            case 3:
                ft = value;
                break;
            }
        }

        private void EndRecording(double at)
        {
            Recording = false;
            MessageLength = Math.Min(Duration, at - recStart);
            RecLed.Set(true);
            Log("EOM-WRITTEN");
            generation++;
        }

        private void StartPlay(double now, bool level)
        {
            if(playing)
            {
                return;
            }
            playing = true;
            levelPlay = level;
            playStart = now;
            Plays++;
            Log(level ? "PLAYL" : "PLAYE");
            var g = ++generation;
            var length = MessageLength > 0 ? MessageLength : Duration;
            PartTime.After(machine, length, () =>
            {
                if(g != generation || !playing)
                {
                    return;
                }
                lastPlayed = length;
                playing = false;
                Log("EOM");
                RecLed.Set(false);
                PartTime.After(machine, EomPulse, () => RecLed.Set(!Recording ? true : false));
            });
        }

        private void StopPlay(double now, string why)
        {
            if(!playing)
            {
                return;
            }
            lastPlayed = now - playStart;
            playing = false;
            generation++;
            Log(why);
        }

        private void Sync()
        {
        }

        private void Log(string e)
        {
            if(events.Count < 100)
            {
                events.Add(e);
            }
        }

        private const double EomPulse = 0.02;

        private readonly IMachine machine;
        private readonly List<string> events = new List<string>();
        private bool rec, playe, playl, ft, playing, levelPlay;
        private double recStart, playStart, lastPlayed;
        private int generation;
    }
}
