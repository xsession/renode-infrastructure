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
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Nordic
{
    /// <summary>
    /// nRF52840 SAADC: 8 channels, single-ended or differential, gain 1/6 to 4, internal 0.6 V or VDD/4
    /// reference, 8/10/12/14-bit resolution, oversampling (averaged), EasyDMA result buffer, limit events and
    /// the internal sample timer (SAMPLERATE.MODE = Timers, 16 MHz / CC).
    /// Inputs: <see cref="SetInputVoltage"/> for AIN0-7, <see cref="Vdd"/> for the VDD input and the VDD/4
    /// reference, <see cref="Vddh"/> for VDDHDIV5.
    /// RESULT = (V(P) - V(N)) * GAIN / REFERENCE * 2^(RESOLUTION - m), m = 1 in differential mode, clipped to the
    /// range of the resolution. Each SAMPLE converts all enabled channels in order, taking tACQ + 2 µs each, and
    /// stores one 16-bit word per channel; DONE follows each conversion, RESULTDONE each stored result, END the
    /// full buffer. With OVERSAMPLE a result is stored after 2^OVERSAMPLE conversions (one per SAMPLE, or all at
    /// once with CONFIG.BURST), as on the chip. CALIBRATEOFFSET takes 1 ms and removes <see cref="OffsetErrorLsb"/>.
    /// </summary>
    public class NRF52840_SAADC : NRF52_Base, IGPIOReceiver
    {
        public NRF52840_SAADC(IMachine machine) : base(machine)
        {
            Reset();
        }

        /// <summary>A digital output wired to AIN <paramref name="number"/> (0-7): high is VDD, low is 0 V.</summary>
        public void OnGPIO(int number, bool value)
        {
            if(number >= 0 && number < 8)
            {
                inputs[number] = value ? Vdd : 0.0;
            }
        }

        public void SetInputVoltage(int ain, double volts)
        {
            if(ain < 0 || ain > 7)
            {
                throw new ArgumentOutOfRangeException(nameof(ain));
            }
            inputs[ain] = volts;
        }

        public double GetInputVoltage(int ain) => inputs[ain];

        public double Vdd { get; set; } = 3.0;

        public double Vddh { get; set; } = 5.0;

        /// <summary>Offset error before CALIBRATEOFFSET, in LSB at 12 bits.</summary>
        public int OffsetErrorLsb { get; set; } = 0;

        public override void Reset()
        {
            started = false;
            busy = false;
            stored = 0;
            calibrated = false;
            samplerToken++;
            pendingOversample = 0;
            Array.Clear(accum, 0, accum.Length);
            base.Reset();
        }

        protected override void ResetValues()
        {
            for(var n = 0; n < 8; n++)
            {
                W(0x518 + 0x10 * n, 0x00020000);   // CONFIG: TACQ = 10 µs
                W(0x51C + 0x10 * n, 0x7FFF8000);   // LIMIT: high 32767, low -32768
            }
            W(0x5F0, 1);
        }

        protected override bool TryRead(long offset, out uint value)
        {
            switch(offset)
            {
            case 0x400:
                value = busy ? 1u : 0u;
                return true;
            case 0x634:
                value = stored;
                return true;
            }
            value = 0;
            return false;
        }

        protected override void OnTask(long offset)
        {
            if((R(Enable) & 1) == 0)
            {
                return;
            }
            switch(offset)
            {
            case 0x0: // START
                started = true;
                stored = 0;
                bufferPtr = R(0x62C);
                bufferMax = R(0x630) & 0x7FFF;
                RaiseEvent(0x100);
                StartInternalTimer();
                break;
            case 0x4: // SAMPLE
                if(started)
                {
                    Sample();
                }
                break;
            case 0x8: // STOP
                // a STOP while started ends the buffer: END (with the RESULT.AMOUNT so far), then STOPPED
                var wasStarted = started;
                started = false;
                busy = false;
                samplerToken++;
                if(wasStarted)
                {
                    RaiseEvent(0x104);
                }
                RaiseEvent(0x114);
                break;
            case 0xC: // CALIBRATEOFFSET
                busy = true;
                machine.ScheduleAction(TimeInterval.FromMicroseconds(1000), _ =>
                {
                    busy = false;
                    calibrated = true;
                    RaiseEvent(0x110);
                });
                break;
            }
        }

        protected override void OnWrite(long offset, uint oldValue, uint value)
        {
            if(offset == 0x5F8 && started)
            {
                StartInternalTimer();
            }
        }

        private void StartInternalTimer()
        {
            samplerToken++;
            var rate = R(0x5F8);
            if((rate & 0x1000) == 0)
            {
                return;
            }
            var cc = rate & 0x7FF;
            if(cc < 80)
            {
                this.Log(LogLevel.Warning, "SAMPLERATE.CC {0} below 80", cc);
                return;
            }
            var token = samplerToken;
            var period = TimeInterval.FromMicroseconds(1) * ((double)cc / 16.0);
            Action<TimeInterval> tick = null;
            tick = _ =>
            {
                if(token != samplerToken || !started)
                {
                    return;
                }
                Sample();
                machine.ScheduleAction(period, tick);
            };
            machine.ScheduleAction(period, tick);
        }

        private void Sample()
        {
            if(busy)
            {
                return;
            }
            var oversample = (int)(R(0x5F4) & 0xF);
            var channels = new List<int>();
            var time = 0.0;
            for(var n = 0; n < 8; n++)
            {
                if((R(0x510 + 0x10 * n) & 0x1F) == 0)
                {
                    continue;
                }
                channels.Add(n);
                time += TacqMicroseconds(R(0x518 + 0x10 * n)) + 2.0;
            }
            if(channels.Count == 0)
            {
                return;
            }
            var samplesPerResult = oversample == 0 ? 1 : 1 << oversample;
            var burst = samplesPerResult > 1 && (R(0x518 + 0x10 * channels[0]) & (1u << 24)) != 0;
            if(burst)
            {
                time *= samplesPerResult;
            }
            busy = true;
            machine.ScheduleAction(TimeInterval.FromMicroseconds(1) * time, _ =>
            {
                busy = false;
                if(!started)
                {
                    return;
                }
                foreach(var n in channels)
                {
                    var value = Convert(n);
                    RaiseEvent(0x108); // DONE
                    if(samplesPerResult > 1 && !burst)
                    {
                        accum[n] += value;
                        if(++pendingOversample < samplesPerResult)
                        {
                            continue;
                        }
                        value = (int)Math.Round(accum[n] / (double)samplesPerResult);
                        accum[n] = 0;
                        pendingOversample = 0;
                    }
                    Store(n, value);
                }
            });
        }

        private void Store(int channel, int value)
        {
            if(stored >= bufferMax)
            {
                return;
            }
            sysbus.WriteWord(bufferPtr + 2 * stored, (ushort)(short)value);
            stored++;
            RaiseEvent(0x10C); // RESULTDONE
            CheckLimits(channel, value);
            if(stored >= bufferMax)
            {
                RaiseEvent(0x104); // END
                started = false;
                samplerToken++;
            }
        }

        private void CheckLimits(int channel, int value)
        {
            var limit = R(0x51C + 0x10 * channel);
            var low = (short)(limit & 0xFFFF);
            var high = (short)(limit >> 16);
            if(value > high)
            {
                RaiseEvent(0x118 + 8 * channel);
            }
            if(value < low)
            {
                RaiseEvent(0x11C + 8 * channel);
            }
        }

        private int Convert(int n)
        {
            var config = R(0x518 + 0x10 * n);
            var vp = InputVoltage(R(0x510 + 0x10 * n));
            var differential = (config & (1u << 20)) != 0;
            var vn = differential ? InputVoltage(R(0x514 + 0x10 * n)) : 0.0;
            double[] gains = { 1.0 / 6, 1.0 / 5, 1.0 / 4, 1.0 / 3, 1.0 / 2, 1, 2, 4 };
            var gain = gains[(config >> 8) & 7];
            var reference = (config & (1u << 12)) != 0 ? Vdd / 4 : 0.6;
            int[] resolutions = { 8, 10, 12, 14 };
            var bits = resolutions[R(0x5F0) & 3];
            var m = differential ? 1 : 0;
            var raw = (vp - vn) * gain / reference * Math.Pow(2, bits - m);
            if(!calibrated && OffsetErrorLsb != 0)
            {
                raw += OffsetErrorLsb * Math.Pow(2, bits - 12);
            }
            var max = (1 << (bits - m)) - 1;
            var min = -(1 << (bits - (differential ? 1 : 1)));
            var result = (int)Math.Floor(raw);
            return Math.Max(min, Math.Min(max, result));
        }

        private double InputVoltage(uint psel)
        {
            psel &= 0x1F;
            if(psel >= 1 && psel <= 8)
            {
                return inputs[psel - 1];
            }
            if(psel == 9)
            {
                return Vdd;
            }
            if(psel == 0xD)
            {
                return Vddh / 5;
            }
            return 0;
        }

        private static double TacqMicroseconds(uint config)
        {
            double[] t = { 3, 5, 10, 15, 20, 40, 40, 40 };
            return t[(config >> 16) & 7];
        }

        private bool started;
        private bool busy;
        private bool calibrated;
        private uint stored;
        private ulong bufferPtr;
        private uint bufferMax;
        private int samplerToken;
        private int pendingOversample;

        private readonly double[] inputs = new double[8];
        private readonly long[] accum = new long[8];
    }
}
