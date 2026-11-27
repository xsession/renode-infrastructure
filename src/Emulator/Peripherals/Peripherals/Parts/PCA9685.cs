//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// PCA9685 16-channel 12-bit PWM driver (I2C, default address 0x40; the Adafruit 16-channel servo board).
    /// Registers: MODE1 (RESTART, EXTCLK, AI auto-increment, SLEEP, ALLCALL), MODE2 (INVRT, OUTDRV), LEDn_ON/OFF
    /// (12-bit counts, bit 4 of the high bytes = full on/off), ALL_LED at FA-FD, PRE_SCALE (FE, writable only
    /// while sleeping; f = 25 MHz / (4096·(PRE_SCALE+1))). After a reset the chip sleeps (MODE1 = 0x11);
    /// clearing SLEEP starts the oscillator 500 µs later. While running, GPIO outputs 0-15 carry the PWM
    /// waveforms (connect a Servo, LED, motor driver input); <see cref="PulseWidth"/> and <see cref="Duty"/>
    /// give each channel's output.
    /// </summary>
    public class PCA9685 : II2CPeripheral, INumberedGPIOOutput
    {
        public PCA9685(IMachine machine, double oscillator = 25e6)
        {
            this.machine = machine;
            Oscillator = oscillator;
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 16; i++)
            {
                c[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public double Oscillator { get; set; }

        public double Frequency => Oscillator / (4096.0 * (regs[0xFE] + 1));

        public bool Running => (regs[0] & 0x10) == 0 && oscillatorOn;

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[0] = 0x11;
            regs[1] = 0x04;
            regs[0xFE] = 0x1E;
            for(var ch = 0; ch < 16; ch++)
            {
                regs[0x06 + 4 * ch + 3] = 0x10;     // full off
            }
            pointer = 0;
            oscillatorOn = false;
            generation++;
            UpdateOutputs(true);
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            pointer = data[0];
            for(var i = 1; i < data.Length; i++)
            {
                WriteRegister(pointer, data[i]);
                if((regs[0] & 0x20) != 0)
                {
                    pointer = NextPointer(pointer);
                }
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = regs[pointer];
                if((regs[0] & 0x20) != 0)
                {
                    pointer = NextPointer(pointer);
                }
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        /// <summary>The ON and OFF counts of a channel, and whether it is fully on or off.</summary>
        public string Channel(int ch)
        {
            var (on, off, fullOn, fullOff) = Counts(ch);
            return string.Format("on={0} off={1}{2}{3}", on, off, fullOn ? " full-on" : "", fullOff ? " full-off" : "");
        }

        /// <summary>High time per period of channel ch in microseconds.</summary>
        public double PulseWidth(int ch)
        {
            return Duty(ch) / Frequency * 1e6;
        }

        public double Duty(int ch)
        {
            if(!Running)
            {
                return 0;
            }
            var (on, off, fullOn, fullOff) = Counts(ch);
            double d;
            if(fullOff)
            {
                d = 0;
            }
            else if(fullOn)
            {
                d = 1;
            }
            else
            {
                d = ((off - on + 4096) % 4096) / 4096.0;
            }
            return (regs[1] & 0x10) != 0 ? 1 - d : d;
        }

        private (int, int, bool, bool) Counts(int ch)
        {
            var b = 0x06 + 4 * ch;
            var on = regs[b] | ((regs[b + 1] & 0x0F) << 8);
            var off = regs[b + 2] | ((regs[b + 3] & 0x0F) << 8);
            var fullOn = (regs[b + 1] & 0x10) != 0;
            var fullOff = (regs[b + 3] & 0x10) != 0;
            return (on, off, fullOn && !fullOff, fullOff);
        }

        private static byte NextPointer(byte p)
        {
            if(p >= 0xFA && p < 0xFD)
            {
                return (byte)(p + 1);
            }
            if(p == 0x45 || p == 0xFD)
            {
                return 0;
            }
            return (byte)(p + 1);
        }

        private void WriteRegister(byte reg, byte value)
        {
            switch(reg)
            {
            case 0x00:
            {
                var wasSleeping = (regs[0] & 0x10) != 0;
                // RESTART: writing 1 clears it, writing 0 leaves it
                var restartBit = (value & 0x80) != 0 ? 0 : regs[0] & 0x80;
                regs[0] = (byte)((value & 0x7F) | restartBit);
                if((value & 0x10) != 0)
                {
                    oscillatorOn = false;
                    if(!wasSleeping)
                    {
                        regs[0] |= 0x80;    // outputs were on: RESTART becomes set
                    }
                }
                else if(wasSleeping)
                {
                    var g = ++generation;
                    PartTime.After(machine, 500e-6, () =>
                    {
                        if(g == generation)
                        {
                            oscillatorOn = true;
                            StartPwm();
                        }
                    });
                }
                break;
            }
            case 0xFE:
                if((regs[0] & 0x10) != 0)
                {
                    regs[0xFE] = Math.Max((byte)3, value);
                }
                break;
            case 0xFA: case 0xFB: case 0xFC: case 0xFD:
                for(var ch = 0; ch < 16; ch++)
                {
                    regs[0x06 + 4 * ch + (reg - 0xFA)] = value;
                }
                break;
            default:
                if(reg < 0xFA && reg >= 0x06 && reg <= 0x45)
                {
                    regs[reg] = value;
                }
                else if(reg <= 0x05)
                {
                    regs[reg] = value;
                }
                break;
            }
            UpdateOutputs(false);
        }

        // one PWM period: each channel rises at its ON count and falls at its OFF count
        private void StartPwm()
        {
            var g = generation;
            Action period = null;
            period = () =>
            {
                if(g != generation || !Running)
                {
                    UpdateOutputs(true);
                    return;
                }
                var t = 1.0 / Frequency;
                for(var ch = 0; ch < 16; ch++)
                {
                    var (on, off, fullOn, fullOff) = Counts(ch);
                    var invert = (regs[1] & 0x10) != 0;
                    var gpio = Connections[ch];
                    if(fullOff || fullOn)
                    {
                        gpio.Set(fullOn != invert);
                        continue;
                    }
                    var c = ch;
                    var start = on / 4096.0 * t;
                    var stop = off / 4096.0 * t;
                    if(stop <= start)
                    {
                        stop += t;
                    }
                    ScheduleLevel(c, start, !invert, g);
                    ScheduleLevel(c, Math.Min(stop, t * 0.9999 + start), invert, g);
                }
                PartTime.After(machine, t, period);
            };
            period();
        }

        private void ScheduleLevel(int ch, double delay, bool level, int g)
        {
            if(delay <= 0)
            {
                Connections[ch].Set(level);
                return;
            }
            PartTime.After(machine, delay, () =>
            {
                if(g == generation)
                {
                    Connections[ch].Set(level);
                }
            });
        }

        private void UpdateOutputs(bool force)
        {
            if(Running && !force)
            {
                return;
            }
            if(!Running)
            {
                for(var ch = 0; ch < 16; ch++)
                {
                    Connections[ch].Set(false);
                }
            }
        }

        private readonly IMachine machine;
        private readonly byte[] regs = new byte[256];
        private byte pointer;
        private bool oscillatorOn;
        private int generation;
    }
}
