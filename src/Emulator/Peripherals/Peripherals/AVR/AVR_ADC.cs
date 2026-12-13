//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Globalization;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;

namespace Antmicro.Renode.Peripherals.AVR
{
    /// <summary>
    /// Classic megaAVR 10-bit ADC: ADCL (+0), ADCH (+1), ADCSRA (+2), ADCSRB (+3), ADMUX (+4), DIDR2 (+5, ATmega2560),
    /// DIDR0 (+6), DIDR1 (+7). A conversion takes 13 ADC clocks (25 for the first after ADEN) at F_CPU / prescaler, then
    /// ADIF is set and ADSC clears; free-running mode (ADATE with ADTS = 0) restarts it. Inputs are voltages
    /// set with <see cref="SetVoltage"/> (channels 0-15, MUX5 in ADCSRB, bit <paramref name="mux5Bit"/> (3 on the ATmega2560, 5 on the
    /// ATmega32U4), selects 8-15); the
    /// internal channels read the temperature sensor (channel 8 on the ATmega328P, <see cref="Temperature"/>),
    /// the 1.1 V bandgap (MUX = 0b1110 / 0b11110) and GND (0b1111 / 0b11111). References: AREF
    /// (<see cref="ExternalReference"/>), AVCC (<see cref="Supply"/>), internal 1.1 V and 2.56 V.
    /// Parts with another ADMUX layout (tinyAVR) give <paramref name="inputs"/> ("0-3 12:bandgap 13:gnd 15:temp 14:supply": the
    /// channel numbers that are pins, then the internal ones) and <paramref name="references"/> (one entry per reference
    /// selection: "vcc aref 1.1 -"). The channel number is then register +8 and the reference number +9; ADMUX keeps
    /// only ADLAR (bit 5), and the platform maps the part's register bits there.
    /// GPIO output: conversion complete (ADIF &amp;&amp; ADIE); ADIF clears when the CPU enters the ADC vector.
    /// </summary>
    public class AVR_ADC : IBytePeripheral, IKnownSize, IAVRInterruptAcknowledge, Parts.IAnalogInputs
    {
        public AVR_ADC(IMachine machine, long frequency = 16000000, int vector = -1, int channels = 8, bool temperatureChannel8 = true, bool mux5 = false, int mux5Bit = 3,
                       string inputs = null, string references = null)
        {
            this.vector = vector;
            this.channels = channels;
            this.temperatureChannel8 = temperatureChannel8;
            this.mux5 = mux5;
            this.mux5Bit = mux5Bit;
            voltages = new double[string.IsNullOrEmpty(inputs) ? 16 : 64];
            if(!string.IsNullOrEmpty(inputs))
            {
                internalInputs = new Dictionary<int, string>();
                foreach(var item in inputs.Split(new[] { ' ', ',' }, StringSplitOptions.RemoveEmptyEntries))
                {
                    var colon = item.IndexOf(':');
                    if(colon >= 0)
                    {
                        internalInputs[int.Parse(item.Substring(0, colon))] = item.Substring(colon + 1);
                    }
                    else
                    {
                        this.channels = int.Parse(item.Substring(item.IndexOf('-') + 1)) + 1;
                    }
                }
            }
            this.references = (references ?? "").Split(new[] { ' ', ',' }, StringSplitOptions.RemoveEmptyEntries);
            clock = new AVR_CycleClock(machine, this, frequency, "adc");
            IRQ = new GPIO();
            Reset();
        }

        public long Size => internalInputs != null ? 10 : 8;

        public GPIO IRQ { get; }

        /// <summary>AVCC in volts.</summary>
        public double Supply { get; set; } = 5.0;

        /// <summary>The voltage on the AREF pin.</summary>
        public double ExternalReference { get; set; } = 5.0;

        /// <summary>Die temperature in °C for the internal sensor.</summary>
        public double Temperature { get; set; } = 25.0;

        public void SetVoltage(int channel, double volts)
        {
            if(channel >= 0 && channel < voltages.Length)
            {
                voltages[channel] = volts;
            }
        }

        public double GetVoltage(int channel)
        {
            return channel >= 0 && channel < voltages.Length ? voltages[channel] : 0;
        }

        public void Reset()
        {
            clock.Reset();
            adcl = adch = adcsra = adcsrb = admux = muxIndex = refIndex = didr0 = didr1 = didr2 = 0;
            first = true;
            locked = false;
            IRQ.Unset();
        }

        public byte ReadByte(long offset)
        {
            switch(offset)
            {
            case 0:
                locked = true;
                latchedHigh = adch;
                return adcl;
            case 1:
            {
                var v = locked ? latchedHigh : adch;
                locked = false;
                return v;
            }
            case 2: return adcsra;
            case 3: return adcsrb;
            case 4: return admux;
            case 5: return didr2;
            case 6: return didr0;
            case 7: return didr1;
            case 8: return muxIndex;
            case 9: return refIndex;
            default: return 0;
            }
        }

        public void WriteByte(long offset, byte value)
        {
            switch(offset)
            {
            case 2:
            {
                var start = (value & 0x40) != 0 && (adcsra & 0x40) == 0;
                if((value & 0x10) != 0)
                {
                    adcsra &= unchecked((byte)~0x10);   // ADIF: write 1 to clear
                }
                if((value & ~adcsra & 0x80) != 0)
                {
                    enabledAt = clock.Now;                      // the prescaler runs from here
                }
                adcsra = (byte)((adcsra & 0x50) | (value & 0xAF));
                if((value & 0x80) == 0)
                {
                    adcsra &= 0x3F;     // ADEN clear stops a conversion
                    clock.Cancel();
                    first = true;
                }
                else if(start || (value & 0x40) != 0)
                {
                    adcsra |= 0x40;
                    if(!clock.Pending)
                    {
                        StartConversion();
                    }
                }
                break;
            }
            case 3: adcsrb = (byte)(internalInputs != null ? value : value & (0x47 | (mux5 ? 1 << mux5Bit | 0x80 : 0))); break;
            case 4: admux = (byte)(internalInputs != null || mux5 ? value : value & 0xEF); break;
            case 5: didr2 = value; break;
            case 6: didr0 = (byte)(internalInputs != null || mux5 ? value : value & 0x3F); break;
            case 7: didr1 = (byte)(value & 3); break;
            case 8: muxIndex = value; break;
            case 9: refIndex = value; break;
            default: break;
            }
            Update();
        }

        public void InterruptAcknowledged(int v)
        {
            if(vector >= 0 && v == vector)
            {
                adcsra &= unchecked((byte)~0x10);
                Update();
            }
        }

        private ulong Prescale => new ulong[] { 2, 2, 4, 8, 16, 32, 64, 128 }[adcsra & 7];

        private void StartConversion()
        {
            var clocks = first ? 25UL : 13UL;
            first = false;
            // it begins with the next rising edge of the ADC clock, which starts half a period after ADEN
            var now = clock.Now;
            var p = Prescale;
            var edge = enabledAt + p / 2;
            edge = now <= edge ? edge : edge + (now - edge + p - 1) / p * p;
            clock.ScheduleAt(edge + clocks * p + (clocks == 25 ? 3UL : 2UL), OnConversionDone);    // the clocks until ADSC reads 0, measured
        }

        private double Reference
        {
            get
            {
                if(references.Length > 0)
                {
                    var name = refIndex < references.Length ? references[refIndex] : "-";
                    switch(name)
                    {
                    case "vcc": return Supply;
                    case "aref": return ExternalReference;
                    case "-": return Supply;    // reserved
                    default: return double.Parse(name, CultureInfo.InvariantCulture);
                    }
                }
                switch(admux >> 6)
                {
                case 0: return ExternalReference;
                case 1: return Supply;
                case 2: return mux5 ? 1.1 : Supply;     // reserved on the 328P
                default: return mux5 ? 2.56 : 1.1;
                }
            }
        }

        private double InputVoltage()
        {
            if(internalInputs != null)
            {
                if(internalInputs.TryGetValue(muxIndex, out var source))
                {
                    switch(source)
                    {
                    case "bandgap": return 1.1;
                    case "temp": return 0.3 + (Temperature - 25.0) * 0.001;     // about 1 mV (one LSB at 1.1 V) per degree
                    case "supply": return Supply;
                    case "supply/4": return Supply / 4;
                    default: return 0;  // gnd
                    }
                }
                if(muxIndex < channels)
                {
                    return voltages[muxIndex];
                }
                this.Log(LogLevel.Debug, "differential channel 0x{0:X2} reads 0", muxIndex);
                return 0;
            }
            var mux = admux & 0x1F;
            if(mux5 && (adcsrb & (1 << mux5Bit)) != 0)
            {
                mux |= 0x20;
            }
            if(!mux5)
            {
                mux &= 0x0F;
                if(mux == 8 && temperatureChannel8)
                {
                    return 0.314 + (Temperature - 25.0) * 0.001;
                }
                if(mux == 14)
                {
                    return 1.1;
                }
                if(mux == 15)
                {
                    return 0;
                }
                return mux < channels ? voltages[mux] : 0;
            }
            // ATmega2560: single-ended channels 0-7 (MUX5 = 0) and 8-15 (MUX5 = 1); 0x1E bandgap, 0x1F GND
            if((mux & 0x1F) == 0x1E)
            {
                return 1.1;
            }
            if((mux & 0x1F) == 0x1F)
            {
                return 0;
            }
            if((mux & 0x18) == 0)
            {
                var ch = (mux & 7) | ((mux & 0x20) != 0 ? 8 : 0);
                return ch < channels ? voltages[ch] : 0;
            }
            this.Log(LogLevel.Debug, "differential channel 0x{0:X2} reads 0", mux);
            return 0;
        }

        private void OnConversionDone()
        {
            if((adcsra & 0x80) == 0)
            {
                return;
            }
            var vref = Reference;
            var code = vref <= 0 ? 0 : (int)Math.Floor(InputVoltage() / vref * 1024.0);
            code = Math.Max(0, Math.Min(1023, code));
            if((admux & 0x20) != 0)
            {
                adch = (byte)(code >> 2);
                adcl = (byte)((code & 3) << 6);
            }
            else
            {
                adch = (byte)(code >> 8);
                adcl = (byte)code;
            }
            adcsra |= 0x10;     // ADIF
            if((adcsra & 0x20) != 0 && (adcsrb & 7) == 0)
            {
                StartConversion();  // free running
            }
            else
            {
                adcsra &= unchecked((byte)~0x40);   // ADSC
            }
            Update();
        }

        private void Update()
        {
            IRQ.Set((adcsra & 0x18) == 0x18);
        }

        private readonly int vector, channels, mux5Bit;
        private readonly bool temperatureChannel8, mux5;
        private readonly double[] voltages;
        private readonly Dictionary<int, string> internalInputs;
        private readonly string[] references;
        private readonly AVR_CycleClock clock;
        private byte muxIndex, refIndex;
        private byte adcl, adch, adcsra, adcsrb, admux, didr0, didr1, didr2, latchedHigh;
        private bool first, locked;
        private ulong enabledAt;
    }
}
