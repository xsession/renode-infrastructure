//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Sensor;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;
using Antmicro.Renode.Utilities.RESD;

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>Which ADC inputs are configured analog (ports read those pins as 0).</summary>
    public interface IdsPIC_AnalogConfig
    {
        /// <summary>Bit n set: ANn is analog.</summary>
        uint AnalogInputs { get; }
    }

    /// <summary>
    /// dsPIC33F ADC1 at 0x0300: ADC1BUF0, AD1CON1-4, AD1CHS123, AD1CHS0, AD1PCFGL, AD1CSSL.
    /// Inputs AN0-AN15 are IADC channels (microvolts; External Control "adc").
    ///
    /// AD12B: one 12-bit sample-and-hold (CH0), 14 TAD per conversion; otherwise 10-bit with CHPS
    /// selecting CH0, CH0-CH1 or CH0-CH3, sampled together (SIMSAM) or one after the other, 12 TAD each.
    /// CH0 input from AD1CHS0 (MUX A/B with ALTS, CH0NA/NB = AN1 or VREF-), CSCNA scans AD1CSSL;
    /// CH1-CH3 from AD1CHS123 (CH123SA: AN0-AN2 or AN3-AN5). TAD = Tcy (ADCS + 1) or <c>rcTad</c>
    /// (ADRC). Triggers by SSRC: 000 manual (clear SAMP), 001 INT0 (GPIO input 0), 010 Timer3,
    /// 011 motor-control PWM special event (<see cref="SpecialEventTrigger"/>), 100 Timer5, 111 auto
    /// (SAMC TAD); ASAM restarts sampling. Each conversion writes ADC1BUF0 and raises IRQ (the DMA
    /// request); with ADDMABM = 0 (scatter/gather) the DMA offset is channel x 2^DMABL + sample index,
    /// the sample index advancing every SMPI + 1 conversions. FORM: integer, signed, fractional,
    /// signed fractional. AD1PCFGL selects digital (1) / analog (0) pins.
    /// </summary>
    public class dsPIC33F_ADC1 : dsPIC30_Sfr, IADC, IGPIOReceiver, IdsPIC_DmaIndirect, IdsPIC_AnalogConfig
    {
        public dsPIC33F_ADC1(IMachine machine, IdsPIC_System system = null, ulong frequency = 40000000, double referenceVoltage = 3.3,
            dsPIC30_TimerPair timer23 = null, dsPIC30_TimerPair timer45 = null, double rcTad = 250e-9, int inputs = 16)
            : base(machine, 0x34)
        {
            this.system = system;
            this.frequency = frequency;
            this.rcTad = rcTad;
            channelCount = inputs;
            avdd = referenceVoltage;
            IRQ = new GPIO();
            ADCContainer = new SimpleContainerHelper<IRESDSampleSource<VoltageSample>>(machine, this);
            this.RegisterDefaultChildren(machine);
            step = new LimitTimer(machine.ClockSource, 1000000000, this, "adc1", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            step.LimitReached += OnStep;
            timer3 = timer23;
            timer5 = timer45;
            if(timer23 != null)
            {
                timer23.PeriodMatch += s => { if(s == 1 && Ssrc == 2) { Trigger(); } };
            }
            if(timer45 != null)
            {
                timer45.PeriodMatch += s => { if(s == 1 && Ssrc == 4) { Trigger(); } };
            }
            if(system != null)
            {
                system.PowerChanged += _ => { if(Halted) { step.Enabled = false; converting = false; } };
            }
            Reset();
        }

        public GPIO IRQ { get; }
        public int ADCChannelCount => channelCount;
        public SimpleContainerHelper<IRESDSampleSource<VoltageSample>> ADCContainer { get; }

        public uint AnalogInputs => (uint)(~pcfgl & 0xFFFF);

        public double ChannelVoltage(int channel) => this.GetVoltage(channel) / 1e6;

        /// <summary>Motor-control PWM special event (SSRC = 011).</summary>
        public void SpecialEventTrigger()
        {
            if(Ssrc == 3)
            {
                Trigger();
            }
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0 && value && Ssrc == 1)
            {
                Trigger();
            }
        }

        public int DmaIndirectOffset(int channel)
        {
            return lastOffset;
        }

        public override void Reset()
        {
            buf0 = 0;
            con1 = con2 = con3 = con4 = chs123 = chs0 = pcfgl = cssl = 0;
            sampling = converting = done = useB = false;
            conversions = 0;
            scan = 0;
            step.Enabled = false;
            timer3?.RequireEvents(1, this, false);
            timer5?.RequireEvents(1, this, false);
        }

        protected override ushort Read(long offset)
        {
            switch(offset)
            {
            case 0x00: return buf0;
            case 0x20: return (ushort)(con1 | (sampling ? 2 : 0) | (done ? 1 : 0));
            case 0x22: return con2;
            case 0x24: return con3;
            case 0x26: return chs123;
            case 0x28: return chs0;
            case 0x2C: return pcfgl;
            case 0x30: return cssl;
            case 0x32: return con4;
            default: return 0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0x20:
            {
                var v = Merge((ushort)(con1 | (sampling ? 2 : 0) | (done ? 1 : 0)), value, mask);
                con1 = (ushort)(v & 0xB7FC);
                done = (v & 1) != 0;
                var samp = (v & 2) != 0;
                timer3?.RequireEvents(1, this, On && Ssrc == 2);
                timer5?.RequireEvents(1, this, On && Ssrc == 4);
                if(!On)
                {
                    sampling = converting = false;
                    step.Enabled = false;
                    break;
                }
                if(samp && !sampling && !converting)
                {
                    StartSampling();
                }
                else if(!samp && sampling && Ssrc == 0)
                {
                    StartConversion();
                }
                if(Bit(con1, 2) && !sampling && !converting)
                {
                    StartSampling();
                }
                break;
            }
            case 0x22: con2 = (ushort)(Merge(con2, value, mask) & 0xE7BF); conversions = 0; scan = 0; break;
            case 0x24: con3 = (ushort)(Merge(con3, value, mask) & 0x9FFF); break;
            case 0x26: chs123 = (ushort)(Merge(chs123, value, mask) & 0x0707); break;
            case 0x28: chs0 = (ushort)(Merge(chs0, value, mask) & 0x9F9F); break;
            case 0x2C: pcfgl = Merge(pcfgl, value, mask); break;
            case 0x30: cssl = Merge(cssl, value, mask); break;
            case 0x32: con4 = (ushort)(Merge(con4, value, mask) & 0x0007); break;
            }
        }

        private bool On => Bit(con1, 15);
        private int Ssrc => (con1 >> 5) & 7;
        private bool Twelve => Bit(con1, 10);
        private ulong Fcy => system?.CpuFrequency ?? frequency;
        private double Tad => Bit(con3, 15) ? rcTad : ((con3 & 0xFF) + 1.0) / Fcy;
        private bool Halted
        {
            get
            {
                var s = system?.PowerState ?? dsPIC30_PowerState.Run;
                return (s == dsPIC30_PowerState.Sleep && !Bit(con3, 15)) || (s == dsPIC30_PowerState.Idle && Bit(con1, 13));
            }
        }

        private void StartSampling()
        {
            sampling = true;
            if(Ssrc == 7)
            {
                Arm(Math.Max(1, (con3 >> 8) & 0x1F) * Tad);
            }
        }

        private void Trigger()
        {
            if(On && sampling)
            {
                StartConversion();
            }
        }

        private void StartConversion()
        {
            sampling = false;
            converting = true;
            var channels = Twelve ? 1 : new[] { 1, 2, 4, 4 }[(con2 >> 8) & 3];
            Arm((Twelve ? 14 : 12) * Tad * channels);
        }

        private void Arm(double seconds)
        {
            step.Enabled = false;
            if(Halted)
            {
                return;
            }
            step.Limit = (ulong)Math.Max(1, Math.Round(seconds * 1e9));
            step.Value = 0;
            step.Enabled = true;
        }

        private void OnStep()
        {
            if(sampling)
            {
                StartConversion();
                return;
            }
            if(!converting)
            {
                return;
            }
            converting = false;
            var channels = Twelve ? 1 : new[] { 1, 2, 4, 4 }[(con2 >> 8) & 3];
            // CH0 first, then CH1-CH3 (the order the results come out)
            var ch0 = Ch0Input(out var ch0Negative);
            Convert(0, ch0, ch0Negative);
            if(channels > 1)
            {
                var a = Bit(chs123, useB ? 8 : 0) ? 3 : 0;
                for(var k = 1; k < channels; k++)
                {
                    Convert(k, a + k - 1, -1);
                }
            }
            if(Bit(con2, 0))
            {
                useB = !useB;
            }
            done = true;
            if(Bit(con1, 2) && On)
            {
                StartSampling();
            }
        }

        private int Ch0Input(out int negative)
        {
            negative = Bit(chs0, useB ? 15 : 7) ? 1 : -1;
            if(Bit(con2, 10))
            {
                var inputs = Enumerable.Range(0, 16).Where(i => (cssl & (1 << i)) != 0).ToArray();
                if(inputs.Length > 0)
                {
                    return inputs[scan++ % inputs.Length];
                }
            }
            return useB ? (chs0 >> 8) & 0x1F : chs0 & 0x1F;
        }

        private void Convert(int sh, int input, int negative)
        {
            var bits = Twelve ? 12 : 10;
            var full = (1 << bits) - 1;
            var vcfg = (con2 >> 13) & 7;
            var vhigh = (vcfg == 1 || vcfg == 3) ? ChannelVoltage(0) : avdd;
            var vlow = (vcfg == 2 || vcfg == 3) ? ChannelVoltage(1) : 0;
            var vin = input < channelCount ? ChannelVoltage(input) : 0;
            var vneg = negative >= 0 && negative < channelCount ? ChannelVoltage(negative) : vlow;
            var counts = (int)Math.Max(0, Math.Min(full, Math.Round((vin - vneg) / Math.Max(1e-6, vhigh - vlow) * full)));
            int result;
            var shift = 16 - bits;
            switch((con1 >> 8) & 3)
            {
            case 1: result = counts - (full + 1) / 2; break;
            case 2: result = counts << shift; break;
            case 3: result = (counts - (full + 1) / 2) << shift; break;
            default: result = counts; break;
            }
            buf0 = (ushort)result;
            // DMA offset: conversion order, or scatter/gather by input
            var perInterrupt = ((con2 >> 2) & 0xF) + 1;
            var sample = conversions / perInterrupt;
            var bufferLength = 1 << (con4 & 7);
            lastOffset = Bit(con1, 12) ? conversions : input * bufferLength + (sample % bufferLength);
            conversions++;
            IRQ.Blink();                                  // AD1IF: the DMA request
        }

        private ushort buf0, con1, con2, con3, con4, chs123, chs0, pcfgl, cssl;
        private bool sampling, converting, done, useB;
        private int conversions, scan, lastOffset;
        private readonly int channelCount;
        private readonly double avdd, rcTad;
        private readonly ulong frequency;
        private readonly IdsPIC_System system;
        private readonly dsPIC30_TimerPair timer3, timer5;
        private readonly LimitTimer step;
    }
}
