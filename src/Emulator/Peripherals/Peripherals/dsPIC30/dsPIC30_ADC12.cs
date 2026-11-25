//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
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
    /// <summary>
    /// dsPIC30F 12-bit ADC at 0x0280: ADCBUF0-F, ADCON1-3, ADCHS, ADPCFG, ADCSSL.
    /// Inputs AN0-AN15 are IADC channels (microvolts; External Control "adc" sets them).
    /// Sampling/conversion: SSRC 000 manual (clearing SAMP converts), 010 Timer3 period match
    /// (<c>timer</c>), 111 auto (SAMC TAD), 001 INT0 (GPIO input 0 rising edge); ASAM restarts
    /// sampling. Conversion time 14 TAD, TAD = Tcy (ADCS + 1) / 2. CSCNA scans the ADCSSL inputs,
    /// ALTS alternates MUX A/B, SMPI+1 conversions per interrupt, BUFM splits the buffer.
    /// References by VCFG: AVdd/AVss (<c>referenceVoltage</c>), or AN0 (VREF+) / AN1 (VREF-).
    /// Result FORM: integer, signed integer, fractional, signed fractional.
    /// ADRC uses the internal RC (TAD = <c>rcTad</c>, 1.5 µs typical) and keeps converting in Sleep
    /// (its interrupt wakes the device); otherwise Sleep stops the ADC, and ADSIDL stops it in Idle.
    /// Fcy comes from <c>system</c> (or <c>frequency</c>).
    /// </summary>
    public class dsPIC30_ADC12 : dsPIC30_Sfr, IADC, IGPIOReceiver, IdsPIC_AnalogConfig
    {
        public dsPIC30_ADC12(IMachine machine, IdsPIC_System system = null, ulong frequency = 30000000,
            double referenceVoltage = 5.0, dsPIC30_TimerPair timer = null, double rcTad = 1.5e-6) : base(machine, 0x2C)
        {
            this.system = system;
            this.timer = timer;
            this.rcTad = rcTad;
            this.frequency = frequency;
            if(system != null)
            {
                system.PowerChanged += state =>
                {
                    if(Halted)
                    {
                        step.Enabled = false;   // conversion abandoned; sampling restarts when running again
                        converting = false;
                    }
                    else if(On && sampling && Ssrc == 7)
                    {
                        StartSampling();
                    }
                };
            }
            avdd = (uint)(referenceVoltage * 1e6);
            IRQ = new GPIO();
            ADCContainer = new SimpleContainerHelper<IRESDSampleSource<VoltageSample>>(machine, this);
            this.RegisterDefaultChildren(machine);
            step = new LimitTimer(machine.ClockSource, 1000000000, this, "adc", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            step.LimitReached += OnStep;
            if(timer != null)
            {
                timer.PeriodMatch += source => { if(source == 1 && Ssrc == 2) { Trigger(); } };
            }
            AnalogPins = () => adpcfg;
            Reset();
        }

        public GPIO IRQ { get; }

        public int ADCChannelCount => 16;

        /// <summary>ADPCFG: pins configured analog (bit 0) read 0 on PORTB.</summary>
        public Func<ushort> AnalogPins { get; private set; }

        public uint AnalogInputs => (uint)(~adpcfg & 0xFFFF);

        public SimpleContainerHelper<IRESDSampleSource<VoltageSample>> ADCContainer { get; }

        public override void Reset()
        {
            Array.Clear(buf, 0, buf.Length);
            adcon1 = adcon2 = adcon3 = adchs = adpcfg = adcssl = 0;
            sampling = converting = false;
            index = 0;
            scan = 0;
            useB = false;
            fillHigh = false;
            step.Enabled = false;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0 && value && Ssrc == 1)
            {
                Trigger();
            }
        }

        /// <summary>Input voltage of channel <paramref name="channel"/> in volts.</summary>
        public double ChannelVoltage(int channel) => this.GetVoltage(channel) / 1e6;

        /// <summary>Converted value of channel <paramref name="channel"/> with the current references (0..4095).</summary>
        public int Counts(int channel)
        {
            double vrefHigh, vrefLow;
            References(out vrefHigh, out vrefLow);
            var v = this.GetVoltage(channel);
            var span = Math.Max(1.0, vrefHigh - vrefLow);
            return (int)Math.Max(0, Math.Min(4095, Math.Round((v - vrefLow) / span * 4095)));
        }

        protected override ushort Read(long offset)
        {
            if(offset < 0x20)
            {
                return buf[offset / 2];
            }
            switch(offset)
            {
            case 0x20: return (ushort)(adcon1 | (sampling ? 2 : 0) | (done ? 1 : 0));
            case 0x22: return (ushort)(adcon2 | (fillHigh ? 0x80 : 0));
            case 0x24: return adcon3;
            case 0x26: return adchs;
            case 0x28: return adpcfg;
            case 0x2A: return adcssl;
            default: return 0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0x20:
            {
                var v = Merge((ushort)(adcon1 | (sampling ? 2 : 0) | (done ? 1 : 0)), value, mask);
                adcon1 = (ushort)(v & 0xA3E4);
                timer?.RequireEvents(1, this, On && Ssrc == 2);
                done = (v & 1) != 0;
                var samp = (v & 2) != 0;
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
                if((adcon1 & 4) != 0 && !sampling && !converting)
                {
                    StartSampling();
                }
                break;
            }
            case 0x22: adcon2 = (ushort)(Merge(adcon2, value, mask) & 0xE43F); index = 0; scan = 0; fillHigh = false; break;
            case 0x24: adcon3 = (ushort)(Merge(adcon3, value, mask) & 0x1FBF); break;
            case 0x26: adchs = (ushort)(Merge(adchs, value, mask) & 0x1F1F); break;
            case 0x28: adpcfg = Merge(adpcfg, value, mask); break;
            case 0x2A: adcssl = Merge(adcssl, value, mask); break;
            }
        }

        private bool On => (adcon1 & 0x8000) != 0;
        private int Ssrc => (adcon1 >> 5) & 7;
        private ulong Fcy => system?.CpuFrequency ?? frequency;
        private bool Rc => (adcon3 & 0x80) != 0;
        /// <summary>TAD in seconds: Tcy (ADCS + 1) / 2, or the internal RC.</summary>
        private double Tad => Rc ? rcTad : ((adcon3 & 0x3F) + 1) / 2.0 / Fcy;
        private bool Halted
        {
            get
            {
                var state = system?.PowerState ?? dsPIC30_PowerState.Run;
                return (state == dsPIC30_PowerState.Sleep && !Rc) || (state == dsPIC30_PowerState.Idle && (adcon1 & 0x2000) != 0);
            }
        }

        private void StartSampling()
        {
            sampling = true;
            if(Ssrc == 7)
            {
                var samc = Math.Max(1, (adcon3 >> 8) & 0x1F);
                Arm(samc * Tad);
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
            Arm(14 * Tad);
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
            Convert();
            done = true;
            if((adcon1 & 4) != 0 && On)
            {
                StartSampling();
            }
        }

        private void Convert()
        {
            int channel;
            if((adcon2 & 0x400) != 0)
            {
                var inputs = Enumerable.Range(0, 16).Where(i => (adcssl & (1 << i)) != 0).ToArray();
                channel = inputs.Length == 0 ? adchs & 0xF : inputs[scan % inputs.Length];
                scan++;
            }
            else
            {
                channel = useB ? (adchs >> 8) & 0xF : adchs & 0xF;
            }
            var negativeAn1 = useB ? (adchs & 0x1000) != 0 : (adchs & 0x10) != 0;
            var counts = Counts(channel);
            if(negativeAn1)
            {
                counts = Math.Max(0, counts - Counts(1));
            }
            if((adcon2 & 1) != 0)
            {
                useB = !useB;
            }
            int result;
            switch((adcon1 >> 8) & 3)
            {
            case 1: result = counts - 2048; break;
            case 2: result = counts << 4; break;
            case 3: result = (counts - 2048) << 4; break;
            default: result = counts; break;
            }
            var bufm = (adcon2 & 2) != 0;
            var slot = (bufm && fillHigh ? 8 : 0) + index;
            buf[slot & 0xF] = (ushort)result;
            index++;
            var smpi = ((adcon2 >> 2) & 0xF) + 1;
            if(index >= smpi || (bufm && index >= 8))
            {
                index = 0;
                scan = 0;
                useB = false;
                if(bufm)
                {
                    fillHigh = !fillHigh;
                }
                IRQ.Blink();
            }
        }

        private void References(out double high, out double low)
        {
            var vcfg = (adcon2 >> 13) & 7;
            high = (vcfg == 1 || vcfg == 3) ? this.GetVoltage(0) : avdd;
            low = (vcfg == 2 || vcfg == 3) ? this.GetVoltage(1) : 0;
        }

        private ushort adcon1, adcon2, adcon3, adchs, adpcfg, adcssl;
        private bool sampling, converting, done, useB, fillHigh;
        private int index, scan;
        private readonly ushort[] buf = new ushort[16];
        private readonly uint avdd;
        private readonly ulong frequency;
        private readonly double rcTad;
        private readonly IdsPIC_System system;
        private readonly dsPIC30_TimerPair timer;
        private readonly LimitTimer step;
    }
}
