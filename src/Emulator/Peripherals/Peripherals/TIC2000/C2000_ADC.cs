//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Sensor;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;
using Antmicro.Renode.Utilities.RESD;

namespace Antmicro.Renode.Peripherals.TIC2000
{
    /// <summary>
    /// F2806x ADC (type 3, 12-bit SAR), control at 0x7100 (0x50 words); results in
    /// <see cref="C2000_ADCResults"/> (0x0B00). Inputs: IADC channels 0-7 ADCINA0-7, 8-15
    /// ADCINB0-7, in microvolts (External Control "adc"); 16 is the temperature sensor.
    ///
    /// 16 SOCs (ADCSOCxCTL: TRIGSEL, CHSEL, ACQPS): a trigger (GPIO input = TRIGSEL code: 1-3
    /// CPU timers, 4 XINT2, 5 + 2(n-1) / 6 + 2(n-1) ePWMn SOCA/SOCB) or ADCSOCFRC1 or
    /// ADCINT1/2 (ADCINTSOCSEL) sets ADCSOCFLG; pending SOCs convert by priority
    /// (SOCPRICTL.SOCPRIORITY high-priority SOCs first, then round robin from RRPOINTER).
    /// A conversion takes (ACQPS + 1) + 13 ADC clocks (SYSCLKOUT / (CLKDIV2EN ? 2 : 1) /
    /// (CLKDIV4EN ? 2 : 1)); simultaneous mode (ADCSAMPLEMODE) converts the A/B pair, the even
    /// SOC first. Result = 4096 (Vin - VREFLO) / (VREFHI - VREFLO), 0..4095, internal reference
    /// 0..3.3 V (ADCREFSEL 1: VREFHI = ADCINA0, VREFLO = 0), plus ADCOFFTRIM.
    /// ADCINTn fires on the end of conversion of SOC INTnSEL (INTPULSEPOS) when INTnE; without
    /// INTnCONT a set flag blocks further pulses (ADCINTOVF records the overflow). Outputs
    /// INT1-INT9; INT1B/INT2B duplicate ADCINT1/2 for PIE group 10.
    /// </summary>
    public class C2000_ADC : C2000_Peripheral, IADC, IGPIOReceiver
    {
        public C2000_ADC(IMachine machine, double referenceVoltage = 3.3, double temperatureVoltage = 0.75) : base(machine, 0x50)
        {
            vref = referenceVoltage;
            tempVolts = temperatureVoltage;
            ADCContainer = new SimpleContainerHelper<IRESDSampleSource<VoltageSample>>(machine, this);
            this.RegisterDefaultChildren(machine);
            var c = new Dictionary<int, IGPIO>();
            for(var i = 1; i <= 9; i++)
            {
                c[i] = new GPIO();
            }
            ints = c;
            INT1B = new GPIO();
            INT2B = new GPIO();
            converter = new LimitTimer(machine.ClockSource, 1000000000, this, "adc", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            converter.LimitReached += ConversionDone;
            Reset();
        }

        public GPIO INT1 => (GPIO)ints[1];
        public GPIO INT2 => (GPIO)ints[2];
        public GPIO INT3 => (GPIO)ints[3];
        public GPIO INT4 => (GPIO)ints[4];
        public GPIO INT5 => (GPIO)ints[5];
        public GPIO INT6 => (GPIO)ints[6];
        public GPIO INT7 => (GPIO)ints[7];
        public GPIO INT8 => (GPIO)ints[8];
        public GPIO INT9 => (GPIO)ints[9];
        public GPIO INT1B { get; }
        public GPIO INT2B { get; }

        public int ADCChannelCount => 17;
        public SimpleContainerHelper<IRESDSampleSource<VoltageSample>> ADCContainer { get; }

        /// <summary>Input voltage of channel (0-15) in volts.</summary>
        public double PinVoltage(int channel) => channel == 16 ? tempVolts : this.GetVoltage(channel) / 1e6;

        /// <summary>Temperature sensor output (V) seen with ADCCTL1.TEMPCONV.</summary>
        public double TemperatureVoltage { get => tempVolts; set => tempVolts = value; }

        public ushort Result(int soc) => results[soc & 15];

        public override void Reset()
        {
            ctl1 = 0;
            ctl2 = 0;
            intFlg = intOvf = 0;
            Array.Clear(intSel, 0, intSel.Length);
            socPri = 0;
            sampleMode = 0;
            intSocSel1 = intSocSel2 = 0;
            socFlg = socOvf = 0;
            Array.Clear(socCtl, 0, socCtl.Length);
            Array.Clear(results, 0, results.Length);
            refTrim = offTrim = 0;
            compHyst = 0;
            converting = -1;
            converter.Enabled = false;
        }

        /// <summary>Trigger input: number = TRIGSEL code (1 TINT0 ... 0x14 ePWM8 SOCB).</summary>
        public void OnGPIO(int number, bool value)
        {
            if(!value || number <= 0 || number > 0x14)
            {
                return;
            }
            for(var s = 0; s < 16; s++)
            {
                if(((socCtl[s] >> 11) & 0x1F) == number)
                {
                    Request(s);
                }
            }
            Schedule();
        }

        protected override ushort Read(int word)
        {
            switch(word)
            {
            case 0x00: return (ushort)(ctl1 | (converting >= 0 ? 0x2000 | (converting << 8) : 0));
            case 0x01: return ctl2;
            case 0x04: return intFlg;
            case 0x06: return intOvf;
            case 0x08: case 0x09: case 0x0A: case 0x0B: case 0x0C:
            {
                var i = 2 * (word - 0x08);
                return (ushort)(intSel[i] | (i + 1 < 9 ? intSel[i + 1] << 8 : 0));
            }
            case 0x10: return socPri;
            case 0x12: return sampleMode;
            case 0x14: return intSocSel1;
            case 0x15: return intSocSel2;
            case 0x18: return socFlg;
            case 0x1C: return socOvf;
            case 0x40: return refTrim;
            case 0x41: return offTrim;
            case 0x4C: return compHyst;
            case 0x4F: return 0x0001;       // ADCREV
            default:
                if(word >= 0x20 && word < 0x30)
                {
                    return socCtl[word - 0x20];
                }
                return 0;
            }
        }

        protected override void Write(int word, ushort value)
        {
            // most ADC registers are EALLOW-protected; the flag/force registers are not
            var unprotected = word == 0x05 || word == 0x07 || word == 0x1A || word == 0x1E;
            if(!unprotected && !Eallow)
            {
                return;
            }
            switch(word)
            {
            case 0x00:
                if(Bit(value, 15))
                {
                    Reset();
                    return;
                }
                ctl1 = (ushort)(value & 0x40EF);
                break;
            case 0x01: ctl2 = (ushort)(value & 7); break;
            case 0x05: intFlg &= (ushort)~(value & 0x1FF); break;
            case 0x07: intOvf &= (ushort)~(value & 0x1FF); break;
            case 0x08: case 0x09: case 0x0A: case 0x0B: case 0x0C:
            {
                var i = 2 * (word - 0x08);
                intSel[i] = (byte)(value & 0x7F);
                if(i + 1 < 9)
                {
                    intSel[i + 1] = (byte)((value >> 8) & 0x7F);
                }
                break;
            }
            case 0x10: socPri = (ushort)((socPri & 0x03E0) | (value & 0x1F)); break;
            case 0x12: sampleMode = (ushort)(value & 0xFF); break;
            case 0x14: intSocSel1 = value; break;
            case 0x15: intSocSel2 = value; break;
            case 0x1A:
                for(var s = 0; s < 16; s++)
                {
                    if(Bit(value, s))
                    {
                        Request(s);
                    }
                }
                Schedule();
                break;
            case 0x1E: socOvf &= (ushort)~value; break;
            case 0x40: refTrim = value; break;
            case 0x41: offTrim = (ushort)(value & 0x1FF); break;
            case 0x4C: compHyst = value; break;
            default:
                if(word >= 0x20 && word < 0x30)
                {
                    socCtl[word - 0x20] = (ushort)(value & 0xFBFF);
                }
                break;
            }
        }

        private bool Enabled => Bit(ctl1, 14) && Bit(ctl1, 7) && Bit(ctl1, 6) && Bit(ctl1, 5);

        private void Request(int s)
        {
            if(Bit(socFlg, s))
            {
                socOvf |= (ushort)(1 << s);
            }
            socFlg |= (ushort)(1 << s);
        }

        private int Next()
        {
            var high = socPri & 0x1F;
            if(high > 16)
            {
                high = 16;
            }
            for(var s = 0; s < high; s++)
            {
                if(Bit(socFlg, s))
                {
                    return s;
                }
            }
            var rr = (socPri >> 5) & 0x1F;
            var start = rr >= 16 ? high : rr + 1;
            for(var k = 0; k < 16; k++)
            {
                var s = (start + k) % 16;
                if(s >= high && Bit(socFlg, s))
                {
                    return s;
                }
            }
            return -1;
        }

        private void Schedule()
        {
            if(converting >= 0 || !Enabled)
            {
                return;
            }
            var s = Next();
            if(s < 0)
            {
                return;
            }
            converting = s;
            var adcclk = (double)SysClk / (Bit(ctl2, 0) ? 2 : 1) / (Bit(ctl2, 2) ? 2 : 1);
            var acq = Math.Max(6, (socCtl[s] & 0x3F) + 1);
            var simultaneous = Bit(sampleMode, s / 2);
            var clocks = acq + 13 + (simultaneous ? 13 : 0);
            converter.Limit = (ulong)Math.Max(1, Math.Round(clocks * 1e9 / Math.Max(1, adcclk)));
            converter.Value = 0;
            converter.Enabled = true;
        }

        private void ConversionDone()
        {
            var s = converting;
            converting = -1;
            if(s < 0)
            {
                return;
            }
            var socs = Bit(sampleMode, s / 2) ? new[] { s & ~1, s | 1 } : new[] { s };
            var ch = (socCtl[s] >> 6) & 0xF;
            foreach(var x in socs)
            {
                var chx = Bit(sampleMode, s / 2) ? ((ch & 7) | (x == (s & ~1) ? 0 : 8)) : ch;
                results[x] = Convert(chx);
                socFlg &= (ushort)~(1 << x);
                if(((socPri & 0x1F) <= x))
                {
                    socPri = (ushort)((socPri & 0x1F) | (x << 5));      // RRPOINTER
                }
                EndOfConversion(x);
            }
            Schedule();
        }

        private ushort Convert(int ch)
        {
            double vin;
            if(ch == 5 && Bit(ctl1, 0))
            {
                vin = tempVolts;            // TEMPCONV: ADCINA5 is the temperature sensor
            }
            else if(ch == 13 && Bit(ctl1, 1))
            {
                vin = 0;                    // VREFLOCONV: ADCINB5 is VREFLO
            }
            else
            {
                vin = PinVoltage(ch);
            }
            var hi = Bit(ctl1, 3) ? PinVoltage(0) : vref;
            var counts = (int)Math.Floor(4096.0 * vin / Math.Max(1e-6, hi));
            var trim = (offTrim & 0x100) != 0 ? (int)offTrim - 0x200 : offTrim;
            counts += trim;
            return (ushort)Math.Max(0, Math.Min(4095, counts));
        }

        private void EndOfConversion(int soc)
        {
            for(var n = 0; n < 9; n++)
            {
                var sel = intSel[n];
                if((sel & 0x1F) != soc || !Bit(sel, 5))
                {
                    continue;
                }
                var flag = 1 << n;
                if((intFlg & flag) != 0 && !Bit(sel, 6))
                {
                    intOvf |= (ushort)flag;
                    continue;
                }
                if((intFlg & flag) != 0)
                {
                    intOvf |= (ushort)flag;
                }
                intFlg |= (ushort)flag;
                ((GPIO)ints[n + 1]).Blink();
                if(n == 0)
                {
                    INT1B.Blink();
                }
                if(n == 1)
                {
                    INT2B.Blink();
                }
                // ADCINT1/2 retrigger SOCs selected in ADCINTSOCSEL
                if(n < 2)
                {
                    for(var s = 0; s < 16; s++)
                    {
                        var reg = s < 8 ? intSocSel1 : intSocSel2;
                        var v = (reg >> (2 * (s % 8))) & 3;
                        if(v == n + 1)
                        {
                            Request(s);
                        }
                    }
                }
            }
        }

        private ushort ctl1, ctl2, intFlg, intOvf, socPri, sampleMode, intSocSel1, intSocSel2, socFlg, socOvf, refTrim, offTrim, compHyst;
        private readonly byte[] intSel = new byte[10];
        private readonly ushort[] socCtl = new ushort[16];
        private readonly ushort[] results = new ushort[16];
        private int converting;
        private readonly double vref;
        private double tempVolts;
        private readonly Dictionary<int, IGPIO> ints;
        private readonly LimitTimer converter;
    }

    /// <summary>ADC result mirror (0x0B00, 16 words, read-only).</summary>
    public class C2000_ADCResults : C2000_Peripheral
    {
        public C2000_ADCResults(IMachine machine, C2000_ADC adc) : base(machine, 0x20)
        {
            this.adc = adc;
        }

        public override void Reset()
        {
        }

        protected override ushort Read(int word) => word < 16 ? adc.Result(word) : (ushort)0;

        protected override void Write(int word, ushort value)
        {
        }

        private readonly C2000_ADC adc;
    }

    /// <summary>
    /// Comparator with 10-bit DAC (COMP1-3 at 0x6400 + 0x20 n). Input A is ADCINA2/A4/A6
    /// (<c>inputA</c>), input B the DAC (COMPSOURCE = 0, Vdac = DACVAL x 3.3 / 1023) or ADCINB2/B4/B6
    /// (<c>inputB</c>). COMPCTL: COMPDACEN (0), COMPSOURCE (1), CMPINV (2), QUALSEL (7:3, QUALSEL + 1
    /// consecutive equal samples), SYNCSEL (8). COMPSTS bit 0 is the output; output OUT drives the
    /// ePWM trip/digital-compare and COMPxOUT. Inputs are sampled every <c>samplePeriodUs</c>.
    /// </summary>
    public class C2000_Comparator : C2000_Peripheral
    {
        public C2000_Comparator(IMachine machine, C2000_ADC adc, int inputA = 2, int inputB = 10, double samplePeriodUs = 1.0)
            : base(machine, 0x20)
        {
            this.adc = adc;
            this.inputA = inputA;
            this.inputB = inputB;
            OUT = new GPIO();
            sampler = new LimitTimer(machine.ClockSource, 1000000, this, "cmp", limit: (ulong)Math.Max(1, samplePeriodUs),
                direction: Direction.Ascending, workMode: WorkMode.Periodic, eventEnabled: true);
            sampler.LimitReached += Sample;
            Reset();
        }

        public GPIO OUT { get; }

        public override void Reset()
        {
            ctl = 0;
            dacCtl = 0;
            dacVal = 0;
            output = false;
            same = 0;
            sampler.Enabled = false;
            OUT.Unset();
        }

        protected override ushort Read(int word)
        {
            switch(word)
            {
            case 0x0: return ctl;
            case 0x2: Sample(); return (ushort)(output ? 1 : 0);
            case 0x4: return dacCtl;
            case 0x6: return dacVal;
            default: return 0;
            }
        }

        protected override void Write(int word, ushort value)
        {
            // COMPCTL and DACCTL are EALLOW protected, DACVAL is not (SPRUH18 table 9-2, SPRUH22 table 10-36)
            if(!Eallow && word != 0x6)
            {
                return;
            }
            switch(word)
            {
            case 0x0: ctl = (ushort)(value & 0x01FF); sampler.Enabled = Bit(ctl, 0); break;
            case 0x4: dacCtl = (ushort)(value & 0xC01F); break;
            case 0x6: dacVal = (ushort)(value & 0x3FF); break;
            }
        }

        private void Sample()
        {
            if(!Bit(ctl, 0))
            {
                return;
            }
            var a = adc.PinVoltage(inputA);
            var b = Bit(ctl, 1) ? adc.PinVoltage(inputB) : dacVal * 3.3 / 1023.0;
            var raw = (a > b) ^ Bit(ctl, 2);
            var qual = (ctl >> 3) & 0x1F;
            if(raw != output)
            {
                same++;
                if(same > qual)
                {
                    output = raw;
                    same = 0;
                    OUT.Set(output);
                }
            }
            else
            {
                same = 0;
            }
        }

        private ushort ctl, dacCtl, dacVal;
        private bool output;
        private int same;
        private readonly int inputA, inputB;
        private readonly C2000_ADC adc;
        private readonly LimitTimer sampler;
    }
}
