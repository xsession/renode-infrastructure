//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.MSPM0
{
    /// <summary>
    /// ADC12 (SLAU846 chapter 18): 12/10/8-bit SAR ADC with 12 (G350x: up to 24 in the header)
    /// MEMCTL/MEMRES pairs.
    /// Inputs: channel voltages set with <see cref="SetChannelVoltage"/> (external pins), internal
    /// channels from <c>internalChannels</c> ("11:TEMP,13:OPA0,14:GPAMP,15:SUPPLY": TEMP is the
    /// temperature sensor computed from the factory TEMP_SENSE0 code (<c>tempSense0</c>, 12-bit, 3.3 V
    /// reference) at 30 C and
    /// -1.8 mV/C, SUPPLY is VDD/3, other names are analog nodes such as DAC0, OPA0, GPAMP).
    /// Reference (MEMCTL.VRSEL): VDDA, external (<see cref="ExternalReference"/>) or the VREF module
    /// output; with <c>referenceBuffer</c> (C series) the internal reference is the ADC's own buffer
    /// (REFCFG at 0x111C: REFEN, REFVSEL 2.5 V / 1.4 V, also published as node VREF) and VRSEL 3
    /// selects it too. Result = round(Vin / Vref x (2^res - 1)), DF = 1 left-aligned signed format.
    /// Timing: sample time SCOMP0/1 (MEMCTL.STIME) ADCCLK cycles (CLKCFG.SAMPCLK SYSOSC/ULPCLK/HFCLK
    /// divided by CTL0.SCLKDIV) plus 12/10/8 cycles of the 80 MHz conversion clock.
    /// Triggers: CTL1.SC (software) or the FSUB_0 event (TRIGSRC = 1); CONSEQ single, sequence
    /// (STARTADD..ENDADD), repeat single, repeat sequence; MEMCTL.TRIG makes the next conversion
    /// wait for a trigger; ENC clears after a single conversion. Hardware averaging (AVGEN, CTL1.AVGN
    /// 2^n samples, AVGD shift). Window comparator (WINCOMP: WCLOW/WCHIGH, LOWIFG/HIGHIFG/INIFG).
    /// MEMRESIFGn on each result (OVIFG when a result was overwritten unread), DMA_TRIG (0x1080,
    /// EVENT2) with CTL2.DMAEN, GEN_EVENT (0x1050, FPUB_1). FIFO mode (CTL2.FIFOEN): results also
    /// queue for FIFODATA (two per read). The "SVT" result alias (FIFODATA at 0x160, MEMRES at
    /// 0x280) is <see cref="MSPM0_ADCResults"/>. MANUAL sampling mode is treated as AUTO.
    /// </summary>
    public class MSPM0_ADC : MSPM0_Peripheral
    {
        public MSPM0_ADC(IMachine machine, int memories = 12, string internalChannels = "", int tempSense0 = 0x6F0, bool referenceBuffer = false) : base(machine, 0x2000, 1)
        {
            this.referenceBuffer = referenceBuffer;
            count = memories;
            this.tempSense0 = tempSense0;
            foreach(var item in internalChannels.Split(new[] { ',' }, StringSplitOptions.RemoveEmptyEntries))
            {
                var kv = item.Split(':');
                internals[int.Parse(kv[0])] = kv[1];
            }
            converter = new LimitTimer(machine.ClockSource, 1000000000, this, "adc", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            converter.LimitReached += ConversionDone;
            Reset();
        }

        public double ExternalReference { get; set; } = 3.3;

        public void SetChannelVoltage(int channel, double volts)
        {
            channels[channel] = volts;
        }

        public override void OnSubscribedEvent(int port)
        {
            if(port == 0 && Bit(ctl1, 0))
            {
                Trigger();
            }
        }

        internal uint ReadAlias(long offset)
        {
            if(offset == 0x160)
            {
                return ReadFifo();
            }
            if(offset >= 0x280 && offset < 0x280 + 4 * count)
            {
                return ReadResult((int)((offset - 0x280) / 4));
            }
            return 0;
        }

        protected override MSPM0_EventKind[] GroupKinds => new[] { MSPM0_EventKind.Generic, MSPM0_EventKind.Dma, MSPM0_EventKind.None };
        protected override int[] GroupPublisher => new[] { 1, 1, 1 };

        protected override void ResetRegisters()
        {
            ctl0 = ctl1 = ctl2 = 0;
            refcfg = 0;
            clkfreq = 0;
            scomp0 = scomp1 = 0;
            wclow = whigh = 0;
            clkcfg = 0;
            Array.Clear(memctl, 0, memctl.Length);
            Array.Clear(memres, 0, memres.Length);
            Array.Clear(unread, 0, unread.Length);
            fifo.Clear();
            busy = false;
            waiting = false;
            current = 0;
            converter.Enabled = false;
        }

        protected override uint ReadRegister(long offset)
        {
            if(offset >= 0x1180 && offset < 0x1180 + 4 * count)
            {
                return memctl[(offset - 0x1180) / 4];
            }
            if(offset >= 0x1280 && offset < 0x1280 + 4 * count)
            {
                return ReadResult((int)((offset - 0x1280) / 4));
            }
            switch(offset)
            {
            case 0x808: return clkcfg;
            case 0x1100: return ctl0;
            case 0x1104: return ctl1;
            case 0x1108: return ctl2;
            case 0x1110: return clkfreq;
            case 0x1114: return scomp0;
            case 0x1118: return scomp1;
            case 0x111C: return referenceBuffer ? refcfg : 0;
            case 0x1148: return wclow;
            case 0x1150: return whigh;
            case 0x1160: return ReadFifo();
            case 0x1340: return (busy ? 1u : 0u) | 2u;     // REFBUFRDY
            default: return 0;
            }
        }

        protected override void WriteRegister(long offset, uint value)
        {
            if(offset >= 0x1180 && offset < 0x1180 + 4 * count)
            {
                memctl[(offset - 0x1180) / 4] = value & 0x1111171F;
                return;
            }
            switch(offset)
            {
            case 0x808:
                if((value >> 24) == 0xA9)
                {
                    clkcfg = value & 0x33;
                }
                break;
            case 0x1100:
                ctl0 = value & 0x07010001;
                if(!Bit(ctl0, 0))
                {
                    waiting = false;
                }
                break;
            case 0x1104:
                ctl1 = value & 0x77330101;
                if(Bit(value, 8))
                {
                    Trigger();
                }
                break;
            case 0x1108: ctl2 = value & 0x1F1FFF17; break;
            case 0x1110: clkfreq = value & 7; break;
            case 0x1114: scomp0 = value & 0x3FF; break;
            case 0x1118: scomp1 = value & 0x3FF; break;
            case 0x111C:
                if(referenceBuffer)
                {
                    refcfg = value & 0x1B;
                    if(Bit(refcfg, 0))
                    {
                        Context.SetNode("VREF", Bit(refcfg, 1) ? 1.4 : 2.5);
                    }
                }
                break;
            case 0x1148: wclow = value & 0xFFFF; break;
            case 0x1150: whigh = value & 0xFFFF; break;
            }
        }

        private int StartAdd => (int)((ctl2 >> 16) & 0x1F);
        private int EndAdd => (int)((ctl2 >> 24) & 0x1F);
        private int Conseq => (int)((ctl1 >> 16) & 3);
        private int ResBits => ((ctl2 >> 1) & 3) == 1 ? 10 : ((ctl2 >> 1) & 3) == 2 ? 8 : 12;

        private void Trigger()
        {
            if(!Bit(ctl0, 0))
            {
                return;
            }
            ctl1 &= ~0x100u;    // SC clears once the trigger is captured
            if(busy)
            {
                return;
            }
            if(!waiting)
            {
                current = StartAdd;
            }
            waiting = false;
            StartConversion();
        }

        private void StartConversion()
        {
            busy = true;
            var m = memctl[current % count];
            var samp = Bit(m, 12) ? scomp1 : scomp0;
            double clk;
            switch(clkcfg & 3)
            {
            case 1: clk = Clocks?.ULPCLK ?? 32000000; break;
            case 2: clk = Clocks?.HFCLK ?? 0; break;
            default: clk = Clocks?.SYSOSC ?? 32000000; break;
            }
            if(clk <= 0)
            {
                clk = 32000000;
            }
            int[] divs = { 1, 2, 4, 8, 16, 24, 32, 48 };
            var adcclk = clk / divs[(ctl0 >> 24) & 7];
            var samples = Bit(m, 16) ? 1 << (int)((ctl1 >> 24) & 7) : 1;
            var ns = samples * ((samp + 1) / adcclk + ResBits / 80e6 + 3 / adcclk) * 1e9;
            converter.Limit = (ulong)Math.Max(1, Math.Round(ns));
            converter.Value = 0;
            converter.Enabled = true;
        }

        private void ConversionDone()
        {
            busy = false;
            var idx = current % count;
            var m = memctl[idx];
            var result = Convert(m);
            if(unread[idx])
            {
                SetRaw(0, 1u << 0);     // OVIFG
            }
            memres[idx] = result;
            unread[idx] = true;
            if(Bit(ctl2, 10))
            {
                fifo.Enqueue((ushort)result);
                if(fifo.Count > 24)
                {
                    fifo.Dequeue();
                    SetRaw(0, 1u << 0);
                }
            }
            if(Bit(m, 28))
            {
                WindowCompare(result);
            }
            SetRaw(0, 1u << (8 + idx));
            SetRaw(1, 1u << (8 + idx));
            DmaRequest(idx);
            // next step
            var sequence = Conseq == 1 || Conseq == 3;
            var repeat = Conseq >= 2;
            var last = !sequence || idx == EndAdd;
            if(last)
            {
                if(!repeat)
                {
                    if(Conseq == 0)
                    {
                        ctl0 &= ~1u;    // single channel single conversion clears ENC
                    }
                    return;
                }
                if(!Bit(ctl0, 0))
                {
                    return;
                }
                current = StartAdd;
            }
            else
            {
                current = idx + 1;
            }
            if(Bit(m, 24) || (repeat && Bit(ctl1, 0) && last))
            {
                waiting = true;     // next conversion needs a trigger
                return;
            }
            StartConversion();
        }

        public override void OnDmaDone(bool rx)
        {
            SetRaw(0, 1u << 5);     // DMADONE
        }

        public override void RetriggerDma()
        {
            DmaRequest(-1);
        }

        /// <summary>DMA trigger: per result (its MEMRES bit), or in FIFO mode whenever a FIFO word (two
        /// samples) is ready, as long as the DMA_TRIG mask selects a result.</summary>
        private void DmaRequest(int idx)
        {
            if(!Bit(ctl2, 8) || Mask(2) == 0)
            {
                return;
            }
            if(Bit(ctl2, 10))
            {
                if(fifo.Count >= 2)
                {
                    SetRaw(2, Mask(2) & 0xFFFFFF00);
                }
                return;
            }
            if(idx >= 0)
            {
                SetRaw(2, 1u << (8 + idx));
            }
        }

        // C series: the ADC's own reference buffer (REFCFG.REFEN, 2.5 V or 1.4 V with REFVSEL)
        private double InternalReference => referenceBuffer && Bit(refcfg, 0) ? (Bit(refcfg, 1) ? 1.4 : 2.5) : Context.Node("VREF", 2.5);

        private uint Convert(uint m)
        {
            var ch = (int)(m & 0x1F);
            var vin = Input(ch);
            double vref;
            switch((m >> 8) & 7)
            {
            case 1: vref = ExternalReference; break;
            case 3: vref = referenceBuffer ? InternalReference : ExternalReference; break;
            case 2: case 4: vref = InternalReference; break;
            default: vref = Context.Vdd; break;
            }
            var max = (1 << ResBits) - 1;
            var code = (int)Math.Round(Math.Max(0, Math.Min(1, vin / Math.Max(1e-6, vref))) * max);
            if(Bit(ctl2, 0))
            {
                // signed, left aligned
                return (uint)(((code - (1 << (ResBits - 1))) << (16 - ResBits)) & 0xFFFF);
            }
            return (uint)code;
        }

        private double Input(int ch)
        {
            if(internals.TryGetValue(ch, out var name))
            {
                switch(name)
                {
                case "TEMP":
                    // factory code at 30 C: 12-bit mode, 3.3 V VDD reference (datasheet)
                    var v30 = tempSense0 / 4095.0 * 3.3;
                    return v30 - 0.0018 * (Context.Temperature - 30);
                case "SUPPLY":
                    return Context.Vdd / 3;
                default:
                    return Context.Node(name);
                }
            }
            return channels.TryGetValue(ch, out var v) ? v : 0;
        }

        private void WindowCompare(uint result)
        {
            int r = (int)result, lo = (int)wclow, hi = (int)whigh;
            if(Bit(ctl2, 0))
            {
                r = (short)result;
                lo = (short)wclow;
                hi = (short)whigh;
            }
            if(r < lo)
            {
                SetRaw(0, 1u << 3);
            }
            else if(r > hi)
            {
                SetRaw(0, 1u << 2);
            }
            else
            {
                SetRaw(0, 1u << 4);
            }
        }

        private uint ReadResult(int idx)
        {
            unread[idx] = false;
            ClearRaw(0, 1u << (8 + idx));
            return memres[idx];
        }

        private uint ReadFifo()
        {
            var lo = fifo.Count > 0 ? fifo.Dequeue() : (ushort)0;
            var hi = fifo.Count > 0 ? fifo.Dequeue() : (ushort)0;
            DmaRequest(-1);
            return lo | ((uint)hi << 16);
        }

        private readonly int count;
        private readonly int tempSense0;
        private readonly Dictionary<int, string> internals = new Dictionary<int, string>();
        private readonly Dictionary<int, double> channels = new Dictionary<int, double>();
        private readonly LimitTimer converter;
        private uint ctl0, ctl1, ctl2, clkfreq, scomp0, scomp1, wclow, whigh, clkcfg;
        private readonly uint[] memctl = new uint[24], memres = new uint[24];
        private readonly bool[] unread = new bool[24];
        private readonly Queue<ushort> fifo = new Queue<ushort>();
        private bool busy, waiting;
        private readonly bool referenceBuffer;
        private uint refcfg;
        private int current;
    }

    /// <summary>ADC result alias ("PERIPHERALREGIONSVT"): FIFODATA at 0x160, MEMRES0.. at 0x280.</summary>
    public class MSPM0_ADCResults : IDoubleWordPeripheral, IKnownSize
    {
        public MSPM0_ADCResults(IMachine machine, MSPM0_ADC adc)
        {
            this.adc = adc;
        }

        public long Size => 0x1000;

        public void Reset()
        {
        }

        public uint ReadDoubleWord(long offset) => adc.ReadAlias(offset);

        public void WriteDoubleWord(long offset, uint value)
        {
        }

        private readonly MSPM0_ADC adc;
    }

    /// <summary>
    /// Analog blocks. COMP (chapter 19): CTL0 input selection (IPSEL/IMSEL channels: voltages via
    /// <see cref="SetInputVoltage"/>, IPEN/IMEN), CTL1 (ENABLE, MODE, EXCH, SHORT, IES, HYST, OUTPOL),
    /// CTL2 (REFSRC: VDDA or VREF, directly or through the 8-bit DAC, replaces the terminal chosen by
    /// REFSEL; DACCTL/DACSW pick DACCODE0/1, or the comparator output does), CTL3 DAC codes. STAT.OUT follows (V+ - V-) with hysteresis 0/10/20/30 mV;
    /// COMPIFG/COMPINVIFG on edges (IES), OUTRDYIFG after enabling; GEN_EVENT (FPUB_1) on COMPIFG;
    /// output "COMPn_OUT" to pins and to the TIMA fault/capture inputs.
    /// </summary>
    public class MSPM0_COMP : MSPM0_Peripheral
    {
        public MSPM0_COMP(IMachine machine, int instance = 0) : base(machine, 0x2000, 0)
        {
            this.instance = instance;
            Context.AnalogChanged += Evaluate;
            Reset();
        }

        public void SetInputVoltage(int channel, bool positive, double volts)
        {
            (positive ? plus : minus)[channel & 7] = volts;
            Evaluate();
        }

        public bool Output => output;

        protected override MSPM0_EventKind[] GroupKinds => new[] { MSPM0_EventKind.Generic, MSPM0_EventKind.None, MSPM0_EventKind.None };
        protected override int[] GroupPublisher => new[] { 1, 1, 1 };

        protected override void ResetRegisters()
        {
            ctl0 = ctl1 = ctl2 = ctl3 = 0;
            output = false;
        }

        protected override uint ReadRegister(long offset)
        {
            switch(offset)
            {
            case 0x1100: return ctl0;
            case 0x1104: return ctl1;
            case 0x1108: return ctl2;
            case 0x110C: return ctl3;
            case 0x1120: return output ? 1u : 0u;
            default: return 0;
            }
        }

        protected override void WriteRegister(long offset, uint value)
        {
            var wasOn = Bit(ctl1, 0);
            switch(offset)
            {
            case 0x1100: ctl0 = value & 0x80078007; break;
            case 0x1104: ctl1 = value & 0x0000037F; break;
            case 0x1108: ctl2 = value & 0x030307BF; break;
            case 0x110C: ctl3 = value & 0x00FF00FF; break;
            }
            if(Bit(ctl1, 0) && !wasOn)
            {
                SetRaw(0, 1u << 3);     // OUTRDYIFG
            }
            Evaluate();
        }

        private void Evaluate()
        {
            if(!Bit(ctl1, 0))
            {
                return;
            }
            var vp = Bit(ctl0, 15) ? plus[ctl0 & 7] : 0;
            var vm = Bit(ctl0, 31) ? minus[(ctl0 >> 16) & 7] : 0;
            // reference (REFSRC: 1 VDDA DAC, 2 VREF DAC, 3 VREF, 5 VDDA, 6 internal VREF DAC, 7 internal
            // VREF) replaces the terminal chosen by REFSEL (0: positive, 1: negative)
            var refsrc = (ctl2 >> 3) & 7;
            if(refsrc != 0)
            {
                var source = (refsrc == 1 || refsrc == 5) ? Context.Vdd : Context.Node("VREF", 2.5);
                double vref;
                if(refsrc == 3 || refsrc == 5 || refsrc == 7)
                {
                    vref = source;
                }
                else
                {
                    // DACCTL: DACSW picks the code, otherwise the comparator output does (DACCODE0 while low)
                    var useCode1 = Bit(ctl2, 16) ? Bit(ctl2, 17) : output;
                    var code = useCode1 ? (ctl3 >> 16) & 0xFF : ctl3 & 0xFF;
                    vref = source * code / 255.0;
                }
                if(Bit(ctl2, 7))
                {
                    vm = vref;
                }
                else
                {
                    vp = vref;
                }
            }
            if(Bit(ctl1, 2))
            {
                var t = vp;
                vp = vm;
                vm = t;
            }
            var hyst = ((ctl1 >> 5) & 3) * 0.010;
            var diff = vp - vm;
            var next = output ? diff > -hyst : diff > hyst;
            if(Bit(ctl1, 3))
            {
                next = false;
            }
            var outValue = next ^ Bit(ctl1, 7);
            if(outValue == output)
            {
                return;
            }
            output = outValue;
            var rising = output;
            if(rising != Bit(ctl1, 4))
            {
                SetRaw(0, 1u << 1);     // COMPIFG
                SetRaw(1, 1u << 1);
            }
            else
            {
                SetRaw(0, 1u << 2);     // COMPINVIFG
            }
            DriveSignal("OUT", output);
            Context.RouteInput("COMP" + instance, output);
            foreach(var t in machine.GetPeripheralsOfType<MSPM0_Timer>())
            {
                t.SetSystemInput("COMP" + instance, output);
            }
        }

        private readonly int instance;
        private readonly double[] plus = new double[8], minus = new double[8];
        private uint ctl0, ctl1, ctl2, ctl3;
        private bool output;
    }

    /// <summary>
    /// DAC12 (chapter 20): DATA0 code (12-bit or 8-bit RES, DFM binary/two's complement) to Vout =
    /// Vref x code / (2^res - 1), reference VDDA or VREF (CTL1 REFSP); the output is analog node "DAC0"
    /// (ADC1 channel 0, COMP, OPA inputs). FIFO (CTL2.FIFOEN, 4 entries) drained by the sample timer
    /// (CTL3.STIMEN, STIMCONFIG 500 sps .. 1 Msps) with FIFO level interrupts, DMA trigger
    /// (DMATRIGEN, output EVENT1) below the FIFOTH level and DMADONEIFG; MODRDYIFG when enabled.
    /// Calibration is accepted and ignored (CALCTL.CALON finishes at once).
    /// </summary>
    public class MSPM0_DAC12 : MSPM0_Peripheral
    {
        public MSPM0_DAC12(IMachine machine) : base(machine, 0x2000, 0)
        {
            sampler = new LimitTimer(machine.ClockSource, 1000000, this, "dac", limit: 1000, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            sampler.LimitReached += Sample;
            Reset();
        }

        public double Output { get; private set; }

        public override void OnDmaDone(bool rx)
        {
            SetRaw(0, 1u << 14);
        }

        protected override MSPM0_EventKind[] GroupKinds => new[] { MSPM0_EventKind.Dma, MSPM0_EventKind.None, MSPM0_EventKind.None };

        protected override void ResetRegisters()
        {
            ctl0 = ctl1 = ctl2 = ctl3 = calctl = 0;
            data = 0;
            fifo.Clear();
            sampler.Enabled = false;
            Update();
        }

        protected override uint ReadRegister(long offset)
        {
            switch(offset)
            {
            case 0x1100: return ctl0;
            case 0x1110: return ctl1;
            case 0x1120: return ctl2;
            case 0x1130: return ctl3;
            case 0x1140: return calctl & ~1u;
            case 0x1160: return 0;
            case 0x1200: return data;
            default: return 0;
            }
        }

        protected override void WriteRegister(long offset, uint value)
        {
            switch(offset)
            {
            case 0x1100:
                var was = Bit(ctl0, 0);
                ctl0 = value & 0x00010101;
                if(Bit(ctl0, 0) && !was)
                {
                    SetRaw(0, 1u << 1);     // MODRDYIFG
                }
                break;
            case 0x1110: ctl1 = value & 0x01000303; break;
            case 0x1120: ctl2 = value & 0x01030301; break;
            case 0x1130:
                ctl3 = value & 0xF01;
                if(Bit(ctl3, 0))
                {
                    double[] rates = { 500, 1000, 2000, 4000, 8000, 16000, 100000, 200000, 500000, 1000000 };
                    var r = rates[Math.Min(rates.Length - 1, (int)((ctl3 >> 8) & 0xF))];
                    sampler.Limit = (ulong)Math.Max(1, Math.Round(1e6 / r));
                    sampler.Enabled = true;
                }
                else
                {
                    sampler.Enabled = false;
                }
                break;
            case 0x1140: calctl = value & 3; break;
            case 0x1200:
                if(Bit(ctl2, 0))
                {
                    if(fifo.Count < 4)
                    {
                        fifo.Enqueue(value & 0xFFF);
                    }
                    if(fifo.Count == 4)
                    {
                        SetRaw(0, 1u << 8);     // FIFOFULL
                    }
                }
                else
                {
                    data = value & 0xFFF;
                }
                break;
            }
            Update();
            Levels();
        }

        private void Sample()
        {
            if(!Bit(ctl2, 0))
            {
                return;
            }
            if(fifo.Count == 0)
            {
                SetRaw(0, 1u << 13);    // FIFOURUN
                return;
            }
            data = fifo.Dequeue();
            if(fifo.Count == 0)
            {
                SetRaw(0, 1u << 12);    // FIFOEMPTY
            }
            Update();
            Levels();
        }

        private void Levels()
        {
            if(!Bit(ctl2, 0))
            {
                return;
            }
            if(fifo.Count <= 1)
            {
                SetRaw(0, 1u << 9);     // FIFO1B4
            }
            if(fifo.Count <= 2)
            {
                SetRaw(0, 1u << 10);    // FIFO1B2
            }
            if(fifo.Count <= 3)
            {
                SetRaw(0, 1u << 11);    // FIFO3B4
            }
            var th = (int)((ctl2 >> 8) & 3);
            var level = th == 0 ? 1 : th == 1 ? 2 : 3;
            if(Bit(ctl2, 24) && fifo.Count < level + 1 && fifo.Count < 4)
            {
                SetRaw(1, 1u << 8);
            }
        }

        public override void RetriggerDma()
        {
            Levels();
        }

        private void Update()
        {
            if(!Bit(ctl0, 0))
            {
                Output = 0;
                Context.SetNode("DAC0", 0);
                return;
            }
            var bits = Bit(ctl0, 8) ? 12 : 8;
            var code = (int)data;
            if(Bit(ctl0, 16))
            {
                code = (code << (32 - bits) >> (32 - bits)) + (1 << (bits - 1));    // two's complement
            }
            var vref = Bit(ctl1, 8) ? Context.Node("VREF", 2.5) : Context.Vdd;
            Output = vref * Math.Max(0, Math.Min((1 << bits) - 1, code)) / ((1 << bits) - 1);
            Context.SetNode("DAC0", Output);
        }

        private readonly LimitTimer sampler;
        private readonly Queue<uint> fifo = new Queue<uint>();
        private uint ctl0, ctl1, ctl2, ctl3, calctl, data;
    }

    /// <summary>
    /// OPA (chapter 21): CTL.ENABLE; CFG PSEL/NSEL/MSEL/GAIN. The output (analog node "OPAn") is
    /// the non-inverting input times the PGA gain (1, 2, 4, 8, 16, 32 for GAIN 0-5 in PGA modes) or
    /// the buffer value, clamped to the rails. Non-inverting input: external channel voltages
    /// (<see cref="SetInputVoltage"/>), DAC0, the GPAMP output or the other OPA (by PSEL as in the
    /// device header: 1-2 pins, 3 DAC, ...). STAT.RDY once enabled.
    /// </summary>
    public class MSPM0_OPA : MSPM0_Peripheral
    {
        public MSPM0_OPA(IMachine machine, int instance = 0) : base(machine, 0x2000, 0)
        {
            this.instance = instance;
            Context.AnalogChanged += Update;
            Reset();
        }

        public void SetInputVoltage(int channel, double volts)
        {
            inputs[channel & 0xF] = volts;
            Update();
        }

        protected override void ResetRegisters()
        {
            ctl = cfgbase = cfg = 0;
        }

        protected override uint ReadRegister(long offset)
        {
            switch(offset)
            {
            case 0x1100: return ctl;
            case 0x1104: return cfgbase;
            case 0x1108: return cfg;
            case 0x1118: return Bit(ctl, 0) ? 1u : 0u;
            default: return 0;
            }
        }

        protected override void WriteRegister(long offset, uint value)
        {
            switch(offset)
            {
            case 0x1100: ctl = value & 1; break;
            case 0x1104: cfgbase = value & 5; break;
            case 0x1108: cfg = value & 0xFFFF; break;
            }
            Update();
        }

        private void Update()
        {
            if(updating)
            {
                return;
            }
            updating = true;
            try
            {
                if(!Bit(ctl, 0))
                {
                    Context.SetNode("OPA" + instance, 0);
                    return;
                }
                var psel = (int)((cfg >> 3) & 0xF);
                double vin;
                switch(psel)
                {
                case 3: vin = Context.Node("DAC0"); break;     // DAC12 output
                case 6: vin = Context.Node("GPAMP"); break;
                case 7: vin = Context.Node("OPA" + (1 - instance)); break;
                default: vin = inputs[psel]; break;
                }
                var nsel = (cfg >> 7) & 7;
                var gainSel = (int)((cfg >> 13) & 7);
                var gain = nsel == 0 ? 1.0 : Math.Pow(2, Math.Min(5, gainSel));
                var vout = Math.Max(0, Math.Min(Context.Vdd, vin * gain));
                if(Math.Abs(Context.Node("OPA" + instance, -1) - vout) > 1e-9)
                {
                    Context.SetNode("OPA" + instance, vout);
                }
            }
            finally
            {
                updating = false;
            }
        }

        private readonly int instance;
        private readonly double[] inputs = new double[16];
        private uint ctl, cfgbase, cfg;
        private bool updating;
    }

    /// <summary>
    /// VREF (chapter 23): CTL0 ENABLE, BUFCONFIG (0: 2.5 V, 1: 1.4 V), SHMODE, COMP_VREF_ENABLE;
    /// CTL1.READY once enabled. The reference is analog node "VREF".
    /// </summary>
    public class MSPM0_VREF : MSPM0_Peripheral
    {
        public MSPM0_VREF(IMachine machine) : base(machine, 0x2000, 0)
        {
            Reset();
        }

        protected override void ResetRegisters()
        {
            ctl0 = ctl2 = clkdiv = clksel = 0;
            Context.SetNode("VREF", 0);
        }

        protected override uint ReadRegister(long offset)
        {
            switch(offset)
            {
            case 0x1000: return clkdiv;
            case 0x1008: return clksel;
            case 0x1100: return ctl0;
            case 0x1104: return Bit(ctl0, 0) ? 1u : 0u;
            case 0x1108: return ctl2;
            default: return 0;
            }
        }

        protected override void WriteRegister(long offset, uint value)
        {
            switch(offset)
            {
            case 0x1000: clkdiv = value & 7; break;
            case 0x1008: clksel = value & 0xE; break;
            case 0x1100:
                ctl0 = value & 0x183;
                Context.SetNode("VREF", Bit(ctl0, 0) ? (Bit(ctl0, 7) ? 1.4 : 2.5) : 0);
                break;
            case 0x1108: ctl2 = value; break;
            }
        }

        private uint ctl0, ctl2, clkdiv, clksel;
    }
}
