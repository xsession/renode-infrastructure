//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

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
    /// F28004x analog subsystem (0x5D700, 0x100 words) and the analog pins. Input voltages are IADC channels in
    /// microvolts: 0-15 ADCINA0-15, 16-31 ADCINB0-15, 32-47 ADCINC0-15, 48-54 PGA1_IN-PGA7_IN. Pins with several names
    /// (A2/B6/PGA1_OF, A0/B15/C15/DACA_OUT, ...) can be set through any of them; the first one that is not 0 V counts.
    /// The ADCs, comparators, amplifiers and DACs read their inputs through <see cref="Channel"/>.
    ///
    /// ANAREFCTL selects the reference of each ADC: internal 3.3 V range (1.65 V reference) or 2.5 V, or external
    /// (<see cref="ExternalReference"/>). The temperature sensor is ADCINB14 (<see cref="Temperature"/>), needs TSNSCTL.ENABLE and
    /// follows the slope and offset that the OTP constants of <see cref="C2000_F28004x_BootROM"/> describe.
    /// The DC-DC converter reports a working inductor. The comparator input multiplexers (CMPxxMXSEL) work; locks are kept.
    /// </summary>
    public class C2000_F28004x_Analog : C2000_Peripheral, IADC
    {
        public C2000_F28004x_Analog(IMachine machine, double externalReference = 3.0, double supply = 3.3) : base(machine, 0x100)
        {
            ExternalReference = externalReference;
            Vdda = supply;
            ADCContainer = new SimpleContainerHelper<IRESDSampleSource<VoltageSample>>(machine, this);
            this.RegisterDefaultChildren(machine);
            foreach(var group in Shared)
            {
                foreach(var channel in group)
                {
                    names[channel] = group;
                }
            }
            Reset();
        }

        public int ADCChannelCount => 55;
        public SimpleContainerHelper<IRESDSampleSource<VoltageSample>> ADCContainer { get; }

        /// <summary>VREFHI (V) with an external reference.</summary>
        public double ExternalReference { get; set; }

        /// <summary>Analog supply (V).</summary>
        public double Vdda { get; set; }

        /// <summary>Die temperature in degrees Celsius.</summary>
        public double Temperature { get; set; } = 25;

        /// <summary>Slope (counts per K x 4096) and offset (counts at 0 degrees C) of the sensor at a 2.5 V reference.</summary>
        public const int TemperatureSlope = 7200, TemperatureOffset = 1640;

        public C2000_PGA[] Amplifiers { get; } = new C2000_PGA[8];
        public C2000_BufferedDAC DacA { get; set; }
        public C2000_BufferedDAC DacB { get; set; }

        /// <summary>Voltage at ADC input <paramref name="channel"/> (0-54, see the class description) in volts.</summary>
        public double Channel(int channel)
        {
            if(channel < 0 || channel >= ADCChannelCount)
            {
                return 0;
            }
            switch(channel)
            {
            case 13: case 29: case 45:
                return 0;                       // VREFLO
            case 30:
                return Bit(regs[0x60], 0)
                    ? (TemperatureOffset + Temperature * TemperatureSlope / 4096.0 + 0.5) * 2.5 / 4096 : 0;
            case 0: case 31: case 47:
                if(DacA != null && DacA.Enabled) { return DacA.Voltage; }
                break;
            case 1:
                if(DacB != null && DacB.Enabled) { return DacB.Voltage; }
                break;
            }
            if(AmplifierOutput.TryGetValue(channel, out var n))
            {
                return Amplifiers[n]?.Voltage ?? 0;
            }
            if(!names.TryGetValue(channel, out var group))
            {
                return this.GetVoltage(channel) / 1e6;
            }
            foreach(var name in group)
            {
                var v = this.GetVoltage(name);
                if(v != 0)
                {
                    return v / 1e6;
                }
            }
            // a filtered amplifier output drives its pin
            var filter = Array.IndexOf(FilterPins, group[0]) + 1;
            return filter > 0 && Amplifiers[filter] != null && Amplifiers[filter].Filtered ? Amplifiers[filter].Voltage : 0;
        }

        /// <summary>Full-scale input voltage of ADC 0-2.</summary>
        public double Reference(int adc)
        {
            return Bit(regs[0x68], adc) ? ExternalReference : Bit(regs[0x68], 8 + adc) ? 2.5 : 3.3;
        }

        /// <summary>Positive input voltage of comparator n (1-7), high or low side.</summary>
        public double ComparatorPositive(int n, bool high)
        {
            var mux = high ? 0x82 : 0x84;
            var value = regs[mux] | ((uint)regs[mux + 1] << 16);
            var select = (int)(value >> (n <= 5 ? 3 * (n - 1) : 16 + 3 * (n - 6))) & 7;
            switch(select)
            {
            case 2: return Channel(47 + n);
            case 4: return Amplifiers[n]?.Voltage ?? 0;
            case 0: case 1: case 3: return Channel(ComparatorInputs[n - 1, select]);
            default: return 0;
            }
        }

        /// <summary>Negative input pin voltage of comparator n.</summary>
        public double ComparatorNegative(int n, bool high)
        {
            return Channel(ComparatorInputs[n - 1, Bit(regs[high ? 0x86 : 0x87], n - 1) ? 1 : 3]);
        }

        public override void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[0x68] = 0x0007;        // external references
        }

        protected override ushort Read(int word)
        {
            return word == 0x7A ? (ushort)(Bit(regs[0x78], 0) ? 3 : 1) : regs[word];
        }

        protected override void Write(int word, ushort value)
        {
            if(!Eallow || word == 0x7A || word == 0x7B)
            {
                return;
            }
            if(word == 0x8E)
            {
                regs[word] |= value;
                return;
            }
            var locked = word == 0x60 ? 0 : word == 0x68 ? 1 : word == 0x70 ? 2 : word == 0x78 ? 3 : word == 0x82 || word == 0x83 ? 5
                : word == 0x84 || word == 0x85 ? 6 : word == 0x86 ? 7 : word == 0x87 ? 8 : -1;
            if(locked < 0 || !Bit(regs[0x8E], locked))
            {
                regs[word] = value;
            }
        }

        private static readonly int[][] Shared =
        {
            new[] { 0, 31, 47 }, new[] { 2, 22 }, new[] { 4, 24 }, new[] { 18, 38 }, new[] { 20, 40 }, new[] { 10, 17, 42 }, new[] { 6 }, new[] { 8 }
        };

        /// <summary>First channel of the pin that carries PGAn_OF.</summary>
        private static readonly int[] FilterPins = { 2, 4, 18, 20, 6, 8, 10 };

        /// <summary>ADC channels connected to amplifier outputs inside the chip.</summary>
        private static readonly Dictionary<int, int> AmplifierOutput = new Dictionary<int, int>
        {
            { 11, 1 }, { 23, 1 }, { 12, 2 }, { 25, 2 }, { 26, 3 }, { 39, 3 }, { 27, 4 }, { 41, 4 }, { 14, 5 }, { 15, 6 }, { 28, 7 }, { 43, 7 }
        };

        /// <summary>Inputs 0, 1, (2 PGAn_IN), 3 of the comparators.</summary>
        private static readonly int[,] ComparatorInputs =
        {
            { 2, 32, -1, 3 }, { 4, 33, -1, 5 }, { 18, 34, -1, 19 }, { 20, 35, -1, 21 }, { 6, 36, -1, 7 }, { 8, 37, -1, 9 }, { 10, 46, -1, 16 }
        };

        private readonly Dictionary<int, int[]> names = new Dictionary<int, int[]>();
        private readonly ushort[] regs = new ushort[0x100];
    }

    /// <summary>
    /// ADC type 4 in 12-bit mode (F28004x; control block 0x7400/0x7480/0x7500, 0x80 words). Number <c>index</c> is 0-2 for A-C.
    ///
    /// 16 SOCs with ACQPS (SYSCLK cycles), CHSEL and TRIGSEL (GPIO input = code: 1-3 CPU timers, 4 ADCEXTSOC,
    /// 5 + 2(n-1) / 6 + 2(n-1) ePWMn SOCA/SOCB), software start, restart by ADCINT1/2, high-priority and round-robin order and
    /// burst mode. A conversion takes 10.5 ADCCLK after the sample window. Interrupts come at its end
    /// (INTPULSEPOS = 1) or at the end of the sample window (0: the result follows 10.5 ADCCLK later), with overflow and
    /// continuous mode. Four post-processing blocks: offset correction, reference, two's complement, limits, zero
    /// crossing, delay stamps. EVT is the event interrupt, EVT1-4 are the levels to the ePWM X-BAR.
    /// Not modelled: the open/short detection divider (OSDETECT is stored), INL trim, and noise.
    /// </summary>
    public class C2000_ADC4 : C2000_Peripheral, IGPIOReceiver
    {
        public C2000_ADC4(IMachine machine, C2000_F28004x_Analog analog, int index) : base(machine, 0x80)
        {
            this.analog = analog;
            this.index = index;
            for(var i = 0; i < 4; i++)
            {
                ints[i] = new GPIO();
                events[i] = new GPIO();
            }
            EVT = new GPIO();
            converter = new LimitTimer(machine.ClockSource, 1000000000, this, "adc", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            converter.LimitReached += Step;
            Reset();
        }

        public GPIO INT1 => ints[0];
        public GPIO INT2 => ints[1];
        public GPIO INT3 => ints[2];
        public GPIO INT4 => ints[3];
        public GPIO EVT { get; }
        public GPIO EVT1 => events[0];
        public GPIO EVT2 => events[1];
        public GPIO EVT3 => events[2];
        public GPIO EVT4 => events[3];

        /// <summary>Word n of the result block (RESULT0-15, then PPB1-4 results, 32 bits each).</summary>
        public ushort Result(int word)
        {
            return word < 16 ? results[word] : word < 24 ? (ushort)(ppbResult[(word - 16) / 2] >> (16 * (word & 1))) : (ushort)0;
        }

        public override void Reset()
        {
            Array.Clear(r, 0, r.Length);
            Array.Clear(results, 0, results.Length);
            Array.Clear(ppbResult, 0, 4);
            r[SocPri] = 0x0200;             // RRPOINTER 16: SOC0 first
            r[0x3A] = 0x0004;               // type 4
            r[0x3B] = 0;
            intFlag = intOverflow = flags = overflow = 0;
            converting = -1;
            sampling = false;
            converter.Enabled = false;
            foreach(var e in events)
            {
                e.Unset();
            }
        }

        public void OnGPIO(int number, bool value)
        {
            if(!value || number <= 0 || number > 0x1F || !Clocked)
            {
                return;
            }
            for(var s = 0; s < 16; s++)
            {
                if(((r[Soc0 + 2 * s + 1] >> 4) & 0x1F) == number && !(Bit(r[2], 15) && s >= High))
                {
                    Request(s);
                }
            }
            if(Bit(r[2], 15) && (r[2] & 0x3F) == number)
            {
                RequestBurst();
            }
            Schedule();
        }

        protected override ushort Read(int word)
        {
            switch(word)
            {
            case 0: return (ushort)(r[0] | (converting >= 0 ? 0x2000 | (converting << 8) : 0));
            case 0x03: return intFlag;
            case 0x05: return intOverflow;
            case 0x0C: return flags;
            case 0x0E: return overflow;
            case 0x04: case 0x06: case 0x0D: case 0x0F: case 0x32: return 0;
            case 0x39: return FreeCount;
            default: return r[word];
            }
        }

        protected override void Write(int word, ushort value)
        {
            switch(word)
            {
            case 0x04:
                intFlag &= (ushort)~value;
                return;
            case 0x06: intOverflow &= (ushort)~value; return;
            case 0x0D:
                for(var s = 0; s < 16; s++)
                {
                    if(Bit(value, s))
                    {
                        Request(s);
                    }
                }
                Schedule();
                return;
            case 0x0F: overflow &= (ushort)~value; return;
            case 0x32:
                r[0x30] &= (ushort)~value;
                UpdateEvents();
                return;
            case 0x03: case 0x05: case 0x0C: case 0x0E: case 0x30: case 0x39: case 0x3A:
                return;
            }
            var block = word >= Ppb && word < Ppb + 0x20;
            if((!Eallow && !(block && ((word & 7) == 3))) || (block && (word & 7) == 1))
            {
                return;             // everything else is EALLOW protected, besides OFFREF
            }
            switch(word)
            {
            case 0: r[0] = (ushort)(value & 0x84); Schedule(); break;
            case 1: r[1] = (ushort)(value & 0xF); break;
            case 2: r[2] = (ushort)(value & 0x8F3F); break;
            case SocPri:
                r[SocPri] = (ushort)((r[SocPri] & 0x3E0) | (value & 0x1F));
                break;
            default: r[word] = value; break;
            }
        }

        private int High => Math.Min(16, r[SocPri] & 0x1F);

        private ushort FreeCount => (ushort)((ulong)(Now * SysClk) & 0xFFF);

        private double Now => machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds;

        private void Request(int s)
        {
            if(Bit(flags, s))
            {
                overflow |= (ushort)(1 << s);
            }
            else
            {
                for(var p = 0; p < 4; p++)
                {
                    if((r[Ppb + 8 * p] & 0xF) == s)
                    {
                        requestTime[p] = FreeCount;
                        r[Ppb + 8 * p + 7] = (ushort)((r[Ppb + 8 * p + 7] & 0xF) | (requestTime[p] << 4));
                    }
                }
            }
            flags |= (ushort)(1 << s);
        }

        private void RequestBurst()
        {
            var size = ((r[2] >> 8) & 0xF) + 1;
            var rr = (r[SocPri] >> 5) & 0x1F;
            var s = rr >= 16 ? High : rr + 1;
            for(var n = 0; n < size && High < 16; n++, s++)
            {
                if(s > 15)
                {
                    s = High;
                }
                Request(s);
            }
        }

        private int Next()
        {
            for(var s = 0; s < High; s++)
            {
                if(Bit(flags, s))
                {
                    return s;
                }
            }
            var rr = (r[SocPri] >> 5) & 0x1F;
            for(var k = 0; k < 16; k++)
            {
                var s = ((rr >= 16 ? High : rr + 1) + k) % 16;
                if(s >= High && Bit(flags, s))
                {
                    return s;
                }
            }
            return -1;
        }

        private void Schedule()
        {
            if(converting >= 0 || !Bit(r[0], 7))
            {
                return;
            }
            var s = Next();
            if(s < 0)
            {
                return;
            }
            converting = s;
            flags &= (ushort)~(1 << s);
            if(s >= High)
            {
                r[SocPri] = (ushort)((r[SocPri] & 0x1F) | (s << 5));
            }
            for(var p = 0; p < 4; p++)
            {
                if((r[Ppb + 8 * p] & 0xF) == s)
                {
                    r[Ppb + 8 * p + 1] = (ushort)((FreeCount - requestTime[p]) & 0xFFF);
                }
            }
            var sample = ((r[Soc0 + 2 * s] & 0x1FF) + 1) / Math.Max(1.0, SysClk);
            var divider = (r[1] & 0xF) == 0 ? 1 : ((r[1] & 0xF) + 2) / 2.0;
            conversion = 10.5 * divider / Math.Max(1.0, SysClk);
            sampling = !Bit(r[0], 2);       // an early interrupt pulse needs a step of its own
            Start(sampling ? sample : sample + conversion);
        }

        private void Start(double seconds)
        {
            converter.Limit = (ulong)Math.Max(1, Math.Round(seconds * 1e9));
            converter.Value = 0;
            converter.Enabled = true;
        }

        private void Step()
        {
            converter.Enabled = false;
            var s = converting;
            if(s < 0)
            {
                return;
            }
            if(sampling)
            {
                sampling = false;
                voltage = Sample(s);
                Start(conversion);
                EndOfConversion(s);
                return;
            }
            if(Bit(r[0], 2))
            {
                voltage = Sample(s);
            }
            converting = -1;
            Store(s);
            if(Bit(r[0], 2))
            {
                EndOfConversion(s);
            }
            Schedule();
        }

        private double Sample(int s)
        {
            var channel = ((r[Soc0 + 2 * s] >> 15) & 1) | ((r[Soc0 + 2 * s + 1] & 7) << 1);
            return analog.Channel(16 * index + channel);
        }

        private void Store(int s)
        {
            var counts = (int)Math.Floor(4096.0 * voltage / Math.Max(1e-6, analog.Reference(index)) + 1e-6) + (sbyte)(r[0x3B] & 0xFF);
            for(var p = 0; p < 4; p++)
            {
                if((r[Ppb + 8 * p] & 0xF) == s && (r[Ppb + 8 * p + 2] & 0x3FF) != 0)
                {
                    var offset = r[Ppb + 8 * p + 2] & 0x3FF;
                    counts = Math.Max(0, Math.Min(4095, counts)) - (offset >= 0x200 ? offset - 0x400 : offset);
                    break;
                }
            }
            counts = Math.Max(0, Math.Min(4095, counts));
            results[s] = (ushort)counts;
            for(var p = 0; p < 4; p++)
            {
                var b = Ppb + 8 * p;
                if((r[b] & 0xF) != s)
                {
                    continue;
                }
                var value = counts - r[b + 3];
                if(Bit(r[b], 4))
                {
                    value = -value;
                }
                var before = (int)ppbResult[p];
                ppbResult[p] = (uint)value;
                var status = 0;
                if(value > Limit(r[b + 4], r[b + 5]))
                {
                    status |= 1;
                }
                if(value < Limit(r[b + 6], r[b + 7]))
                {
                    status |= 2;
                }
                if((before < 0) != (value < 0))
                {
                    status |= 4;
                }
                if(Bit(r[b], 5))
                {
                    r[0x30] &= (ushort)~(3 << (4 * p));     // cycle-by-cycle: the limits clear themselves
                }
                var old = r[0x30];
                r[0x30] |= (ushort)(status << (4 * p));
                if((r[0x30] & ~old & r[0x36] & (7 << (4 * p))) != 0)
                {
                    EVT.Blink();
                }
            }
            UpdateEvents();
        }

        private static int Limit(ushort low, ushort high) => Bit(high, 0) ? low - 0x10000 : low;

        private void UpdateEvents()
        {
            for(var p = 0; p < 4; p++)
            {
                events[p].Set(((r[0x30] & r[0x34]) >> (4 * p) & 7) != 0);
            }
        }

        private void EndOfConversion(int s)
        {
            for(var n = 0; n < 4; n++)
            {
                var select = r[7 + n / 2] >> (8 * (n % 2));
                if((select & 0xF) != s || !Bit((uint)select, 5))
                {
                    continue;
                }
                if(Bit(intFlag, n))
                {
                    intOverflow |= (ushort)(1 << n);
                    if(!Bit((uint)select, 6))
                    {
                        continue;
                    }
                }
                intFlag |= (ushort)(1 << n);
                ints[n].Blink();
                for(var t = 0; n < 2 && t < 16; t++)
                {
                    if(((r[0xA + t / 8] >> (2 * (t % 8))) & 3) == n + 1)
                    {
                        Request(t);
                    }
                }
            }
        }

        private readonly ushort[] r = new ushort[0x80], results = new ushort[16];
        private readonly uint[] ppbResult = new uint[4];
        private readonly ushort[] requestTime = new ushort[4];
        private ushort intFlag, intOverflow, flags, overflow;
        private int converting;
        private bool sampling;
        private double conversion, voltage;
        private readonly int index;
        private readonly GPIO[] ints = new GPIO[4], events = new GPIO[4];
        private readonly C2000_F28004x_Analog analog;
        private readonly LimitTimer converter;

        private const int SocPri = 0x09, Soc0 = 0x10, Ppb = 0x40;
    }

    /// <summary>Result registers of a type 4 ADC (0x0B00, 0x0B20, 0x0B40), read only.</summary>
    public class C2000_ADC4Results : C2000_Peripheral
    {
        public C2000_ADC4Results(IMachine machine, C2000_ADC4 adc) : base(machine, 0x20)
        {
            this.adc = adc;
        }

        public override void Reset()
        {
        }

        protected override ushort Read(int word) => adc.Result(word);

        protected override void Write(int word, ushort value)
        {
        }

        private readonly C2000_ADC4 adc;
    }

    /// <summary>Programmable gain amplifier n (1-7): gain 3, 6, 12, 24 from PGAn_IN, output filter resistor to the PGAn_OF pin.</summary>
    public class C2000_PGA : C2000_Peripheral
    {
        public C2000_PGA(IMachine machine, C2000_F28004x_Analog analog, int index) : base(machine, 0x10)
        {
            this.analog = analog;
            this.index = index;
            analog.Amplifiers[index] = this;
            Reset();
        }

        public bool Filtered => Bit(r[0], 0) && ((r[0] >> 1) & 0xF) != 0;

        public double Voltage => Bit(r[0], 0)
            ? Math.Max(0, Math.Min(analog.Vdda, analog.Channel(47 + index) * (3 << Math.Min(3, r[0] >> 5)))) : 0;

        public override void Reset()
        {
            Array.Clear(r, 0, r.Length);
        }

        protected override ushort Read(int word) => r[word];

        protected override void Write(int word, ushort value)
        {
            if(Eallow && (word == 0 ? !Bit(r[2], 0) : word < 8 && word != 2))
            {
                r[word] = word == 0 ? (ushort)(value & 0xFF) : value;
            }
            else if(Eallow && word == 2)
            {
                r[2] |= value;
            }
        }

        private readonly ushort[] r = new ushort[0x10];
        private readonly int index;
        private readonly C2000_F28004x_Analog analog;
    }

    /// <summary>
    /// Buffered 12-bit DAC A (<c>index</c> 0, pin A0/B15/C15) or B (1, pin A1). The value is loaded at once or at the
    /// ePWM sync pulse SYNCSEL selects (GPIO input n: EPWMn SYNCPER). The reference is the VDAC pin (B3) or VREFHI of ADC A
    /// (B for DAC B), the latter with gain 1 (MODE 0) or 2 (MODE 1).
    /// </summary>
    public class C2000_BufferedDAC : C2000_Peripheral, IGPIOReceiver
    {
        public C2000_BufferedDAC(IMachine machine, C2000_F28004x_Analog analog, int index) : base(machine, 0x10)
        {
            this.analog = analog;
            if(index == 0)
            {
                analog.DacA = this;
            }
            else
            {
                analog.DacB = this;
            }
            Reset();
        }

        public bool Enabled => Bit(r[4], 0);

        public double Voltage
        {
            get
            {
                // internal reference: 1.65 V x 2 or 2.5 V
                var reference = Bit(r[1], 0) ? Math.Min(analog.Vdda, analog.Reference(0)) : analog.Channel(19);
                if(Bit(r[1], 0) && Math.Abs(reference - 3.3) < 1e-6)
                {
                    reference = Bit(r[1], 1) ? 3.3 : 1.65;
                }
                else if(Bit(r[1], 1))
                {
                    reference *= 2;
                }
                return Math.Min(analog.Vdda, r[2] * reference / 4096);
            }
        }

        public override void Reset()
        {
            Array.Clear(r, 0, r.Length);
        }

        public void OnGPIO(int number, bool value)
        {
            if(value && Bit(r[1], 2) && ((r[1] >> 4) & 0xF) + 1 == number)
            {
                r[2] = r[3];
            }
        }

        protected override ushort Read(int word) => r[word];

        protected override void Write(int word, ushort value)
        {
            switch(word)
            {
            case 1: if(Eallow && !Bit(r[5], 0)) { r[1] = (ushort)(value & 0xF7); } break;
            case 3:
                if(!Bit(r[5], 1))
                {
                    r[3] = (ushort)(value & 0xFFF);
                    if(!Bit(r[1], 2))
                    {
                        r[2] = r[3];
                    }
                }
                break;
            case 4: if(Eallow && !Bit(r[5], 2)) { r[4] = (ushort)(value & 1); } break;
            case 5: if(Eallow && value >> 12 == 0xA) { r[5] |= (ushort)(value & 7); } break;
            case 6: if(Eallow) { r[6] = value; } break;
            }
        }

        private readonly ushort[] r = new ushort[0x10];
        private readonly C2000_F28004x_Analog analog;
    }

    /// <summary>
    /// Comparator subsystem n (CMPSS1-7): two comparators (H, L) with 12-bit reference DACs (VDDA or the VDAC pin), ramp
    /// generator for the high side, digital filters, latches, and the CTRIPx and CTRIPOUTx output selection.
    /// GPIO input n is the SYNCPER pulse of EPWMn (DAC load, ramp start, latch clear).
    ///
    /// The inputs are compared every <c>samplePeriodUs</c> microseconds and whenever the DACs change; a running ramp
    /// crosses its input at the exact time. The filter output follows THRESH + 1 filter clocks after an input change.
    /// Hysteresis is stored only, and the ramp's blanking (BLANKEN) is not modelled.
    /// </summary>
    public class C2000_CMPSS : C2000_Peripheral, IGPIOReceiver
    {
        public C2000_CMPSS(IMachine machine, C2000_F28004x_Analog analog, int index, double samplePeriodUs = 1.0) : base(machine, 0x20)
        {
            this.analog = analog;
            this.index = index;
            CTRIPH = new GPIO();
            CTRIPL = new GPIO();
            CTRIPOUTH = new GPIO();
            CTRIPOUTL = new GPIO();
            sampler = new LimitTimer(machine.ClockSource, 1000000000, this, "cmp", limit: (ulong)Math.Max(1, samplePeriodUs * 1000),
                direction: Direction.Ascending, workMode: WorkMode.Periodic, eventEnabled: true);
            sampler.LimitReached += Compare;
            Reset();
        }

        public GPIO CTRIPH { get; }
        public GPIO CTRIPL { get; }
        public GPIO CTRIPOUTH { get; }
        public GPIO CTRIPOUTL { get; }

        public override void Reset()
        {
            Array.Clear(r, 0, r.Length);
            Array.Clear(raw, 0, 2);
            Array.Clear(filtered, 0, 2);
            Array.Clear(latched, 0, 2);
            filterSequence[0]++;
            filterSequence[1]++;
            rampSequence++;
            rampStart = -1;
            sampler.Enabled = false;
            UpdateOutputs();
        }

        public void OnGPIO(int number, bool value)
        {
            if(!value || !Clocked)
            {
                return;
            }
            var sync = number - 1;
            if(Bit(r[3], 2) && ((r[4] >> 1) & 0xF) == sync) { latched[0] = false; }
            if(Bit(r[3], 10) && ((r[4] >> 1) & 0xF) == sync) { latched[1] = false; }
            if(((r[4] >> 1) & 0xF) == sync)
            {
                if(Bit(r[4], 7))
                {
                    r[7] = r[6];
                    r[0x13] = r[0x12];
                }
                if(Bit(r[4], 0))
                {
                    StartRamp();
                }
            }
            Compare();
        }

        protected override ushort Read(int word)
        {
            switch(word)
            {
            case 2:
                Compare();
                return (ushort)((filtered[0] ? 1 : 0) | (latched[0] ? 2 : 0) | (filtered[1] ? 0x100 : 0) | (latched[1] ? 0x200 : 0));
            case 0x10: return Ramp;
            default: return r[word];
            }
        }

        protected override void Write(int word, ushort value)
        {
            switch(word)
            {
            case 6: case 0x12:
                r[word] = (ushort)(value & 0xFFF);
                if(!Bit(r[4], 7))
                {
                    r[word + 1] = r[word];
                }
                Compare();
                return;
            case 0x0A: r[0x0A] = value; return;
            case 0x0E: r[0x0E] = value; return;
            case 0x15: r[0x15] = (ushort)(value & 0x1FFF); return;
            case 2: case 7: case 8: case 0xC: case 0x10: case 0x13: case 0x14:
                return;
            }
            if(!Eallow)
            {
                return;
            }
            if(word == 3)
            {
                r[3] = (ushort)(value & 0x404);
                if(Bit(value, 1)) { latched[0] = false; }
                if(Bit(value, 9)) { latched[1] = false; }
                Compare();
                return;
            }
            r[word] = value;
            if(word == 0x18 && Bit(value, 15) || word == 0x16 && Bit(value, 15))
            {
                // FILINIT: all samples become the current input
                var side = word == 0x18 ? 0 : 1;
                filterSequence[side]++;
                filtered[side] = raw[side];
                r[word] &= 0x7FFF;
            }
            if(word == 0)
            {
                sampler.Enabled = Bit(value, 15);
            }
            Compare();
        }

        private double Reference => Bit(r[4], 5) ? analog.Channel(19) : analog.Vdda;

        private double Now => machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds;

        /// <summary>Present value of the ramp (16 bits; the DAC uses the upper 12).</summary>
        private ushort Ramp
        {
            get
            {
                if(rampStart < 0)
                {
                    return r[8];
                }
                var cycles = Math.Max(0, Now - rampStart) * SysClk;
                return (ushort)Math.Max(0, r[8] - cycles * r[0xC]);
            }
        }

        private void StartRamp()
        {
            r[8] = r[0xA];
            r[0xC] = r[0xE];
            r[0x14] = r[0x15];
            rampStart = Now + r[0x14] / Math.Max(1.0, SysClk);
            var sequence = ++rampSequence;
            if(r[0xC] == 0 || Bit(r[0], 0))
            {
                return;
            }
            // the time the ramp meets the input as it is now
            var target = analog.ComparatorPositive(index, true) / Math.Max(1e-6, Reference) * 65536;
            var cycles = Math.Max(0, (r[8] - target) / r[0xC]) + 16.0 / r[0xC];
            if(target > 0)
            {
                machine.ScheduleAction(TimeInterval.FromSeconds(r[0x14] / Math.Max(1.0, SysClk) + cycles / Math.Max(1.0, SysClk)), _ =>
                {
                    if(sequence == rampSequence)
                    {
                        Compare();
                    }
                });
            }
        }

        private void Compare()
        {
            if(!Bit(r[0], 15))
            {
                UpdateOutputs();
                return;
            }
            for(var side = 0; side < 2; side++)
            {
                var high = side == 0;
                var shift = 8 * side;
                var dac = high && Bit(r[4], 0) ? Ramp >> 4 : r[high ? 7 : 0x13];
                var negative = Bit(r[0], shift) ? analog.ComparatorNegative(index, high) : dac * Reference / 4096;
                var value = (analog.ComparatorPositive(index, high) > negative) ^ Bit(r[0], shift + 1);
                if(value == raw[side])
                {
                    continue;
                }
                raw[side] = value;
                if(value && high && Bit(r[4], 0))
                {
                    rampStart = -1;         // the trip resets the ramp
                    rampSequence++;
                }
                var sequence = ++filterSequence[side];
                var control = r[high ? 0x18 : 0x16];
                var delay = (((control >> 9) & 0x1F) + 1) * ((r[high ? 0x19 : 0x17] & 0x3FF) + 1) / Math.Max(1.0, SysClk);
                var which = side;
                machine.ScheduleAction(TimeInterval.FromSeconds(Math.Max(1e-9, delay)), _ =>
                {
                    if(sequence == filterSequence[which])
                    {
                        filtered[which] = value;
                        UpdateOutputs();
                    }
                });
            }
            UpdateOutputs();
        }

        private void UpdateOutputs()
        {
            for(var side = 0; side < 2; side++)
            {
                latched[side] |= filtered[side];
                var on = Bit(r[0], 15);
                var level = new[] { on && raw[side], on && raw[side], filtered[side], latched[side] };
                var async = Bit(r[0], side == 0 ? 6 : 14) && on && raw[side];
                var trip = level[(r[0] >> (2 + 8 * side)) & 3] || async;
                var output = level[(r[0] >> (4 + 8 * side)) & 3] || async;
                var t = side == 0 ? CTRIPH : CTRIPL;
                var o = side == 0 ? CTRIPOUTH : CTRIPOUTL;
                if(t.IsSet != trip) { t.Set(trip); }
                if(o.IsSet != output) { o.Set(output); }
            }
        }

        private readonly ushort[] r = new ushort[0x20];
        private readonly bool[] raw = new bool[2], filtered = new bool[2], latched = new bool[2];
        private readonly int[] filterSequence = new int[2];
        private int rampSequence;
        private double rampStart = -1;
        private readonly int index;
        private readonly C2000_F28004x_Analog analog;
        private readonly LimitTimer sampler;
    }
}
