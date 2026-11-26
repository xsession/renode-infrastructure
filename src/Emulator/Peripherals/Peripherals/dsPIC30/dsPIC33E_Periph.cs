//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Sensor;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>
    /// dsPIC33E output compare with its own timer (DS70616 section 15 / DS70005159), 10 bytes:
    /// OCxCON1 (OCTSEL clock: 000 T2, 001 T3, 010 T4, 011 T5, 100 T1, 111 Fp; ENFLTA-C, OCFLTA-C, TRIGMODE,
    /// OCM), OCxCON2 (FLTMD, FLTOUT, FLTTRIEN, OCINV, OC32, OCTRIG, TRIGSTAT, OCTRIS, SYNCSEL), OCxRS, OCxR,
    /// OCxTMR. OCxTMR counts the selected clock; it restarts when it reaches OCxRS (SYNCSEL 11111, the
    /// usual PWM period), on the period match of Timer1-5 (SYNCSEL 01011-01111, timers given as
    /// <c>timer23</c>/<c>timer45</c>), or wraps at 0xFFFF (no sync source).
    /// Modes: 001/010 single compare (OCx set/cleared at OCxR), 011 toggle at OCxR, 100/101 double compare
    /// (set at OCxR, cleared at OCxRS; single shot / continuous), 110 edge-aligned PWM (set at the period
    /// start, cleared at OCxR), 111 center-aligned PWM (set at OCxR, cleared at OCxRS). OCINV inverts the
    /// output (output <c>Pin</c>, to the pin select); IRQ pulses at the compare event (PWM: the period
    /// start). Faults, OC32 cascading and trigger mode (OCTRIG) are stored only.
    /// </summary>
    public class dsPIC33E_OutputCompare : dsPIC30_Sfr
    {
        public dsPIC33E_OutputCompare(IMachine machine, IdsPIC_System system = null, dsPIC30_TimerPair timer23 = null,
            dsPIC30_TimerPair timer45 = null, ulong frequency = 60000000) : base(machine, 10)
        {
            this.system = system;
            this.timer23 = timer23;
            this.timer45 = timer45;
            this.frequency = frequency;
            IRQ = new GPIO();
            Pin = new GPIO();
            // periodic: the limit is set again at every event (a one-shot timer would disable itself after
            // the callback that scheduled the next point)
            ev = new LimitTimer(machine.ClockSource, 1000000, this, "oc", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            ev.LimitReached += OnEvent;
            if(timer23 != null)
            {
                timer23.PeriodMatch += s => SyncFrom(s == 0 ? 0x0C : 0x0D);
            }
            if(timer45 != null)
            {
                timer45.PeriodMatch += s => SyncFrom(s == 0 ? 0x0E : 0x0F);
            }
            if(system != null)
            {
                system.ClockChanged += _ => ScheduleFrom(Counter() % Period);
            }
            Reset();
        }

        public GPIO IRQ { get; }
        public GPIO Pin { get; }

        public override void Reset()
        {
            con1 = 0;
            con2 = 0x000C;
            rs = r = 0;
            segStart = 0;
            output = false;
            ev.Enabled = false;
            Drive();
        }

        protected override ushort Read(long offset)
        {
            switch(offset)
            {
            case 0: return con1;
            case 2: return con2;
            case 4: return rs;
            case 6: return r;
            case 8: return (ushort)Counter();
            default: return 0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            var c = Counter();
            switch(offset)
            {
            case 0:
            {
                var oldMode = Mode;
                con1 = (ushort)(Merge(con1, value, mask) & 0x3FFF);
                if(Mode != oldMode)
                {
                    c = 0;
                    output = Mode == 2;     // 010 initialises high, the others low
                    shotDone = false;
                    if(Mode >= 6)
                    {
                        PeriodStart();
                    }
                    Drive();
                }
                break;
            }
            case 2: con2 = (ushort)(Merge(con2, value, mask) & 0xF1FF); Drive(); break;
            case 4: rs = Merge(rs, value, mask); break;
            case 6: r = Merge(r, value, mask); break;
            case 8: c = Merge((ushort)c, value, mask); break;
            }
            ScheduleFrom(c % Period);
        }

        private int Mode => con1 & 7;
        private int SyncSel => con2 & 0x1F;
        private bool SelfSync => SyncSel == 0x1F;

        private double Clock
        {
            get
            {
                switch((con1 >> 10) & 7)
                {
                case 0: return timer23?.TickFrequency(0) ?? Fcy;
                case 1: return timer23?.TickFrequency(1) ?? Fcy;
                case 2: return timer45?.TickFrequency(0) ?? Fcy;
                case 3: return timer45?.TickFrequency(1) ?? Fcy;
                default: return Fcy;
                }
            }
        }

        private double Fcy => system?.CpuFrequency ?? frequency;

        // period in ticks (counter values 0 .. period - 1)
        private ulong Period => SelfSync ? (ulong)rs + 1 : 0x10000;

        // OCxTMR: the count at the last scheduling point plus the ticks the event timer has counted since
        private ulong Counter() => Mode == 0 ? 0 : segStart + (ev.Enabled ? ev.Value : 0);

        private void SyncFrom(int source)
        {
            if(Mode == 0 || SyncSel != source)
            {
                return;
            }
            PeriodStart();
            ScheduleFrom(0);
        }

        private void PeriodStart()
        {
            if(Mode == 6)
            {
                output = r != 0;                 // OCxR = 0: 0 % duty
                IRQ.Blink();
            }
            else if(Mode == 7)
            {
                IRQ.Blink();
            }
            Drive();
        }

        // schedule the next compare point (OCxR, OCxRS) or the period end after count c
        private void ScheduleFrom(ulong c)
        {
            ev.Enabled = false;
            segStart = c;
            var clock = Clock;
            if(Mode == 0 || clock <= 0)
            {
                return;
            }
            var p = Period;
            var next = p;
            if(r > c && r < next)
            {
                next = r;
            }
            if(Mode >= 4 && rs > c && rs < next)
            {
                next = rs;
            }
            ev.Frequency = Math.Max(1UL, (ulong)Math.Round(clock));
            ev.Limit = Math.Max(1UL, next - c);
            ev.Value = 0;
            ev.Enabled = true;
        }

        private void OnEvent()
        {
            var c = segStart + ev.Limit;
            if(c >= Period)
            {
                PeriodStart();
                ScheduleFrom(0);
                return;
            }
            if(c == r)
            {
                switch(Mode)
                {
                case 1: if(!output) { output = true; IRQ.Blink(); } break;
                case 2: if(output) { output = false; IRQ.Blink(); } break;
                case 3: output = !output; IRQ.Blink(); break;
                case 4: if(!shotDone) { output = true; } break;
                case 5: output = true; break;
                case 6: output = false; break;
                case 7: output = true; break;
                }
            }
            if(c == rs && Mode >= 4)
            {
                switch(Mode)
                {
                case 4: if(!shotDone) { output = false; shotDone = true; IRQ.Blink(); } break;
                case 5: output = false; IRQ.Blink(); break;
                case 7: output = false; break;
                }
            }
            Drive();
            ScheduleFrom(c);
        }

        private void Drive()
        {
            var level = Mode != 0 && (output ^ Bit(con2, 12));
            Pin.Set(level);
        }

        private readonly IdsPIC_System system;
        private readonly dsPIC30_TimerPair timer23, timer45;
        private readonly ulong frequency;
        private readonly LimitTimer ev;
        private ushort con1, con2, rs, r;
        private ulong segStart;
        private bool output, shotDone;
    }

    /// <summary>
    /// dsPIC33E input capture with its own timer, 8 bytes: ICxCON1 (ICSIDL, ICTSEL: 000 T3, 001 T2, 010 T4,
    /// 011 T5, 100 T1, 111 Fp; ICI captures per interrupt, ICOV, ICBNE, ICM), ICxCON2 (IC32, ICTRIG,
    /// TRIGSTAT, SYNCSEL), ICxBUF (4-word FIFO), ICxTMR. ICxTMR counts the selected clock and restarts
    /// on the period match of Timer2-5 (SYNCSEL 01100-01111) or wraps at 0xFFFF. ICM: 001 every edge,
    /// 010 falling, 011 rising, 100 every 4th rising, 101 every 16th rising, 111 interrupt only. Each
    /// capture pushes ICxTMR (ICOV when the FIFO is full); IRQ after ICI + 1 captures. GPIO input 0 is
    /// the capture pin (from the pin select). IC32 cascading and trigger mode are stored only.
    /// </summary>
    public class dsPIC33E_InputCapture : dsPIC30_Sfr, IGPIOReceiver
    {
        public dsPIC33E_InputCapture(IMachine machine, IdsPIC_System system = null, dsPIC30_TimerPair timer23 = null,
            dsPIC30_TimerPair timer45 = null, ulong frequency = 60000000) : base(machine, 8)
        {
            this.system = system;
            this.timer23 = timer23;
            this.timer45 = timer45;
            this.frequency = frequency;
            IRQ = new GPIO();
            tmr = new LimitTimer(machine.ClockSource, 1000000, this, "ictmr", limit: 0x10000, direction: Direction.Ascending,
                workMode: WorkMode.Periodic,
                eventEnabled: false);
            if(timer23 != null)
            {
                timer23.PeriodMatch += s => SyncFrom(s == 0 ? 0x0C : 0x0D);
            }
            if(timer45 != null)
            {
                timer45.PeriodMatch += s => SyncFrom(s == 0 ? 0x0E : 0x0F);
            }
            if(system != null)
            {
                system.ClockChanged += _ => Retime();
            }
            Reset();
        }

        public GPIO IRQ { get; }

        public override void Reset()
        {
            con1 = 0;
            con2 = 0x000D;
            fifo.Clear();
            overflow = false;
            edges = captures = 0;
            tmr.Enabled = false;
            tmr.Value = 0;
            level = false;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0 || value == level)
            {
                return;
            }
            level = value;
            var mode = con1 & 7;
            bool hit;
            switch(mode)
            {
            case 1: hit = true; break;
            case 2: hit = !value; break;
            case 3: hit = value; break;
            case 4: hit = value && (++edges % 4) == 0; break;
            case 5: hit = value && (++edges % 16) == 0; break;
            case 7: if(value) { IRQ.Blink(); } return;
            default: return;
            }
            if(!hit)
            {
                return;
            }
            if(fifo.Count >= 4)
            {
                overflow = true;
                return;
            }
            fifo.Enqueue((ushort)Counter());
            if(++captures >= (mode == 1 ? 1 : ((con1 >> 5) & 3) + 1))
            {
                captures = 0;
                IRQ.Blink();
            }
        }

        protected override ushort Read(long offset)
        {
            switch(offset)
            {
            case 0: return (ushort)(con1 | (overflow ? 0x10 : 0) | (fifo.Count > 0 ? 0x08 : 0));
            case 2: return con2;
            case 4:
            {
                var v = fifo.Count > 0 ? fifo.Dequeue() : (ushort)0;
                return v;
            }
            case 6: return (ushort)Counter();
            default: return 0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0:
            {
                var oldMode = con1 & 7;
                con1 = (ushort)(Merge(con1, value, mask) & 0x3C67);
                if((con1 & 7) == 0)
                {
                    fifo.Clear();
                    overflow = false;
                    captures = edges = 0;
                }
                if(oldMode == 0 && (con1 & 7) != 0)
                {
                    tmr.Value = 0;
                }
                Retime();
                break;
            }
            case 2: con2 = (ushort)(Merge(con2, value, mask) & 0x01DF); break;
            case 6: tmr.Value = Merge((ushort)Counter(), value, mask); break;
            }
        }

        // ICxTMR runs from the selected clock while the module is on
        private void Retime()
        {
            var on = (con1 & 7) != 0 && Clock > 0;
            if(on)
            {
                var v = tmr.Value;
                tmr.Frequency = Math.Max(1UL, (ulong)Math.Round(Clock));
                tmr.Value = v;
            }
            tmr.Enabled = on;
        }

        private double Clock
        {
            get
            {
                switch((con1 >> 10) & 7)
                {
                case 0: return timer23?.TickFrequency(1) ?? Fcy;
                case 1: return timer23?.TickFrequency(0) ?? Fcy;
                case 2: return timer45?.TickFrequency(0) ?? Fcy;
                case 3: return timer45?.TickFrequency(1) ?? Fcy;
                default: return Fcy;
                }
            }
        }

        private double Fcy => system?.CpuFrequency ?? frequency;

        private ulong Counter() => tmr.Value & 0xFFFF;

        private void SyncFrom(int source)
        {
            if((con2 & 0x1F) == source && (con1 & 7) != 0)
            {
                tmr.Value = 0;
            }
        }

        private readonly IdsPIC_System system;
        private readonly dsPIC30_TimerPair timer23, timer45;
        private readonly ulong frequency;
        private readonly Queue<ushort> fifo = new Queue<ushort>();
        private readonly LimitTimer tmr;
        private ushort con1, con2;
        private bool overflow, level;
        private int edges, captures;
    }

    /// <summary>
    /// dsPIC33E 32-bit programmable CRC at 0x0640 (DS70005158 "32-bit Programmable CRC"): CRCCON1 (CRCEN,
    /// CSIDL, VWORD FIFO count, CRCFUL, CRCMPT, CRCISEL, CRCGO, LENDIAN), CRCCON2 (DWIDTH data width - 1,
    /// PLEN polynomial length - 1), CRCXORL/H (polynomial, bit 0 implied), CRCDATL/H (FIFO input: 16, 8 or
    /// 4 entries for widths up to 8, 16, 32 bits), CRCWDATL/H (shift register: seed and result).
    /// With CRCEN and CRCGO the FIFO entries are shifted in at once, MSb first (LENDIAN 0) or LSb first
    /// (LENDIAN 1), DWIDTH + 1 bits each, into a PLEN + 1 bit LFSR without augmentation (the result is the
    /// CRC of the data with the seed as initial value, no final XOR). IRQ when the FIFO empties
    /// (CRCISEL 0) or the shift completes (1).
    /// </summary>
    public class dsPIC33E_CRC : dsPIC30_Sfr
    {
        public dsPIC33E_CRC(IMachine machine) : base(machine, 0x10)
        {
            IRQ = new GPIO();
            Reset();
        }

        public GPIO IRQ { get; }

        public override void Reset()
        {
            con1 = 0x0040;
            con2 = 0;
            xor = 0;
            wdat = 0;
            fifo.Clear();
        }

        protected override ushort Read(long offset)
        {
            switch(offset)
            {
            case 0x0:
                return (ushort)((con1 & 0xA038) | ((Math.Min(31, fifo.Count) & 0x1F) << 8)
                    | (fifo.Count >= Depth ? 0x80 : 0) | (fifo.Count == 0 ? 0x40 : 0));
            case 0x2: return con2;
            case 0x4: return (ushort)xor;
            case 0x6: return (ushort)(xor >> 16);
            case 0xC: return (ushort)wdat;
            case 0xE: return (ushort)(wdat >> 16);
            default: return 0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0x0:
                con1 = (ushort)(Merge(con1, value, mask) & 0xA038);
                if(!Bit(con1, 15))
                {
                    fifo.Clear();
                }
                Run();
                break;
            case 0x2: con2 = (ushort)(Merge(con2, value, mask) & 0x1F1F); break;
            case 0x4: xor = (xor & 0xFFFF0000) | Merge((ushort)xor, value, mask); break;
            case 0x6: xor = (xor & 0xFFFF) | ((uint)Merge((ushort)(xor >> 16), value, mask) << 16); break;
            case 0x8:
                pendingLow = Merge(0, value, mask);
                if(DataWidth <= 16)
                {
                    Push(pendingLow);
                }
                break;
            case 0xA:
                Push(pendingLow | ((uint)Merge(0, value, mask) << 16));
                break;
            case 0xC: wdat = (wdat & 0xFFFF0000) | Merge((ushort)wdat, value, mask); break;
            case 0xE: wdat = (wdat & 0xFFFF) | ((uint)Merge((ushort)(wdat >> 16), value, mask) << 16); break;
            }
        }

        private int DataWidth => ((con2 >> 8) & 0x1F) + 1;
        private int PolyLength => (con2 & 0x1F) + 1;
        private int Depth => DataWidth <= 8 ? 16 : DataWidth <= 16 ? 8 : 4;

        private void Push(uint value)
        {
            if(!Bit(con1, 15) || fifo.Count >= Depth)
            {
                return;
            }
            fifo.Enqueue(value);
            Run();
        }

        private void Run()
        {
            if(!Bit(con1, 15) || !Bit(con1, 4) || fifo.Count == 0)
            {
                return;
            }
            var plen = PolyLength;
            var top = 1UL << (plen - 1);
            var pmask = plen >= 32 ? 0xFFFFFFFFUL : (1UL << plen) - 1;
            var poly = ((ulong)xor | 1) & pmask;
            var crc = (ulong)wdat & pmask;
            while(fifo.Count > 0)
            {
                var d = fifo.Dequeue();
                var w = DataWidth;
                for(var i = 0; i < w; i++)
                {
                    var bit = Bit(con1, 3) ? (d >> i) & 1 : (d >> (w - 1 - i)) & 1;
                    var fb = ((crc & top) != 0 ? 1UL : 0UL) ^ bit;
                    crc = (crc << 1) & pmask;
                    if(fb != 0)
                    {
                        crc ^= poly;
                    }
                }
            }
            wdat = (uint)crc;
            con1 &= unchecked((ushort)~0x10);       // CRCGO clears when the shift completes
            IRQ.Blink();
        }

        private readonly Queue<uint> fifo = new Queue<uint>();
        private ushort con1, con2;
        private uint xor, wdat, pendingLow;
    }

    /// <summary>
    /// dsPIC33E comparators at 0x0A80 (DS70616 section 25): CMSTAT (CxOUT, CxEVT, CMSIDL), CVRCON (VREFSEL,
    /// BGSEL, CVREN, CVROE, CVRR, CVRSS, CVR), then per comparator (8 bytes) CMxCON (CON, COE, CPOL, CEVT,
    /// COUT, EVPOL, CREF, CCH), CMxMSKSRC, CMxMSKCON, CMxFLTR. The non-inverting input is CxIN1+ (ADC
    /// channel from <c>inputPlus</c>, "c1,c2,c3") or CVREFIN (CREF: VREF+ with VREFSEL, else the ladder
    /// (CVRR ? CVR/24 : 1/4 + CVR/32) x CVRSRC, CVRSRC = AVDD or VREF+ - VREF- (AN0 - AN1) with CVRSS);
    /// the inverting input (CCH) 00 CxIN2-, 01 CxIN1-, 10 CxIN3-, 11 IVREF (BGSEL: 2.2 V, 0.6 V, 0.2 V,
    /// VREF+). <c>inputMinus</c> gives the ADC channels of IN1-, IN2-, IN3- per comparator
    /// ("a,b,c;a,b,c;..."). Voltages come from <c>adc</c> (pins without an ANx number can use spare channels).
    ///
    /// <c>layoutGM</c> (dsPIC33EP GM, DS70000689 section 26): five op amp/comparators, CMSTAT COUT in bits 0-4
    /// and CEVT in bits 8-12, CVR1CON at +0x02 and CVR2CON at +0x34 (CVRR<1:0> in bits 11 and 5: 11 CVR/16,
    /// 10 1/3 + CVR/24, 01 CVR/24, 00 1/4 + CVR/32 of CVRSRC; CVR1CON.VREFSEL = VREF+ (AN <c>vrefChannel</c>);
    /// CVR2CON.VREFSEL selects CVR2 instead of CVR1 as CVREFIN), CCH 00-11 = CxIN1- ... CxIN4- (four
    /// channels per comparator in <c>inputMinus</c>). OPMODE (comparators 1, 2, 3, 5) makes it an op amp:
    /// its output OAxOUT = VIN+ x <c>opampGains</c> (the closed-loop gain set by the external network,
    /// default 1: a follower), limited to 0..AVDD, is written to the ADC channel in <c>opampOutputs</c>.
    /// The comparator outputs are also available as fault/current-limit sources (<see cref="Output"/>).
    /// Outputs 0..count-1: CxOUT levels (to the pin select and the PWM).
    /// Blanking masks and digital filters are stored only.
    /// </summary>
    public class dsPIC33E_Comparator : dsPIC30_Sfr, INumberedGPIOOutput
    {
        public dsPIC33E_Comparator(IMachine machine, IADC adc = null, int count = 3, string inputPlus = "",
            string inputMinus = "", double supply = 3.3, bool layoutGM = false, string opampOutputs = "",
            string opampGains = "", int vrefChannel = 0)
            : base(machine, layoutGM ? 0x36 : 4 + 8 * count)
        {
            this.adc = adc;
            this.count = count;
            this.supply = supply;
            this.layoutGM = layoutGM;
            this.vrefChannel = vrefChannel;
            var minusCount = layoutGM ? 4 : 3;
            plus = Parse(inputPlus, count);
            minus = new int[count][];
            var groups = (inputMinus ?? "").Split(new[] { ';' }, StringSplitOptions.RemoveEmptyEntries);
            for(var i = 0; i < count; i++)
            {
                minus[i] = i < groups.Length ? Parse(groups[i], minusCount) : Parse("", minusCount);
            }
            opOut = Parse(opampOutputs, count);
            opGain = new double[count];
            var g = (opampGains ?? "").Split(new[] { ',' }, StringSplitOptions.RemoveEmptyEntries);
            for(var i = 0; i < count; i++)
            {
                opGain[i] = i < g.Length && g[i].Trim() != "-" ? double.Parse(g[i].Trim(), System.Globalization.CultureInfo.InvariantCulture) : 1.0;
            }
            IRQ = new GPIO();
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < count; i++)
            {
                c[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            con = new ushort[count];
            msksrc = new ushort[count];
            mskcon = new ushort[count];
            fltr = new ushort[count];
            Reset();
        }

        public GPIO IRQ { get; }
        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        /// <summary>Raised when comparator n's output changes (PWM fault and current-limit sources).</summary>
        public event Action<int, bool> OutputChanged;

        /// <summary>Current output of comparator <paramref name="n"/> (0-based).</summary>
        public bool Output(int n) => n >= 0 && n < count && Bit(con[n], 8);

        public override void Reset()
        {
            stat = 0;
            cvrcon = cvr2con = 0;
            for(var i = 0; i < count; i++)
            {
                con[i] = msksrc[i] = mskcon[i] = fltr[i] = 0;
            }
            Evaluate();
        }

        /// <summary>Re-evaluate the comparators (call after changing input voltages).</summary>
        public void Evaluate()
        {
            var outShift = layoutGM ? 0 : 0;
            var evtShift = 8;
            for(var i = 0; i < count; i++)
            {
                var on = Bit(con[i], 15);
                var vp = Bit(con[i], 4) ? Cvref : Voltage(plus[i]);
                if(layoutGM && on && Bit(con[i], 10))
                {
                    // op amp: drive OAxOUT, no comparator output
                    if(opOut[i] >= 0 && adc != null)
                    {
                        var vout = Math.Max(0, Math.Min(supply, vp * opGain[i]));
                        try
                        {
                            adc.SetVoltage((uint)Math.Round(vout * 1e6), opOut[i]);
                        }
                        catch(Exceptions.RecoverableException)
                        {
                        }
                    }
                    SetOutput(i, false, false);
                    continue;
                }
                var cch = con[i] & 3;
                double vm;
                if(layoutGM)
                {
                    vm = Voltage(minus[i][cch]);
                }
                else
                {
                    vm = cch == 3 ? Ivref : Voltage(minus[i][cch == 0 ? 1 : cch == 1 ? 0 : 2]);
                }
                var o = on && ((vp > vm) ^ Bit(con[i], 13));
                SetOutput(i, o, on);
                stat = (ushort)(o ? stat | (1 << (outShift + i)) : stat & ~(1 << (outShift + i)));
                if(Bit(con[i], 9))
                {
                    stat |= (ushort)(1 << (evtShift + i));
                }
            }
        }

        protected override ushort Read(long offset)
        {
            Evaluate();
            if(offset == 0)
            {
                return stat;
            }
            if(offset == 2)
            {
                return cvrcon;
            }
            if(layoutGM && offset == 0x34)
            {
                return cvr2con;
            }
            var i = (int)((offset - 4) / 8);
            if(i < 0 || i >= count)
            {
                return 0;
            }
            switch((offset - 4) % 8)
            {
            case 0: return con[i];
            case 2: return msksrc[i];
            case 4: return mskcon[i];
            default: return fltr[i];
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            if(offset == 0)
            {
                stat = (ushort)((stat & 0x7FFF) | (Merge(stat, value, mask) & 0x8000));
            }
            else if(offset == 2)
            {
                cvrcon = (ushort)(Merge(cvrcon, value, mask) & (layoutGM ? 0x0CFF : 0x07FF));
            }
            else if(layoutGM && offset == 0x34)
            {
                cvr2con = (ushort)(Merge(cvr2con, value, mask) & 0x0CFF);
            }
            else
            {
                var i = (int)((offset - 4) / 8);
                if(i >= 0 && i < count)
                {
                    switch((offset - 4) % 8)
                    {
                    case 0:
                        con[i] = (ushort)((Merge(con[i], value, mask) & (layoutGM ? 0xE6D3 : 0xE2D3)) | (con[i] & 0x100));
                        if(!Bit(con[i], 9))
                        {
                            stat &= (ushort)~(1 << (8 + i));
                        }
                        break;
                    case 2: msksrc[i] = Merge(msksrc[i], value, mask); break;
                    case 4: mskcon[i] = Merge(mskcon[i], value, mask); break;
                    default: fltr[i] = Merge(fltr[i], value, mask); break;
                    }
                }
            }
            Evaluate();
        }

        private void SetOutput(int i, bool o, bool on)
        {
            var old = Bit(con[i], 8);
            if(o == old)
            {
                return;
            }
            con[i] = (ushort)(o ? con[i] | 0x100 : con[i] & ~0x100);
            var evpol = (con[i] >> 6) & 3;
            var fire = evpol == 3 || (evpol == 1 && o) || (evpol == 2 && !o);
            if(fire && on && !Bit(con[i], 9))
            {
                con[i] |= 0x200;
                IRQ.Blink();
            }
            Connections[i].Set(o);
            OutputChanged?.Invoke(i, o);
        }

        private double Cvref
        {
            get
            {
                if(layoutGM)
                {
                    var reg = Bit(cvr2con, 10) ? cvr2con : cvrcon;
                    if(reg == cvrcon && Bit(cvrcon, 10))
                    {
                        return Voltage(vrefChannel);
                    }
                    return Ladder(reg, (Bit(reg, 11) ? 2 : 0) | (Bit(reg, 5) ? 1 : 0));
                }
                if(Bit(cvrcon, 10))
                {
                    return Voltage(0);
                }
                return Ladder(cvrcon, Bit(cvrcon, 5) ? 1 : 0);
            }
        }

        // range 0: 1/4 + CVR/32, 1: CVR/24, 2: 1/3 + CVR/24, 3: CVR/16 (of CVRSRC)
        private double Ladder(ushort reg, int range)
        {
            if(!Bit(reg, 7))
            {
                return 0;
            }
            var src = Bit(reg, 4) ? (layoutGM ? Voltage(vrefChannel) : Voltage(0) - Voltage(1)) : supply;
            var cvr = reg & 0xF;
            switch(range)
            {
            case 1: return cvr / 24.0 * src;
            case 2: return (1 / 3.0 + cvr / 24.0) * src;
            case 3: return cvr / 16.0 * src;
            default: return (0.25 + cvr / 32.0) * src;
            }
        }

        private double Ivref
        {
            get
            {
                switch((cvrcon >> 8) & 3)
                {
                case 0: return 2.2;
                case 1: return 0.6;
                case 2: return 0.2;
                default: return Voltage(0);
                }
            }
        }

        private double Voltage(int channel)
        {
            if(adc == null || channel < 0)
            {
                return 0;
            }
            try
            {
                return adc.GetVoltage(channel) / 1e6;
            }
            catch(Exceptions.RecoverableException)
            {
                return 0;       // channels not registered yet (platform creation)
            }
        }

        private static int[] Parse(string s, int n)
        {
            var r = new int[n];
            var parts = (s ?? "").Split(new[] { ',' }, StringSplitOptions.RemoveEmptyEntries);
            for(var i = 0; i < n; i++)
            {
                r[i] = i < parts.Length && parts[i].Trim() != "-" ? int.Parse(parts[i].Trim()) : -1;
            }
            return r;
        }

        private readonly IADC adc;
        private readonly int count, vrefChannel;
        private readonly double supply;
        private readonly bool layoutGM;
        private readonly int[] plus, opOut;
        private readonly double[] opGain;
        private readonly int[][] minus;
        private readonly ushort[] con, msksrc, mskcon, fltr;
        private ushort stat, cvrcon, cvr2con;
    }

    /// <summary>
    /// dsPIC33E peripheral pin select at 0x0680: RPORx (RPnR output function codes, 6 bits) and RPINRx (at
    /// <c>rpinrOffset</c>, input functions: 7-bit RP/RPI pin numbers). Pin numbers: n = 16 x port + pin
    /// with port A = 1 ... G = 7 (RD0 = RP64). The register layout of a device is given as strings:
    /// <c>outputs</c> "reg.half:RP" (e.g. "0.L:64,0.H:65,...") and <c>inputs</c> "NAME=reg.half,..." (e.g.
    /// "INT1=0.H,INT2=1.L,..."): outputs 0.. of this model follow the pins selected for the input
    /// functions in that order. GPIO inputs 0-127 are pin levels (connect the ports' mirror outputs:
    /// <c>portd [48-63] -> pps@[64-79]</c>); inputs 128 + code are peripheral output functions (code 1
    /// U1TX, 3 U2TX, 5 SDO1, 16 OC1 ... per the device's output selection table). An RP pin with an
    /// output function is driven on its port (<c>portA</c> ... <c>portG</c>). IOLOCK (<c>system</c>)
    /// blocks writes.
    /// </summary>
    public class dsPIC33E_PPS : dsPIC30_Sfr, IGPIOReceiver, INumberedGPIOOutput
    {
        public dsPIC33E_PPS(IMachine machine, string outputs = "", string inputs = "", int rpinrOffset = 0x20,
            dsPIC33F_SystemControl system = null, dsPIC30_GPIOPort portA = null, dsPIC30_GPIOPort portB = null, dsPIC30_GPIOPort portC = null,
            dsPIC30_GPIOPort portD = null, dsPIC30_GPIOPort portE = null, dsPIC30_GPIOPort portF = null,
            dsPIC30_GPIOPort portG = null, int size = 0x80) : base(machine, size)
        {
            this.system = system;
            this.rpinrOffset = rpinrOffset;
            ports = new[] { null, portA, portB, portC, portD, portE, portF, portG };
            foreach(var item in (outputs ?? "").Split(new[] { ',' }, StringSplitOptions.RemoveEmptyEntries))
            {
                var kv = item.Split(':');
                rpOf[Slot(kv[0])] = int.Parse(kv[1]);
            }
            foreach(var item in (inputs ?? "").Split(new[] { ',' }, StringSplitOptions.RemoveEmptyEntries))
            {
                var kv = item.Split('=');
                inputNames.Add(kv[0].Trim());
                inputSlots.Add(Slot(kv[1]));
            }
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < inputNames.Count; i++)
            {
                c[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        /// <summary>Index of input function <paramref name="name"/> (its output number), or -1.</summary>
        public int InputIndex(string name) => inputNames.IndexOf(name);

        public override void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            Array.Clear(functionLevel, 0, functionLevel.Length);
            foreach(var rp in rpOf.Values)
            {
                Release(rp);
            }
            Route();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number >= 0 && number < 128)
            {
                pinLevel[number] = value;
                Route();
            }
            else if(number >= 128 && number < 192)
            {
                functionLevel[number - 128] = value;
                DriveOutputs();
            }
        }

        protected override ushort Read(long offset) => offset / 2 < regs.Length ? regs[offset / 2] : (ushort)0;

        protected override void Write(long offset, ushort value, ushort mask)
        {
            if(system != null && system.IoLocked)
            {
                return;
            }
            if(offset / 2 < regs.Length)
            {
                regs[offset / 2] = Merge(regs[offset / 2], value, mask);
            }
            Route();
            DriveOutputs();
        }

        // slot = byte offset of the half register (outputs from 0, inputs from rpinrOffset when "I" prefix)
        private int Slot(string spec)
        {
            var parts = spec.Trim().Split('.');
            var reg = int.Parse(parts[0]);
            return 2 * reg + (parts[1] == "H" ? 1 : 0);
        }

        private int InputSelection(int slot)
        {
            var byteOffset = rpinrOffset + slot;
            var w = regs[byteOffset / 2];
            return (byteOffset & 1) != 0 ? (w >> 8) & 0x7F : w & 0x7F;
        }

        private void Route()
        {
            for(var f = 0; f < inputSlots.Count; f++)
            {
                var pin = InputSelection(inputSlots[f]);
                var level = pin > 0 && pin < 128 && pinLevel[pin];
                if(Connections[f].IsSet != level)
                {
                    Connections[f].Set(level);
                }
            }
        }

        private void DriveOutputs()
        {
            foreach(var kv in rpOf)
            {
                var w = regs[kv.Key / 2];
                var code = ((kv.Key & 1) != 0 ? w >> 8 : w) & 0x3F;
                if(code == 0)
                {
                    Release(kv.Value);
                }
                else
                {
                    Port(kv.Value)?.DrivePeripheral(kv.Value & 15, functionLevel[code]);
                }
            }
        }

        private void Release(int rp)
        {
            Port(rp)?.ReleasePeripheral(rp & 15);
        }

        private dsPIC30_GPIOPort Port(int rp)
        {
            var p = rp >> 4;
            return p >= 0 && p < ports.Length ? ports[p] : null;
        }

        private readonly dsPIC33F_SystemControl system;
        private readonly int rpinrOffset;
        private readonly dsPIC30_GPIOPort[] ports;
        private readonly Dictionary<int, int> rpOf = new Dictionary<int, int>();
        private readonly List<string> inputNames = new List<string>();
        private readonly List<int> inputSlots = new List<int>();
        private readonly ushort[] regs = new ushort[0x40];
        private readonly bool[] pinLevel = new bool[128];
        private readonly bool[] functionLevel = new bool[64];
    }
}
