//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>
    /// dsPIC33F parallel master port at 0x0600: PMCON, PMMODE, PMADDR/PMDOUT1, PMDOUT2, PMDIN1, PMDIN2,
    /// PMAEN, PMSTAT. Master modes (PMMODE.MODE 10/11): writing PMDIN1 runs a write cycle (address
    /// PMADDR, <see cref="Written"/> event), reading PMDIN1 returns the previous read and starts the
    /// next (data from <see cref="QueueRead"/>, else 0xFF); BUSY lasts (WAITB + 1) + (WAITM + 1) +
    /// (WAITE + 1) Tcy; INCM increments/decrements PMADDR; IRQM = 01 interrupts after each cycle.
    /// Slave modes (00 legacy, 01 buffered): an external master uses <see cref="ExternalWrite"/> and
    /// <see cref="ExternalRead"/>; IBF/OBE/IBOV/OBUF and the interrupt follow.
    /// </summary>
    public class dsPIC33F_PMP : dsPIC30_Sfr
    {
        public dsPIC33F_PMP(IMachine machine, IdsPIC_System system = null, ulong frequency = 40000000) : base(machine, 0x10)
        {
            this.system = system;
            this.frequency = frequency;
            IRQ = new GPIO();
            busy = new LimitTimer(machine.ClockSource, 1000000000, this, "pmp", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            busy.LimitReached += CycleDone;
            Reset();
        }

        public GPIO IRQ { get; }

        /// <summary>A master write cycle: (address, data).</summary>
        public event Action<int, int> Written;

        /// <summary>Data the next master read cycles return.</summary>
        public void QueueRead(int data) => reads.Enqueue((ushort)data);

        /// <summary>Slave mode: the external master writes <paramref name="data"/> (buffered mode: to buffer <paramref name="address"/>).</summary>
        public void ExternalWrite(int address, int data)
        {
            var i = Mode == 1 ? address & 3 : 0;
            if(Bit(stat, 8 + i))
            {
                stat |= 0x4000;                    // IBOV
                return;
            }
            inBuf[i] = (byte)data;
            stat |= (ushort)(1 << (8 + i));
            if(Mode == 0 || i == 3)
            {
                stat |= 0x8000;                    // IBF
            }
            IRQ.Blink();
        }

        /// <summary>Slave mode: the external master reads (buffered mode: buffer <paramref name="address"/>).</summary>
        public int ExternalRead(int address)
        {
            var i = Mode == 1 ? address & 3 : 0;
            if(Bit(stat, i))
            {
                stat |= 0x0040;                    // OBUF: read of an empty buffer
            }
            stat |= (ushort)(1 << i);
            if(Mode == 0 || i == 3)
            {
                stat |= 0x0080;                    // OBE
            }
            IRQ.Blink();
            return outBuf[i];
        }

        public override void Reset()
        {
            con = mode = addr = dout2 = din2 = aen = 0;
            stat = 0x008F;
            din1 = 0;
            Array.Clear(inBuf, 0, 4);
            Array.Clear(outBuf, 0, 4);
            reads.Clear();
            busy.Enabled = false;
        }

        protected override ushort Read(long offset)
        {
            switch(offset)
            {
            case 0x0: return con;
            case 0x2: return (ushort)(mode | (busy.Enabled ? 0x8000 : 0));
            case 0x4: return Master ? addr : (ushort)(outBuf[0] | (outBuf[1] << 8));
            case 0x6: return dout2;
            case 0x8:
                if(Master)
                {
                    var v = din1;
                    StartCycle(false, 0);
                    return v;
                }
                stat &= 0x70FF;                     // reading the input buffers clears IBF/IBxF
                return (ushort)(inBuf[0] | (inBuf[1] << 8));
            case 0xA: return din2;
            case 0xC: return aen;
            case 0xE: return stat;
            default: return 0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0x0: con = Merge(con, value, mask); break;
            case 0x2: mode = (ushort)(Merge(mode, value, mask) & 0x7FFF); break;
            case 0x4:
                if(Master)
                {
                    addr = Merge(addr, value, mask);
                }
                else
                {
                    outBuf[0] = (byte)value;
                    outBuf[1] = (byte)(value >> 8);
                    stat &= 0xFF70;
                }
                break;
            case 0x6: dout2 = Merge(dout2, value, mask); break;
            case 0x8:
                if(Master)
                {
                    StartCycle(true, (ushort)(value & mask));
                }
                break;
            case 0xA: din2 = Merge(din2, value, mask); break;
            case 0xC: aen = Merge(aen, value, mask); break;
            case 0xE: stat &= (ushort)~(~value & mask & 0x4040); break;       // IBOV, OBUF cleared by software
            }
        }

        private int Mode => (mode >> 8) & 3;
        private bool Master => Mode >= 2;

        private void StartCycle(bool write, ushort data)
        {
            if(!Bit(con, 15))
            {
                return;
            }
            pendingWrite = write;
            pendingData = data;
            var fcy = (double)(system?.CpuFrequency ?? frequency);
            var cycles = ((mode >> 6) & 3) + 1 + ((mode >> 2) & 0xF) + 1 + (mode & 3) + 1;
            busy.Enabled = false;
            busy.Limit = (ulong)Math.Max(1, Math.Round(cycles * 1e9 / fcy));
            busy.Value = 0;
            busy.Enabled = true;
        }

        private void CycleDone()
        {
            var address = addr & 0x3FFF;
            if(pendingWrite)
            {
                Written?.Invoke(address, pendingData);
            }
            else
            {
                din1 = reads.Count > 0 ? reads.Dequeue() : (ushort)0xFF;
            }
            switch((mode >> 11) & 3)
            {
            case 1: addr = (ushort)((addr & 0xC000) | ((addr + 1) & 0x3FFF)); break;
            case 2: addr = (ushort)((addr & 0xC000) | ((addr - 1) & 0x3FFF)); break;
            }
            if(((mode >> 13) & 3) == 1)
            {
                IRQ.Blink();
            }
        }

        private ushort con, mode, addr, dout2, din1, din2, aen, stat, pendingData;
        private bool pendingWrite;
        private readonly byte[] inBuf = new byte[4];
        private readonly byte[] outBuf = new byte[4];
        private readonly Queue<ushort> reads = new Queue<ushort>();
        private readonly IdsPIC_System system;
        private readonly ulong frequency;
        private readonly LimitTimer busy;
    }

    /// <summary>
    /// dsPIC33F real-time clock and calendar at 0x0620: ALRMVAL, ALCFGRPT, RTCVAL, RCFGCAL. RTCPTR /
    /// ALRMPTR select the BCD value pair read or written through RTCVAL / ALRMVAL (3 year, 2 month/day,
    /// 1 weekday/hour, 0 minute/second; each access decrements the pointer). RTCVAL writes need RTCWREN.
    /// With RTCEN the time advances every second (from the 32.768 kHz secondary oscillator; HALFSEC
    /// toggles). The alarm (ALRMEN) compares the fields selected by AMASK (half second .. year), raises
    /// IRQ, counts ARPT down and clears ALRMEN at the end unless CHIME.
    /// </summary>
    public class dsPIC33F_RTCC : dsPIC30_Sfr
    {
        public dsPIC33F_RTCC(IMachine machine) : base(machine, 8)
        {
            IRQ = new GPIO();
            tick = new LimitTimer(machine.ClockSource, 1000, this, "rtcc", limit: 500, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            tick.LimitReached += HalfSecond;
            Reset();
        }

        public GPIO IRQ { get; }

        /// <summary>The calendar time.</summary>
        public DateTime Time => now;

        public override void Reset()
        {
            now = new DateTime(2000, 1, 1, 0, 0, 0);
            alarm = new int[6];
            alcfg = 0;
            cfg = 0;
            half = false;
            tick.Enabled = false;
        }

        protected override ushort Read(long offset)
        {
            switch(offset)
            {
            case 0:
            {
                var p = (alcfg >> 8) & 3;
                var v = p == 2 ? Pair(alarm[4], alarm[3]) : p == 1 ? Pair(alarm[5], alarm[2]) : Pair(alarm[1], alarm[0]);
                if(p > 0) { alcfg = (ushort)(alcfg - 0x100); }
                return v;
            }
            case 2: return alcfg;
            case 4:
            {
                var p = (cfg >> 8) & 3;
                ushort v;
                switch(p)
                {
                case 3: v = Bcd(now.Year % 100); break;
                case 2: v = Pair(now.Month, now.Day); break;
                case 1: v = Pair((int)now.DayOfWeek, now.Hour); break;
                default: v = Pair(now.Minute, now.Second); break;
                }
                if(p > 0) { cfg = (ushort)(cfg - 0x100); }
                return v;
            }
            case 6: return (ushort)(cfg | (half ? 0x0800 : 0));
            default: return 0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0:
            {
                var p = (alcfg >> 8) & 3;
                int hi = Unbcd(value >> 8), lo = Unbcd(value & 0xFF);
                if(p == 2) { alarm[4] = hi; alarm[3] = lo; }
                else if(p == 1) { alarm[5] = hi; alarm[2] = lo; }
                else { alarm[1] = hi; alarm[0] = lo; }
                if(p > 0) { alcfg = (ushort)(alcfg - 0x100); }
                break;
            }
            case 2: alcfg = Merge(alcfg, value, mask); break;
            case 4:
            {
                if(!Bit(cfg, 13))
                {
                    this.Log(LogLevel.Debug, "RTCVAL write without RTCWREN ignored");
                    break;
                }
                var p = (cfg >> 8) & 3;
                int hi = Unbcd(value >> 8), lo = Unbcd(value & 0xFF);
                try
                {
                    switch(p)
                    {
                    case 3: now = new DateTime(2000 + lo, now.Month, Math.Min(now.Day, DateTime.DaysInMonth(2000 + lo, now.Month)), now.Hour, now.Minute, now.Second); break;
                    case 2: now = new DateTime(now.Year, Math.Max(1, hi), Math.Max(1, lo), now.Hour, now.Minute, now.Second); break;
                    case 1: now = new DateTime(now.Year, now.Month, now.Day, lo, now.Minute, now.Second); break;
                    default: now = new DateTime(now.Year, now.Month, now.Day, now.Hour, hi, lo); break;
                    }
                }
                catch(ArgumentOutOfRangeException)
                {
                    this.Log(LogLevel.Warning, "Invalid RTCC value 0x{0:X4}", value);
                }
                if(p > 0) { cfg = (ushort)(cfg - 0x100); }
                break;
            }
            case 6:
                cfg = (ushort)(Merge(cfg, value, mask) & 0xB7FF);
                tick.Enabled = Bit(cfg, 15);
                break;
            }
        }

        private void HalfSecond()
        {
            half = !half;
            if(!half)
            {
                now = now.AddSeconds(1);
            }
            if(!Bit(alcfg, 15))
            {
                return;
            }
            var amask = (alcfg >> 10) & 0xF;
            bool match;
            switch(amask)
            {
            case 0: match = true; break;
            case 1: match = !half; break;
            case 2: match = !half && now.Second % 10 == alarm[0] % 10; break;
            case 3: match = !half && now.Second == alarm[0]; break;
            case 4: match = !half && now.Second == alarm[0] && now.Minute % 10 == alarm[1] % 10; break;
            case 5: match = !half && now.Second == alarm[0] && now.Minute == alarm[1]; break;
            case 6: match = !half && now.Second == alarm[0] && now.Minute == alarm[1] && now.Hour == alarm[2]; break;
            case 7: match = !half && now.Second == alarm[0] && now.Minute == alarm[1] && now.Hour == alarm[2] && (int)now.DayOfWeek == alarm[5]; break;
            case 8: match = !half && now.Second == alarm[0] && now.Minute == alarm[1] && now.Hour == alarm[2] && now.Day == alarm[3]; break;
            default: match = !half && now.Second == alarm[0] && now.Minute == alarm[1] && now.Hour == alarm[2] && now.Day == alarm[3] && now.Month == alarm[4]; break;
            }
            if(!match)
            {
                return;
            }
            IRQ.Blink();
            var arpt = alcfg & 0xFF;
            if(arpt > 0)
            {
                alcfg = (ushort)((alcfg & 0xFF00) | (arpt - 1));
            }
            else if(Bit(alcfg, 14))
            {
                alcfg |= 0xFF;                     // CHIME: ARPT rolls over
            }
            else
            {
                alcfg &= 0x7FFF;                   // done: ALRMEN clears
            }
        }

        private static ushort Bcd(int v) => (ushort)(((v / 10) << 4) | (v % 10));
        private static ushort Pair(int hi, int lo) => (ushort)((Bcd(hi) << 8) | Bcd(lo));
        private static int Unbcd(int b) => ((b >> 4) & 0xF) * 10 + (b & 0xF);

        private DateTime now;
        private int[] alarm;                      // sec, min, hour, day, month, weekday
        private ushort alcfg, cfg;
        private bool half;
        private readonly LimitTimer tick;
    }

    /// <summary>
    /// dsPIC33F comparators at 0x0630: CMCON (C1/C2 enable, POS/NEG input select, INV, OUT, EVT,
    /// OUTEN) and CVRCON (voltage reference CVREN, CVRR, CVRSS, CVR). Inputs are ADC channels of
    /// <c>adc</c> (C1IN- AN4, C1IN+ AN5, C2IN- AN2, C2IN+ AN3 by default): positive input CxIN+ (CxPOS)
    /// or CVREF, negative input CxIN- or, with CxNEG, CxIN+ of the other comparator. CVREF = CVR/24 x
    /// Vsrc (CVRR) or Vsrc/4 + CVR/32 x Vsrc. Evaluated every <c>sampleTime</c> and on CMCON reads; an
    /// output change sets CxEVT and raises IRQ. Outputs 0/1 = C1OUT/C2OUT (to pin select).
    /// </summary>
    public class dsPIC33F_Comparator : dsPIC30_Sfr, INumberedGPIOOutput
    {
        public dsPIC33F_Comparator(IMachine machine, dsPIC33F_ADC1 adc, double referenceVoltage = 3.3, string inputs = "4,5,2,3",
            double sampleTime = 0.0001) : base(machine, 4)
        {
            this.adc = adc;
            vdd = referenceVoltage;
            var p = Array.ConvertAll(inputs.Split(','), int.Parse);
            in1n = p[0]; in1p = p[1]; in2n = p[2]; in2p = p[3];
            IRQ = new GPIO();
            Connections = new ReadOnlyDictionary<int, IGPIO>(new Dictionary<int, IGPIO> { { 0, new GPIO() }, { 1, new GPIO() } });
            poll = new LimitTimer(machine.ClockSource, 1000000, this, "cmp", limit: (ulong)Math.Max(1, sampleTime * 1e6),
                direction: Direction.Ascending, workMode: WorkMode.Periodic, eventEnabled: true);
            poll.LimitReached += Evaluate;
            Reset();
        }

        public GPIO IRQ { get; }
        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public double ReferenceVoltage => Bit(cvrcon, 5) ? (cvrcon & 0xF) / 24.0 * vdd : vdd / 4 + (cvrcon & 0xF) / 32.0 * vdd;

        public override void Reset()
        {
            cmcon = cvrcon = 0;
            poll.Enabled = false;
        }

        protected override ushort Read(long offset)
        {
            if(offset == 0)
            {
                Evaluate();
                return cmcon;
            }
            return offset == 2 ? cvrcon : (ushort)0;
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            if(offset == 0)
            {
                cmcon = (ushort)((Merge(cmcon, value, mask) & ~0x00C0) | (cmcon & 0x00C0));   // CxOUT read-only
                poll.Enabled = Bit(cmcon, 10) || Bit(cmcon, 11);
                Evaluate();
            }
            else if(offset == 2)
            {
                cvrcon = (ushort)(Merge(cvrcon, value, mask) & 0xFF);
            }
        }

        private void Evaluate()
        {
            Compare(0, in1p, in1n, in2p);
            Compare(1, in2p, in2n, in1p);
        }

        private void Compare(int c, int plus, int minus, int otherPlus)
        {
            if(!Bit(cmcon, 10 + c))
            {
                return;
            }
            var vp = Bit(cmcon, 2 * c) ? V(plus) : ReferenceVoltage;
            var vn = Bit(cmcon, 2 * c + 1) ? V(otherPlus) : V(minus);
            var output = (vp > vn) ^ Bit(cmcon, 4 + c);
            var was = Bit(cmcon, 6 + c);
            if(output != was)
            {
                cmcon ^= (ushort)(1 << (6 + c));
                cmcon |= (ushort)(1 << (12 + c));         // CxEVT
                Connections[c].Set(output);
                IRQ.Blink();
            }
        }

        private double V(int input) => adc?.ChannelVoltage(input) ?? 0;

        private ushort cmcon, cvrcon;
        private readonly int in1n, in1p, in2n, in2p;
        private readonly double vdd;
        private readonly dsPIC33F_ADC1 adc;
        private readonly LimitTimer poll;
    }

    /// <summary>
    /// dsPIC33F programmable CRC generator at 0x0640: CRCCON (PLEN, CRCGO, CRCMPT, CRCFUL, VWORD),
    /// CRCXOR (polynomial; bit 0 always 1), CRCDAT (FIFO input), CRCWDAT (shift register / result).
    /// Polynomial length PLEN + 1 bits; each FIFO entry shifts PLEN + 1 bits in, MSb first, in the
    /// augmented form (data enters at the bottom of the register): append PLEN + 1 zero bits to read the
    /// CRC of a message, as the reference manual describes for this module (unverified on silicon). The FIFO
    /// holds 16 entries for PLEN &lt; 8, else 8. With CRCGO the FIFO is processed at once; emptying it
    /// raises IRQ.
    /// </summary>
    public class dsPIC33F_CRC : dsPIC30_Sfr
    {
        public dsPIC33F_CRC(IMachine machine) : base(machine, 8)
        {
            IRQ = new GPIO();
            Reset();
        }

        public GPIO IRQ { get; }

        public override void Reset()
        {
            con = 0;
            xor = 0;
            wdat = 0;
            fifo.Clear();
        }

        protected override ushort Read(long offset)
        {
            switch(offset)
            {
            case 0:
                return (ushort)((con & 0x201F) | (fifo.Count == 0 ? 0x40 : 0) | (fifo.Count >= Depth ? 0x80 : 0) | ((Math.Min(31, fifo.Count) & 0x1F) << 8));
            case 2: return xor;
            case 6: return wdat;
            default: return 0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0:
                con = (ushort)(Merge(con, value, mask) & 0x201F);
                if(Bit(con, 4))
                {
                    Process();
                }
                break;
            case 2: xor = (ushort)(Merge(xor, value, mask) | 1); break;
            case 4:
                if(fifo.Count >= Depth)
                {
                    this.Log(LogLevel.Warning, "CRC FIFO full, data dropped");
                    break;
                }
                fifo.Enqueue((ushort)(value & mask));
                if(Bit(con, 4))
                {
                    Process();
                }
                break;
            case 6: wdat = Merge(wdat, value, mask); break;
            }
        }

        private int Length => (con & 0xF) + 1;
        private int Depth => Length <= 8 ? 16 : 8;

        private void Process()
        {
            if(fifo.Count == 0)
            {
                return;
            }
            var top = 1 << (Length - 1);
            var maskBits = (1 << Length) - 1;
            while(fifo.Count > 0)
            {
                var data = fifo.Dequeue();
                for(var i = Length - 1; i >= 0; i--)
                {
                    // augmented form: the data bit enters at the bottom, the bit shifted out feeds back
                    var bit = (data >> i) & 1;
                    var outBit = (wdat & top) != 0;
                    wdat = (ushort)(((wdat << 1) | bit) & maskBits);
                    if(outBit)
                    {
                        wdat ^= (ushort)(xor & maskBits);
                    }
                }
            }
            IRQ.Blink();
        }

        private ushort con, xor, wdat;
        private readonly Queue<ushort> fifo = new Queue<ushort>();
    }
    /// <summary>
    /// dsPIC33F audio DAC (DAC1, MC804/GP804 parts) at 0x03F0: DAC1CON (DACEN, DACSIDL, AMPON, FORM signed,
    /// DACFDIV), DAC1STAT (per channel: OEN, MVOEN, ITYPE, FULL, EMPTY), DAC1DFLT, DAC1RDAT, DAC1LDAT.
    /// Writes to the data registers enter 4-word FIFOs. While DACEN, each channel outputs one sample every
    /// 256 DAC clocks (DACCLK = auxiliary clock / (DACFDIV + 1), see dsPIC33F_SystemControl.AuxiliaryClock);
    /// an empty FIFO outputs DAC1DFLT. Interrupts (outputs RightIRQ/LeftIRQ, pulses): ITYPE 0 when the FIFO
    /// becomes empty, 1 when it has room. Output samples are recorded per channel (<see cref="Samples"/>,
    /// <see cref="SampleCount"/>, <see cref="Voltage"/>: 16-bit code to 0..AVDD, signed codes centred).
    /// </summary>
    public class dsPIC33F_DAC : dsPIC30_Sfr
    {
        public dsPIC33F_DAC(IMachine machine, dsPIC33F_SystemControl system = null, double supply = 3.3) : base(machine, 0x10)
        {
            this.system = system;
            this.supply = supply;
            RightIRQ = new GPIO();
            LeftIRQ = new GPIO();
            timer = new LimitTimer(machine.ClockSource, 1000000, this, "dac", limit: 1, workMode: WorkMode.Periodic, eventEnabled: true);
            timer.LimitReached += Sample;
            Reset();
        }

        public GPIO RightIRQ { get; }
        public GPIO LeftIRQ { get; }

        /// <summary>Samples output so far on channel 0 (right) or 1 (left).</summary>
        public int SampleCount(int channel) => recorded[channel].Count;

        /// <summary>The last <paramref name="count"/> output codes of a channel, hex, oldest first.</summary>
        public string Samples(int channel, int count = 16)
        {
            var l = recorded[channel];
            return string.Join(" ", l.GetRange(Math.Max(0, l.Count - count), Math.Min(count, l.Count)).ConvertAll(x => x.ToString("X4")));
        }

        /// <summary>Output voltage of a channel for its last sample.</summary>
        public double Voltage(int channel)
        {
            var l = recorded[channel];
            if(l.Count == 0)
            {
                return 0;
            }
            var code = l[l.Count - 1];
            var frac = Bit(con, 8) ? ((short)code + 32768) / 65535.0 : code / 65535.0;
            return frac * supply;
        }

        /// <summary>Current sample rate in Hz (0 while disabled).</summary>
        public double SampleRate => Bit(con, 15) ? DacClock / 256.0 : 0;

        public override void Reset()
        {
            con = 0;
            stat = 0;
            dflt = 0;
            fifo[0].Clear();
            fifo[1].Clear();
            recorded[0].Clear();
            recorded[1].Clear();
            timer.Enabled = false;
        }

        protected override ushort Read(long offset)
        {
            switch(offset)
            {
            case 0x0: return con;
            case 0x2: return Status();
            case 0x4: return dflt;
            default: return 0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0x0:
                con = (ushort)(Merge(con, value, mask) & 0xB17F);
                Restart();
                break;
            case 0x2: stat = (ushort)(Merge(stat, value, mask) & 0xA4A4); break;
            case 0x4: dflt = Merge(dflt, value, mask); break;
            case 0x6: Push(0, value); break;
            case 0x8: Push(1, value); break;
            }
        }

        private double DacClock => (system?.AuxiliaryClock ?? 0) / (double)((con & 0x7F) + 1);

        private ushort Status()
        {
            ushort v = stat;
            for(var ch = 0; ch < 2; ch++)
            {
                var shift = ch == 0 ? 0 : 8;
                if(fifo[ch].Count == 0)
                {
                    v |= (ushort)(1 << shift);
                }
                if(fifo[ch].Count >= Depth)
                {
                    v |= (ushort)(2 << shift);
                }
            }
            return v;
        }

        private void Push(int ch, ushort value)
        {
            if(fifo[ch].Count < Depth)
            {
                fifo[ch].Enqueue(value);
            }
        }

        private void Restart()
        {
            timer.Enabled = false;
            var rate = SampleRate;
            if(rate <= 0)
            {
                if(Bit(con, 15))
                {
                    this.Log(LogLevel.Warning, "DAC enabled without an auxiliary clock (ACLKCON / PLL)");
                }
                return;
            }
            timer.Frequency = Math.Max(1UL, (ulong)Math.Round(rate));
            timer.Limit = 1;
            timer.Enabled = true;
        }

        private void Sample()
        {
            for(var ch = 0; ch < 2; ch++)
            {
                var enabled = Bit(stat, ch == 0 ? 7 : 15);
                if(!enabled)
                {
                    continue;
                }
                var hadData = fifo[ch].Count > 0;
                var code = hadData ? fifo[ch].Dequeue() : dflt;
                var l = recorded[ch];
                l.Add(code);
                if(l.Count > 65536)
                {
                    l.RemoveRange(0, 32768);
                }
                var itype = Bit(stat, ch == 0 ? 2 : 10);
                var fire = itype ? fifo[ch].Count < Depth : hadData && fifo[ch].Count == 0;
                if(fire)
                {
                    (ch == 0 ? RightIRQ : LeftIRQ).Blink();
                }
            }
        }

        private const int Depth = 4;
        private readonly dsPIC33F_SystemControl system;
        private readonly double supply;
        private readonly LimitTimer timer;
        private readonly Queue<ushort>[] fifo = { new Queue<ushort>(), new Queue<ushort>() };
        private readonly List<ushort>[] recorded = { new List<ushort>(), new List<ushort>() };
        private ushort con, stat, dflt;
    }
}
