//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Peripherals.UART;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.DSP56300
{
    /// <summary>
    /// DSP56300 interrupt priority controller (DSP56303 User's Manual, section 4.4): IPR-P at X:$FFFFFE and IPR-C at
    /// X:$FFFFFF, mapped as two 32-bit bus words (offset 0: IPR-P, 4: IPR-C), i.e. at 0x07FFFFF8 on the DSP56300 bus.
    ///
    /// GPIO input n is the request whose vector is VBA + 2n (IRQA = 8 ... Host Command = 0x32); true means asserted
    /// (for IRQA-IRQD and NMI: the pin is low). IRQA-IRQD are level-sensitive, or edge-triggered when their IxL2 bit is
    /// set (an assertion is latched until the CPU takes it); NMI (5) is edge-triggered at level 3. The other sources
    /// are the peripherals' request levels; they get their priority level from their IPR field (01: IPL 0, 10: IPL 1,
    /// 11: IPL 2, 00: disabled). The CPU is offered the enabled request with the highest level, and within a level the
    /// one listed first in Table 4-4.
    /// </summary>
    public class DSP56300_InterruptController : IDoubleWordPeripheral, IGPIOReceiver, IKnownSize
    {
        public DSP56300_InterruptController(IMachine machine, CPU.DSP56300 cpu, string model = "dsp56303")
        {
            this.machine = machine;
            this.cpu = cpu;
            switch(model.ToLowerInvariant())
            {
            case "dsp56303": sources = Dsp56303Sources(); break;
            case "dsp56362": sources = Dsp56362Sources(); break;
            default: throw new ArgumentException($"Unknown model {model} (dsp56303, dsp56362)");
            }
            cpu.Acknowledged += OnAcknowledged;
            Reset();
        }

        public long Size => 8;

        /// <summary>The CPU took the interrupt with this vector offset (from VBA, in words).</summary>
        public event Action<int> Serviced;

        public void Reset()
        {
            iprc = iprp = 0;
            Array.Clear(level, 0, level.Length);
            Array.Clear(latched, 0, latched.Length);
            hostCommandPending = false;
            Update();
        }

        public uint ReadDoubleWord(long offset)
        {
            return offset == 0 ? iprp : offset == 4 ? iprc : 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset == 0)
            {
                iprp = value & 0xFFF;
            }
            else if(offset == 4)
            {
                iprc = value & 0xFFFFFF;
            }
            Update();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= Requests)
            {
                this.Log(LogLevel.Warning, "No interrupt request {0}", number);
                return;
            }
            if(number == HostCommand / 2)
            {
                this.Log(LogLevel.Warning, "The host command comes from the HI08 (SetHostCommand)");
                return;
            }
            if(value && !level[number])
            {
                latched[number] = true;
            }
            level[number] = value;
            Update();
        }

        /// <summary>Request state of the source with this vector offset (peripherals use this or the GPIO inputs).</summary>
        public void SetRequest(int vector, bool value)
        {
            OnGPIO(vector / 2, value);
        }

        /// <summary>
        /// The HI08 host command: pending or not, and its vector offset (2 x HV). It has the HI08's level (IPR-P HPL)
        /// and the priority Table 4-4 gives the host command, whatever its vector.
        /// </summary>
        public void SetHostCommand(bool pending, int vector)
        {
            hostCommandPending = pending;
            hostCommandVector = vector;
            Update();
        }

        /// <summary>The level (0-2, 3 for NMI) the source with this vector offset currently has, or -1 when disabled.</summary>
        public int LevelOf(int vector)
        {
            var s = sources.FirstOrDefault(x => x.Vector == vector);
            return s == null ? -1 : SourceLevel(s);
        }

        private int SourceLevel(Source s)
        {
            if(s.Field < 0)
            {
                return 3;
            }
            var reg = s.InIprC ? iprc : iprp;
            var field = (int)((reg >> s.Field) & 3);
            return field - 1;
        }

        private bool EdgeTriggered(Source s)
        {
            return s.Field < 0 || (s.HasMode && ((iprc >> (s.Field + 2)) & 1) != 0);
        }

        private bool Pending(Source s)
        {
            if(s.Vector == HostCommand)
            {
                return hostCommandPending;
            }
            var n = s.Vector / 2;
            return EdgeTriggered(s) ? latched[n] : level[n];
        }

        private void Update()
        {
            Source best = null;
            var bestLevel = -1;
            foreach(var s in sources)
            {
                if(!Pending(s))
                {
                    continue;
                }
                var l = SourceLevel(s);
                if(l > bestLevel)
                {
                    best = s;
                    bestLevel = l;
                }
            }
            offeredHostCommand = best != null && best.Vector == HostCommand;
            if(best == null)
            {
                cpu.RequestInterrupt(-1, 0);
            }
            else
            {
                cpu.RequestInterrupt(best.Vector == HostCommand ? hostCommandVector : best.Vector, bestLevel);
            }
        }

        private void OnAcknowledged(int vector)
        {
            if(offeredHostCommand && vector == hostCommandVector)
            {
                hostCommandPending = false;
                Serviced?.Invoke(HostCommand);
                Update();
                return;
            }
            var s = sources.FirstOrDefault(x => x.Vector == vector);
            if(s != null && EdgeTriggered(s))
            {
                latched[vector / 2] = false;
            }
            Serviced?.Invoke(vector);
            Update();
        }

        private static List<Source> Dsp56303Sources()
        {
            // Table 4-4 order within a level; vectors from Table 4-2
            var l = new List<Source>
            {
                new Source(0x0A, false, -1),                                       // NMI
                new Source(0x10, true, 0, true), new Source(0x12, true, 3, true),  // IRQA, IRQB
                new Source(0x14, true, 6, true), new Source(0x16, true, 9, true),  // IRQC, IRQD
            };
            for(var d = 0; d < 6; d++)
            {
                l.Add(new Source(0x18 + 2 * d, true, 12 + 2 * d));                 // DMA channels
            }
            foreach(var v in new[] { 0x64, 0x62, 0x60 })
            {
                l.Add(new Source(v, false, 0));                                    // HI08: command, transmit, receive
            }
            foreach(var v in new[] { 0x32, 0x30, 0x34, 0x38, 0x3A, 0x36 })
            {
                l.Add(new Source(v, false, 2));                                    // ESSI0
            }
            foreach(var v in new[] { 0x42, 0x40, 0x44, 0x48, 0x4A, 0x46 })
            {
                l.Add(new Source(v, false, 4));                                    // ESSI1
            }
            foreach(var v in new[] { 0x52, 0x50, 0x54, 0x56, 0x58 })
            {
                l.Add(new Source(v, false, 6));                                    // SCI
            }
            foreach(var v in new[] { 0x26, 0x24, 0x2A, 0x28, 0x2E, 0x2C })
            {
                l.Add(new Source(v, false, 8));                                    // timers: overflow, compare
            }
            return l;
        }

        /// <summary>The vector offset that stands for "the host command" in <see cref="Serviced"/>.</summary>
        public const int HostCommand = 0x64;

        private bool hostCommandPending;
        private bool offeredHostCommand;
        private int hostCommandVector = HostCommand;
        private static List<Source> Dsp56362Sources()
        {
            // DSP56362 User Manual Table D-3 order within a level, vectors from Table D-2, IPR-P fields from Figure 4-3
            var l = new List<Source>
            {
                new Source(0x0A, false, -1),
                new Source(0x10, true, 0, true), new Source(0x12, true, 3, true),
                new Source(0x14, true, 6, true), new Source(0x16, true, 9, true),
            };
            for(var d = 0; d < 6; d++)
            {
                l.Add(new Source(0x18 + 2 * d, true, 12 + 2 * d));
            }
            foreach(var v in new[] { 0x34, 0x32, 0x30, 0x36, 0x3C, 0x3E, 0x3A, 0x38 })
            {
                l.Add(new Source(v, false, 0));                                    // ESAI
            }
            foreach(var v in new[] { 0x4C, 0x4A, 0x42, 0x48, 0x40, 0x44 })
            {
                l.Add(new Source(v, false, 2));                                    // SHI
            }
            foreach(var v in new[] { 0x64, 0x60, 0x62 })
            {
                l.Add(new Source(v, false, 4));                                    // HDI08
            }
            foreach(var v in new[] { 0x28, 0x2A, 0x2E })
            {
                l.Add(new Source(v, false, 6));                                    // DAX
            }
            foreach(var v in new[] { 0x56, 0x54, 0x5A, 0x58, 0x5E, 0x5C })
            {
                l.Add(new Source(v, false, 8));                                    // timers
            }
            return l;
        }

        private uint iprc;
        private uint iprp;
        private readonly bool[] level = new bool[Requests];
        private readonly bool[] latched = new bool[Requests];
        private readonly List<Source> sources;
        private readonly IMachine machine;
        private readonly CPU.DSP56300 cpu;

        private const int Requests = 128;

        private class Source
        {
            public Source(int vector, bool inIprC, int field, bool hasMode = false)
            {
                Vector = vector;
                InIprC = inIprC;
                Field = field;
                HasMode = hasMode;
            }

            public int Vector { get; }
            public bool InIprC { get; }
            public int Field { get; }       // the IPL field's low bit, -1: level 3
            public bool HasMode { get; }    // IRQx: the bit above the field selects edge triggering
        }
    }

    /// <summary>
    /// DSP56303 triple timer (DSP56303 User's Manual, chapter 9), X:$FFFF80-$FFFF8F (0x07FFFE00 on the DSP56300 bus,
    /// one register per 32-bit word): TPCR $82, TPLR $83, then for timer 2, 1, 0 at $84, $88, $8C: TCR (count, read
    /// only), TCPR (compare), TLR (load), TCSR (control/status).
    ///
    /// The timer modes 0-2 count CLK/2 (<paramref name="frequency"/>, or the prescaler when PCE is set): setting TE
    /// loads TLR; TCF is set N - M + 1 counts later (N: TCPR, M: TLR) and then, with TRM, the count reloads; without TRM
    /// it runs on to $FFFFFF, overflows to 0 (TOF) and continues. TCF/TOF are cleared by writing 1 to them or when their
    /// interrupt is serviced; with TCIE/TOIE they request the compare/overflow interrupt (VBA + $24/$26 + 4 x timer;
    /// <c>vectorBase</c> $54 for the DSP56362's timer/event counter, which has the same registers).
    /// The TIO pins, the measurement modes and the watchdog modes are not modelled.
    /// </summary>
    public class DSP56303_TripleTimer : IDoubleWordPeripheral, IKnownSize
    {
        public DSP56303_TripleTimer(IMachine machine, DSP56300_InterruptController controller, long frequency = 50000000, int vectorBase = 0x24)
        {
            this.controller = controller;
            this.frequency = frequency;
            this.vectorBase = vectorBase;
            for(var i = 0; i < 3; i++)
            {
                channels[i] = new Channel(this, machine, i);
            }
            controller.Serviced += vector =>
            {
                for(var i = 0; i < 3; i++)
                {
                    if(vector == vectorBase + 4 * i)
                    {
                        channels[i].ClearFlags(TCF);
                    }
                    else if(vector == vectorBase + 2 + 4 * i)
                    {
                        channels[i].ClearFlags(TOF);
                    }
                }
            };
            Reset();
        }

        public long Size => 0x40;

        public void Reset()
        {
            tpcr = tplr = 0;
            foreach(var c in channels)
            {
                c.Reset();
            }
        }

        public uint ReadDoubleWord(long offset)
        {
            var w = (int)(offset >> 2);
            switch(w)
            {
            case 2: return tpcr;
            case 3: return tplr;
            }
            if(w < 4 || w > 15)
            {
                return 0;
            }
            return channels[(15 - w) / 4].Read(w & 3);
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            var w = (int)(offset >> 2);
            value &= 0xFFFFFF;
            switch(w)
            {
            case 2: tpcr = value; return;
            case 3: tplr = value; return;
            }
            if(w < 4 || w > 15)
            {
                return;
            }
            channels[(15 - w) / 4].Write(w & 3, value);
        }

        private uint tpcr;
        private uint tplr;
        private readonly Channel[] channels = new Channel[3];
        private readonly DSP56300_InterruptController controller;
        private readonly long frequency;
        private readonly int vectorBase;

        private const uint TE = 1u << 0;
        private const uint TOIE = 1u << 1;
        private const uint TCIE = 1u << 2;
        private const uint TRM = 1u << 9;
        private const uint PCE = 1u << 15;
        private const uint TOF = 1u << 20;
        private const uint TCF = 1u << 21;
        private const uint M24 = 0xFFFFFF;

        private class Channel
        {
            public Channel(DSP56303_TripleTimer parent, IMachine machine, int index)
            {
                this.parent = parent;
                this.index = index;
                timer = new LimitTimer(machine.ClockSource, (ulong)parent.frequency, parent, $"timer{index}", 0xFFFFFFFF,
                    Direction.Ascending, enabled: false, workMode: WorkMode.Periodic, eventEnabled: true);
                timer.LimitReached += OnEvent;
            }

            public void Reset()
            {
                timer.Enabled = false;
                tcsr = tlr = tcpr = 0;
                count = 0;
                UpdateRequests();
            }

            public uint Read(int register)
            {
                switch(register)
                {
                case 0: return Count;            // TCR
                case 1: return tcpr;
                case 2: return tlr;
                default: return tcsr;
                }
            }

            public void Write(int register, uint value)
            {
                switch(register)
                {
                case 0:
                    return;                      // TCR is read-only
                case 1:
                    count = Count;
                    tcpr = value;
                    Schedule();
                    return;
                case 2:
                    tlr = value;
                    return;
                }
                var wasEnabled = (tcsr & TE) != 0;
                var clear = value & (TOF | TCF);
                tcsr = (value & ~(TOF | TCF) & 0x00AFF7) | (tcsr & (TOF | TCF) & ~clear);
                if((tcsr & PCE) != 0)
                {
                    parent.Log(LogLevel.Warning, "Timer {0}: the prescaler clock is not modelled; counting CLK/2", index);
                }
                if((tcsr & TE) == 0)
                {
                    tcsr &= ~(TOF | TCF);
                    timer.Enabled = false;
                }
                else if(!wasEnabled)
                {
                    count = tlr;
                    Schedule();
                }
                else
                {
                    count = Count;
                    Schedule();
                }
                UpdateRequests();
            }

            public void ClearFlags(uint flags)
            {
                tcsr &= ~flags;
                UpdateRequests();
            }

            private uint Count => timer.Enabled ? (uint)((count + timer.Value) & M24) : count;

            private ulong ToCompare => (((ulong)tcpr - count) & M24) + 1;
            private ulong ToOverflow => 0x1000000ul - count;

            private void Schedule()
            {
                timer.Enabled = false;
                if((tcsr & TE) == 0)
                {
                    return;
                }
                timer.Value = 0;
                timer.Limit = Math.Min(ToCompare, ToOverflow);
                timer.Enabled = true;
            }

            private void OnEvent()
            {
                var steps = timer.Limit;
                var compare = steps == ToCompare;
                var overflow = steps == ToOverflow;
                count = (uint)((count + steps) & M24);
                if(compare)
                {
                    tcsr |= TCF;
                    if((tcsr & TRM) != 0)
                    {
                        count = tlr;
                    }
                }
                if(overflow)
                {
                    tcsr |= TOF;
                }
                Schedule();
                UpdateRequests();
            }

            private void UpdateRequests()
            {
                parent.controller.SetRequest(parent.vectorBase + 4 * index, (tcsr & (TCF | TCIE)) == (TCF | TCIE));
                parent.controller.SetRequest(parent.vectorBase + 2 + 4 * index, (tcsr & (TOF | TOIE)) == (TOF | TOIE));
            }

            private uint tcsr;
            private uint tlr;
            private uint tcpr;
            private uint count;
            private readonly LimitTimer timer;
            private readonly DSP56303_TripleTimer parent;
            private readonly int index;
        }
    }
}

namespace Antmicro.Renode.Peripherals.DSP56300
{
    /// <summary>
    /// DSP56303/56362-style 8-bit host interface HI08 (DSP56303 User's Manual, chapter 6).
    ///
    /// DSP side: X:$FFFFC2-$FFFFC9 (0x07FFFF08 on the DSP56300 bus, one register per 32-bit word): HCR, HSR, HPCR,
    /// HBAR, HRX (read), HTX (write), HDDR, HDR. Host side: the eight byte registers ICR, CVR, ISR, IVR, -, RXH/TXH,
    /// RXM/TXM, RXL/TXL (order of the data bytes per ICR HLEND), as the region "host" for a host CPU's bus, and as
    /// <see cref="HostRead"/>/<see cref="HostWrite"/> for scripts. The host side works while HPCR HEN is set.
    ///
    /// Writing the last transmit byte (TXL, or TXH with HLEND) moves TXH:TXM:TXL to HRX when HRX is empty (HRDF set,
    /// TXDE set again); reading HRX empties it and takes the next host word. Writing HTX moves it to RXH:RXM:RXL when
    /// they are empty (RXDF set, HTDE set again); reading the last receive byte empties them. CVR HC sets HCP: with
    /// HCIE that is an interrupt at 2 x HV (HV resets to $32: the vector table's host command at $64), and taking
    /// it clears HC. HRDF/HTDE with HRIE/HTIE request VBA + $60/$62. <see cref="HostRequest"/> is HREQ: active high,
    /// asserted while RREQ and RXDF or TREQ and TXDE (single request mode). GPIO (HDDR/HDR) is register-only.
    /// </summary>
    public class DSP56300_HI08 : IDoubleWordPeripheral, IKnownSize
    {
        public DSP56300_HI08(IMachine machine, DSP56300_InterruptController controller)
        {
            this.controller = controller;
            controller.Serviced += vector =>
            {
                if(vector == DSP56300_InterruptController.HostCommand)
                {
                    cvr &= 0x7F;
                    Update();
                }
            };
            Reset();
        }

        public long Size => 0x20;

        public GPIO HostRequest { get; } = new GPIO();

        public void Reset()
        {
            hcr = hpcr = hddr = hdr = 0;
            hbar = 0x80;
            hf01 = 0;
            hrdf = false;
            htde = true;
            hrx = htx = 0;
            icr = 0;
            cvr = 0x32;
            ivr = 0x0F;
            txde = true;
            rxdf = false;
            tx = rx = 0;
            Update();
        }

        // ---- DSP side ----

        public uint ReadDoubleWord(long offset)
        {
            switch(offset >> 2)
            {
            case 0: return hcr;
            case 1: return (uint)((hrdf ? 1 : 0) | (htde ? 2 : 0) | ((cvr & 0x80) != 0 ? 4 : 0) | hf01 << 3);
            case 2: return hpcr;
            case 3: return hbar;
            case 4:
            {
                var value = hrx;
                if(hrdf)
                {
                    hrdf = false;
                    TransferToDsp();
                    Update();
                }
                return value;
            }
            case 5: return 0;               // HTX is write-only
            case 6: return hddr;
            case 7: return hdr;
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            value &= 0xFFFFFF;
            switch(offset >> 2)
            {
            case 0: hcr = value & 0x1F; break;
            case 1: break;                   // HSR is read-only
            case 2:
                hpcr = value & 0xFF7F;
                if((hpcr & HEN) == 0)
                {
                    // individual reset: HCP, HRDF cleared, HTDE set, the data registers empty
                    cvr &= 0x7F;
                    hrdf = false;
                    htde = true;
                    txde = true;
                    rxdf = false;
                }
                break;
            case 3: hbar = value & 0xFF; break;
            case 4: break;                   // HRX is read-only
            case 5:
                htx = value;
                htde = false;
                TransferToHost();
                break;
            case 6: hddr = value & 0xFFFF; break;
            case 7: hdr = value & 0xFFFF; break;
            }
            Update();
        }

        // ---- host side ----

        [ConnectionRegion("host")]
        public byte ReadByteFromHost(long offset)
        {
            return HostRead((int)offset);
        }

        [ConnectionRegion("host")]
        public void WriteByteToHost(long offset, byte value)
        {
            HostWrite((int)offset, value);
        }

        /// <summary>Read host register 0-7 (ICR, CVR, ISR, IVR, -, data bytes).</summary>
        public byte HostRead(int address)
        {
            if((hpcr & HEN) == 0)
            {
                return 0;
            }
            switch(address & 7)
            {
            case 0: return icr;
            case 1: return cvr;
            case 2:
                return (byte)((rxdf ? 1 : 0) | (txde ? 2 : 0) | (txde && !hrdf ? 4 : 0) | ((hcr >> 3) & 3) << 3
                              | (HostRequestActive ? 0x80 : 0));
            case 3: return ivr;
            case 4: return 0;
            }
            var shift = ByteShift(address & 7);
            var value = (byte)(rx >> shift);
            if(shift == LastByteShift(false) && rxdf)
            {
                rxdf = false;
                TransferToHost();
                Update();
            }
            return value;
        }

        /// <summary>Write host register 0-7.</summary>
        public void HostWrite(int address, byte value)
        {
            if((hpcr & HEN) == 0)
            {
                this.Log(LogLevel.Warning, "Host write to {0} while HEN is clear", address);
                return;
            }
            switch(address & 7)
            {
            case 0:
                icr = (byte)(value & 0x3F);
                hf01 = (uint)(value >> 3) & 3;
                if((value & 0x80) != 0)
                {
                    Initialize();
                }
                break;
            case 1:
                cvr = value;
                break;
            case 2:
                break;
            case 3:
                ivr = value;
                break;
            case 4:
                break;
            default:
            {
                var shift = ByteShift(address & 7);
                tx = (tx & ~(0xFFu << shift)) | (uint)value << shift;
                if(shift == LastByteShift(true))
                {
                    txde = false;
                    TransferToDsp();
                }
                break;
            }
            }
            Update();
        }

        /// <summary>Host side: write a 24-bit word (TXH, TXM, TXL).</summary>
        public void HostWriteWord(uint word)
        {
            var little = (icr & HLEND) != 0;
            HostWrite(little ? 7 : 5, (byte)(word >> 16));
            HostWrite(6, (byte)(word >> 8));
            HostWrite(little ? 5 : 7, (byte)word);
        }

        /// <summary>Host side: read a 24-bit word (RXH, RXM, RXL).</summary>
        public uint HostReadWord()
        {
            var little = (icr & HLEND) != 0;
            uint h = HostRead(little ? 7 : 5);
            uint m = HostRead(6);
            uint l = HostRead(little ? 5 : 7);
            return h << 16 | m << 8 | l;
        }

        private bool HostRequestActive => (hpcr & HEN) != 0 && (((icr & RREQ) != 0 && rxdf) || ((icr & TREQ) != 0 && txde));

        // the byte of the data registers at host address 5-7
        private int ByteShift(int address)
        {
            var little = (icr & HLEND) != 0;
            var index = little ? address - 5 : 7 - address;     // 0: low byte
            return 8 * index;
        }

        // the byte whose access completes a transfer: TXL/RXL (HLEND = 0, address 7) or TXH/RXH (HLEND = 1, address 7)
        private int LastByteShift(bool transmit)
        {
            return (icr & HLEND) != 0 ? 16 : 0;
        }

        private void Initialize()
        {
            var t = (icr & TREQ) != 0;
            var r = (icr & RREQ) != 0;
            if(r)
            {
                rxdf = false;
                htde = true;
            }
            if(t)
            {
                txde = true;
                hrdf = false;
            }
            icr &= 0x7F;
        }

        private void TransferToDsp()
        {
            if(!txde && !hrdf)
            {
                hrx = tx & 0xFFFFFF;
                hrdf = true;
                txde = true;
            }
        }

        private void TransferToHost()
        {
            if(!htde && !rxdf)
            {
                rx = htx;
                rxdf = true;
                htde = true;
            }
        }

        private void Update()
        {
            var on = (hpcr & HEN) != 0;
            controller.SetRequest(0x60, on && hrdf && (hcr & 1) != 0);
            controller.SetRequest(0x62, on && htde && (hcr & 2) != 0);
            controller.SetHostCommand(on && (cvr & 0x80) != 0 && (hcr & 4) != 0, 2 * (cvr & 0x7F));
            HostRequest.Set(HostRequestActive);
        }

        private uint hcr, hpcr, hbar, hddr, hdr, hf01;
        private bool hrdf, htde;
        private uint hrx, htx;
        private byte icr, cvr, ivr;
        private bool txde, rxdf;
        private uint tx, rx;
        private readonly DSP56300_InterruptController controller;

        private const uint HEN = 1u << 6;
        private const byte RREQ = 1 << 0;
        private const byte TREQ = 1 << 1;
        private const byte HLEND = 1 << 5;
    }
}

namespace Antmicro.Renode.Peripherals.DSP56300
{
    /// <summary>
    /// DSP56303 serial communication interface SCI (DSP56303 User's Manual, chapter 8): X:$FFFF93-$FFFF9C
    /// (0x07FFFE4C on the DSP56300 bus, one register per 32-bit word): SSR $93, STXA $94, STXL/STXM/STXH $95-$97,
    /// SRXL/SRXM/SRXH $98-$9A, SCCR $9B, SCR $9C; the port E registers $9D-$9F are plain registers.
    ///
    /// The asynchronous modes are a Renode UART: a character written to STXL, STXM or STXH (bits 7-0, 15-8 or 23-16
    /// of the word; STXA for the address bit modes) is sent at once while TE is set, and TDRE/TRNE stay set; a
    /// received character waits until the previous one has been read and then sets RDRF, read in bits 7-0, 15-8 or
    /// 23-16 through SRXL, SRXM or SRXH. Interrupts: receive VBA + $50 (RIE), transmit $54 (TIE, while TDRE and TE).
    /// The baud rate is Fcore / (64 x (CD + 1)) (x 1/8 with SCP). The synchronous mode, the idle line and timer
    /// interrupts, parity and the 9-bit formats are not modelled.
    /// </summary>
    public class DSP56303_SCI : UARTBase, IDoubleWordPeripheral, IKnownSize
    {
        public DSP56303_SCI(IMachine machine, DSP56300_InterruptController controller, long frequency = 100000000) : base(machine)
        {
            this.controller = controller;
            this.frequency = frequency;
            Reset();
        }

        public long Size => 0x34;

        /// <summary>The characters sent so far (the last 4096), for scripts and tests.</summary>
        public string Transmitted => sent.ToString();

        public override Bits StopBits => Bits.One;
        public override Parity ParityBit => Parity.None;
        public override uint BaudRate => (uint)(frequency / (64L * ((sccr & 0xFFF) + 1) * ((sccr & (1u << 13)) != 0 ? 8 : 1)));

        public override void Reset()
        {
            base.Reset();
            scr = sccr = 0;
            port = new uint[3];
            rdrf = false;
            received = 0;
            sent?.Clear();
            UpdateInterrupts();
        }

        public uint ReadDoubleWord(long offset)
        {
            var w = (int)(offset >> 2);       // 0: SSR ($93)
            switch(w)
            {
            case 0:
                return (uint)(1 | 2 | (rdrf ? 4 : 0));          // TRNE, TDRE, RDRF
            case 5: case 6: case 7:
            {
                var value = (uint)received << (8 * (w - 5));
                if(rdrf)
                {
                    rdrf = false;
                    Fill();
                    UpdateInterrupts();
                }
                return value;
            }
            case 8: return sccr;
            case 9: return scr;
            case 10: case 11: case 12: return port[w - 10];
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            var w = (int)(offset >> 2);
            value &= 0xFFFFFF;
            switch(w)
            {
            case 1: case 2: case 3: case 4:
                if((scr & TE) != 0)
                {
                    var c = (byte)(value >> (w == 1 ? 0 : 8 * (w - 2)));
                    TransmitCharacter(c);
                    sent.Append((char)c);
                    if(sent.Length > 4096)
                    {
                        sent.Remove(0, sent.Length - 4096);
                    }
                }
                else
                {
                    this.Log(LogLevel.Warning, "Transmit while TE is clear: 0x{0:X}", value);
                }
                break;
            case 8: sccr = value & 0xFFFF; break;
            case 9:
                scr = value & 0x1FFFF;
                Fill();
                break;
            case 10: case 11: case 12: port[w - 10] = value; break;
            }
            UpdateInterrupts();
        }

        protected override void CharWritten()
        {
            Fill();
            UpdateInterrupts();
        }

        protected override void QueueEmptied()
        {
        }

        private void Fill()
        {
            if(!rdrf && (scr & RE) != 0 && TryGetCharacter(out var c))
            {
                received = c;
                rdrf = true;
            }
        }

        private void UpdateInterrupts()
        {
            controller.SetRequest(0x50, rdrf && (scr & RIE) != 0);
            controller.SetRequest(0x54, (scr & TE) != 0 && (scr & TIE) != 0);
        }

        private uint scr, sccr;
        private uint[] port;
        private readonly System.Text.StringBuilder sent = new System.Text.StringBuilder();
        private bool rdrf;
        private byte received;
        private readonly long frequency;
        private readonly DSP56300_InterruptController controller;

        private const uint RE = 1u << 8;
        private const uint TE = 1u << 9;
        private const uint RIE = 1u << 11;
        private const uint TIE = 1u << 12;
    }

    /// <summary>
    /// DSP56303 enhanced synchronous serial interface ESSI (DSP56303 User's Manual, chapter 7). ESSI0 is at
    /// X:$FFFFB1-$FFFFBF (bus 0x07FFFEC4), ESSI1 at X:$FFFFA1-$FFFFAF (0x07FFFE84); one register per 32-bit word:
    /// RSMB, RSMA, TSMB, TSMA, CRA, CRB, SSISR, RX, TSR, TX2, TX1, TX0, then the port C/D registers (plain).
    ///
    /// Time slots are simulated, not bits: one slot per word period, DC + 1 slots per frame. The word rate is
    /// <see cref="WordRate"/> when set (an external clock, e.g. a codec), otherwise the internal bit clock
    /// Fcore / (4 x PM+1 x (8 with PSR clear)) over the word length. In each enabled transmit slot (slot 0 in normal
    /// mode; TSMA/TSMB in network mode) the TX registers of the enabled transmitters are sent (<see cref="Transmitted"/>,
    /// <see cref="OutputFile"/>), TDE is set, and TUE when they had not been rewritten; TDE is cleared when all the
    /// enabled TX registers or TSR have been written. In each enabled receive slot RX takes the next sample of
    /// <see cref="QueueSample"/> (0 when there is none) and RDF is set (ROE when it already was). Interrupts (ESSI0;
    /// ESSI1 is $10 higher): receive $30, receive with exception $32, receive last slot $34, transmit $36, transmit
    /// with exception $38, transmit last slot $3A. Frame sync and clock pins, and the flags pins, are not modelled.
    /// </summary>
    public class DSP56303_ESSI : IDoubleWordPeripheral, IKnownSize
    {
        public DSP56303_ESSI(IMachine machine, DSP56300_InterruptController controller, int index = 0, long frequency = 100000000)
        {
            this.controller = controller;
            this.frequency = frequency;
            vectorBase = 0x30 + 0x10 * index;
            timer = new LimitTimer(machine.ClockSource, 1000000000, this, "slot", 0xFFFFFFFF, Direction.Ascending,
                enabled: false, workMode: WorkMode.Periodic, eventEnabled: true);
            timer.LimitReached += OnSlot;
            Reset();
        }

        public long Size => 0x3C;

        /// <summary>Words per second from an external clock; 0: the internal clock.</summary>
        public long WordRate
        {
            get => wordRate;
            set
            {
                wordRate = value;
                Schedule();
            }
        }

        /// <summary>When set, every transmitted slot is appended as a line "slot tx0 tx1 tx2" (hex).</summary>
        public string OutputFile { get; set; }

        /// <summary>A transmitted slot: slot number and the TX0, TX1, TX2 words.</summary>
        public event Action<int, uint, uint, uint> Transmitted;

        public int TransmittedCount => transmitted.Count;

        /// <summary>TX0 of the n-th transmitted slot (0 first), or the TX register given by <paramref name="register"/>.</summary>
        public uint GetTransmitted(int n, int register = 0)
        {
            return n < transmitted.Count ? transmitted[n][register] : 0;
        }

        public void QueueSample(uint value)
        {
            input.Enqueue(value & 0xFFFFFF);
        }

        public void Reset()
        {
            cra = crb = tsr = 0;
            tsma = tsmb = rsma = rsmb = 0xFFFF;
            Array.Clear(tx, 0, 3);
            Array.Clear(port, 0, 3);
            rx = 0;
            tde = rdf = tue = roe = false;
            written = 0;
            slot = 0;
            transmitted.Clear();
            input.Clear();
            timer.Enabled = false;
            Update();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset >> 2)
            {
            case 0: return rsmb;
            case 1: return rsma;
            case 2: return tsmb;
            case 3: return tsma;
            case 4: return cra;
            case 5: return crb;
            case 6:
                statusRead = true;
                return (uint)((slot == 0 ? 0xC : 0) | (tue ? 0x10 : 0) | (roe ? 0x20 : 0) | (tde ? 0x40 : 0) | (rdf ? 0x80 : 0));
            case 7:
                rdf = false;
                if(statusRead)
                {
                    roe = false;
                }
                Update();
                return rx;
            case 12: case 13: case 14: return port[(offset >> 2) - 12];
            }
            return 0;                    // TSR and TX are write-only
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            value &= 0xFFFFFF;
            var w = (int)(offset >> 2);
            switch(w)
            {
            case 0: rsmb = value & 0xFFFF; break;
            case 1: rsma = value & 0xFFFF; break;
            case 2: tsmb = value & 0xFFFF; break;
            case 3: tsma = value & 0xFFFF; break;
            case 4: cra = value; Schedule(); break;
            case 5:
            {
                var wasOn = (crb & (TEALL | RE)) != 0;
                crb = value;
                if((crb & (TEALL | RE)) == 0)
                {
                    tde = rdf = tue = roe = false;
                }
                else if(!wasOn)
                {
                    slot = 0;
                }
                Schedule();
                break;
            }
            case 8:                       // TSR: nothing goes out in the next slot
                written = Enabled;
                skipNext = true;
                tde = false;
                break;
            case 9: case 10: case 11:
            {
                var n = 11 - w;            // TX2 at 9, TX1 at 10, TX0 at 11
                tx[n] = value;
                written |= 1 << n;
                if((written & Enabled) == Enabled)
                {
                    tde = false;
                    if(statusRead)
                    {
                        tue = false;
                    }
                }
                break;
            }
            case 12: case 13: case 14: port[w - 12] = value; break;
            }
            Update();
        }

        private int Enabled => ((crb & TE0) != 0 ? 1 : 0) | ((crb & TE1) != 0 ? 2 : 0) | ((crb & TE2) != 0 ? 4 : 0);

        private int SlotsPerFrame => (int)((cra >> 12) & 0x1F) + 1;

        private bool Network => (crb & MOD) != 0;

        private int WordBits
        {
            get
            {
                switch((cra >> 19) & 7)
                {
                case 0: return 8;
                case 1: return 12;
                case 2: return 16;
                case 4: return 32;
                default: return 24;
                }
            }
        }

        private void Schedule()
        {
            timer.Enabled = false;
            if((crb & (TEALL | RE)) == 0)
            {
                return;
            }
            double rate = wordRate;
            if(rate <= 0)
            {
                var pm = (cra & 0xFF) + 1;
                var psr = (cra & (1u << 11)) != 0 ? 1 : 8;
                rate = frequency / (4.0 * pm * psr) / WordBits;
            }
            timer.Value = 0;
            timer.Limit = Math.Max(1, (ulong)(1e9 / rate));
            timer.Enabled = true;
        }

        private void OnSlot()
        {
            var last = slot == SlotsPerFrame - 1;
            var txOn = Enabled != 0 && (Network ? ((tsmb << 16 | tsma) >> slot & 1) != 0 : slot == 0);
            var rxOn = (crb & RE) != 0 && (Network ? ((rsmb << 16 | rsma) >> slot & 1) != 0 : slot == 0);
            if(Enabled != 0 && (Network || slot == 0))
            {
                if(txOn && !skipNext)
                {
                    if(tde)
                    {
                        tue = true;
                    }
                    var words = new[] { tx[0], tx[1], tx[2] };
                    transmitted.Add(words);
                    Transmitted?.Invoke(slot, words[0], words[1], words[2]);
                    if(OutputFile != null)
                    {
                        System.IO.File.AppendAllText(OutputFile, $"{slot} {words[0]:x6} {words[1]:x6} {words[2]:x6}\n");
                    }
                }
                skipNext = false;
                tde = true;
                written = 0;
                statusRead = false;
            }
            if(rxOn)
            {
                if(rdf)
                {
                    roe = true;
                }
                rx = input.Count > 0 ? input.Dequeue() : 0;
                rdf = true;
            }
            lastSlot = last;
            slot = last ? 0 : slot + 1;
            Update();
            lastSlot = false;
        }

        private void Update()
        {
            controller.SetRequest(vectorBase + 0x0, rdf && (crb & RIE) != 0);
            controller.SetRequest(vectorBase + 0x2, roe && (crb & REIE) != 0);
            controller.SetRequest(vectorBase + 0x4, lastSlot && (crb & RLIE) != 0);
            controller.SetRequest(vectorBase + 0x6, tde && (crb & TIE) != 0);
            controller.SetRequest(vectorBase + 0x8, tue && (crb & TEIE) != 0);
            controller.SetRequest(vectorBase + 0xA, lastSlot && (crb & TLIE) != 0);
        }

        private uint cra, crb, tsr, tsma, tsmb, rsma, rsmb, rx;
        private readonly uint[] tx = new uint[3];
        private readonly uint[] port = new uint[3];
        private bool tde, rdf, tue, roe, statusRead, skipNext, lastSlot;
        private int written, slot;
        private long wordRate;
        private readonly List<uint[]> transmitted = new List<uint[]>();
        private readonly Queue<uint> input = new Queue<uint>();
        private readonly LimitTimer timer;
        private readonly long frequency;
        private readonly int vectorBase;
        private readonly DSP56300_InterruptController controller;

        private const uint MOD = 1u << 13;
        private const uint TE2 = 1u << 14;
        private const uint TE1 = 1u << 15;
        private const uint TE0 = 1u << 16;
        private const uint TEALL = TE0 | TE1 | TE2;
        private const uint RE = 1u << 17;
        private const uint TIE = 1u << 18;
        private const uint RIE = 1u << 19;
        private const uint TLIE = 1u << 20;
        private const uint RLIE = 1u << 21;
        private const uint TEIE = 1u << 22;
        private const uint REIE = 1u << 23;
    }
}
