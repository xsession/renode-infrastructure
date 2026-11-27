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
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Concerto
{
    /// <summary>
    /// M3 micro DMA (SPRUH22 chapter 16, ARM PL230 with TI channel mapping), 32 channels.
    /// Registers: STAT, CFG (MASTEN), CTLBASE (1 KB aligned; alternate structures at +0x200), ALTBASE,
    /// WAITSTAT, SWREQ, USEBURSTSET/CLR, REQMASKSET/CLR, ENASET/CLR, ALTSET/CLR, PRIOSET/CLR, ERRCLR,
    /// CHALT (first/second mapping) and CHMAP0-3 (4 bits per channel: first, second, third mapping).
    /// Channel control structures (SRCENDP, DSTENDP, CHCTL) in memory: DSTINC/DSTSIZE/SRCINC/SRCSIZE,
    /// ARBSIZE (2^n items between arbitrations), XFERSIZE (n - 1), NXTUSEBURST, XFERMODE: stop, basic,
    /// auto, ping-pong, memory and peripheral scatter-gather (with the alternate variants). The next item
    /// of a channel is at END - (remaining - 1) x increment; CHCTL is written back after each arbitration.
    ///
    /// Requests: GPIO input 4 c + e is peripheral request e (CHMAP encoding 0-2) of channel c, a level
    /// that the peripheral holds while it needs service; SWREQ requests a channel from software. A channel
    /// requested by its mapped peripheral moves items while the request stays high (up to ARBSIZE per
    /// arbitration; a basic transfer stops when the request drops). At the end the channel is disabled
    /// (ENA cleared, XFERMODE stop) and the peripheral is told through output 4 c + e (a pulse:
    /// connect it to the peripheral's DMA-done input); software-requested transfers pulse that output too when
    /// it is connected (a peripheral's channel), else <see cref="SoftwareIRQ"/>. Bus errors set ERRCLR and <see cref="ErrorIRQ"/>. Data moves at once; the
    /// completion pulse of a software-requested transfer comes 2 M3 cycles per item later (its bus time), so
    /// code that restarts the transfer from its interrupt leaves the CPU time in between, as on silicon.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord | AllowedTranslation.WordToDoubleWord)]
    public class Concerto_UDMA : IDoubleWordPeripheral, IKnownSize, IGPIOReceiver, INumberedGPIOOutput
    {
        public Concerto_UDMA(IMachine machine, ICPU cpu = null, Concerto_Clocks clocks = null)
        {
            this.machine = machine;
            this.cpu = cpu;
            this.clocks = clocks;
            SoftwareIRQ = new GPIO();
            ErrorIRQ = new GPIO();
            var d = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 128; i++)
            {
                d[i] = new GPIO();
            }
            Connections = d;
            Reset();
        }

        public long Size => 0x1000;
        public GPIO SoftwareIRQ { get; }
        public GPIO ErrorIRQ { get; }
        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public void Reset()
        {
            masten = false;
            ctlbase = 0;
            useburst = reqmask = ena = alt = prio = 0;
            err = false;
            for(var i = 0; i < 4; i++)
            {
                chmap[i] = 0;
            }
            Array.Clear(requests, 0, requests.Length);
            Array.Clear(swItems, 0, swItems.Length);
            ErrorIRQ.Set(false);
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= 128)
            {
                return;
            }
            requests[number] = value;
            if(value)
            {
                Service(number / 4);
            }
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x000: return (31u << 16) | (masten ? 1u : 0u);
            case 0x008: return ctlbase;
            case 0x00C: return ctlbase + 0x200;
            case 0x010: return 0;                       // WAITSTAT
            case 0x018: return useburst;
            case 0x020: return reqmask;
            case 0x028: return ena;
            case 0x030: return alt;
            case 0x038: return prio;
            case 0x04C: return err ? 1u : 0u;
            case 0x500:
            {
                uint v = 0;
                for(var c = 0; c < 32; c++)
                {
                    if(Map(c) == 1)
                    {
                        v |= 1u << c;
                    }
                }
                return v;
            }
            case 0x510: case 0x514: case 0x518: case 0x51C: return chmap[(offset - 0x510) / 4];
            case 0xFE0: return 0x30;
            case 0xFE4: return 0xB2;
            case 0xFE8: return 0x0B;
            case 0xFF0: return 0x0D;
            case 0xFF4: return 0xF0;
            case 0xFF8: return 0x05;
            case 0xFFC: return 0xB1;
            default: return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x004: masten = (value & 1) != 0; break;
            case 0x008: ctlbase = value & 0xFFFFFC00; break;
            case 0x014:
                for(var c = 0; c < 32; c++)
                {
                    if((value & (1u << c)) != 0)
                    {
                        Service(c, true);
                    }
                }
                break;
            case 0x018: useburst |= value; break;
            case 0x01C: useburst &= ~value; break;
            case 0x020: reqmask |= value; break;
            case 0x024: reqmask &= ~value; break;
            case 0x028:
                ena |= value;
                for(var c = 0; c < 32; c++)
                {
                    if((value & (1u << c)) != 0)
                    {
                        Service(c);
                    }
                }
                break;
            case 0x02C: ena &= ~value; break;
            case 0x030: alt |= value; break;
            case 0x034: alt &= ~value; break;
            case 0x038: prio |= value; break;
            case 0x03C: prio &= ~value; break;
            case 0x04C: if((value & 1) != 0) { err = false; ErrorIRQ.Set(false); } break;
            case 0x500:
                for(var c = 0; c < 32; c++)
                {
                    SetMap(c, (value & (1u << c)) != 0 ? 1u : 0u);
                }
                break;
            case 0x510: case 0x514: case 0x518: case 0x51C: chmap[(offset - 0x510) / 4] = value; break;
            }
        }

        private uint Map(int c) => (chmap[c / 8] >> (4 * (c % 8))) & 0xF;

        private void SetMap(int c, uint e)
        {
            var i = c / 8;
            var s = 4 * (c % 8);
            chmap[i] = (chmap[i] & ~(0xFu << s)) | (e << s);
        }

        private bool PeripheralRequest(int c) => requests[4 * c + (int)Math.Min(3u, Map(c))] && (reqmask & (1u << c)) == 0;

        private void Service(int c, bool software = false)
        {
            if(!masten || (ena & (1u << c)) == 0)
            {
                return;
            }
            if(!software && !PeripheralRequest(c))
            {
                return;
            }
            if(busy[c])
            {
                again[c] = true;
                return;
            }
            busy[c] = true;
            try
            {
                bool progressed;
                var pulsed = false;
                do
                {
                    progressed = Run(c, software, pulsed);
                    pulsed = again[c];      // a request that came (and may have gone) while the channel was busy
                    again[c] = false;
                }
                while(progressed && (ena & (1u << c)) != 0 && (pulsed || (!software && PeripheralRequest(c))));
            }
            finally
            {
                busy[c] = false;
            }
        }

        private ulong Struct(int c, bool alternate) => ctlbase + (alternate ? 0x200u : 0u) + 16u * (uint)c;

        private bool Run(int c, bool software, bool pulsed = false)
        {
            var guard = 0;
            var any = false;
            while((ena & (1u << c)) != 0 && guard++ < 4096)
            {
                var useAlt = (alt & (1u << c)) != 0;
                var s = Struct(c, useAlt);
                var ctl = Read32(s + 8);
                var mode = ctl & 7;
                if(mode == 0)
                {
                    Finish(c, software);
                    return any;
                }
                var remaining = ((ctl >> 4) & 0x3FF) + 1;
                var arb = 1u << (int)((ctl >> 14) & 0xF);
                // auto, the scatter-gather task copies and software requests run to the end; peripheral
                // requests move items while the request stays high (re-arbitrating every ARBSIZE items)
                var whole = software || mode == 2 || mode == 4 || mode == 5 || mode == 6;
                var moved = 0u;
                while(remaining > 0)
                {
                    // a peripheral request moves items only while it is high (a pulse seen while the channel was
                    // busy still moves one)
                    if(!whole && (moved >= arb || (!PeripheralRequest(c) && !(pulsed && moved == 0))))
                    {
                        break;
                    }
                    if(!MoveItem(s, ctl, remaining))
                    {
                        return any;
                    }
                    if(software)
                    {
                        swItems[c]++;
                    }
                    remaining--;
                    moved++;
                    any = true;
                }
                // write back the control word
                ctl = (ctl & ~(0x3FFu << 4)) | (((remaining == 0 ? 0 : remaining - 1) & 0x3FF) << 4);
                if(remaining != 0)
                {
                    Write32(s + 8, ctl);
                    return any;     // wait for the next request
                }
                Write32(s + 8, ctl & ~7u);     // XFERMODE stop
                switch(mode)
                {
                case 3:     // ping-pong: continue with the other structure
                    alt ^= 1u << c;
                    if((Read32(Struct(c, !useAlt) + 8) & 7) == 0)
                    {
                        Finish(c, software);
                        return any;
                    }
                    Done(c, software);
                    if(!software && !PeripheralRequest(c))
                    {
                        return any;
                    }
                    continue;
                case 4: case 6:     // a task was copied into the alternate structure: run it
                    alt |= 1u << c;
                    continue;
                case 5: case 7:     // alternate task done: back to the primary list
                    alt &= ~(1u << c);
                    if((Read32(Struct(c, false) + 8) & 7) == 0)
                    {
                        Finish(c, software);
                        return any;
                    }
                    continue;
                default:
                    Finish(c, software);
                    return any;
                }
            }
            return any;
        }

        private bool MoveItem(ulong s, uint ctl, uint remaining)
        {
            var srcEnd = Read32(s);
            var dstEnd = Read32(s + 4);
            var srcSize = 1 << (int)((ctl >> 24) & 3);
            var dstSize = 1 << (int)((ctl >> 28) & 3);
            var srcInc = (ctl >> 26) & 3;
            var dstInc = (ctl >> 30) & 3;
            // the end pointers may name the last byte (TI's driverlib: start + bytes - 1); the bus drops
            // the address bits below the item size
            var src = (srcInc == 3 ? srcEnd : srcEnd - (remaining - 1) * (uint)(1 << (int)srcInc)) & ~(uint)(srcSize - 1);
            var dst = (dstInc == 3 ? dstEnd : dstEnd - (remaining - 1) * (uint)(1 << (int)dstInc)) & ~(uint)(dstSize - 1);
            var bus = machine.SystemBus;
            if(bus.WhatIsAt(src, cpu) == null || bus.WhatIsAt(dst, cpu) == null)
            {
                this.Log(LogLevel.Warning, "bus error: 0x{0:X} -> 0x{1:X}", src, dst);
                err = true;
                ErrorIRQ.Set(true);
                return false;
            }
            ulong v = srcSize == 1 ? bus.ReadByte(src, cpu) : srcSize == 2 ? bus.ReadWord(src, cpu) : bus.ReadDoubleWord(src, cpu);
            switch(dstSize)
            {
            case 1: bus.WriteByte(dst, (byte)v, cpu); break;
            case 2: bus.WriteWord(dst, (ushort)v, cpu); break;
            default: bus.WriteDoubleWord(dst, (uint)v, cpu); break;
            }
            return true;
        }

        private void Finish(int c, bool software)
        {
            ena &= ~(1u << c);
            Done(c, software);
        }

        private void Done(int c, bool software)
        {
            var peripheral = Connections[4 * c + (int)Math.Min(3u, Map(c))];
            if(software)
            {
                // a software request on a peripheral's channel completes on the peripheral's interrupt (SPRUH22
                // 16.3.9), on the software channel interrupt otherwise
                var ns = swItems[c] * 2 * 1e9 / Math.Max(1UL, clocks?.M3Clk ?? 75000000UL);
                swItems[c] = 0;
                var target = peripheral.IsConnected ? (IGPIO)peripheral : SoftwareIRQ;
                machine.ScheduleAction(TimeInterval.FromNanoseconds((ulong)Math.Max(1, Math.Round(ns))), _ => target.Blink());
                return;
            }
            peripheral.Blink();
        }

        private uint Read32(ulong a) => machine.SystemBus.ReadDoubleWord(a, cpu);
        private void Write32(ulong a, uint v) => machine.SystemBus.WriteDoubleWord(a, v, cpu);

        private readonly IMachine machine;
        private readonly ICPU cpu;
        private readonly uint[] chmap = new uint[4];
        private readonly bool[] requests = new bool[128], busy = new bool[32], again = new bool[32];
        private readonly uint[] swItems = new uint[32];
        private readonly Concerto_Clocks clocks;
        private bool masten, err;
        private uint ctlbase, useburst, reqmask, ena, alt, prio;
    }

    /// <summary>
    /// M3 synchronous serial interface (SPRUH22 chapter 20, PL022 style): CR0 (DSS data size - 1, FRF,
    /// SPO, SPH, SCR), CR1 (LBM loopback, SSE, MS slave, SOD, EOT), DR, SR (TFE, TNF, RNE, RFF, BSY), CPSR,
    /// IM/RIS/MIS/ICR (ROR 0, RT 1, RX 2, TX 3), DMACTL (RXDMAE, TXDMAE: outputs DmaRx/DmaTx). As master,
    /// each word written to DR is exchanged at once with the attached <see cref="ISPIPeripheral"/> (or
    /// looped back); the received word enters the 8-entry RX FIFO (overrun sets ROR). The SSInFss line is
    /// not modelled (the device sees one transfer per word; FinishTransmission when SSE is cleared).
    /// Slave (MS): the module is itself an <see cref="ISPIPeripheral"/>; words written to DR wait in an
    /// 8-entry TX FIFO and go out as the master clocks (bytes low first for frames over 8 bits), received
    /// words enter the RX FIFO. <c>ExternalLoopback</c> is a TX-to-RX jumper. <c>WireSlave</c> connects another
    /// SSI as this master's device (board jumpers); <c>SetChipSelect</c> gates the device with a GPIO chip select;
    /// a master wired so keeps its words in an 8-entry TX FIFO and sends one per frame time (DSS + 1 bits at
    /// M3 clock / (CPSDVSR (1 + SCR))), so the slave's interrupts keep up as on silicon.
    /// GPIO inputs 0/1 are the uDMA done signals (RX/TX), which pulse IRQ.
    /// </summary>
    public class Concerto_SSI : SimpleContainer<ISPIPeripheral>, IDoubleWordPeripheral, IBytePeripheral, IWordPeripheral, IKnownSize, IGPIOReceiver, ISPIPeripheral
    {
        // 8/16-bit accesses: aligned ones are zero-extended 32-bit accesses (data registers take them
        // as they are), unaligned ones read the register and pick the bytes
        public byte ReadByte(long offset) => (byte)(ReadDoubleWord(offset & ~3L) >> (int)(8 * (offset & 3)));
        public ushort ReadWord(long offset) => (ushort)(ReadDoubleWord(offset & ~3L) >> (int)(8 * (offset & 2)));
        public void WriteByte(long offset, byte value) => WriteDoubleWord(offset & ~3L, (uint)value << (int)(8 * (offset & 3)));
        public void WriteWord(long offset, ushort value) => WriteDoubleWord(offset & ~3L, (uint)value << (int)(8 * (offset & 2)));

        public Concerto_SSI(IMachine machine, Concerto_Clocks clocks = null) : base(machine)
        {
            this.clocks = clocks;
            frameTimer = new LimitTimer(machine.ClockSource, 75000000, this, "frame", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            frameTimer.LimitReached += OnFrame;
            IRQ = new GPIO();
            DmaRx = new GPIO();
            DmaTx = new GPIO();
            Reset();
        }

        public long Size => 0x1000;
        public GPIO IRQ { get; }
        public GPIO DmaRx { get; }
        public GPIO DmaTx { get; }

        public override void Reset()
        {
            cr0 = cr1 = cpsr = im = ris = dmactl = 0;
            rx.Clear();
            tx.Clear();
            slaveByte = 0;
            frameTimer.Enabled = false;
            Update();
        }

        /// <summary>The TX pin is wired to this SSI's own RX pin (board jumper): received = sent, as with LBE.</summary>
        public bool ExternalLoopback { get; set; }

        /// <summary>Word-level device of this master (an on-chip loopback: SERPLOOP SSI3 to SPI-A).</summary>
        public Func<uint, uint> WordPeer { get; set; }

        /// <summary>This SSI as a slave seen byte by byte, high byte first (as the C28 SPI master sends).</summary>
        public ISPIPeripheral SlaveHighByteFirst => slaveAdapter ?? (slaveAdapter = new SlaveAdapter(this));

        /// <summary>Slave: one whole frame clocked in; returns the frame sent back.</summary>
        public uint SlaveWord(uint data)
        {
            if((cr1 & 6) != 6)
            {
                return 0xFFFF;
            }
            var bits = (int)(cr0 & 0xF) + 1;
            var outWord = tx.Count > 0 ? tx.Dequeue() : 0u;
            Receive(data & (uint)((1 << bits) - 1));
            return outWord;
        }

        private sealed class SlaveAdapter : ISPIPeripheral
        {
            public SlaveAdapter(Concerto_SSI ssi)
            {
                this.ssi = ssi;
            }

            public byte Transmit(byte data)
            {
                if((ssi.cr0 & 0xF) < 8)
                {
                    return (byte)ssi.SlaveWord(data);
                }
                if(!second)
                {
                    second = true;
                    high = data;
                    return (byte)((ssi.tx.Count > 0 ? ssi.tx.Peek() : 0u) >> 8);
                }
                second = false;
                return (byte)ssi.SlaveWord((uint)high << 8 | data);
            }

            public void FinishTransmission()
            {
                second = false;
            }

            public void Reset()
            {
                second = false;
            }

            private readonly Concerto_SSI ssi;
            private bool second;
            private byte high;
        }

        private SlaveAdapter slaveAdapter;

        /// <summary>Make <paramref name="slave"/> the device of this SSI (wired CLK/FSS/TX/RX pins).</summary>
        public void WireSlave(Concerto_SSI slave)
        {
            wired = slave;
        }

        /// <summary>
        /// The attached device's chip select is GPIO <paramref name="gpio"/> (driven by software, as the SD card's
        /// PD3 in TI's sd_card example): while the pin is high the device sees no frames and the master reads
        /// all ones; the first frame after the pin went high (and low again) starts a new transaction for the
        /// device (FinishTransmission).
        /// </summary>
        public void SetChipSelect(Concerto_Pins pins, int gpio)
        {
            csPins = pins;
            csPin = gpio;
            csSelected = false;
        }

        private Concerto_Pins csPins;
        private int csPin;
        private bool csSelected;

        // ---- ISPIPeripheral: this SSI as a slave ----
        public byte Transmit(byte data)
        {
            if((cr1 & 6) != 6)
            {
                return 0xFF;    // not an enabled slave
            }
            var bits = (int)(cr0 & 0xF) + 1;
            var outWord = tx.Count > 0 ? tx.Peek() : 0u;
            var mask = (uint)((1 << bits) - 1);
            if(bits <= 8)
            {
                if(tx.Count > 0)
                {
                    tx.Dequeue();
                }
                Receive(data & mask);
                return (byte)outWord;
            }
            if(slaveByte == 0)
            {
                slaveLow = data;
                slaveByte = 1;
                return (byte)outWord;
            }
            slaveByte = 0;
            if(tx.Count > 0)
            {
                tx.Dequeue();
            }
            Receive(((uint)data << 8 | slaveLow) & mask);
            return (byte)(outWord >> 8);
        }

        public void FinishTransmission()
        {
            slaveByte = 0;
        }

        private void Receive(uint word)
        {
            if(rx.Count >= 8)
            {
                ris |= 1;   // overrun
            }
            else
            {
                rx.Enqueue(word);
            }
            Update();
        }

        public void OnGPIO(int number, bool value)
        {
            if(value && !IRQ.IsSet)
            {
                IRQ.Blink();
            }
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x000: return cr0;
            case 0x004: return cr1;
            case 0x008:
            {
                var v = rx.Count > 0 ? rx.Dequeue() : 0u;
                Update();
                return v;
            }
            case 0x00C:
                return (tx.Count == 0 ? 0x1u : 0) | (tx.Count < 8 ? 0x2u : 0) | (rx.Count > 0 ? 0x4u : 0) | (rx.Count >= 8 ? 0x8u : 0)
                    | (frameTimer.Enabled ? 0x10u : 0);
            case 0x010: return cpsr;
            case 0x014: return im;
            case 0x018: return ris;
            case 0x01C: return ris & im;
            case 0x024: return dmactl;
            case 0xFE0: return 0x22;
            case 0xFE4: return 0x00;
            case 0xFE8: return 0x18;
            case 0xFEC: return 0x01;
            case 0xFF0: return 0x0D;
            case 0xFF4: return 0xF0;
            case 0xFF8: return 0x05;
            case 0xFFC: return 0xB1;
            default: return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x000: cr0 = value & 0xFFFF; break;
            case 0x004:
            {
                var was = (cr1 & 2) != 0;
                cr1 = value & 0x1F;
                if(was && (cr1 & 2) == 0)
                {
                    foreach(var p in ChildCollection.Values)
                    {
                        p.FinishTransmission();
                    }
                }
                Update();
                break;
            }
            case 0x008: Exchange(value); break;
            case 0x010: cpsr = value & 0xFE; break;
            case 0x014: im = value & 0xF; Update(); break;
            case 0x020: ris &= ~(value & 3); Update(); break;
            case 0x024: dmactl = value & 3; Update(); break;
            }
        }

        private void Exchange(uint value)
        {
            var bits = (int)(cr0 & 0xF) + 1;
            var mask = (uint)((1 << bits) - 1);
            value &= mask;
            if((cr1 & 4) != 0)
            {
                if(tx.Count < 8)
                {
                    tx.Enqueue(value);  // slave: waits for the master's clock
                }
                Update();
                return;
            }
            if((cr1 & 2) == 0)
            {
                return;
            }
            if(wired != null)
            {
                if(tx.Count < 8)
                {
                    tx.Enqueue(value);  // paced master: sent at the frame rate
                }
                StartFrame();
                Update();
                return;
            }
            Shift(value, mask, bits);
        }

        private void StartFrame()
        {
            if(frameTimer.Enabled || tx.Count == 0 || (cr1 & 2) == 0)
            {
                return;
            }
            var div = Math.Max(2u, cpsr) * (1 + ((cr0 >> 8) & 0xFF));
            var bits = (cr0 & 0xF) + 1;
            frameTimer.Frequency = Math.Max(1UL, clocks?.M3Clk ?? 75000000UL);
            frameTimer.Value = 0;
            frameTimer.Limit = bits * div;
            frameTimer.Enabled = true;
        }

        private void OnFrame()
        {
            frameTimer.Enabled = false;
            if(tx.Count > 0 && (cr1 & 2) != 0)
            {
                var bits = (int)(cr0 & 0xF) + 1;
                Shift(tx.Dequeue(), (uint)((1 << bits) - 1), bits);
            }
            StartFrame();
            Update();
        }

        private void Shift(uint value, uint mask, int bits)
        {
            uint received;
            if((cr1 & 1) != 0 || ExternalLoopback)
            {
                received = value;
            }
            else if(WordPeer != null)
            {
                received = WordPeer(value);
            }
            else if(csPins != null && csPins.PinLevel(csPin))
            {
                received = mask;        // device not selected: its data-out floats high
                csSelected = false;
            }
            else
            {
                var dev = (ISPIPeripheral)wired ?? ChildCollection.Values.FirstOrDefault();
                if(csPins != null && !csSelected)
                {
                    dev?.FinishTransmission();      // the chip select went high since the last frame: new transaction
                    csSelected = true;
                }
                received = dev == null ? mask : dev.Transmit((byte)value);
                if(bits > 8 && dev != null)
                {
                    received = (received & 0xFF) | ((uint)dev.Transmit((byte)(value >> 8)) << 8);
                }
            }
            if(rx.Count >= 8)
            {
                ris |= 1;   // overrun
            }
            else
            {
                rx.Enqueue(received & mask);
            }
            Update();
        }

        private void Update()
        {
            // unpaced master: the TX FIFO is always empty (words leave at once); otherwise TXRIS while half empty
            var txLow = tx.Count <= 4;
            ris = (ris & 3) | (txLow ? 0x8u : 0) | (rx.Count >= 4 ? 0x4u : 0);
            if(rx.Count > 0 && rx.Count < 4)
            {
                ris |= 0x2;     // receive time-out stand-in: data waiting below the level
            }
            IRQ.Set((ris & im) != 0);
            DmaRx.Set((dmactl & 1) != 0 && rx.Count > 0);
            DmaTx.Set((dmactl & 2) != 0 && (cr1 & 2) != 0 && tx.Count < 8);
        }

        private readonly Queue<uint> rx = new Queue<uint>();
        private readonly Queue<uint> tx = new Queue<uint>();
        private Concerto_SSI wired;
        private readonly Concerto_Clocks clocks;
        private readonly LimitTimer frameTimer;
        private int slaveByte;
        private byte slaveLow;
        private uint cr0, cr1, cpsr, im, ris, dmactl;
    }

    /// <summary>
    /// M3 I2C (SPRUH22 chapter 22, Stellaris): master at +0x000 (MSA, MCS, MDR, MTPR, MIMR, MRIS, MMIS,
    /// MICR, MCR with LPBK/MFE/SFE) and slave at +0x800 (SOAR, SCSR, SDR, SIMR, SRIS, SMIS, SICR).
    /// Master commands (MCS: RUN, START, STOP, ACK) run at once against the I2C devices attached at their
    /// 7-bit addresses (Renode <see cref="II2CPeripheral"/>): bytes written in one transaction go to the
    /// device at STOP or a repeated START; reads take one byte per command. A missing device sets
    /// ERROR + ADRACK. With LPBK the master talks to this module's own slave (SOAR): the slave sees
    /// RREQ/TREQ and SDR, and the master waits for the slave's data (it is taken when the slave
    /// writes SDR). MRIS/SRIS bit 0 (data) raise IRQ.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord | AllowedTranslation.WordToDoubleWord)]
    public class Concerto_I2C : SimpleContainer<II2CPeripheral>, IDoubleWordPeripheral, IKnownSize
    {
        public Concerto_I2C(IMachine machine) : base(machine)
        {
            IRQ = new GPIO();
            Reset();
        }

        public long Size => 0x1000;
        public GPIO IRQ { get; }

        public override void Reset()
        {
            msa = mcs = mdr = 0;
            mtpr = 1;
            mimr = mris = mcr = 0;
            soar = sdr = simr = sris = 0;
            scsr = 0;
            active = null;
            pending.Clear();
            Update();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x000: return msa;
            case 0x004: return mcs | (active != null ? 0x40u : 0) | (active == null && (mcs & 1) == 0 ? 0x20u : 0);
            case 0x008: return mdr;
            case 0x00C: return mtpr;
            case 0x010: return mimr;
            case 0x014: return mris;
            case 0x018: return mris & mimr;
            case 0x020: return mcr;
            case 0x800: return soar;
            case 0x804: return scsr;
            case 0x808:
                scsr &= ~1u;    // RREQ cleared by the read
                return sdr;
            case 0x80C: return simr;
            case 0x810: return sris;
            case 0x814: return sris & simr;
            default: return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x000: msa = value & 0xFF; break;
            case 0x004: Command(value & 0xF); break;
            case 0x008: mdr = value & 0xFF; break;
            case 0x00C: mtpr = value & 0x7F; break;
            case 0x010: mimr = value & 1; Update(); break;
            case 0x01C: mris &= ~(value & 1); Update(); break;
            case 0x020: mcr = value & 0x31; break;
            case 0x800: soar = value & 0x7F; break;
            case 0x804: break;      // DA (device active)
            case 0x808:
                sdr = value & 0xFF;
                scsr &= ~2u;        // TREQ answered
                if(loopRead)
                {
                    loopRead = false;
                    mdr = sdr;
                    MasterDone(false);
                }
                break;
            case 0x80C: simr = value & 1; Update(); break;
            case 0x818: sris &= ~(value & 1); Update(); break;
            }
        }

        private bool Loopback => (mcr & 1) != 0;

        private void Command(uint cmd)
        {
            if((cmd & 1) == 0)
            {
                if((cmd & 4) != 0)
                {
                    Stop();
                }
                return;
            }
            var address = (int)(msa >> 1);
            var read = (msa & 1) != 0;
            if((cmd & 2) != 0)
            {
                Flush();
                if(Loopback)
                {
                    active = null;
                    if(address != soar)
                    {
                        MasterDone(true);
                        return;
                    }
                    loopActive = true;
                }
                else
                {
                    if(!ChildCollection.TryGetValue(address, out var dev))
                    {
                        active = null;
                        MasterDone(true);
                        return;
                    }
                    active = dev;
                }
            }
            if(!loopActive && active == null)
            {
                MasterDone(true);
                return;
            }
            if(read)
            {
                Flush();
                if(loopActive)
                {
                    scsr |= 2;          // TREQ: the slave must write SDR
                    sris |= 1;
                    loopRead = true;
                    Update();
                }
                else
                {
                    var data = active.Read(1);
                    mdr = data.Length > 0 ? data[0] : 0xFFu;
                    MasterDone(false);
                }
            }
            else
            {
                if(loopActive)
                {
                    sdr = mdr;
                    scsr |= 1 | ((cmd & 2) != 0 ? 4u : 0);  // RREQ (FBR on the first byte)
                    sris |= 1;
                    MasterDone(false);
                }
                else
                {
                    pending.Add((byte)mdr);
                    MasterDone(false);
                }
            }
            if((cmd & 4) != 0 && !loopRead)
            {
                Stop();
            }
        }

        private void Flush()
        {
            if(active != null && pending.Count > 0)
            {
                active.Write(pending.ToArray());
            }
            pending.Clear();
        }

        private void Stop()
        {
            Flush();
            active?.FinishTransmission();
            active = null;
            loopActive = false;
        }

        private void MasterDone(bool nack)
        {
            mcs = nack ? 0x6u : 0;      // ERROR + ADRACK
            mris |= 1;
            Update();
        }

        private void Update()
        {
            IRQ.Set((mris & mimr) != 0 || (sris & simr) != 0);
        }

        private readonly List<byte> pending = new List<byte>();
        private II2CPeripheral active;
        private bool loopActive, loopRead;
        private uint msa, mcs, mdr, mtpr, mimr, mris, mcr, soar, scsr, sdr, simr, sris;
    }

    /// <summary>
    /// M3 µCRC (SPRUH22 1.11, 0x400FB600): CRCCONFIG (CRC8 0x07, CRC16 0x8005, CRC16 0x1021, CRC32
    /// 0x04C11DB7), CRCCONTROL (CLEAR, SOFTRESET), CRCRES (writable, so software can save and restore it).
    /// Bytes read by the M3 through a <see cref="Concerto_UCRCWindow"/> (the mirrored ROM, flash and RAM)
    /// are fed MSB first with no reflection or final XOR; half-word and word reads are ignored.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord | AllowedTranslation.WordToDoubleWord)]
    public class Concerto_UCRC : IDoubleWordPeripheral, IKnownSize
    {
        public long Size => 0x80;

        public void Reset()
        {
            config = 0;
            result = 0;
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x0: return config;
            case 0x8: return result;
            default: return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x0: config = value & 3; break;
            case 0x4:
                if((value & 2) != 0)
                {
                    Reset();
                }
                if((value & 1) != 0)
                {
                    result = 0;
                }
                break;
            case 0x8: result = value; break;
            }
        }

        public void Feed(byte b)
        {
            int width;
            uint poly;
            switch(config & 3)
            {
            case 0: width = 8; poly = 0x07; break;
            case 1: width = 16; poly = 0x8005; break;
            case 2: width = 16; poly = 0x1021; break;
            default: width = 32; poly = 0x04C11DB7; break;
            }
            var top = 1u << (width - 1);
            var mask = width == 32 ? 0xFFFFFFFFu : (1u << width) - 1;
            var crc = result ^ ((uint)b << (width - 8));
            for(var i = 0; i < 8; i++)
            {
                crc = (crc & top) != 0 ? (crc << 1) ^ poly : crc << 1;
            }
            result = crc & mask;
        }

        private uint config, result;
    }

    /// <summary>
    /// A mirror of M3 memory for the µCRC (SPRUH22 table 8-8/8-9): reads at offset o return the M3 bus at
    /// <c>target</c> + o; byte reads also feed <c>crc</c>. Writes go through to the target.
    /// </summary>
    public class Concerto_UCRCWindow : IBytePeripheral, IWordPeripheral, IDoubleWordPeripheral, IKnownSize
    {
        public Concerto_UCRCWindow(IMachine machine, Concerto_UCRC crc, ICPU cpu, long target, long size)
        {
            this.machine = machine;
            this.crc = crc;
            this.cpu = cpu;
            this.target = (ulong)target;
            Size = size;
        }

        public long Size { get; }

        public void Reset()
        {
        }

        public byte ReadByte(long offset)
        {
            var b = machine.SystemBus.ReadByte(target + (ulong)offset, cpu);
            crc.Feed(b);
            return b;
        }

        public ushort ReadWord(long offset) => machine.SystemBus.ReadWord(target + (ulong)offset, cpu);
        public uint ReadDoubleWord(long offset) => machine.SystemBus.ReadDoubleWord(target + (ulong)offset, cpu);
        public void WriteByte(long offset, byte value) => machine.SystemBus.WriteByte(target + (ulong)offset, value, cpu);
        public void WriteWord(long offset, ushort value) => machine.SystemBus.WriteWord(target + (ulong)offset, value, cpu);
        public void WriteDoubleWord(long offset, uint value) => machine.SystemBus.WriteDoubleWord(target + (ulong)offset, value, cpu);

        private readonly IMachine machine;
        private readonly Concerto_UCRC crc;
        private readonly ICPU cpu;
        private readonly ulong target;
    }

    /// <summary>
    /// Cortex-M3 bit-band alias (ARMv7-M B3.1.2): word n of the alias (offset 4 n) is bit n % 32 of the word at
    /// <c>target</c> + 4 (n / 32), accessed as <c>cpu</c> (the Concerto memory is registered per CPU, so
    /// Renode's context-free <c>BitBanding</c> cannot reach it). Reads return 0 or 1; writes set or clear
    /// the bit with a read-modify-write of the whole word. 0x22000000 aliases the SRAM at 0x20000000,
    /// 0x42000000 the peripherals at 0x40000000.
    /// </summary>
    public class Concerto_BitBand : IBytePeripheral, IWordPeripheral, IDoubleWordPeripheral, IKnownSize
    {
        public Concerto_BitBand(IMachine machine, ICPU cpu, long target, long size = 0x2000000)
        {
            this.machine = machine;
            this.cpu = cpu;
            this.target = (ulong)target;
            Size = size;
        }

        public long Size { get; }

        public void Reset()
        {
        }

        public uint ReadDoubleWord(long offset)
        {
            return (machine.SystemBus.ReadDoubleWord(Word(offset), cpu) >> Bit(offset)) & 1;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            var a = Word(offset);
            var v = machine.SystemBus.ReadDoubleWord(a, cpu);
            v = (value & 1) != 0 ? v | (1u << Bit(offset)) : v & ~(1u << Bit(offset));
            machine.SystemBus.WriteDoubleWord(a, v, cpu);
        }

        public ushort ReadWord(long offset) => (ushort)ReadDoubleWord(offset);
        public void WriteWord(long offset, ushort value) => WriteDoubleWord(offset, value);
        public byte ReadByte(long offset) => (byte)ReadDoubleWord(offset);
        public void WriteByte(long offset, byte value) => WriteDoubleWord(offset, value);

        private ulong Word(long offset) => target + (((ulong)offset >> 5) & ~3UL);
        private static int Bit(long offset) => (int)((offset >> 2) & 31);

        private readonly IMachine machine;
        private readonly ICPU cpu;
        private readonly ulong target;
    }
}
