//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.USB;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Utilities.Packets;

namespace Antmicro.Renode.Peripherals.USB
{
    /// <summary>
    /// SAMD21/SAMD11/SAML21 full-speed USB controller in device mode (DS40001882 chapter 32), as a Renode
    /// <see cref="IUSBDevice"/> (attach it to a USB host, e.g. the test host's <c>Attach</c>).
    /// <list type="bullet">
    /// <item>Registers: CTRLA (SWRST, ENABLE, MODE), SYNCBUSY (never busy), QOSCTRL, CTRLB (DETACH), DADD, STATUS,
    /// FNUM, INTENCLR/INTENSET/INTFLAG (SUSPEND, SOF, EORST, WAKEUP), EPINTSMRY, DESCADD, PADCAL and per endpoint
    /// (0x100 + 0x20·n) EPCFG, EPSTATUSCLR/SET/EPSTATUS (BK0RDY, BK1RDY, STALLRQ0/1), EPINTFLAG (TRCPT0/1, RXSTP,
    /// STALL0/1), EPINTENCLR/SET.</item>
    /// <item>Endpoint descriptors live in RAM at DESCADD: two 16-byte banks per endpoint (bank 0 OUT and SETUP,
    /// bank 1 IN) with the buffer ADDR and PCKSIZE (BYTE_COUNT, MULTI_PACKET_SIZE, SIZE, AUTO_ZLP). OUT data and
    /// SETUP packets are written to the buffer (BYTE_COUNT, BK0RDY, TRCPT0 or RXSTP); an IN bank the firmware
    /// marks ready (BK1RDY) is read by the host in max-packet pieces (multi-packet transfers, AUTO_ZLP), then
    /// BK1RDY clears and TRCPT1 is set. A full OUT bank or an empty IN bank NAKs; STALLRQ stalls.</item>
    /// <item>The host sees the device while ENABLE is set and DETACH clear; connecting signals a bus reset
    /// (EORST). While attached a start of frame every 1 ms sets SOF and advances FNUM. GPIO output: the USB
    /// interrupt.</item>
    /// </list>
    /// </summary>
    public class SAMD21_USB : IBytePeripheral, IWordPeripheral, IDoubleWordPeripheral, IKnownSize, IUSBDevice
    {
        public SAMD21_USB(IMachine machine)
        {
            this.machine = machine;
            IRQ = new GPIO();
            sof = new LimitTimer(machine.ClockSource, 1000, this, "sof", limit: 1, direction: Antmicro.Renode.Time.Direction.Ascending,
                                 enabled: false, workMode: Antmicro.Renode.Time.WorkMode.Periodic, eventEnabled: true);
            sof.LimitReached += () =>
            {
                frame = (frame + 1) & 0x7FF;
                intflag |= 0x04;
                Update();
            };
            Reset();
        }

        public long Size => 0x200;

        public GPIO IRQ { get; }

        public byte Address => (byte)(regs[0x0A] & 0x7F);

        public IUSBConnection ConnectUSB() => connection ?? (connection = new Connection(this));

        public bool Attached => (regs[0] & 0x02) != 0 && (regs[0x08] & 0x01) == 0;

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[0x08] = 0x01;      // DETACH
            intflag = 0;
            intenset = 0;
            frame = 0;
            hostPresent = false;
            sof.Enabled = false;
            for(var i = 0; i < 8; i++)
            {
                inQueue[i].Clear();
                outQueue[i].Clear();
                heldSetup = null;
            }
            IRQ.Unset();
        }

        public byte ReadByte(long offset)
        {
            switch(offset)
            {
            case 0x02: return 0;    // SYNCBUSY
            case 0x10: return (byte)(frame << 3);
            case 0x11: return (byte)(frame >> 5);
            case 0x1C: return (byte)intflag;
            case 0x1D: return (byte)(intflag >> 8);
            case 0x14: case 0x18: return (byte)intenset;
            case 0x15: case 0x19: return (byte)(intenset >> 8);
            case 0x20: return (byte)EpSummary();
            case 0x21: return 0;
            }
            if(offset >= 0x100 && offset < 0x200)
            {
                var ep = (int)(offset - 0x100) / 0x20;
                var reg = (offset - 0x100) % 0x20;
                switch(reg)
                {
                case 0x04: case 0x05: case 0x06: return epstatus[ep];
                case 0x07: return epintflag[ep];
                case 0x08: case 0x09: return epintenset[ep];
                }
            }
            return offset >= 0 && offset < regs.Length ? regs[offset] : (byte)0;
        }

        public void WriteByte(long offset, byte value)
        {
            if(offset >= 0x100 && offset < 0x200)
            {
                WriteEndpoint((int)(offset - 0x100) / 0x20, (offset - 0x100) % 0x20, value);
                Update();
                return;
            }
            switch(offset)
            {
            case 0x00:
                if((value & 0x01) != 0)
                {
                    Reset();
                    return;
                }
                regs[0] = (byte)(value & 0x86);
                AttachChanged();
                break;
            case 0x08:
                regs[0x08] = value;
                AttachChanged();
                break;
            case 0x14: intenset &= (ushort)~value; break;
            case 0x15: intenset &= (ushort)~(value << 8); break;
            case 0x18: intenset |= value; break;
            case 0x19: intenset |= (ushort)(value << 8); break;
            case 0x1C: intflag &= (ushort)~value; break;
            case 0x1D: intflag &= (ushort)~(value << 8); break;
            default:
                if(offset >= 0 && offset < 0x100)
                {
                    regs[offset] = value;
                }
                break;
            }
            Update();
        }

        public ushort ReadWord(long offset) => (ushort)(ReadByte(offset) | ReadByte(offset + 1) << 8);

        public void WriteWord(long offset, ushort value)
        {
            WriteByte(offset, (byte)value);
            WriteByte(offset + 1, (byte)(value >> 8));
        }

        public uint ReadDoubleWord(long offset) => (uint)(ReadWord(offset) | ReadWord(offset + 2) << 16);

        public void WriteDoubleWord(long offset, uint value)
        {
            WriteWord(offset, (ushort)value);
            WriteWord(offset + 2, (ushort)(value >> 16));
        }

        // ---- endpoints ----

        private void WriteEndpoint(int ep, long reg, byte value)
        {
            switch(reg)
            {
            case 0x00: regs[0x100 + 0x20 * ep] = value; break;
            case 0x04:  // EPSTATUSCLR
                epstatus[ep] &= (byte)~value;
                if((value & 0x40) != 0)
                {
                    DeliverOut(ep);     // bank 0 emptied: the next OUT packet may come in
                }
                break;
            case 0x05:  // EPSTATUSSET
                epstatus[ep] |= value;
                if((value & 0x80) != 0)
                {
                    StartIn(ep);
                }
                break;
            case 0x07: epintflag[ep] &= (byte)~value; break;
            case 0x08: epintenset[ep] &= (byte)~value; break;
            case 0x09: epintenset[ep] |= value; break;
            default: break;
            }
        }

        private uint DescAddr => (uint)(regs[0x24] | regs[0x25] << 8 | regs[0x26] << 16 | regs[0x27] << 24);

        private uint Bank(int ep, int bank) => DescAddr + (uint)(32 * ep + 16 * bank);

        private uint ReadDesc(uint address) => machine.SystemBus.ReadDoubleWord(address);

        private void WriteDesc(uint address, uint value) => machine.SystemBus.WriteDoubleWord(address, value);

        private static int SizeCode(uint pcksize) => new[] { 8, 16, 32, 64, 128, 256, 512, 1023 }[(pcksize >> 28) & 7];

        // the firmware made the IN bank ready: split it into packets for the host
        private void StartIn(int ep)
        {
            var bank = Bank(ep, 1);
            var address = ReadDesc(bank);
            var pcksize = ReadDesc(bank + 4);
            var count = (int)(pcksize & 0x3FFF);
            var max = SizeCode(pcksize);
            var data = new byte[count];
            if(count > 0)
            {
                machine.SystemBus.ReadBytes(address, count, data, 0);
            }
            // a data endpoint the host reads is posted: the bank completes at once and its packets wait here for the host.
            // The test host reads at the next synchronisation point, which often coincides with SOF; the Arduino core's
            // USB interrupt clears every endpoint flag on SOF, so a send() waiting for TRCPT1 would miss it and give up.
            var posted = ep != 0 && connection != null && connection.HasPipe(ep);
            if(!posted)
            {
                if(inQueue[ep].Count > 0)
                {
                    this.Log(LogLevel.Debug, "ep{0}: IN bank re-armed with {1} packets unread", ep, inQueue[ep].Count);
                }
                inQueue[ep].Clear();
            }
            for(var i = 0; i < count; i += max)
            {
                inQueue[ep].Enqueue(data.Skip(i).Take(max).ToArray());
            }
            if(count == 0 || ((pcksize & 0x80000000) != 0 && count % max == 0))
            {
                inQueue[ep].Enqueue(new byte[0]);    // zero-length packet (AUTO_ZLP after full packets)
            }
            inTotal[ep] = count;
            this.Log(LogLevel.Noisy, "ep{0}: IN armed, {1} bytes{2}", ep, count, posted ? " (posted)" : "");
            if(posted)
            {
                CompleteIn(ep);
            }
            RaiseHost(ep);
        }

        private byte[] HostTakesIn(int ep)
        {
            if((epstatus[ep] & 0x20) != 0)
            {
                return null;    // STALLRQ1
            }
            var bankReady = (epstatus[ep] & 0x80) != 0;
            if(inQueue[ep].Count == 0 || (!bankReady && ep == 0))
            {
                this.Log(LogLevel.Noisy, "ep{0}: IN NAK", ep);
                return null;    // NAK
            }
            var p = inQueue[ep].Dequeue();
            this.Log(LogLevel.Noisy, "ep{0}: IN taken, {1} bytes", ep, p.Length);
            if(inQueue[ep].Count == 0 && bankReady)
            {
                CompleteIn(ep);
            }
            return p;
        }

        private void CompleteIn(int ep)
        {
            epstatus[ep] &= 0x7F;           // BK1RDY
            epintflag[ep] |= 0x02;          // TRCPT1
            var bank = Bank(ep, 1);
            var pcksize = ReadDesc(bank + 4);
            // MULTI_PACKET_SIZE reports the bytes sent
            WriteDesc(bank + 4, (pcksize & ~(0x3FFFu << 14)) | ((uint)inTotal[ep] & 0x3FFF) << 14);
            Update();
        }

        private void HostSetup(byte[] setup)
        {
            if(!Attached || DescAddr == 0)
            {
                heldSetup = setup;
                return;
            }
            epstatus[0] &= 0xCF;    // a SETUP clears both STALLRQ
            inQueue[0].Clear();
            outQueue[0].Clear();
            var bank = Bank(0, 0);
            var address = ReadDesc(bank);
            machine.SystemBus.WriteBytes(setup, address);
            var pcksize = ReadDesc(bank + 4);
            WriteDesc(bank + 4, (pcksize & ~0x3FFFu) | 8);
            epstatus[0] |= 0x40;    // BK0RDY
            epstatus[0] &= 0x7F;    // the IN bank is no longer ready
            epintflag[0] |= 0x10;   // RXSTP
            Update();
        }

        private void HostWrites(int ep, byte[] data)
        {
            if(ep == 0 && data.Length == 0)
            {
                return;     // status stage of a control read
            }
            var bank = Bank(ep, 0);
            var max = SizeCode(ReadDesc(bank + 4));
            for(var i = 0; i < data.Length || i == 0; i += max)
            {
                outQueue[ep].Enqueue(data.Skip(i).Take(max).ToArray());
                if(data.Length == 0)
                {
                    break;
                }
            }
            DeliverOut(ep);
        }

        private void DeliverOut(int ep)
        {
            if((epstatus[ep] & 0x40) != 0 || outQueue[ep].Count == 0 || DescAddr == 0)
            {
                return;     // bank 0 still full
            }
            var p = outQueue[ep].Dequeue();
            var bank = Bank(ep, 0);
            var address = ReadDesc(bank);
            if(p.Length > 0)
            {
                machine.SystemBus.WriteBytes(p, address);
            }
            var pcksize = ReadDesc(bank + 4);
            WriteDesc(bank + 4, (pcksize & ~0x3FFFu) | (uint)p.Length);
            epstatus[ep] |= 0x40;   // BK0RDY
            epintflag[ep] |= 0x01;  // TRCPT0
            Update();
        }

        private int EpSummary()
        {
            var s = 0;
            for(var i = 0; i < 8; i++)
            {
                if((epintflag[i] & epintenset[i]) != 0)
                {
                    s |= 1 << i;
                }
            }
            return s;
        }

        private void AttachChanged()
        {
            sof.Enabled = Attached && hostPresent;
            if(Attached && heldSetup != null && DescAddr != 0)
            {
                var s = heldSetup;
                heldSetup = null;
                HostSetup(s);
            }
        }

        private void HostConnected()
        {
            hostPresent = true;
            intflag |= 0x08;    // EORST
            regs[0x0A] = 0;
            AttachChanged();
            Update();
        }

        private void Update()
        {
            IRQ.Set((intflag & intenset) != 0 || EpSummary() != 0);
        }

        private void RaiseHost(int ep)
        {
            connection?.Raise(ep);
        }

        private class Connection : IUSBConnection
        {
            public Connection(SAMD21_USB usb)
            {
                this.usb = usb;
            }

            public IUSBPipeSetup ConnectEndpointSetup(byte endpoint)
            {
                if(endpoint != 0 || !usb.Attached)
                {
                    return null;
                }
                if(!usb.hostPresent)
                {
                    usb.Log(LogLevel.Debug, "host connected (bus reset)");
                    usb.HostConnected();
                }
                return Get(0);
            }

            public IUSBPipeRead ConnectEndpointRead(byte endpoint) => (endpoint & 0xF) == 0 ? null : Get(endpoint & 0xF);

            public IUSBPipeWrite ConnectEndpointWrite(byte endpoint) => (endpoint & 0xF) == 0 ? null : Get(endpoint & 0xF);

            public void Dispose()
            {
            }

            public bool HasPipe(int ep) => pipes.ContainsKey(ep);

            public void Raise(int ep)
            {
                if(pipes.TryGetValue(ep, out var p))
                {
                    p.Raise();
                }
            }

            private Pipe Get(int ep)
            {
                if(ep > 7)
                {
                    return null;
                }
                if(!pipes.TryGetValue(ep, out var p))
                {
                    p = new Pipe(usb, ep);
                    pipes[ep] = p;
                }
                return p;
            }

            private readonly SAMD21_USB usb;
            private readonly Dictionary<int, Pipe> pipes = new Dictionary<int, Pipe>();
        }

        private class Pipe : IUSBPipeSetup
        {
            public Pipe(SAMD21_USB usb, int ep)
            {
                this.usb = usb;
                this.ep = ep;
            }

            public event Action NewPacket;

            public void Raise() => NewPacket?.Invoke();

            public void SetupPacketWrite(SetupPacket packet)
            {
                usb.Log(LogLevel.Debug, "SETUP {0}", packet);
                usb.HostSetup(Packet.Encode(packet));
            }

            public void Write(byte[] data)
            {
                usb.HostWrites(ep, data);
            }

            public bool TryRead(out byte[] data)
            {
                var d = usb.HostTakesIn(ep);
                data = d ?? new byte[0];
                return d != null;
            }

            private readonly SAMD21_USB usb;
            private readonly int ep;
        }

        private readonly IMachine machine;
        private readonly LimitTimer sof;
        private readonly byte[] regs = new byte[0x200];
        private readonly byte[] epstatus = new byte[8];
        private readonly byte[] epintflag = new byte[8];
        private readonly byte[] epintenset = new byte[8];
        private readonly int[] inTotal = new int[8];
        private readonly Queue<byte[]>[] inQueue = Enumerable.Range(0, 8).Select(_ => new Queue<byte[]>()).ToArray();
        private readonly Queue<byte[]>[] outQueue = Enumerable.Range(0, 8).Select(_ => new Queue<byte[]>()).ToArray();
        private Connection connection;
        private ushort intflag, intenset;
        private int frame;
        private bool hostPresent;
        private byte[] heldSetup;
    }
}
