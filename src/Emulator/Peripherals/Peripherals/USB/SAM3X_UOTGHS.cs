//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Core.USB;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Utilities.Packets;

namespace Antmicro.Renode.Peripherals.USB
{
    /// <summary>
    /// SAM3X UOTGHS in device mode (SAM3X datasheet chapter 40), as a Renode <see cref="IUSBDevice"/> (attach it to a
    /// USB host, e.g. the test host's <c>Attach</c>): the Arduino Due's native USB port (SerialUSB).
    /// <list type="bullet">
    /// <item>Registers (default region, 0x400AC000): DEVCTRL (UADD, ADDEN, DETACH), DEVISR/ICR/IFR (SUSP, SOF, EORST,
    /// PEP_n), DEVIMR/IDR/IER, DEVEPT (EPEN, EPRST), DEVFNUM, DEVEPTCFG[n] (ALLOC, EPSIZE, EPDIR), DEVEPTISR/ICR/IFR[n]
    /// (TXINI, RXOUTI, RXSTPI, STALLEDI, NBUSYBK, RWALL, CTRLDIR, CFGOK, BYCT), DEVEPTIMR/IDR/IER[n] (the interrupt enables,
    /// FIFOCON, STALLRQ), CTRL (USBE, FRZCLK, UIMOD...), SR (CLKUSABLE, VBUS, ID; SPEED full), SCR/SFR, FSM.</item>
    /// <item>Endpoint FIFOs (region "fifo", 0x20180000, 0x8000 bytes per endpoint) are byte-addressed: the firmware
    /// writes an IN packet at offsets 0..n-1 and reads the received packet the same way.</item>
    /// <item>Control endpoint: a SETUP fills the FIFO (RXSTPI, BYCT = 8); clearing TXINI sends the bytes written since
    /// (a zero-length packet when none); OUT data sets RXOUTI. Data endpoints (one bank): clearing FIFOCON sends an IN
    /// packet; once the host has opened the endpoint the bank is free again at once (TXINI). OUT packets fill the bank
    /// (RXOUTI, FIFOCON) until the firmware clears FIFOCON. STALLRQ stalls.</item>
    /// <item>The host sees the device while USBE is set and DETACH is clear; connecting signals EORST, and SETUP
    /// packets wait until the firmware has cleared it. IRQ: the UOTGHS interrupt.</item>
    /// </list>
    /// </summary>
    public class SAM3X_UOTGHS : IDoubleWordPeripheral, IWordPeripheral, IBytePeripheral, IKnownSize, IUSBDevice
    {
        public SAM3X_UOTGHS(IMachine machine)
        {
            IRQ = new GPIO();
            for(var i = 0; i < Endpoints; i++)
            {
                eps[i] = new Endpoint();
            }
            Reset();
        }

        public long Size => 0x4000;

        public GPIO IRQ { get; }

        public byte Address => (byte)(devctrl & 0x7F);

        public IUSBConnection ConnectUSB() => connection ?? (connection = new Connection(this));

        public bool Attached => (ctrl & (1u << 15)) != 0 && (devctrl & (1u << 8)) == 0;

        public void Reset()
        {
            ctrl = 0x03004000;      // UIDE, UIMOD (device), FRZCLK
            devctrl = 1u << 8;      // DETACH
            devisr = 0;
            devimr = 0;
            devept = 0;
            frame = 0;
            hostPresent = false;
            resetPending = false;
            heldSetup = null;
            foreach(var ep in eps)
            {
                ep.Reset();
            }
            IRQ.Unset();
        }

        // ---- registers ----

        public uint ReadDoubleWord(long offset)
        {
            if(offset >= 0x100 && offset < 0x100 + 4 * Endpoints)
            {
                return eps[(offset - 0x100) / 4].Config;
            }
            if(offset >= 0x130 && offset < 0x130 + 4 * Endpoints)
            {
                return Isr((int)(offset - 0x130) / 4);
            }
            if(offset >= 0x1C0 && offset < 0x1C0 + 4 * Endpoints)
            {
                return Imr((int)(offset - 0x1C0) / 4);
            }
            switch(offset)
            {
            case 0x0000: return devctrl;
            case 0x0004: return DevIsr();
            case 0x0010: return devimr;
            case 0x001C: return devept;
            case 0x0020: return (uint)(frame << 3);
            case 0x0800: return ctrl;
            case 0x0804: return (1u << 14) | (1u << 11) | (1u << 10);   // CLKUSABLE, VBUS, ID (device); SPEED full
            case 0x082C: return 0x9;                                    // FSM: B_PERIPHERAL
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset >= 0x100 && offset < 0x100 + 4 * Endpoints)
            {
                eps[(offset - 0x100) / 4].Config = value;
                return;
            }
            if(offset >= 0x160 && offset < 0x160 + 4 * Endpoints)
            {
                ClearFlags((int)(offset - 0x160) / 4, value);
                return;
            }
            if(offset >= 0x190 && offset < 0x190 + 4 * Endpoints)
            {
                eps[(offset - 0x190) / 4].Flags |= value & 0xFF;
                Update();
                return;
            }
            if(offset >= 0x1F0 && offset < 0x1F0 + 4 * Endpoints)
            {
                SetMask((int)(offset - 0x1F0) / 4, value);
                return;
            }
            if(offset >= 0x220 && offset < 0x220 + 4 * Endpoints)
            {
                ClearMask((int)(offset - 0x220) / 4, value);
                return;
            }
            switch(offset)
            {
            case 0x0000:
                devctrl = value;
                AttachChanged();
                return;
            case 0x0008:
                devisr &= ~value;
                Update();
                ReleaseHeldSetup();
                return;
            case 0x000C:
                devisr |= value;
                Update();
                return;
            case 0x0014:
                devimr &= ~value;
                Update();
                return;
            case 0x0018:
                devimr |= value;
                Update();
                return;
            case 0x001C:
                for(var i = 0; i < Endpoints; i++)
                {
                    if((value & (1u << (16 + i))) != 0)
                    {
                        eps[i].Reset();     // EPRST
                    }
                }
                devept = value & 0x1FF;
                Update();
                return;
            case 0x0800:
                ctrl = value;
                AttachChanged();
                return;
            }
        }

        public ushort ReadWord(long offset) => (ushort)(ReadDoubleWord(offset & ~3) >> (int)(8 * (offset & 2)));

        public void WriteWord(long offset, ushort value) => WriteDoubleWord(offset & ~3, value);

        public byte ReadByte(long offset) => (byte)(ReadDoubleWord(offset & ~3) >> (int)(8 * (offset & 3)));

        public void WriteByte(long offset, byte value) => WriteDoubleWord(offset & ~3, value);

        // ---- endpoint FIFOs ----

        // any address in an endpoint's 32 KB window accesses the next FIFO byte (the offset is only there for memcpy)
        [ConnectionRegion("fifo")]
        public byte ReadByteFromFifo(long offset)
        {
            var ep = eps[Math.Min(Endpoints - 1, offset / FifoStride)];
            return ep.Received != null && ep.ReadPos < ep.Received.Length ? ep.Received[ep.ReadPos++] : (byte)0;
        }

        [ConnectionRegion("fifo")]
        public void WriteByteToFifo(long offset, byte value)
        {
            var ep = eps[Math.Min(Endpoints - 1, offset / FifoStride)];
            if(ep.Written < ep.Write.Length)
            {
                ep.Write[ep.Written++] = value;
            }
        }

        [ConnectionRegion("fifo")]
        public ushort ReadWordFromFifo(long offset) => (ushort)(ReadByteFromFifo(offset) | ReadByteFromFifo(offset + 1) << 8);

        [ConnectionRegion("fifo")]
        public void WriteWordToFifo(long offset, ushort value)
        {
            WriteByteToFifo(offset, (byte)value);
            WriteByteToFifo(offset + 1, (byte)(value >> 8));
        }

        [ConnectionRegion("fifo")]
        public uint ReadDoubleWordFromFifo(long offset) => (uint)(ReadWordFromFifo(offset) | ReadWordFromFifo(offset + 2) << 16);

        [ConnectionRegion("fifo")]
        public void WriteDoubleWordToFifo(long offset, uint value)
        {
            WriteWordToFifo(offset, (ushort)value);
            WriteWordToFifo(offset + 2, (ushort)(value >> 16));
        }

        // ---- endpoint state ----

        private uint Isr(int n)
        {
            var ep = eps[n];
            var v = ep.Flags;
            var bankFull = ep.IsIn ? ep.InFull : ep.Received != null && ep.RxPending;
            if(bankFull)
            {
                v |= 1u << 12;      // NBUSYBK = 1
            }
            if(ep.IsIn ? !ep.InFull : ep.Received != null && ep.RxPending)
            {
                v |= 1u << 16;      // RWALL
            }
            if((ep.Config & 2) != 0)
            {
                v |= 1u << 18;      // CFGOK
            }
            var count = ep.IsIn ? ep.Written : (ep.Received?.Length ?? 0) - ep.ReadPos;
            v |= (uint)(count & 0x7FF) << 20;   // BYCT
            return v;
        }

        private uint Imr(int n) => eps[n].Mask | (eps[n].FifoCon ? 1u << 14 : 0) | (eps[n].Stall ? 1u << 19 : 0);

        private void SetMask(int n, uint value)
        {
            var ep = eps[n];
            ep.Mask |= value & 0xFF | value & (1u << 12);
            if((value & (1u << 19)) != 0)
            {
                ep.Stall = true;
            }
            if((value & (1u << 14)) != 0)
            {
                ep.FifoCon = true;
            }
            Update();
        }

        private void ClearMask(int n, uint value)
        {
            var ep = eps[n];
            ep.Mask &= ~(value & 0x10FF);
            if((value & (1u << 19)) != 0)
            {
                ep.Stall = false;
            }
            if((value & (1u << 14)) != 0)
            {
                // FIFOCON cleared: an IN bank is handed to the hardware, an OUT bank is released
                if(ep.IsIn)
                {
                    Commit(n);
                }
                else
                {
                    ep.Received = null;
                    ep.RxPending = false;
                    ep.FifoCon = false;
                    DeliverOut(n);
                }
            }
            Update();
        }

        private void ClearFlags(int n, uint value)
        {
            var ep = eps[n];
            if(n == 0 && (value & 1) != 0 && (ep.Flags & 1) != 0)
            {
                ep.Flags &= ~1u;
                Commit(0);      // EP0: clearing TXINI sends the bytes written
            }
            else
            {
                ep.Flags &= ~(value & 0xFF & ~1u);
                if((value & 1) != 0 && n != 0)
                {
                    ep.Flags &= ~1u;
                }
            }
            if((value & 2) != 0 || (value & 4) != 0)
            {
                // RXOUTI / RXSTPI cleared: the control bank is free
                if(n == 0)
                {
                    ep.Received = null;
                    ep.RxPending = false;
                    DeliverOut(0);
                }
            }
            Update();
        }

        private void Commit(int n)
        {
            var ep = eps[n];
            var packet = ep.Write.Take(ep.Written).ToArray();
            ep.Written = 0;
            ep.InQueue.Enqueue(packet);
            this.Log(LogLevel.Noisy, "ep{0} IN: {1} bytes", n, packet.Length);
            if(n != 0 && connection != null && connection.HasPipe(n))
            {
                ep.Flags |= 1;          // posted: TXINI, the bank is free again
                ep.InFull = false;
                ep.FifoCon = true;
            }
            else
            {
                ep.InFull = true;
                ep.FifoCon = false;
            }
            Update();
            connection?.Raise(n);
        }

        private byte[] HostReads(int n)
        {
            var ep = eps[n];
            if(ep.Stall || ep.InQueue.Count == 0)
            {
                return null;
            }
            var p = ep.InQueue.Dequeue();
            if(ep.InFull)
            {
                ep.InFull = false;
                ep.Flags |= 1;          // TXINI: the bank is free
                ep.FifoCon = true;
                Update();
            }
            return p;
        }

        private void HostWrites(int n, byte[] data)
        {
            var ep = eps[n];
            for(var i = 0; i < data.Length || i == 0; i += 64)
            {
                ep.OutQueue.Enqueue(data.Skip(i).Take(64).ToArray());
                if(data.Length == 0)
                {
                    break;
                }
            }
            DeliverOut(n);
        }

        private void DeliverOut(int n)
        {
            var ep = eps[n];
            if(ep.RxPending || ep.OutQueue.Count == 0)
            {
                return;
            }
            ep.Received = ep.OutQueue.Dequeue();
            ep.ReadPos = 0;
            ep.RxPending = true;
            ep.Flags |= 2;              // RXOUTI
            if(n != 0)
            {
                ep.FifoCon = true;
            }
            Update();
        }

        private void HostSetup(byte[] setup)
        {
            if(!Attached || resetPending)
            {
                heldSetup = setup;
                return;
            }
            var ep = eps[0];
            ep.OutQueue.Clear();
            ep.InQueue.Clear();
            ep.Stall = false;
            ep.Received = setup;
            ep.ReadPos = 0;
            ep.RxPending = true;
            ep.Flags |= 4;              // RXSTPI
            ep.Flags |= 1;              // TXINI: the IN bank is free
            ep.InFull = false;
            ep.Written = 0;
            Update();
        }

        private void HostConnected()
        {
            hostPresent = true;
            devisr |= 1u << 3;          // EORST
            resetPending = true;
            Update();
        }

        private void ReleaseHeldSetup()
        {
            if(resetPending && (devisr & (1u << 3)) == 0)
            {
                resetPending = false;
            }
            if(heldSetup != null && Attached && !resetPending)
            {
                var s = heldSetup;
                heldSetup = null;
                HostSetup(s);
            }
        }

        private void AttachChanged()
        {
            ReleaseHeldSetup();
        }

        private uint DevIsr()
        {
            var v = devisr;
            for(var n = 0; n < Endpoints; n++)
            {
                if((eps[n].Flags & eps[n].Mask & 0xFF) != 0)
                {
                    v |= 1u << (12 + n);    // PEP_n
                }
            }
            return v;
        }

        private void Update()
        {
            IRQ.Set((DevIsr() & devimr) != 0);
        }

        private const int Endpoints = 10;
        private const long FifoStride = 0x8000;

        private class Endpoint
        {
            public void Reset()
            {
                Config = 0;
                Flags = 0;
                Mask = 0;
                FifoCon = false;
                Stall = false;
                Written = 0;
                Received = null;
                RxPending = false;
                InFull = false;
                InQueue.Clear();
                OutQueue.Clear();
                Flags = 1;              // TXINI: an IN bank is free
            }

            public bool IsIn => (Config & (1u << 8)) != 0;

            public uint Config;
            public uint Flags;
            public uint Mask;
            public bool FifoCon;
            public bool Stall;
            public bool InFull;
            public bool RxPending;
            public int Written;
            public int ReadPos;
            public byte[] Received;
            public readonly byte[] Write = new byte[1024];
            public readonly Queue<byte[]> InQueue = new Queue<byte[]>();
            public readonly Queue<byte[]> OutQueue = new Queue<byte[]>();
        }

        private class Connection : IUSBConnection
        {
            public Connection(SAM3X_UOTGHS usb)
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
                if(ep >= Endpoints)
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

            private readonly SAM3X_UOTGHS usb;
            private readonly Dictionary<int, Pipe> pipes = new Dictionary<int, Pipe>();
        }

        private class Pipe : IUSBPipeSetup
        {
            public Pipe(SAM3X_UOTGHS usb, int ep)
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
                var d = usb.HostReads(ep);
                data = d ?? new byte[0];
                return d != null;
            }

            private readonly SAM3X_UOTGHS usb;
            private readonly int ep;
        }

        private readonly Endpoint[] eps = new Endpoint[Endpoints];
        private Connection connection;
        private uint ctrl, devctrl, devisr, devimr, devept;
        private int frame;
        private bool hostPresent, resetPending;
        private byte[] heldSetup;
    }
}
