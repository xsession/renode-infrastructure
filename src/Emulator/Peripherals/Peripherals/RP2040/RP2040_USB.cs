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
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Peripherals.USB;
using Antmicro.Renode.Utilities.Packets;

namespace Antmicro.Renode.Peripherals.RP2040
{
    /// <summary>
    /// RP2040 USB controller in device mode (datasheet 4.1), as a Renode <see cref="IUSBDevice"/> (attach it to a
    /// USB host, e.g. the test host's <c>Attach</c>). The model covers the USBCTRL_REGS block (0x50110000); the
    /// 4 KiB DPRAM at 0x50100000 stays a plain memory, which the controller reads and writes as the hardware does.
    /// <list type="bullet">
    /// <item>Registers: ADDR_ENDP, MAIN_CTRL (CONTROLLER_EN; host mode is not modelled), SOF_RD (frame number;
    /// reading it clears INTR.DEV_SOF), SIE_CTRL (PULLUP_EN: the host sees the device while it and CONTROLLER_EN are
    /// set), SIE_STATUS (VBUS_DETECTED, CONNECTED, SETUP_REC, BUS_RESET, TRANS_COMPLETE, write 1 to clear),
    /// BUFF_STATUS (write 1 to clear), EP_STALL_ARM, EP_ABORT/EP_ABORT_DONE, EP_STATUS_STALL_NAK, INTR/INTE/INTF/INTS
    /// (BUFF_STATUS, TRANS_COMPLETE, BUS_RESET, DEV_CONN_DIS, SETUP_REQ, DEV_SOF, ABORT_DONE, EP_STALL_NAK). The
    /// rest is storage.</item>
    /// <item>DPRAM: a SETUP packet is written at 0x0 (SETUP_REC). An endpoint's buffer control (0x80 + 8·n IN,
    /// 0x84 + 8·n OUT) is served when AVAILABLE is set: an IN buffer gives the host LENGTH bytes from the buffer
    /// (EP0 at 0x100, others at the endpoint control's BUFFER_ADDRESS); an OUT buffer receives the host's packet
    /// (LENGTH, FULL). Then AVAILABLE clears and the endpoint's BUFF_STATUS bit is set. Double-buffered
    /// endpoints alternate between buffer 0 and buffer 1 (+64 bytes, upper half of the buffer control). STALL
    /// stalls.</item>
    /// <item>The controller only learns about a buffer the firmware armed when the host polls: the host is asked
    /// to poll at every start of frame (1 ms) and whenever it writes, and OUT data waits for an armed buffer.</item>
    /// <item>Connecting the host signals a bus reset (BUS_RESET, CONNECTED, ADDR_ENDP cleared); SETUP packets wait
    /// until the firmware has cleared it. VBUS is always present. IRQ: USBCTRL_IRQ.</item>
    /// </list>
    /// </summary>
    public class RP2040_USB : RP2040_Peripheral, IUSBDevice
    {
        public RP2040_USB(IMachine machine, ulong dpram = 0x50100000) : base(machine, 24)
        {
            dpramBase = dpram;
            IRQ = new GPIO();
            sof = new LimitTimer(machine.ClockSource, 1000, this, "sof", limit: 1, direction: Antmicro.Renode.Time.Direction.Ascending,
                                 enabled: false, workMode: Antmicro.Renode.Time.WorkMode.Periodic, eventEnabled: true);
            sof.LimitReached += StartOfFrame;
            Reset();
        }

        public GPIO IRQ { get; }

        public byte Address => (byte)(regs[ADDR_ENDP / 4] & 0x7F);

        public IUSBConnection ConnectUSB() => connection ?? (connection = new Connection(this));

        /// <summary>The host sees the device: CONTROLLER_EN, device mode and PULLUP_EN.</summary>
        public bool Attached => (regs[MAIN_CTRL / 4] & 3) == 1 && (regs[SIE_CTRL / 4] & (1u << 16)) != 0;

        public override void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            sieStatus = 0;
            buffStatus = 0;
            abortDone = 0;
            stallNak = 0;
            connDis = false;
            devSof = false;
            frame = 0;
            hostPresent = false;
            resetPending = false;
            heldSetup = null;
            Array.Clear(bufSel, 0, bufSel.Length);
            foreach(var q in outQueue)
            {
                q.Clear();
            }
            sof.Enabled = false;
            IRQ.Unset();
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case SOF_RD:
                devSof = false;
                Update();
                return (uint)frame;
            case SIE_STATUS:
                return SieStatus();
            case BUFF_STATUS:
                return buffStatus;
            case BUFF_CPU_SHOULD_HANDLE:
                return 0;
            case EP_ABORT_DONE:
                return abortDone;
            case EP_STATUS_STALL_NAK:
                return stallNak;
            case INTR:
                return Intr();
            case INTS:
                return (Intr() | regs[INTF / 4]) & regs[INTE / 4];
            }
            return offset < 0x100 ? regs[offset / 4] : 0;
        }

        protected override void Write(long offset, uint value, uint mask)
        {
            switch(offset)
            {
            case SIE_STATUS:
            {
                var clear = W1C(value, mask);
                sieStatus &= ~(clear & 0xFF0E0810u);
                if((clear & (1u << 16)) != 0)
                {
                    connDis = false;
                }
                Update();
                ReleaseHeldSetup();
                return;
            }
            case BUFF_STATUS:
                buffStatus &= ~W1C(value, mask);
                Update();
                return;
            case EP_ABORT_DONE:
                abortDone &= ~W1C(value, mask);
                Update();
                return;
            case EP_STATUS_STALL_NAK:
                stallNak &= ~W1C(value, mask);
                Update();
                return;
            case EP_ABORT:
                regs[EP_ABORT / 4] = Merge(regs[EP_ABORT / 4], value, mask);
                abortDone |= regs[EP_ABORT / 4];      // nothing is in flight: aborts complete at once
                Update();
                return;
            case INTR:
            case INTS:
                return;
            }
            if(offset >= 0x100)
            {
                return;
            }
            regs[offset / 4] = Merge(regs[offset / 4], value, mask);
            switch(offset)
            {
            case MAIN_CTRL:
            case SIE_CTRL:
                AttachChanged();
                break;
            case INTE:
            case INTF:
                Update();
                break;
            }
        }

        private uint SieStatus()
        {
            var v = sieStatus | 1u;     // VBUS_DETECTED
            if(hostPresent && Attached)
            {
                v |= 1u << 16;          // CONNECTED
                v |= 1u << 8;           // SPEED: full speed
            }
            return v;
        }

        private uint Intr()
        {
            uint v = 0;
            var s = sieStatus;
            if((s & (1u << 18)) != 0)
            {
                v |= 1u << 3;           // TRANS_COMPLETE
            }
            if(buffStatus != 0)
            {
                v |= 1u << 4;           // BUFF_STATUS
            }
            if((s & (1u << 19)) != 0)
            {
                v |= 1u << 12;          // BUS_RESET
            }
            if(connDis)
            {
                v |= 1u << 13;          // DEV_CONN_DIS
            }
            if((s & (1u << 17)) != 0)
            {
                v |= 1u << 16;          // SETUP_REQ
            }
            if(devSof)
            {
                v |= 1u << 17;          // DEV_SOF
            }
            if(abortDone != 0)
            {
                v |= 1u << 18;
            }
            if(stallNak != 0)
            {
                v |= 1u << 19;
            }
            return v;
        }

        private void Update()
        {
            IRQ.Set(((Intr() | regs[INTF / 4]) & regs[INTE / 4]) != 0);
        }

        private void AttachChanged()
        {
            sof.Enabled = Attached && hostPresent;
            ReleaseHeldSetup();
        }

        private void HostConnected()
        {
            hostPresent = true;
            regs[ADDR_ENDP / 4] = 0;
            sieStatus |= 1u << 19;      // BUS_RESET
            connDis = true;
            resetPending = true;
            sof.Enabled = Attached;
            Update();
        }

        private void StartOfFrame()
        {
            frame = (frame + 1) & 0x7FF;
            devSof = true;
            for(var ep = 0; ep < 16; ep++)
            {
                DeliverOut(ep);
            }
            Update();
            connection?.RaiseAll();
        }

        private void ReleaseHeldSetup()
        {
            if(resetPending && (sieStatus & (1u << 19)) == 0)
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

        private uint Dpram(uint offset) => machine.SystemBus.ReadDoubleWord(dpramBase + offset);

        private void SetDpram(uint offset, uint value) => machine.SystemBus.WriteDoubleWord(dpramBase + offset, value);

        private static uint BufferControl(int ep, bool input) => 0x80u + 8u * (uint)ep + (input ? 0u : 4u);

        private uint EndpointControl(int ep, bool input) => ep == 0 ? 0 : Dpram(8u * (uint)ep + (input ? 0u : 4u));

        private bool DoubleBuffered(int ep, bool input) => ep == 0 ? (regs[SIE_CTRL / 4] & (1u << 30)) != 0 : (EndpointControl(ep, input) & (1u << 30)) != 0;

        // buffer address of buffer `half` of an endpoint
        private uint BufferAddress(int ep, bool input, int half)
        {
            var b = ep == 0 ? 0x100u : EndpointControl(ep, input) & 0xFFC0u;
            return b + 64u * (uint)half;
        }

        private int Half(int ep, bool input, uint control)
        {
            var i = 2 * ep + (input ? 0 : 1);
            if((control & (1u << 12)) != 0)
            {
                bufSel[i] = 0;      // RESET: back to buffer 0
            }
            return DoubleBuffered(ep, input) ? bufSel[i] : 0;
        }

        private void Advance(int ep, bool input)
        {
            if(DoubleBuffered(ep, input))
            {
                bufSel[2 * ep + (input ? 0 : 1)] ^= 1;
            }
        }

        private bool EndpointEnabled(int ep, bool input) => ep == 0 || (EndpointControl(ep, input) & 0x80000000u) != 0;

        private void HostSetup(byte[] setup)
        {
            if(!Attached || resetPending)
            {
                heldSetup = setup;      // the firmware has not handled the bus reset yet
                return;
            }
            outQueue[0].Clear();
            bufSel[0] = bufSel[1] = 0;
            SetDpram(0, BitConverter.ToUInt32(setup, 0));
            SetDpram(4, BitConverter.ToUInt32(setup, 4));
            // a SETUP clears an armed EP0 stall
            regs[EP_STALL_ARM / 4] &= ~3u;
            sieStatus |= 1u << 17;      // SETUP_REC
            Update();
        }

        private byte[] HostReads(int ep)
        {
            if(!EndpointEnabled(ep, true))
            {
                return null;
            }
            var bc = BufferControl(ep, true);
            var control = Dpram(bc);
            var half = Half(ep, true, control);
            var c = control >> (16 * half);
            if((c & (1u << 11)) != 0 && (ep != 0 || (regs[EP_STALL_ARM / 4] & 1) != 0))
            {
                return null;        // STALL
            }
            if((c & (1u << 10)) == 0)
            {
                if((ep == 0 ? (regs[SIE_CTRL / 4] & (1u << 27)) != 0 : (EndpointControl(ep, true) & (1u << 16)) != 0))
                {
                    stallNak |= 1u << (2 * ep);
                    Update();
                }
                return null;        // NAK
            }
            var length = (int)(c & 0x3FF);
            var data = new byte[length];
            if(length > 0)
            {
                machine.SystemBus.ReadBytes(dpramBase + BufferAddress(ep, true, half), length, data, 0);
            }
            // AVAILABLE and FULL clear: the buffer was sent
            var cleared = control & ~((0x8400u) << (16 * half));
            SetDpram(bc, cleared);
            Complete(ep, true, c);
            Advance(ep, true);
            this.Log(LogLevel.Noisy, "ep{0} IN: {1} bytes", ep, length);
            return data;
        }

        private void Complete(int ep, bool input, uint c)
        {
            buffStatus |= 1u << (2 * ep + (input ? 0 : 1));
            if((c & (1u << 14)) != 0)
            {
                sieStatus |= 1u << 18;  // TRANS_COMPLETE (LAST)
            }
            Update();
        }

        private void HostWrites(int ep, byte[] data)
        {
            var max = 64;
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
            while(outQueue[ep].Count > 0 && EndpointEnabled(ep, false))
            {
                var bc = BufferControl(ep, false);
                var control = Dpram(bc);
                var half = Half(ep, false, control);
                var c = control >> (16 * half);
                if((c & (1u << 10)) == 0 || (c & (1u << 15)) != 0)
                {
                    return;     // not armed (NAK)
                }
                var p = outQueue[ep].Dequeue();
                var length = Math.Min(p.Length, (int)(c & 0x3FF));
                if(length > 0)
                {
                    machine.SystemBus.WriteBytes(p, dpramBase + BufferAddress(ep, false, half), 0, length);
                }
                var nc = (c & ~0x07FFu & 0xFFFF) | 0x8000u | (uint)length;      // FULL, AVAILABLE cleared, LENGTH
                var newControl = half == 0 ? (control & 0xFFFF0000u) | nc : (control & 0x0000FFFFu) | (nc << 16);
                SetDpram(bc, newControl);
                Complete(ep, false, c);
                Advance(ep, false);
                this.Log(LogLevel.Noisy, "ep{0} OUT: {1} bytes", ep, length);
            }
        }

        private const long ADDR_ENDP = 0x00;
        private const long MAIN_CTRL = 0x40;
        private const long SOF_RD = 0x48;
        private const long SIE_CTRL = 0x4C;
        private const long SIE_STATUS = 0x50;
        private const long BUFF_STATUS = 0x58;
        private const long BUFF_CPU_SHOULD_HANDLE = 0x5C;
        private const long EP_ABORT = 0x60;
        private const long EP_ABORT_DONE = 0x64;
        private const long EP_STALL_ARM = 0x68;
        private const long EP_STATUS_STALL_NAK = 0x70;
        private const long INTR = 0x8C;
        private const long INTE = 0x90;
        private const long INTF = 0x94;
        private const long INTS = 0x98;

        private class Connection : IUSBConnection
        {
            public Connection(RP2040_USB usb)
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

            public void RaiseAll()
            {
                foreach(var p in pipes.Values.ToList())
                {
                    p.Raise();
                }
            }

            private Pipe Get(int ep)
            {
                if(!pipes.TryGetValue(ep, out var p))
                {
                    p = new Pipe(usb, ep);
                    pipes[ep] = p;
                }
                return p;
            }

            private readonly RP2040_USB usb;
            private readonly Dictionary<int, Pipe> pipes = new Dictionary<int, Pipe>();
        }

        private class Pipe : IUSBPipeSetup
        {
            public Pipe(RP2040_USB usb, int ep)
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

            private readonly RP2040_USB usb;
            private readonly int ep;
        }

        private readonly ulong dpramBase;
        private readonly LimitTimer sof;
        private readonly uint[] regs = new uint[0x40];
        private readonly int[] bufSel = new int[32];
        private readonly Queue<byte[]>[] outQueue = Enumerable.Range(0, 16).Select(_ => new Queue<byte[]>()).ToArray();
        private Connection connection;
        private uint sieStatus, buffStatus, abortDone, stallNak;
        private bool connDis, devSof, hostPresent, resetPending;
        private int frame;
        private byte[] heldSetup;
    }
}
