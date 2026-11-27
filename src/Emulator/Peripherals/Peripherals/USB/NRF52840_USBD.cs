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
using Antmicro.Renode.Peripherals.Miscellaneous;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Utilities.Packets;

namespace Antmicro.Renode.Peripherals.USB
{
    /// <summary>
    /// nRF52840 USBD (Product Specification 6.35) in the way the hardware presents itself to firmware, as a Renode
    /// <see cref="IUSBDevice"/> (attach it to a USB host, e.g. the test host's <c>Attach</c>). Firmware sees the raw
    /// requests: unlike <see cref="NRF_USBD"/> nothing is answered by the model except what the silicon answers.
    /// <list type="bullet">
    /// <item>Tasks: STARTEPIN[0-7] and STARTEPOUT[0-7] (EasyDMA between RAM at EPIN/EPOUT PTR, MAXCNT and the
    /// endpoint buffer at once: STARTED, then ENDEPIN/ENDEPOUT, AMOUNT), EP0RCVOUT, EP0STATUS, EP0STALL.
    /// Events: USBRESET, STARTED, ENDEPIN[n], EP0DATADONE, ENDEPOUT[n], SOF, USBEVENT, EP0SETUP, EPDATA, each with its
    /// INTEN bit and as an event for the PPI. SHORTS (EP0DATADONE_STARTEPIN0/STARTEPOUT0/EP0STATUS,
    /// ENDEPOUT0_EP0STATUS/EP0RCVOUT).</item>
    /// <item>EVENTCAUSE (READY a moment after ENABLE, with USBEVENT; write 1 to clear), EPSTATUS and EPDATASTATUS
    /// (write 1 to clear), HALTED, EPSTALL, USBADDR, the SETUP registers BMREQUESTTYPE..WLENGTHH, SIZE.EPOUT,
    /// FRAMECNTR; EPINEN/EPOUTEN, DTOGGLE, LOWPOWER, ISO and the undocumented errata registers are storage.</item>
    /// <item>Control transfers: a SETUP fills the request registers (EP0SETUP). IN data loaded by STARTEPIN0 goes to
    /// the host, then EP0DATADONE. OUT data is accepted after EP0RCVOUT (EP0DATADONE, SIZE.EPOUT[0]) and copied by
    /// STARTEPOUT0. The status stage completes once EP0STATUS was triggered; EP0STALL stalls. SET_ADDRESS is
    /// handled by the hardware (USBADDR, status stage) and still reported with EP0SETUP.</item>
    /// <item>Bulk/interrupt endpoints: a buffer loaded by STARTEPIN[n] is sent when the host polls (EPDATASTATUS
    /// EPINn, EPDATA). A packet from the host fills a free OUT buffer (EPDATASTATUS EPOUTn, EPDATA, SIZE.EPOUT[n]);
    /// STARTEPOUT[n] copies it out and frees the buffer for the next one.</item>
    /// <item>ENABLE switches the USB regulator of <c>power</c> (USBREGSTATUS.OUTPUTRDY, USBPWRRDY with VBUS present).
    /// The host sees the device while ENABLE and USBPULLUP are set; connecting signals USBRESET, and SETUP
    /// packets wait until the firmware has cleared it. A start of frame every 1 ms (SOF, FRAMECNTR) also asks the
    /// host to poll.</item>
    /// </list>
    /// </summary>
    public class NRF52840_USBD : IDoubleWordPeripheral, IKnownSize, IUSBDevice, INRFEventProvider
    {
        public NRF52840_USBD(IMachine machine, Nordic.NRF52840_ClockPower power = null)
        {
            this.machine = machine;
            this.power = power;
            IRQ = new GPIO();
            sof = new LimitTimer(machine.ClockSource, 1000, this, "sof", limit: 1, direction: Antmicro.Renode.Time.Direction.Ascending,
                                 enabled: false, workMode: Antmicro.Renode.Time.WorkMode.Periodic, eventEnabled: true);
            sof.LimitReached += StartOfFrame;
            Reset();
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        public event Action<uint> EventTriggered;

        public byte Address => (byte)regs[USBADDR / 4];

        public IUSBConnection ConnectUSB() => connection ?? (connection = new Connection(this));

        public bool Attached => (regs[ENABLE / 4] & 1) != 0 && (regs[USBPULLUP / 4] & 1) != 0;

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            Array.Clear(events, 0, events.Length);
            inten = 0;
            eventCause = 0;
            epStatus = 0;
            epDataStatus = 0;
            Array.Clear(inBuf, 0, inBuf.Length);
            Array.Clear(outBuf, 0, outBuf.Length);
            Array.Clear(halted, 0, halted.Length);
            foreach(var q in outQueue)
            {
                q.Clear();
            }
            hostPresent = false;
            resetPending = false;
            heldSetup = null;
            ep0Stage = Stage.Idle;
            rcvAllowed = false;
            statusAllowed = false;
            hostStatus = false;
            ep0Stalled = false;
            addressStatus = false;
            frame = 0;
            sof.Enabled = false;
            IRQ.Unset();
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset >= 0x100 && offset < 0x100 + 4 * EventCount)
            {
                return events[(offset - 0x100) / 4] ? 1u : 0u;
            }
            if(offset >= HALTED_EPIN && offset < HALTED_EPIN + 0x48)
            {
                var i = (int)(offset - HALTED_EPIN) / 4;
                return halted[i] ? 1u : 0u;
            }
            switch(offset)
            {
            case INTEN:
            case INTENSET:
            case INTENCLR:
                return inten;
            case EVENTCAUSE:
                return eventCause;
            case EPSTATUS:
                return epStatus;
            case EPDATASTATUS:
                return epDataStatus;
            case FRAMECNTR:
                return (uint)frame;
            }
            return offset >= 0 && offset < Size ? regs[offset / 4] : 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset < 0x100)
            {
                if((value & 1) != 0)
                {
                    Task(offset);
                }
                return;
            }
            if(offset < 0x100 + 4 * EventCount)
            {
                events[(offset - 0x100) / 4] = value != 0;
                Update();
                if(offset == 0x100 && value == 0)
                {
                    ReleaseHeldSetup();     // the firmware handled USBRESET
                }
                return;
            }
            switch(offset)
            {
            case INTEN:
                inten = value;
                Update();
                return;
            case INTENSET:
                inten |= value;
                Update();
                return;
            case INTENCLR:
                inten &= ~value;
                Update();
                return;
            case EVENTCAUSE:
                eventCause &= ~value;
                return;
            case EPSTATUS:
                epStatus &= ~value;
                return;
            case EPDATASTATUS:
                epDataStatus &= ~value;
                return;
            case EPSTALL:
            {
                var ep = (int)(value & 7);
                var input = (value & 0x80) != 0;
                halted[(input ? 0 : 9) + ep] = (value & 0x100) != 0;
                if(ep == 0)
                {
                    ep0Stalled = (value & 0x100) != 0;
                }
                return;
            }
            }
            if(offset >= 0 && offset < Size)
            {
                regs[offset / 4] = value;
            }
            if(offset == ENABLE || offset == USBPULLUP)
            {
                if(offset == ENABLE)
                {
                    // the USB regulator follows ENABLE (POWER: USBPWRRDY)
                    power?.SetUsbRegulator((value & 1) != 0);
                    if((value & 1) != 0)
                    {
                        eventCause |= 1u << 11;     // READY
                        SetEvent(UsbEvent);
                    }
                }
                sof.Enabled = Attached && hostPresent;
                ReleaseHeldSetup();
            }
        }

        private void Task(long offset)
        {
            if(offset >= 0x004 && offset < 0x024)
            {
                StartEpIn((int)(offset - 0x004) / 4);
            }
            else if(offset >= 0x028 && offset < 0x048)
            {
                StartEpOut((int)(offset - 0x028) / 4);
            }
            else if(offset == 0x04C)
            {
                // EP0RCVOUT: accept the next OUT data packet on the control endpoint
                rcvAllowed = true;
                DeliverOut(0);
            }
            else if(offset == 0x050)
            {
                // EP0STATUS: allow the status stage
                if(ep0Stage == Stage.Idle)
                {
                    return;
                }
                statusAllowed = true;
                if(hostStatus)
                {
                    EndControl();
                }
                RaiseHost(0);
            }
            else if(offset == 0x054)
            {
                ep0Stalled = true;
                RaiseHost(0);
            }
        }

        // EasyDMA from RAM into the IN endpoint buffer
        private void StartEpIn(int ep)
        {
            var ptr = regs[(EPIN + 0x14 * ep) / 4];
            var count = (int)(regs[(EPIN + 0x14 * ep + 4) / 4] & 0x7F);
            var data = new byte[count];
            if(count > 0)
            {
                machine.GetSystemBus(this).ReadBytes(ptr, count, data, 0);
            }
            regs[(EPIN + 0x14 * ep + 8) / 4] = (uint)count;     // AMOUNT
            inBuf[ep] = data;
            SetEvent(Started);
            epStatus |= 1u << ep;
            SetEvent(EndEpIn0 + ep);
            this.Log(LogLevel.Noisy, "ep{0} IN loaded, {1} bytes", ep, count);
            RaiseHost(ep);
        }

        // EasyDMA from the OUT endpoint buffer into RAM
        private void StartEpOut(int ep)
        {
            var packet = outBuf[ep] ?? new byte[0];
            var ptr = regs[(EPOUT + 0x14 * ep) / 4];
            var max = (int)(regs[(EPOUT + 0x14 * ep + 4) / 4] & 0x7F);
            var count = Math.Min(packet.Length, max);
            if(count > 0)
            {
                machine.GetSystemBus(this).WriteBytes(packet, ptr, 0, count);
            }
            regs[(EPOUT + 0x14 * ep + 8) / 4] = (uint)count;    // AMOUNT
            outBuf[ep] = null;
            SetEvent(Started);
            epStatus |= 1u << (16 + ep);
            SetEvent(EndEpOut0 + ep);
            this.Log(LogLevel.Noisy, "ep{0} OUT copied, {1} bytes", ep, count);
            if(ep == 0)
            {
                var shorts = regs[SHORTS / 4];
                if((shorts & (1u << 3)) != 0)
                {
                    Task(0x050);    // ENDEPOUT0_EP0STATUS
                }
                if((shorts & (1u << 4)) != 0)
                {
                    Task(0x04C);    // ENDEPOUT0_EP0RCVOUT
                }
            }
            else
            {
                DeliverOut(ep);
            }
        }

        private void Ep0DataDone()
        {
            SetEvent(Ep0DataDoneEvent);
            var shorts = regs[SHORTS / 4];
            if((shorts & 1) != 0)
            {
                Task(0x004);        // EP0DATADONE_STARTEPIN0
            }
            if((shorts & 2) != 0)
            {
                Task(0x028);        // EP0DATADONE_STARTEPOUT0
            }
            if((shorts & 4) != 0)
            {
                Task(0x050);        // EP0DATADONE_EP0STATUS
            }
        }

        private void SetEvent(int index)
        {
            events[index] = true;
            EventTriggered?.Invoke((uint)(0x100 + 4 * index));
            Update();
        }

        private void Update()
        {
            var active = false;
            for(var i = 0; i < EventCount; i++)
            {
                if(events[i] && (inten & (1u << i)) != 0)
                {
                    active = true;
                    break;
                }
            }
            IRQ.Set(active);
        }

        private void StartOfFrame()
        {
            frame = (frame + 1) & 0x7FF;
            SetEvent(SofEvent);
            for(var ep = 1; ep < 8; ep++)
            {
                DeliverOut(ep);
            }
            connection?.RaiseAll();
        }

        private void HostConnected()
        {
            hostPresent = true;
            regs[USBADDR / 4] = 0;
            resetPending = true;
            sof.Enabled = Attached;
            SetEvent(UsbReset);
        }

        private void ReleaseHeldSetup()
        {
            if(resetPending && !events[UsbReset])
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

        private void HostSetup(byte[] setup)
        {
            if(!Attached || resetPending)
            {
                heldSetup = setup;      // the firmware has not handled USBRESET yet
                return;
            }
            var requestType = setup[0];
            var length = setup[6] | setup[7] << 8;
            for(var i = 0; i < 8; i++)
            {
                regs[(BMREQUESTTYPE + 4 * i) / 4] = setup[i];
            }
            inBuf[0] = null;
            outBuf[0] = null;
            outQueue[0].Clear();
            rcvAllowed = false;
            statusAllowed = false;
            hostStatus = false;
            ep0Stalled = false;
            halted[0] = halted[9] = false;
            addressStatus = requestType == 0x00 && setup[1] == 5;
            if(addressStatus)
            {
                regs[USBADDR / 4] = (uint)(setup[2] & 0x7F);
                ep0Stage = Stage.Idle;
            }
            else
            {
                ep0Stage = length == 0 ? Stage.NoData : ((requestType & 0x80) != 0 ? Stage.Read : Stage.Write);
            }
            SetEvent(Ep0Setup);
            if(addressStatus)
            {
                RaiseHost(0);
            }
        }

        private void EndControl()
        {
            ep0Stage = Stage.Idle;
            statusAllowed = false;
            hostStatus = false;
        }

        private byte[] HostReads(int ep)
        {
            if(ep == 0)
            {
                if(addressStatus)
                {
                    addressStatus = false;
                    return new byte[0];     // the hardware sends the SET_ADDRESS status stage
                }
                if(ep0Stalled)
                {
                    return null;
                }
                if(ep0Stage == Stage.Read)
                {
                    if(inBuf[0] == null)
                    {
                        return null;
                    }
                    var p = inBuf[0];
                    inBuf[0] = null;
                    Ep0DataDone();
                    return p;
                }
                if((ep0Stage == Stage.Write || ep0Stage == Stage.NoData) && statusAllowed)
                {
                    EndControl();
                    return new byte[0];
                }
                return null;
            }
            if(halted[ep] || inBuf[ep] == null)
            {
                return null;
            }
            var packet = inBuf[ep];
            inBuf[ep] = null;
            epDataStatus |= 1u << ep;
            SetEvent(EpData);
            return packet;
        }

        private void HostWrites(int ep, byte[] data)
        {
            if(ep == 0)
            {
                if(data.Length == 0 && ep0Stage == Stage.Read)
                {
                    hostStatus = true;      // status stage of a control read
                    if(statusAllowed)
                    {
                        EndControl();
                    }
                    return;
                }
                if(ep0Stage != Stage.Write)
                {
                    return;
                }
            }
            for(var i = 0; i < data.Length || i == 0; i += 64)
            {
                outQueue[ep].Enqueue(data.Skip(i).Take(64).ToArray());
                if(data.Length == 0)
                {
                    break;
                }
            }
            DeliverOut(ep);
        }

        private void DeliverOut(int ep)
        {
            if(outQueue[ep].Count == 0 || outBuf[ep] != null || (ep != 0 && halted[9 + ep]))
            {
                return;
            }
            if(ep == 0)
            {
                if(!rcvAllowed)
                {
                    return;
                }
                rcvAllowed = false;
            }
            else if((regs[EPOUTEN / 4] & (1u << ep)) == 0)
            {
                return;
            }
            var p = outQueue[ep].Dequeue();
            outBuf[ep] = p;
            regs[(SIZE_EPOUT + 4 * ep) / 4] = (uint)p.Length;
            this.Log(LogLevel.Noisy, "ep{0} OUT received, {1} bytes", ep, p.Length);
            if(ep == 0)
            {
                Ep0DataDone();
            }
            else
            {
                epDataStatus |= 1u << (16 + ep);
                SetEvent(EpData);
            }
        }

        private void RaiseHost(int ep)
        {
            connection?.Raise(ep);
        }

        private const int EventCount = 25;
        private const int UsbReset = 0;
        private const int Started = 1;
        private const int EndEpIn0 = 2;
        private const int Ep0DataDoneEvent = 10;
        private const int EndEpOut0 = 12;
        private const int SofEvent = 21;
        private const int UsbEvent = 22;
        private const int Ep0Setup = 23;
        private const int EpData = 24;

        private const long SHORTS = 0x200;
        private const long INTEN = 0x300;
        private const long INTENSET = 0x304;
        private const long INTENCLR = 0x308;
        private const long EVENTCAUSE = 0x400;
        private const long HALTED_EPIN = 0x420;
        private const long EPSTATUS = 0x468;
        private const long EPDATASTATUS = 0x46C;
        private const long USBADDR = 0x470;
        private const long BMREQUESTTYPE = 0x480;
        private const long SIZE_EPOUT = 0x4A0;
        private const long ENABLE = 0x500;
        private const long USBPULLUP = 0x504;
        private const long EPOUTEN = 0x514;
        private const long EPSTALL = 0x518;
        private const long FRAMECNTR = 0x520;
        private const long EPIN = 0x600;
        private const long EPOUT = 0x700;

        private enum Stage
        {
            Idle,
            Read,
            Write,
            NoData,
        }

        private class Connection : IUSBConnection
        {
            public Connection(NRF52840_USBD usb)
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

            public IUSBPipeRead ConnectEndpointRead(byte endpoint) => (endpoint & 0xF) == 0 ? null : Get(endpoint & 7);

            public IUSBPipeWrite ConnectEndpointWrite(byte endpoint) => (endpoint & 0xF) == 0 ? null : Get(endpoint & 7);

            public void Dispose()
            {
            }

            public void Raise(int ep)
            {
                if(pipes.TryGetValue(ep, out var p))
                {
                    p.Raise();
                }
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

            private readonly NRF52840_USBD usb;
            private readonly Dictionary<int, Pipe> pipes = new Dictionary<int, Pipe>();
        }

        private class Pipe : IUSBPipeSetup
        {
            public Pipe(NRF52840_USBD usb, int ep)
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

            private readonly NRF52840_USBD usb;
            private readonly int ep;
        }

        private readonly IMachine machine;
        private readonly Nordic.NRF52840_ClockPower power;
        private readonly LimitTimer sof;
        private readonly uint[] regs = new uint[0x400];
        private readonly bool[] events = new bool[EventCount];
        private readonly byte[][] inBuf = new byte[8][];
        private readonly byte[][] outBuf = new byte[8][];
        private readonly bool[] halted = new bool[18];
        private readonly Queue<byte[]>[] outQueue = Enumerable.Range(0, 8).Select(_ => new Queue<byte[]>()).ToArray();
        private Connection connection;
        private uint inten, eventCause, epStatus, epDataStatus;
        private bool hostPresent, resetPending, rcvAllowed, statusAllowed, hostStatus, ep0Stalled, addressStatus;
        private Stage ep0Stage;
        private int frame;
        private byte[] heldSetup;
    }
}
