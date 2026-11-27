//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
#nullable enable
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Core.USB;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;
using Antmicro.Renode.Utilities.Packets;

namespace Antmicro.Renode.Peripherals.Concerto
{
    /// <summary>
    /// M3 USB 2.0 full-speed OTG controller (USB0, 0x40050000, vector 60 = NVIC IRQ 44; SPRUH22 chapter 22, MWare <c>hw_usb.h</c>:
    /// the MUSB-derived Stellaris register set). Packets move at once (no bus timing, no double buffering, no
    /// µDMA); one device or one host is connected.
    /// <list type="bullet">
    /// <item>Device mode (GPCS DEVMOD, or OTG with a host attached): the controller is an <see cref="IUSBDevice"/>
    /// for a Renode USB host (e.g. <c>Concerto_USBTestHost</c>), connectable while POWER.SOFTCONN is set (the
    /// first connection signals a bus reset, IS.RESET). A SETUP packet lands in FIFO0 with CSRL0.RXRDY; OUT
    /// data packets (control or endpoint n) wait one at a time in the endpoint's receive FIFO (RXRDY, COUNT);
    /// a packet loaded with TXRDY is what the host reads next. EP0 interrupts follow each packet the host takes;
    /// after DATAEND the interrupt comes with the status stage. RXRDYC + DATAEND of a request without IN data
    /// offers the host the status packet (for a request without a data stage RXRDYC alone does, as usblib's
    /// class requests rely on).</item>
    /// <item>Host mode (GPCS DEVMODOTG without DEVMOD, or OTG with a device attached): the attached
    /// <see cref="IUSBDevice"/> (registered here, e.g. Renode's USBKeyboard, USBMouse, USBPendrive) connects when
    /// DEVCTL.SESSION is set: DEVCTL reads A-side host with VBUS valid and a full-speed device, and IS.CONN and
    /// IDVRIS.ID (mode detect) are raised. CSRL0 SETUP+TXRDY sends the 8 bytes in FIFO0 as a SETUP packet,
    /// TXRDY sends OUT data, REQPKT requests an IN packet (it completes when the device has one, as the
    /// controller's NAK retries would; the device's response is given out in 64-byte packets), and the status
    /// stages (STATUS with TXRDY or REQPKT) complete at once, as Renode's devices have no status packets; endpoint n does the same with TXCSRL.TXRDY and RXCSRL.REQPKT for the
    /// device endpoint in TXTYPE/RXTYPE bits 3:0. Function and hub addresses are stored only. While the session
    /// lasts, IS.SOF is raised every 1 ms and FRAME counts frames (usblib's host enumeration runs on SOF).</item>
    /// <item>Interrupts: TXIS/RXIS (read to clear) per endpoint, IS (read to clear), EPCRIS and IDVRIS (cleared
    /// through EPCISC/IDVISC), each with its enable register, ORed to <c>IRQ</c>.</item>
    /// <item>µDMA: outputs 0-5 are the requests of µDMA channels 0-5 (USB DMA A RX/TX, B, C), whose endpoints
    /// DMASEL selects: a TX channel requests while its endpoint has TXCSRH.DMAEN and no packet pending, an RX
    /// channel while RXCSRH.DMAEN and a packet waits. AUTOSET sends a packet when the TX FIFO holds TXMAXP bytes;
    /// AUTOCLEAR releases a received packet once its FIFO is read. A done pulse on input c raises the
    /// endpoint's interrupt (the µDMA completion is signalled through the USB interrupt). In DMA mode 1 (DMAEN
    /// with TXCSRH/RXCSRH DMAMOD) packets raise no endpoint interrupt, except a short received packet.</item>
    /// </list>
    /// STALL handshakes, isochronous transfers, suspend/resume and the VBUS comparators are not modelled.
    /// </summary>
    public class Concerto_USB : SimpleContainer<IUSBDevice>, IUSBDevice, IBytePeripheral, IWordPeripheral, IDoubleWordPeripheral, IKnownSize,
        INumberedGPIOOutput, IGPIOReceiver
    {
        public Concerto_USB(IMachine machine) : base(machine)
        {
            IRQ = new GPIO();
            var dma = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 6; i++)
            {
                dma[i] = new GPIO();
            }
            Connections = dma;
            sofTimer = new LimitTimer(machine.ClockSource, 1000, this, "sof", 1, Antmicro.Renode.Time.Direction.Ascending, false, WorkMode.Periodic, true);
            sofTimer.LimitReached += () =>
            {
                frame = (ushort)((frame + 1) & 0x7FF);
                isr |= 0x08;    // SOF
                UpdateInterrupts();
            };
            for(var i = 0; i < Endpoints; i++)
            {
                ep[i] = new Endpoint(this, i);
            }
            Reset();
        }

        public override void Reset()
        {
            Array.Clear(storage, 0, storage.Length);
            foreach(var e in ep)
            {
                e.Reset();
            }
            txis = rxis = 0;
            txie = 0xFFFF;
            rxie = 0xFFFE;
            isr = 0;
            ie = 0x06;
            idvris = epcris = 0;
            devctl = 0x80;
            hostConnection = null;
            deviceResetSent = false;
            sofTimer.Enabled = false;
            frame = 0;
            UpdateInterrupts();
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        /// <summary>µDMA requests of the USB DMA channels 0-5 (USBEP1RX, USBEP1TX, ... USBEP3TX).</summary>
        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        /// <summary>µDMA done for channel <paramref name="number"/> (0-5): the endpoint's interrupt.</summary>
        public void OnGPIO(int number, bool value)
        {
            if(!value || number < 0 || number > 5)
            {
                return;
            }
            var index = DmaEndpoint(number);
            if(index != 0)
            {
                EndpointInterrupt(index, (number & 1) != 0);
            }
        }

        private int DmaEndpoint(int channel) => (int)((storage[0x450] | (storage[0x451] << 8) | (storage[0x452] << 16)) >> (4 * channel)) & 0xF;

        /// <summary>Raise the request of each USB DMA channel whose endpoint has DMA enabled and needs service.</summary>
        private void UpdateDma()
        {
            for(var c = 0; c < 6; c++)
            {
                var index = DmaEndpoint(c);
                var e = ep[index];
                bool request;
                if(index == 0)
                {
                    request = false;
                }
                else if((c & 1) != 0)
                {
                    request = (e.TxCsrH & 0x10) != 0 && (e.TxCsrL & 1) == 0 && e.TxRoom;      // TX: DMAEN, FIFO free
                }
                else
                {
                    request = (e.RxCsrH & 0x20) != 0 && (e.RxCsrL & 1) != 0;      // RX: DMAEN, packet waiting
                }
                Connections[c].Set(request);
            }
        }

        public byte Address => storage[0x00];

        // ---- IUSBDevice: the controller in device mode ----

        public IUSBConnection ConnectUSB() => deviceConnection ?? (deviceConnection = new DeviceConnection(this));

        // ---- register access ----

        public byte ReadByte(long offset)
        {
            if(offset >= 0x20 && offset < 0x60)
            {
                return ep[(offset - 0x20) / 4].Pop();
            }
            switch(offset)
            {
            case 0x02: return (byte)ReadTxis();
            case 0x03: return (byte)(ReadTxis() >> 8);
            case 0x04: return (byte)ReadRxis();
            case 0x05: return (byte)(ReadRxis() >> 8);
            case 0x0A:
            {
                var v = isr;
                isr = 0;
                UpdateInterrupts();
                return v;
            }
            case 0x0B: return ie;
            case 0x0C: return (byte)frame;
            case 0x0D: return (byte)(frame >> 8);
            case 0x06: return (byte)txie;
            case 0x07: return (byte)(txie >> 8);
            case 0x08: return (byte)rxie;
            case 0x09: return (byte)(rxie >> 8);
            case 0x60: return Devctl;
            case 0x62: case 0x63: case 0x64: case 0x65: case 0x66: case 0x67:
                return fifoConfig[storage[0x0E] & 0xF, offset - 0x62];
            }
            if(offset >= 0x100 && offset < 0x200)
            {
                var e = ep[(offset - 0x100) >> 4];
                switch(offset & 0xF)
                {
                case 0x2: return e.TxCsrL;
                case 0x3: return e.TxCsrH;
                case 0x6: return e.RxCsrL;
                case 0x7: return e.RxCsrH;
                case 0x8: return (byte)e.RxCount;
                case 0x9: return (byte)(e.RxCount >> 8);
                }
            }
            switch(offset)
            {
            case 0x404: return (byte)epcris;
            case 0x40C: return (byte)(epcris & storage[0x408]);
            case 0x444: return (byte)idvris;
            case 0x44C: return (byte)(idvris & storage[0x448]);
            }
            return offset < storage.Length ? storage[offset] : (byte)0;
        }

        public void WriteByte(long offset, byte value)
        {
            if(offset >= 0x20 && offset < 0x60)
            {
                ep[(offset - 0x20) / 4].Push(value);
                return;
            }
            switch(offset)
            {
            case 0x01:
                WritePower(value);
                return;
            case 0x06: txie = (ushort)((txie & 0xFF00) | value); UpdateInterrupts(); return;
            case 0x07: txie = (ushort)((txie & 0x00FF) | (value << 8)); UpdateInterrupts(); return;
            case 0x08: rxie = (ushort)((rxie & 0xFF00) | value); UpdateInterrupts(); return;
            case 0x09: rxie = (ushort)((rxie & 0x00FF) | (value << 8)); UpdateInterrupts(); return;
            case 0x0B: ie = value; UpdateInterrupts(); return;
            case 0x02: case 0x03: case 0x04: case 0x05: case 0x0A:
                return;     // read-only
            case 0x60: WriteDevctl(value); return;
            case 0x62: case 0x63: case 0x64: case 0x65: case 0x66: case 0x67:
                fifoConfig[storage[0x0E] & 0xF, offset - 0x62] = value;
                return;
            case 0x40C:     // EPCISC: write 1 to clear
                epcris &= ~(uint)value;
                UpdateInterrupts();
                return;
            case 0x44C:     // IDVISC
                idvris &= ~(uint)value;
                UpdateInterrupts();
                return;
            }
            if(offset >= 0x100 && offset < 0x200)
            {
                var e = ep[(offset - 0x100) >> 4];
                switch(offset & 0xF)
                {
                case 0x2: e.WriteTxCsrL(value); return;
                case 0x3: e.TxCsrH = value; if(e.Index == 0 && (value & 1) != 0) { e.FlushTx(); e.FlushRx(); } UpdateDma(); return;
                case 0x6: e.WriteRxCsrL(value); return;
                case 0x7: e.RxCsrH = value; UpdateDma(); return;
                case 0x8: case 0x9: return;
                }
            }
            if(offset < storage.Length)
            {
                storage[offset] = value;
                if(offset == 0x41C || offset == 0x408 || offset == 0x448 || (offset >= 0x450 && offset <= 0x453))
                {
                    UpdateInterrupts();
                }
            }
        }

        public ushort ReadWord(long offset)
        {
            if(offset >= 0x20 && offset < 0x60)
            {
                var e = ep[(offset - 0x20) / 4];
                return (ushort)(e.Pop() | (e.Pop() << 8));
            }
            if(offset == 0x02)
            {
                return ReadTxis();
            }
            if(offset == 0x04)
            {
                return ReadRxis();
            }
            return (ushort)(ReadByte(offset) | (ReadByte(offset + 1) << 8));
        }

        public void WriteWord(long offset, ushort value)
        {
            if(offset >= 0x20 && offset < 0x60)
            {
                var e = ep[(offset - 0x20) / 4];
                e.Push((byte)value);
                e.Push((byte)(value >> 8));
                return;
            }
            if(offset == 0x06)
            {
                txie = value;
                UpdateInterrupts();
                return;
            }
            if(offset == 0x08)
            {
                rxie = value;
                UpdateInterrupts();
                return;
            }
            // the CSR pairs: the high byte first, so that a TXRDY/REQPKT in the low byte sees the final mode bits
            WriteByte(offset + 1, (byte)(value >> 8));
            WriteByte(offset, (byte)value);
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset >= 0x20 && offset < 0x60)
            {
                var e = ep[(offset - 0x20) / 4];
                return (uint)(e.Pop() | (e.Pop() << 8) | (e.Pop() << 16) | (e.Pop() << 24));
            }
            return (uint)(ReadWord(offset) | (ReadWord(offset + 2) << 16));
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset >= 0x20 && offset < 0x60)
            {
                var e = ep[(offset - 0x20) / 4];
                for(var i = 0; i < 4; i++)
                {
                    e.Push((byte)(value >> (8 * i)));
                }
                return;
            }
            WriteWord(offset + 2, (ushort)(value >> 16));
            WriteWord(offset, (ushort)value);
        }

        // ---- state ----

        private bool DeviceMode
        {
            get
            {
                var gpcs = storage[0x41C] & 3;
                if(gpcs == 3)
                {
                    return true;
                }
                if(gpcs == 2)
                {
                    return false;
                }
                return ChildCollection.Count == 0;  // OTG: the role follows what is plugged in
            }
        }

        private byte Devctl
        {
            get
            {
                if(!DeviceMode)
                {
                    // A side: HOST with VBUS valid and a full-speed device once connected
                    return (byte)((hostConnection != null ? 0x40 | 0x18 | 0x04 : 0) | (devctl & 1));
                }
                if(DeviceMode)
                {
                    return (byte)(0x80 | ((storage[0x01] & 0x40) != 0 ? 0x18 : 0x00) | (devctl & 1));
                }
                return (byte)(0x80 | (devctl & 1));
            }
        }

        private void WritePower(byte value)
        {
            var was = storage[0x01];
            storage[0x01] = value;
            if((was & 0x40) != 0 && (value & 0x40) == 0)
            {
                deviceResetSent = false;     // soft disconnect
            }
        }

        private void WriteDevctl(byte value)
        {
            var start = (value & 1) != 0 && (devctl & 1) == 0;
            devctl = (byte)((devctl & ~1) | (value & 1));
            if((value & 1) == 0)
            {
                if(hostConnection != null)
                {
                    hostConnection = null;
                    sofTimer.Enabled = false;
                    isr |= 0x20;    // DISCON
                    UpdateInterrupts();
                }
                return;
            }
            if(start && !DeviceMode)
            {
                var device = ChildCollection.Values.FirstOrDefault();
                if(device != null)
                {
                    hostConnection = device.ConnectUSB();
                    sofTimer.Value = 0;
                    sofTimer.Enabled = true;        // start-of-frame every 1 ms
                    isr |= 0x10;        // CONN
                    idvris |= 1;        // ID valid: the mode can be read
                    this.Log(LogLevel.Debug, "host: device connected");
                    UpdateInterrupts();
                }
            }
        }

        private ushort ReadTxis()
        {
            var v = txis;
            txis = 0;
            UpdateInterrupts();
            for(var i = 1; i < Endpoints; i++)
            {
                if((v & (1 << i)) != 0 && ep[i].HasInPacket)
                {
                    deviceConnection?.EpNewPacket(i);      // packets held back while the interrupt was pending
                }
            }
            return v;
        }

        private ushort ReadRxis()
        {
            var v = rxis;
            rxis = 0;
            UpdateInterrupts();
            return v;
        }

        private void EndpointInterrupt(int index, bool tx)
        {
            if(tx || index == 0)
            {
                txis |= (ushort)(1 << index);
            }
            else
            {
                rxis |= (ushort)(1 << index);
            }
            UpdateInterrupts();
        }

        private void UpdateInterrupts()
        {
            UpdateDma();
            var irq = (txis & txie) != 0 || (rxis & rxie) != 0 || (isr & ie) != 0
                || (idvris & storage[0x448] & 1) != 0 || (epcris & storage[0x408] & 1) != 0;
            IRQ.Set(irq);
        }

        private bool DeviceConnectable => DeviceMode && (storage[0x01] & 0x40) != 0;

        private void SignalBusReset()
        {
            if(deviceResetSent)
            {
                return;
            }
            deviceResetSent = true;
            storage[0x00] = 0;
            foreach(var e in ep)
            {
                e.Reset();
            }
            isr |= 0x04;    // RESET
            UpdateInterrupts();
        }

        private const int Endpoints = 16;

        private readonly Endpoint[] ep = new Endpoint[Endpoints];
        private readonly byte[] storage = new byte[0x500];
        private readonly byte[,] fifoConfig = new byte[Endpoints, 6];
        private DeviceConnection? deviceConnection;
        private IUSBConnection? hostConnection;
        private bool deviceResetSent;
        private readonly LimitTimer sofTimer;
        private ushort txis, rxis, txie, rxie, frame;
        private byte isr, ie, devctl;
        private uint idvris, epcris;

        /// <summary>One endpoint: its FIFOs, CSRs and the packets in flight in either role.</summary>
        private class Endpoint
        {
            public Endpoint(Concerto_USB usb, int index)
            {
                this.usb = usb;
                Index = index;
            }

            public int Index { get; }

            public byte TxCsrL { get; private set; }
            public byte TxCsrH { get; set; }
            public byte RxCsrL { get; private set; }
            public byte RxCsrH { get; set; }
            public int RxCount => rx.Count;

            public void Reset()
            {
                rx.Clear();
                tx.Clear();
                outPackets.Clear();
                inPackets.Clear();
                TxCsrL = RxCsrL = TxCsrH = RxCsrH = 0;
                statusPending = false;
                inLastPending = false;
                waitingIn = false;
            }

            public byte Pop()
            {
                var b = rx.Count > 0 ? rx.Dequeue() : (byte)0;
                if(Index != 0 && rx.Count == 0 && (RxCsrL & 1) != 0 && (RxCsrH & 0x80) != 0 && usb.DeviceMode)
                {
                    // AUTOCLEAR: the packet has been read
                    RxCsrL &= 0xFE;
                    DeliverOut();
                    usb.UpdateDma();
                }
                return b;
            }

            public void Push(byte b)
            {
                tx.Add(b);
                AutoSet();
            }

            private int TxMaxPacket => (usb.storage[0x100 + 0x10 * Index] | (usb.storage[0x101 + 0x10 * Index] << 8)) & 0x7FF;

            private int RxMaxPacket => (usb.storage[0x104 + 0x10 * Index] | (usb.storage[0x105 + 0x10 * Index] << 8)) & 0x7FF;

            public bool TxRoom => TxMaxPacket == 0 || tx.Count < TxMaxPacket;

            /// <summary>AUTOSET: a full packet in the TX FIFO is sent without TXRDY from software.</summary>
            private void AutoSet()
            {
                var maxPacket = TxMaxPacket;
                if(Index != 0 && (TxCsrH & 0x80) != 0 && usb.DeviceMode && maxPacket > 0 && tx.Count >= maxPacket && (TxCsrL & 1) == 0)
                {
                    var rest = tx.Skip(maxPacket).ToArray();
                    tx.RemoveRange(maxPacket, rest.Length);
                    DeviceTxCsr((byte)(TxCsrL | 1));
                    tx.AddRange(rest);
                    usb.UpdateDma();
                }
            }

            public void FlushTx() => tx.Clear();

            public void FlushRx() => rx.Clear();

            // ---- CSR writes ----

            public void WriteTxCsrL(byte value)
            {
                if(usb.DeviceMode)
                {
                    if(Index == 0)
                    {
                        DeviceCsr0(value);
                    }
                    else
                    {
                        DeviceTxCsr(value);
                    }
                }
                else if(Index == 0)
                {
                    HostCsr0(value);
                }
                else
                {
                    HostTxCsr(value);
                }
            }

            public void WriteRxCsrL(byte value)
            {
                if(usb.DeviceMode)
                {
                    if((value & 0x10) != 0)
                    {
                        FlushRx();      // FLUSH
                    }
                    RxCsrL = (byte)(value & 0xA0);      // STALL, CLRDT kept; RXRDY etc. cleared by writing 0
                    if((value & 1) == 0)
                    {
                        rx.Clear();
                        DeliverOut();
                    }
                    else
                    {
                        RxCsrL |= 1;
                    }
                    return;
                }
                // host: software clears RXRDY (writing 0) once it has read the packet; REQPKT asks for the next one
                var rxrdy = (byte)(RxCsrL & value & 1);
                if((value & 0x10) != 0)
                {
                    FlushRx();
                }
                if(rxrdy == 0)
                {
                    rx.Clear();
                }
                RxCsrL = (byte)((value & 0x80) | (RxCsrL & 0x20) | rxrdy);
                if((value & 0x20) != 0 && (RxCsrL & 0x20) == 0)
                {
                    RxCsrL |= 0x20;
                    HostRequestIn();
                }
            }

            // ---- device role ----

            private void DeviceCsr0(byte value)
            {
                usb.Log(LogLevel.Noisy, "device: CSRL0 <- 0x{0:X2} ({1} IN bytes)", value, tx.Count);
                if((value & 0x80) != 0)
                {
                    TxCsrL &= 0xEF;     // SETENDC clears SETEND
                }
                if((value & 0x40) != 0)
                {
                    // RXRDYC: the received SETUP/OUT packet is consumed
                    TxCsrL &= 0xFE;
                    rx.Clear();
                    if(((value & 0x08) != 0 || (setupNoData && !statusOffered)) && !setupIn)
                    {
                        // DATAEND with the last OUT packet, or the SETUP of a request without data (usblib acks those
                        // without DATAEND, and the controller still completes them): status stage (IN ZLP)
                        statusOffered = true;
                        statusPending = true;
                        inPackets.Enqueue(new byte[0]);
                        usb.deviceConnection?.Ep0NewPacket();
                    }
                    else
                    {
                        DeliverOut();
                    }
                }
                if((value & 0x02) != 0)
                {
                    // TXRDY: an IN data packet
                    var last = (value & 0x08) != 0;
                    inPackets.Enqueue(tx.ToArray());
                    tx.Clear();
                    if(last)
                    {
                        inLastPending = true;
                    }
                    usb.deviceConnection?.Ep0NewPacket();
                }
                if((value & 0x20) != 0)
                {
                    usb.Log(LogLevel.Debug, "device EP0 STALL");
                }
            }

            private void DeviceTxCsr(byte value)
            {
                if((value & 0x08) != 0)
                {
                    FlushTx();
                }
                var pending = (TxCsrL & 1) != 0;
                TxCsrL = (byte)((value & 0x50) | (pending ? 1 : 0));     // STALL, CLRDT; TXRDY stays until sent
                if((value & 1) != 0 && !pending)
                {
                    inPackets.Enqueue(tx.ToArray());
                    tx.Clear();
                    TxCsrL |= 1;
                    usb.deviceConnection?.EpNewPacket(Index);
                }
            }

            /// <summary>Host side read of the next IN packet (null: NAK).</summary>
            public byte[]? HostTakesIn()
            {
                if(inPackets.Count == 0)
                {
                    return null;
                }
                if(Index != 0 && (usb.txis & (1 << Index)) != 0)
                {
                    // the CPU has not yet seen the previous packet's completion: NAK, so that each packet (and a
                    // µDMA done before it) gets its own interrupt, as the bus time between packets allows
                    return null;
                }
                var data = inPackets.Dequeue();
                if(Index == 0)
                {
                    if(statusPending && data.Length == 0)
                    {
                        statusPending = false;
                        usb.EndpointInterrupt(0, true);     // status stage complete
                    }
                    else if(inLastPending && inPackets.Count == 0)
                    {
                        // the interrupt comes with the status stage (host OUT ZLP)
                    }
                    else
                    {
                        usb.EndpointInterrupt(0, true);
                    }
                }
                else
                {
                    TxCsrL &= 0xFE;
                    if((TxCsrH & 0x14) != 0x14)
                    {
                        usb.EndpointInterrupt(Index, true);     // none per packet in µDMA mode 1 (DMAEN + DMAMOD)
                    }
                    AutoSet();
                    usb.UpdateDma();
                }
                return data;
            }

            /// <summary>Host side SETUP packet for EP0.</summary>
            public void HostSetup(byte[] setup)
            {
                rx.Clear();
                inPackets.Clear();
                outPackets.Clear();
                statusPending = inLastPending = false;
                setupIn = (setup[0] & 0x80) != 0;
                setupNoData = setup[6] == 0 && setup[7] == 0;
                statusOffered = false;
                foreach(var b in setup)
                {
                    rx.Enqueue(b);
                }
                TxCsrL = 0x01;      // RXRDY
                usb.EndpointInterrupt(0, true);
            }

            /// <summary>Host side OUT data (EP0 data/status stage or endpoint n).</summary>
            public void HostWrites(byte[] data, int maxPacket)
            {
                if(Index == 0 && data.Length == 0)
                {
                    if(inLastPending)
                    {
                        inLastPending = false;
                        usb.EndpointInterrupt(0, true);     // status OUT after the last IN packet
                    }
                    return;
                }
                for(var i = 0; i < data.Length || (i == 0 && data.Length == 0); i += Math.Max(1, maxPacket))
                {
                    outPackets.Enqueue(data.Skip(i).Take(maxPacket).ToArray());
                }
                DeliverOut();
            }

            private void DeliverOut()
            {
                var busy = Index == 0 ? (TxCsrL & 1) != 0 : (RxCsrL & 1) != 0;
                if(busy || outPackets.Count == 0)
                {
                    return;
                }
                var p = outPackets.Dequeue();
                rx.Clear();
                foreach(var b in p)
                {
                    rx.Enqueue(b);
                }
                if(Index == 0)
                {
                    TxCsrL |= 1;
                    usb.EndpointInterrupt(0, true);
                }
                else
                {
                    RxCsrL |= 1;
                    if((RxCsrH & 0x28) != 0x28 || p.Length < RxMaxPacket)
                    {
                        usb.EndpointInterrupt(Index, false);    // µDMA mode 1: only a short packet interrupts
                    }
                    usb.UpdateDma();
                }
            }

            public bool HasInPacket => inPackets.Count > 0;

            // ---- host role ----

            private void HostCsr0(byte value)
            {
                var conn = usb.hostConnection;
                TxCsrL = (byte)(value & 0x80);
                if((value & 0x01) == 0)
                {
                    rx.Clear();     // RXRDY cleared by software
                }
                if(conn == null)
                {
                    return;
                }
                var pipe = setupPipe ?? (setupPipe = conn.ConnectEndpointSetup(0));
                if(pipe == null)
                {
                    usb.Log(LogLevel.Warning, "host: the device has no control endpoint");
                    return;
                }
                // Renode's device side takes a whole control request at once (the SETUP, then the OUT data in one
                // write, or the IN data as one chunk) and has no status packets: the status stages complete here
                if((value & 0x0A) == 0x0A)
                {
                    // SETUP + TXRDY
                    var bytes = tx.ToArray();
                    tx.Clear();
                    hostIn.Clear();
                    if(bytes.Length == 8)
                    {
                        pipe.SetupPacketWrite(Packet.Decode<SetupPacket>(bytes));
                    }
                    usb.EndpointInterrupt(0, true);
                }
                else if((value & 0x02) != 0)
                {
                    // TXRDY: OUT data (with STATUS: the status stage, no data for the device)
                    if((value & 0x40) == 0)
                    {
                        pipe.Write(tx.ToArray());
                    }
                    tx.Clear();
                    usb.EndpointInterrupt(0, true);
                }
                else if((value & 0x20) != 0)
                {
                    TxCsrL |= 0x20;
                    if((value & 0x40) != 0)
                    {
                        // STATUS + REQPKT: the status stage of a request without IN data
                        HostEp0In(new byte[0]);
                    }
                    else if(hostIn.Count > 0)
                    {
                        HostEp0In(TakeHostIn());
                    }
                    else
                    {
                        // REQPKT: IN data, given out in 64-byte packets
                        WaitIn(pipe, data =>
                        {
                            hostIn.AddRange(data);
                            HostEp0In(TakeHostIn());
                        });
                    }
                }
            }

            private byte[] TakeHostIn()
            {
                var n = Math.Min(64, hostIn.Count);
                var packet = hostIn.Take(n).ToArray();
                hostIn.RemoveRange(0, n);
                return packet;
            }

            private void HostEp0In(byte[] data)
            {
                TxCsrL &= 0xDF;
                rx.Clear();
                foreach(var b in data)
                {
                    rx.Enqueue(b);
                }
                TxCsrL |= 1;    // RXRDY
                usb.EndpointInterrupt(0, true);
            }

            private void HostTxCsr(byte value)
            {
                if((value & 0x08) != 0)
                {
                    FlushTx();
                }
                TxCsrL = (byte)(value & 0x40);
                if((value & 1) == 0 || usb.hostConnection == null)
                {
                    return;
                }
                var target = (byte)(usb.storage[0x100 + 0x10 * Index + 0xA] & 0xF);
                var pipe = usb.hostConnection.ConnectEndpointWrite(target);
                if(pipe == null)
                {
                    usb.Log(LogLevel.Warning, "host: device has no OUT endpoint {0}", target);
                    return;
                }
                pipe.Write(tx.ToArray());
                tx.Clear();
                usb.EndpointInterrupt(Index, true);
            }

            private void HostRequestIn()
            {
                if(usb.hostConnection == null)
                {
                    return;
                }
                var target = (byte)(usb.storage[0x100 + 0x10 * Index + 0xC] & 0xF);
                var pipe = usb.hostConnection.ConnectEndpointRead(target);
                if(pipe == null)
                {
                    usb.Log(LogLevel.Warning, "host: device has no IN endpoint {0}", target);
                    return;
                }
                WaitIn(pipe, data =>
                {
                    RxCsrL &= 0xDF;     // REQPKT done
                    rx.Clear();
                    foreach(var b in data)
                    {
                        rx.Enqueue(b);
                    }
                    RxCsrL |= 1;
                    usb.EndpointInterrupt(Index, false);
                });
            }

            /// <summary>
            /// Next packet of a Renode device pipe. Renode ends a transfer that fills whole packets with an empty
            /// chunk (an end marker of its API, not a packet a device sends on an interrupt or bulk endpoint):
            /// on endpoints 1-15 such markers are skipped.
            /// </summary>
            private bool TryReadPacket(IUSBPipeRead pipe, out byte[] data)
            {
                while(pipe.TryRead(out data))
                {
                    if(Index != 0 && data.Length == 0 && lastInFull)
                    {
                        lastInFull = false;
                        continue;
                    }
                    lastInFull = data.Length > 0 && data.Length >= Math.Max(1, RxMaxPacket);
                    return true;
                }
                return false;
            }

            /// <summary>Complete an IN request now, or when the device has a packet (the controller retries NAKs).</summary>
            private void WaitIn(IUSBPipeRead pipe, Action<byte[]> done)
            {
                if(TryReadPacket(pipe, out var data))
                {
                    done(data);
                    return;
                }
                if(waitingIn)
                {
                    return;
                }
                waitingIn = true;
                Action? handler = null;
                handler = () =>
                {
                    if(!TryReadPacket(pipe, out var d))
                    {
                        return;
                    }
                    pipe.NewPacket -= handler;
                    waitingIn = false;
                    usb.machine.LocalTimeSource.ExecuteInNearestSyncedState(_ => done(d));
                };
                pipe.NewPacket += handler;
            }

            private readonly Concerto_USB usb;
            private readonly Queue<byte> rx = new Queue<byte>();
            private readonly List<byte> tx = new List<byte>();
            private readonly Queue<byte[]> outPackets = new Queue<byte[]>();
            private readonly Queue<byte[]> inPackets = new Queue<byte[]>();
            private readonly List<byte> hostIn = new List<byte>();
            private IUSBPipeSetup? setupPipe;
            private bool statusPending, inLastPending, setupIn, setupNoData, statusOffered, waitingIn, lastInFull;
        }

        /// <summary>The controller's endpoints as seen by a USB host (device role).</summary>
        private class DeviceConnection : IUSBConnection
        {
            public DeviceConnection(Concerto_USB usb)
            {
                this.usb = usb;
            }

            public IUSBPipeSetup? ConnectEndpointSetup(byte endpoint)
            {
                if(endpoint != 0 || !usb.DeviceConnectable)
                {
                    usb.Log(LogLevel.Debug, "device: host connect refused (soft-disconnected or host mode)");
                    return null;
                }
                usb.Log(LogLevel.Debug, "device: host connected to EP0");
                usb.SignalBusReset();
                return ep0 ?? (ep0 = new Pipe(usb, 0));
            }

            public IUSBPipeRead? ConnectEndpointRead(byte endpoint) => Get(endpoint);

            public IUSBPipeWrite? ConnectEndpointWrite(byte endpoint) => Get(endpoint);

            public void Dispose()
            {
            }

            public void Ep0NewPacket() => ep0?.Raise();

            public void EpNewPacket(int index)
            {
                if(pipes.TryGetValue(index, out var p))
                {
                    p.Raise();
                }
            }

            private Pipe? Get(byte endpoint)
            {
                endpoint &= 0xF;
                if(endpoint == 0 || !usb.DeviceConnectable)
                {
                    return null;
                }
                if(!pipes.TryGetValue(endpoint, out var p))
                {
                    p = new Pipe(usb, endpoint);
                    pipes[endpoint] = p;
                }
                return p;
            }

            private readonly Concerto_USB usb;
            private readonly Dictionary<int, Pipe> pipes = new Dictionary<int, Pipe>();
            private Pipe? ep0;
        }

        private class Pipe : IUSBPipeSetup
        {
            public Pipe(Concerto_USB usb, int index)
            {
                this.usb = usb;
                this.index = index;
            }

            public event Action? NewPacket;

            // the host sees the packet after the firmware's register write, at the next synchronisation point (a
            // packet takes bus time)
            public void Raise() => usb.machine.LocalTimeSource.ExecuteInNearestSyncedState(_ => NewPacket?.Invoke());

            public void SetupPacketWrite(SetupPacket packet)
            {
                usb.Log(LogLevel.Debug, "device: SETUP {0}", packet);
                usb.ep[0].HostSetup(Packet.Encode(packet));
            }

            public void Write(byte[] data)
            {
                var maxPacket = index == 0 ? 64 : Math.Max(8, (usb.storage[0x100 + 0x10 * index + 4] | (usb.storage[0x100 + 0x10 * index + 5] << 8)) & 0x7FF);
                usb.ep[index].HostWrites(data, maxPacket);
            }

            public bool TryRead(out byte[] data)
            {
                var d = usb.ep[index].HostTakesIn();
                usb.Log(LogLevel.Noisy, "device: host IN ep{0}: {1}", index, d == null ? "NAK" : d.Length + " bytes");
                data = d ?? new byte[0];
                return d != null;
            }

            private readonly Concerto_USB usb;
            private readonly int index;
        }
    }
}
