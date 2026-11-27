//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.USB;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Peripherals.USB;
using Antmicro.Renode.Time;
using Antmicro.Renode.Utilities.Packets;

namespace Antmicro.Renode.Peripherals.AVR
{
    /// <summary>
    /// ATmega16U4/32U4 full-speed USB device controller (DS7766 chapter 21-22), registered over the data-space
    /// block 0xD7-0xF4 (UHWCON .. UEINT); PLLCSR (0x49) and PLLFRQ (0x52) through <see cref="AVR_RegisterAlias"/>
    /// ("PLLCSR", "PLLFRQ"; PLOCK sets 100 µs after PLLE).
    /// <list type="bullet">
    /// <item>The controller is a Renode <see cref="IUSBDevice"/>: attach it to a USB host (e.g. the test host's
    /// <c>Attach</c>). The host sees the device while USBE is set, the clock runs (FRZCLK clear) and DETACH is
    /// clear; connecting signals a bus reset (UDINT.EORSTI). While attached, a start of frame every 1 ms sets
    /// SOFI and advances UDFNUM.</item>
    /// <item>Endpoints 0-6 selected by UENUM: UECONX (EPEN, STALLRQ), UECFG0X (type, direction), UECFG1X (size 8-64,
    /// one or two banks, ALLOC → UESTA0X.CFGOK), UEINTX flags, UEIENX, UEDATX FIFO, UEBCLX byte count, UEINT summary.
    /// Control endpoint: a SETUP fills the FIFO and sets RXSTPI (TXINI clears until RXSTPI is cleared); clearing
    /// TXINI sends the IN bank (a zero-length one for status stages); OUT data set RXOUTI. Data endpoints: banks
    /// are released with FIFOCON (IN: sent to the host; OUT: the next packet comes in), RWAL tells whether the
    /// bank has room or data.</item>
    /// <item>GPIO outputs: 0 USB general (UDINT &amp; UDIEN, VBUSTI), 1 endpoint interrupt (UEINTX &amp; UEIENX).</item>
    /// </list>
    /// </summary>
    public class AVR_USB : IBytePeripheral, IKnownSize, IUSBDevice, IAVRRegisterAliasOwner, INumberedGPIOOutput
    {
        public AVR_USB(IMachine machine, long frequency = 16000000)
        {
            this.machine = machine;
            this.frequency = frequency;
            pll = new AVR_CycleClock(machine, this, frequency, "pll");
            sof = new LimitTimer(machine.ClockSource, 1000, this, "sof", limit: 1, direction: Antmicro.Renode.Time.Direction.Ascending,
                                 enabled: false, workMode: WorkMode.Periodic, eventEnabled: true);
            sof.LimitReached += OnSof;
            for(var i = 0; i < ep.Length; i++)
            {
                ep[i] = new Endpoint(this, i);
            }
            var c = new Dictionary<int, IGPIO> { [0] = new GPIO(), [1] = new GPIO() };
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            Reset();
        }

        public long Size => 0x1E;   // 0xD7 .. 0xF4

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public byte Address => (byte)(udaddr & 0x7F);

        public IUSBConnection ConnectUSB() => connection ?? (connection = new Connection(this));

        public bool Attached => (usbcon & 0x80) != 0 && (usbcon & 0x20) == 0 && (udcon & 0x01) == 0;

        public void Reset()
        {
            uhwcon = 0;
            usbcon = 0x20;
            usbint = 0;
            udcon = 0x01;
            udint = 0;
            udien = 0;
            udaddr = 0;
            frame = 0;
            uenum = 0;
            pllcsr = 0;
            pllfrq = 0x04;
            pll.Reset();
            sof.Enabled = false;
            foreach(var e in ep)
            {
                e.Reset();
            }
            Update();
        }

        public byte ReadByte(long offset)
        {
            switch(offset + 0xD7)
            {
            case 0xD7: return uhwcon;
            case 0xD8: return usbcon;
            case 0xD9: return (byte)(0x08 | (hostPresent ? 0x01 : 0x00));     // SPEED full, VBUS
            case 0xDA: return usbint;
            case 0xE0: return udcon;
            case 0xE1: return udint;
            case 0xE2: return udien;
            case 0xE3: return udaddr;
            case 0xE4: return (byte)frame;
            case 0xE5: return (byte)((frame >> 8) & 7);
            case 0xE6: return 0;
            case 0xE8: return Current.UEINTX;
            case 0xE9: return uenum;
            case 0xEA: return 0;
            case 0xEB: return Current.Uecon;
            case 0xEC: return Current.Cfg0;
            case 0xED: return Current.Cfg1;
            case 0xEE: return Current.Sta0;
            case 0xEF: return (byte)(Current.Index == 0 ? 0x00 : 0x00);
            case 0xF0: return Current.Ien;
            case 0xF1: return Current.ReadData();
            case 0xF2: return (byte)Current.ByteCount;
            case 0xF3: return (byte)(Current.ByteCount >> 8);
            case 0xF4: return Ueint();
            default: return 0;
            }
        }

        public void WriteByte(long offset, byte value)
        {
            switch(offset + 0xD7)
            {
            case 0xD7: uhwcon = (byte)(value & 0x01); break;
            case 0xD8:
                usbcon = (byte)(value & 0xB1);
                if((usbcon & 0x80) == 0)
                {
                    // USBE clear resets the controller
                    udint = 0;
                    udaddr = 0;
                    foreach(var e in ep)
                    {
                        e.Reset();
                    }
                }
                AttachChanged();
                break;
            case 0xDA: usbint &= value; break;
            case 0xE0:
                udcon = (byte)(value & 0x0F);
                AttachChanged();
                break;
            case 0xE1: udint &= (byte)(value | 0x80); break;     // flags clear by writing 0
            case 0xE2: udien = (byte)(value & 0x7D); break;
            case 0xE3: udaddr = value; break;
            case 0xE9: uenum = (byte)(value & 7); break;
            case 0xEA:
                for(var i = 0; i < 7; i++)
                {
                    if((value & (1 << i)) != 0)
                    {
                        ep[i].ResetFifo();
                    }
                }
                break;
            case 0xEB: Current.WriteUecon(value); break;
            case 0xEC: Current.Cfg0 = value; break;
            case 0xED: Current.WriteCfg1(value); break;
            case 0xE8: Current.WriteUeintx(value); break;
            case 0xF0: Current.Ien = value; break;
            case 0xF1: Current.WriteData(value); break;
            default: break;
            }
            Update();
        }

        public byte ReadAlias(string register)
        {
            switch(register)
            {
            case "PLLCSR":
                if((pllcsr & 0x02) != 0 && !pll.Pending)
                {
                    pllcsr |= 0x01;
                }
                return pllcsr;
            case "PLLFRQ": return pllfrq;
            default: return 0;
            }
        }

        public void WriteAlias(string register, byte value)
        {
            switch(register)
            {
            case "PLLCSR":
                var enable = (value & 0x02) != 0 && (pllcsr & 0x02) == 0;
                pllcsr = (byte)((pllcsr & 0x01) | (value & 0x12));
                if((value & 0x02) == 0)
                {
                    pllcsr &= 0xFE;
                }
                else if(enable)
                {
                    pll.Schedule((ulong)(100e-6 * frequency), () => pllcsr |= 0x01);
                }
                break;
            case "PLLFRQ": pllfrq = value; break;
            default: break;
            }
            AttachChanged();
        }

        private Endpoint Current => ep[uenum];

        private byte Ueint()
        {
            byte v = 0;
            for(var i = 0; i < 7; i++)
            {
                if(ep[i].InterruptPending)
                {
                    v |= (byte)(1 << i);
                }
            }
            return v;
        }

        private void AttachChanged()
        {
            var running = (usbcon & 0x80) != 0 && (usbcon & 0x20) == 0;
            sof.Enabled = running && Attached && hostPresent;
        }

        private void OnSof()
        {
            frame = (frame + 1) & 0x7FF;
            udint |= 0x04;      // SOFI
            Update();
        }

        internal void Update()
        {
            Connections[0].Set((udint & udien & 0x7D) != 0 || ((usbint & 1) != 0 && (usbcon & 1) != 0));
            Connections[1].Set(ep.Any(e => e.InterruptPending));
        }

        internal void HostConnected()
        {
            hostPresent = true;
            usbint |= 0x01;     // VBUSTI
            udint |= 0x08;      // EORSTI: the host resets the bus first
            udaddr = 0;
            AttachChanged();
            Update();
        }

        internal void RaiseHost(int index)
        {
            machine.LocalTimeSource.ExecuteInNearestSyncedState(_ => connection?.Raise(index));
        }

        private class Endpoint
        {
            public Endpoint(AVR_USB usb, int index)
            {
                this.usb = usb;
                Index = index;
            }

            public int Index { get; }
            public byte Uecon { get; private set; }
            public byte Cfg0 { get; set; }
            public byte Cfg1 { get; private set; }
            public byte Ien { get; set; }
            public byte Sta0 => (byte)(configured ? 0x80 : 0x00);

            public bool IsIn => Index != 0 && (Cfg0 & 1) != 0;
            public int Banks => ((Cfg1 >> 2) & 3) == 1 ? 2 : 1;
            public int Size => 8 << ((Cfg1 >> 4) & 7);

            public int ByteCount => IsIn || (Index == 0 && !setupPending && rx.Count == 0) ? tx.Count : rx.Count;

            public bool InterruptPending => (Uecon & 1) != 0 && (UEINTX & Ien & 0xDF) != 0;

            public byte UEINTX
            {
                get
                {
                    var v = flags;
                    if(Index == 0)
                    {
                        // control endpoint: RXSTPI in the flags, TXINI and RXOUTI from the banks; no RWAL
                        v = (byte)(v & ~0x25);
                        if(txini && !setupPending)
                        {
                            v |= 0x01;
                        }
                        if(rxouti)
                        {
                            v |= 0x04;
                        }
                        return v;
                    }
                    if(IsIn)
                    {
                        var free = inPackets.Count < Banks;
                        v = (byte)(v & ~0xA1);
                        if(free)
                        {
                            v |= 0x80;              // FIFOCON: a bank for the CPU
                            if(tx.Count < Size)
                            {
                                v |= 0x20;          // RWAL
                            }
                        }
                        if(txini)
                        {
                            v |= 0x01;
                        }
                        return v;
                    }
                    v = (byte)(v & ~0xA4);
                    if(rxValid)
                    {
                        v |= 0x80;
                        if(rx.Count > 0)
                        {
                            v |= 0x20;
                        }
                    }
                    if(rxouti)
                    {
                        v |= 0x04;
                    }
                    return v;
                }
            }

            public void Reset()
            {
                Uecon = 0;
                Cfg0 = 0;
                Cfg1 = 0;
                Ien = 0;
                configured = false;
                heldSetup = null;
                ResetFifo();
            }

            public void ResetFifo()
            {
                flags = 0;
                tx.Clear();
                rx.Clear();
                inPackets.Clear();
                outPackets.Clear();
                setupPending = false;
                rxValid = false;
                rxouti = false;
                txini = Index == 0 || IsIn;
            }

            public void WriteUecon(byte value)
            {
                if((value & 0x10) != 0)
                {
                    Uecon &= 0xDF;  // STALLRQC
                }
                Uecon = (byte)((Uecon & 0x20) | (value & 0x29));
                if((value & 0x20) != 0)
                {
                    Uecon |= 0x20;  // STALLRQ: the next host request is stalled; a SETUP clears it
                }
                if((value & 1) == 0)
                {
                    configured = false;
                }
            }

            public void WriteCfg1(byte value)
            {
                Cfg1 = value;
                configured = (value & 0x02) != 0 && (Uecon & 1) != 0;
                ResetFifo();
                if(configured && heldSetup != null)
                {
                    // a SETUP that came while the firmware was still handling the bus reset
                    var s = heldSetup;
                    heldSetup = null;
                    HostSetup(s);
                }
            }

            public byte ReadData()
            {
                if(rx.Count > 0)
                {
                    return rx.Dequeue();
                }
                return 0;
            }

            public void WriteData(byte value)
            {
                if(tx.Count < Size)
                {
                    tx.Add(value);
                }
            }

            public void WriteUeintx(byte value)
            {
                var current = UEINTX;
                var cleared = (byte)(current & ~value);
                // STALLEDI, NAKINI, NAKOUTI just clear
                flags &= (byte)~(cleared & 0x52);
                if(Index == 0)
                {
                    if((cleared & 0x08) != 0)
                    {
                        // RXSTPI cleared: the SETUP bank is free, the IN bank can be filled
                        setupPending = false;
                        flags &= 0xF7;
                        rx.Clear();
                        txini = true;
                    }
                    if((cleared & 0x04) != 0)
                    {
                        rxouti = false;
                        rx.Clear();
                        NextOut();
                    }
                    if((cleared & 0x01) != 0 && txini && !setupPending)
                    {
                        Send();
                    }
                    usb.Update();
                    return;
                }
                if(IsIn)
                {
                    if((cleared & 0x01) != 0)
                    {
                        txini = false;
                    }
                    if((cleared & 0x80) != 0)
                    {
                        Send();
                    }
                }
                else
                {
                    if((cleared & 0x04) != 0)
                    {
                        rxouti = false;
                    }
                    if((cleared & 0x80) != 0)
                    {
                        rxValid = false;
                        rx.Clear();
                        NextOut();
                    }
                }
                usb.Update();
            }

            // the CPU released the IN bank: it goes to the host
            private void Send()
            {
                inPackets.Enqueue(tx.ToArray());
                tx.Clear();
                txini = Index != 0 && inPackets.Count < Banks;
                usb.RaiseHost(Index);
            }

            public byte[] HostTakesIn()
            {
                if((Uecon & 0x20) != 0 || inPackets.Count == 0)
                {
                    return null;
                }
                var p = inPackets.Dequeue();
                txini = true;
                usb.Update();
                return p;
            }

            public void HostSetup(byte[] setup)
            {
                if(!configured)
                {
                    // the host does not wait for the reset recovery: keep the SETUP until EP0 is configured
                    heldSetup = setup;
                    return;
                }
                Uecon &= 0xDF;  // a SETUP clears STALLRQ
                tx.Clear();
                rx.Clear();
                inPackets.Clear();
                outPackets.Clear();
                rxouti = false;
                foreach(var b in setup)
                {
                    rx.Enqueue(b);
                }
                setupPending = true;
                txini = false;
                flags |= 0x08;  // RXSTPI
                usb.Update();
            }

            public void HostWrites(byte[] data)
            {
                if(Index == 0 && data.Length == 0)
                {
                    return;     // status stage of a control read
                }
                var size = Math.Max(8, Size);
                for(var i = 0; i < data.Length; i += size)
                {
                    outPackets.Enqueue(data.Skip(i).Take(size).ToArray());
                }
                NextOut();
                usb.Update();
            }

            private void NextOut()
            {
                if(Index == 0)
                {
                    if(rxouti || setupPending || outPackets.Count == 0)
                    {
                        return;
                    }
                    rx.Clear();
                    foreach(var b in outPackets.Dequeue())
                    {
                        rx.Enqueue(b);
                    }
                    rxouti = true;
                    return;
                }
                if(rxValid || outPackets.Count == 0)
                {
                    return;
                }
                rx.Clear();
                foreach(var b in outPackets.Dequeue())
                {
                    rx.Enqueue(b);
                }
                rxValid = true;
                rxouti = true;
            }

            private readonly AVR_USB usb;
            private readonly List<byte> tx = new List<byte>();
            private readonly Queue<byte> rx = new Queue<byte>();
            private readonly Queue<byte[]> inPackets = new Queue<byte[]>();
            private readonly Queue<byte[]> outPackets = new Queue<byte[]>();
            private byte flags;
            private bool configured, setupPending, rxValid, rxouti, txini;
            private byte[] heldSetup;
        }

        private class Connection : IUSBConnection
        {
            public Connection(AVR_USB usb)
            {
                this.usb = usb;
            }

            public IUSBPipeSetup ConnectEndpointSetup(byte endpoint)
            {
                if(endpoint != 0)
                {
                    return null;
                }
                if(!usb.Attached)
                {
                    usb.Log(LogLevel.Debug, "host connect refused: the device is detached");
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

            public void Raise(int index)
            {
                if(pipes.TryGetValue(index, out var p))
                {
                    p.Raise();
                }
            }

            private Pipe Get(int index)
            {
                if(index > 6)
                {
                    return null;
                }
                if(!pipes.TryGetValue(index, out var p))
                {
                    p = new Pipe(usb, index);
                    pipes[index] = p;
                }
                return p;
            }

            private readonly AVR_USB usb;
            private readonly Dictionary<int, Pipe> pipes = new Dictionary<int, Pipe>();
        }

        private class Pipe : IUSBPipeSetup
        {
            public Pipe(AVR_USB usb, int index)
            {
                this.usb = usb;
                this.index = index;
            }

            public event Action NewPacket;

            public void Raise() => NewPacket?.Invoke();

            public void SetupPacketWrite(SetupPacket packet)
            {
                usb.Log(LogLevel.Debug, "SETUP {0}", packet);
                usb.ep[0].HostSetup(Packet.Encode(packet));
            }

            public void Write(byte[] data)
            {
                usb.Log(LogLevel.Debug, "host OUT ep{0}: {1} bytes", index, data.Length);
                usb.ep[index].HostWrites(data);
            }

            public bool TryRead(out byte[] data)
            {
                var d = usb.ep[index].HostTakesIn();
                usb.Log(LogLevel.Noisy, "host IN ep{0}: {1}", index, d == null ? "NAK" : d.Length + " bytes");
                data = d ?? new byte[0];
                return d != null;
            }

            private readonly AVR_USB usb;
            private readonly int index;
        }

        private readonly IMachine machine;
        private readonly long frequency;
        private readonly AVR_CycleClock pll;
        private readonly LimitTimer sof;
        private readonly Endpoint[] ep = new Endpoint[7];
        private Connection connection;
        private byte uhwcon, usbcon, usbint, udcon, udint, udien, udaddr, uenum, pllcsr, pllfrq;
        private int frame;
        private bool hostPresent;
    }
}
