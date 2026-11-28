//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Time;
using Antmicro.Renode.Peripherals.Wireless;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// The BLE devices around an nRF52840 whose firmware runs its own link layer on the RADIO (ArduinoBLE's Cordio on
    /// the Nano 33 BLE): the same emulated neighbourhood as <see cref="BleController"/> (<c>Peers</c>, <c>PeerGatt</c>,
    /// the emulated central's <c>CentralConnect</c>/<c>CentralRead</c>/<c>CentralWrite</c>/<c>CentralSubscribe</c>,
    /// <c>AdvertisedName</c>), spoken at packet level on the <c>radio</c>:
    /// <list type="bullet">
    /// <item>advertising PDUs the sketch sends are decoded (name, services); a SCAN_REQ for a peer is answered with its
    /// SCAN_RSP, and while the sketch listens on the advertising access address the peers' ADV_IND come in turn;</item>
    /// <item>a CONNECT_IND from the sketch opens a connection to the peer (the peer is the slave and answers each packet
    /// of the sketch); <c>CentralConnect</c> answers the sketch's next ADV_IND with a CONNECT_IND (the emulated
    /// central is the master and hands a packet in whenever the sketch's receiver opens);</item>
    /// <item>the link layer acknowledges with SN/NESN, answers VERSION_IND, FEATURE_REQ, LENGTH_REQ, PING_REQ (others
    /// get UNKNOWN_RSP) and ends on TERMINATE_IND; L2CAP carries ATT (CID 4) to the GATT logic and answers connection
    /// parameter update requests (CID 5); SMP (CID 6) is refused.</item>
    /// </list>
    /// The radio model ignores channels and timing of the access windows, so packets go where the sketch listens next.
    /// </summary>
    public class BleRadioPeer : BleController
    {
        public BleRadioPeer(IMachine machine, NRF52840_Radio radio) : base(machine)
        {
            this.radio = radio;
            radio.FrameSent += (_, frame) => OnFrameSent(frame);
            radio.RxStarted += _ => OnRxStarted();
        }

        public string CentralAddress { get; set; } = "C0:FF:EE:00:00:AA";

        /// <summary>The last packets on the air: "&gt;" sent by the sketch, "&lt;" handed to it (hex, access address first).</summary>
        public string AirLog => string.Join("\n", airLog);

        public override void Reset()
        {
            base.Reset();
            pendingRx = null;
            connectRequested = false;
            ResetLinkLayer();
        }

        public override void CentralConnect(string address = "C0:FF:EE:00:00:AA")
        {
            CentralAddress = address;
            connectRequested = true;
            centralLog.Append("connecting\n");
        }

        public override void CentralDisconnect()
        {
            if(connection != null)
            {
                txQueue.Enqueue(Tuple.Create((byte)3, new byte[] { 0x02, 0x13 }));     // LL_TERMINATE_IND
                terminating = true;
            }
        }

        protected override void SendAtt(params byte[] att)
        {
            if(connection == null)
            {
                return;
            }
            var l2cap = new List<byte> { Lo(att.Length), Hi(att.Length), 0x04, 0x00 };
            l2cap.AddRange(att);
            txQueue.Enqueue(Tuple.Create((byte)2, l2cap.ToArray()));
        }

        // ---- radio ----

        private void OnFrameSent(byte[] frame)
        {
            Air('>', frame);
            if(frame.Length < 6)
            {
                return;
            }
            var aa = BitConverter.ToUInt32(frame, 0);
            var header = frame[4];
            var payload = frame.Skip(6).Take(frame[5]).ToArray();
            if(aa == AdvertisingAccessAddress)
            {
                OnAdvertisingPdu(header, payload);
            }
            else if(connection != null)
            {
                lastSketchTx = machine.ElapsedVirtualTime.TimeElapsed.TotalMilliseconds;
                sketchMoreData = (header & 0x10) != 0;
                OnDataPdu(header, payload);
                if(connection != null && connection.LocalIsCentral)
                {
                    // the peer is the slave: it answers right after the sketch's packet
                    pendingRx = DataFrame(NextPdu());
                }
            }
        }

        // the packet's access address ends 40 us (preamble and access address at 1M PHY) after the receiver starts: a
        // link layer handles READY first (Cordio clears EVENTS_ADDRESS there and arms its receive timeout)
        private void Deliver(byte[] f)
        {
            machine.ScheduleAction(TimeInterval.FromMicroseconds(40), _ =>
            {
                Air('<', f);
                radio.ReceiveFrame(f, null);
            });
        }

        private void Air(char direction, byte[] f)
        {
            airLog.Enqueue($"{machine.ElapsedVirtualTime.TimeElapsed.TotalMilliseconds:F3} {direction} {string.Concat(f.Select(x => x.ToString("X2")))}");
            while(airLog.Count > 60)
            {
                airLog.Dequeue();
            }
        }

        private void OnRxStarted()
        {
            if(pendingRx != null)
            {
                var f = pendingRx;
                pendingRx = null;
                Deliver(f);
                return;
            }
            if(radio.AccessAddress == AdvertisingAccessAddress)
            {
                // the sketch scans (or listens after advertising): one peer's ADV_IND at a time
                var peers = PeerList;
                var now = machine.ElapsedVirtualTime.TimeElapsed.TotalMilliseconds;
                if(peers.Count > 0 && now - lastInjection >= 1)
                {
                    lastInjection = now;
                    var peer = peers[injectIndex++ % peers.Count];
                    Deliver(AdvFrame(0x00, AddressBytes(peer[0]), AdvData(peer)));
                }
                return;
            }
            if(connection != null && !connection.LocalIsCentral)
            {
                // the emulated central is the master: its packet opens each connection event; within an event (the
                // receive the sketch opens right after its answer) it sends again only when either side has more data
                var now = machine.ElapsedVirtualTime.TimeElapsed.TotalMilliseconds;
                if(now - lastSketchTx < 1.0 && !ourMoreData && !sketchMoreData)
                {
                    return;
                }
                var pdu = NextPdu();
                ourMoreData = (pdu[0] & 0x10) != 0;
                Deliver(DataFrame(pdu));
            }
        }

        private void OnAdvertisingPdu(byte header, byte[] payload)
        {
            var type = header & 0x0F;
            switch(type)
            {
            case 0x0:   // ADV_IND
            case 0x2:   // ADV_NONCONN_IND
            case 0x6:   // ADV_SCAN_IND
                if(payload.Length >= 6)
                {
                    advData = payload.Skip(6).ToArray();
                    sketchAddress = payload.Take(6).ToArray();
                    sketchTxAdd = (header & 0x40) != 0;
                    Advertising = true;
                    if(connectRequested && type == 0x0)
                    {
                        connectRequested = false;
                        pendingRx = ConnectIndFrame();
                        connection = new Connection { Handle = 0x0041, PeerAddress = CentralAddress, LocalIsCentral = false };
                        ResetLinkLayer();
                        Advertising = false;
                        centralLog.Append("connected\n");
                    }
                    else if((type == 0x0 || type == 0x6) && scanData.Length == 0 && pendingRx == null)
                    {
                        // scan the sketch once (SCAN_REQ) to learn its scan response (ArduinoBLE puts the name there)
                        var req = AddressBytes(CentralAddress).Concat(sketchAddress).ToArray();
                        var reqHeader = (byte)(0x03 | (sketchTxAdd ? 0x80 : 0));
                        pendingRx = BitConverter.GetBytes(AdvertisingAccessAddress).Concat(new[] { reqHeader, (byte)req.Length }).Concat(req).ToArray();
                    }
                }
                return;
            case 0x4:   // SCAN_RSP
                scanData = payload.Skip(6).ToArray();
                return;
            case 0x3:   // SCAN_REQ: ScanA, AdvA
            {
                var peer = PeerList.FirstOrDefault(p => AddressBytes(p[0]).SequenceEqual(payload.Skip(6).Take(6)));
                if(peer != null)
                {
                    pendingRx = AdvFrame(0x04, AddressBytes(peer[0]), ScanResponseData(peer));
                }
                return;
            }
            case 0x5:   // CONNECT_IND: InitA, AdvA, LLData
            {
                var advA = payload.Skip(6).Take(6).ToArray();
                var peer = PeerList.FirstOrDefault(p => AddressBytes(p[0]).SequenceEqual(advA));
                if(peer != null)
                {
                    connection = new Connection { Handle = 0x0040, PeerAddress = peer[0], LocalIsCentral = true };
                    peerDb = BuildDb();
                    ResetLinkLayer();
                    this.Log(LogLevel.Info, "connected to the sketch as {0}", peer[0]);
                }
                return;
            }
            }
        }

        // ---- link layer ----

        private void OnDataPdu(byte header, byte[] payload)
        {
            var sn = (header >> 3) & 1;
            var nesnIn = (header >> 2) & 1;
            if(nesnIn != this.sn)
            {
                // our last packet was acknowledged
                this.sn ^= 1;
                if(lastSent != null)
                {
                    lastSent = null;
                    if(terminating && txQueue.Count == 0)
                    {
                        EndConnection("disconnected");
                        return;
                    }
                }
            }
            if(sn != nesn)
            {
                return;     // a retransmission we already have
            }
            nesn ^= 1;
            var llid = header & 3;
            if(payload.Length == 0)
            {
                return;
            }
            switch(llid)
            {
            case 3:
                Control(payload);
                return;
            case 2:     // L2CAP start
                rxL2cap.Clear();
                rxL2cap.AddRange(payload);
                break;
            case 1:     // L2CAP continuation
                rxL2cap.AddRange(payload);
                break;
            }
            if(rxL2cap.Count >= 4 && rxL2cap.Count >= 4 + (rxL2cap[0] | rxL2cap[1] << 8))
            {
                var cid = rxL2cap[2] | rxL2cap[3] << 8;
                var data = rxL2cap.Skip(4).Take(rxL2cap[0] | rxL2cap[1] << 8).ToArray();
                rxL2cap.Clear();
                L2cap(cid, data);
            }
        }

        private void Control(byte[] p)
        {
            switch(p[0])
            {
            case 0x02:  // TERMINATE_IND
                EndConnection("terminated by the sketch");
                return;
            case 0x0C:  // VERSION_IND: Bluetooth 5.0, Nordic
                Ctrl(0x0C, 0x09, 0x59, 0x00, 0x00, 0x00);
                return;
            case 0x08:  // FEATURE_REQ
            case 0x0E:  // PERIPHERAL_FEATURE_REQ
                Ctrl(0x09, 0x20, 0, 0, 0, 0, 0, 0, 0);
                return;
            case 0x14:  // LENGTH_REQ: 27 bytes, 328 us both ways
                Ctrl(0x15, 27, 0, 0x48, 0x01, 27, 0, 0x48, 0x01);
                return;
            case 0x12:  // PING_REQ
                Ctrl(0x13);
                return;
            case 0x00:  // CONNECTION_UPDATE_IND
            case 0x01:  // CHANNEL_MAP_IND
            case 0x07:  // UNKNOWN_RSP
            case 0x09:  // FEATURE_RSP
            case 0x15:  // LENGTH_RSP
                return;
            }
            Ctrl(0x07, p[0]);   // UNKNOWN_RSP
        }

        private void L2cap(int cid, byte[] data)
        {
            switch(cid)
            {
            case 0x0004:
                HandleAtt(data);
                return;
            case 0x0005:    // signalling: accept a connection parameter update request
                if(data.Length >= 2 && data[0] == 0x12)
                {
                    var r = new byte[] { 0x13, data[1], 0x02, 0x00, 0x00, 0x00 };
                    txQueue.Enqueue(Tuple.Create((byte)2, new byte[] { Lo(r.Length), Hi(r.Length), 0x05, 0x00 }.Concat(r).ToArray()));
                }
                return;
            case 0x0006:    // SMP: pairing not supported
                if(data.Length >= 1 && data[0] == 0x01)
                {
                    var r = new byte[] { 0x05, 0x05 };
                    txQueue.Enqueue(Tuple.Create((byte)2, new byte[] { Lo(r.Length), Hi(r.Length), 0x06, 0x00 }.Concat(r).ToArray()));
                }
                return;
            }
        }

        private void Ctrl(params byte[] p)
        {
            txQueue.Enqueue(Tuple.Create((byte)3, p));
        }

        // the next packet of the peer: the unacknowledged one again, the next queued one, or an empty PDU
        private byte[] NextPdu()
        {
            if(lastSent == null && txQueue.Count > 0)
            {
                lastSent = txQueue.Dequeue();
            }
            var llid = lastSent?.Item1 ?? 1;
            var data = lastSent?.Item2 ?? new byte[0];
            var header = (byte)(llid | nesn << 2 | sn << 3 | (txQueue.Count > 0 ? 0x10 : 0));
            return new[] { header, (byte)data.Length }.Concat(data).ToArray();
        }

        private void EndConnection(string why)
        {
            this.Log(LogLevel.Info, "connection ended: {0}", why);
            centralLog.Append(why).Append('\n');
            connection = null;
            terminating = false;
            ResetLinkLayer();
        }

        private void ResetLinkLayer()
        {
            sn = nesn = 0;
            lastSent = null;
            txQueue.Clear();
            rxL2cap.Clear();
        }

        // ---- frames ----

        private byte[] DataFrame(byte[] pdu)
        {
            return BitConverter.GetBytes(radio.AccessAddress).Concat(pdu).ToArray();
        }

        private static byte[] AdvFrame(byte type, byte[] advA, byte[] data)
        {
            var payload = advA.Concat(data).ToArray();
            return BitConverter.GetBytes(AdvertisingAccessAddress).Concat(new[] { type, (byte)payload.Length }).Concat(payload).ToArray();
        }

        private byte[] ConnectIndFrame()
        {
            var ll = new List<byte>();
            ll.AddRange(BitConverter.GetBytes(0x50654A3Bu));        // access address
            ll.AddRange(new byte[] { 0x56, 0x34, 0x12 });            // CRC init
            ll.Add(2);                                               // window size (2.5 ms)
            ll.AddRange(new byte[] { 0, 0 });                        // window offset
            ll.AddRange(new byte[] { 24, 0 });                       // interval 30 ms
            ll.AddRange(new byte[] { 0, 0 });                        // latency
            ll.AddRange(new byte[] { 200, 0 });                      // supervision timeout 2 s
            ll.AddRange(new byte[] { 0xFF, 0xFF, 0xFF, 0xFF, 0x1F }); // all data channels
            ll.Add(0x07);                                            // hop 7, 500 ppm
            var payload = AddressBytes(CentralAddress).Concat(sketchAddress ?? new byte[6]).Concat(ll).ToArray();
            var header = (byte)(0x05 | (sketchTxAdd ? 0x80 : 0));    // CONNECT_IND, RxAdd = the advertiser's TxAdd
            return BitConverter.GetBytes(AdvertisingAccessAddress).Concat(new[] { header, (byte)payload.Length }).Concat(payload).ToArray();
        }

        private static byte[] AdvData(string[] peer)
        {
            var ad = new List<byte> { 0x02, 0x01, 0x06 };
            var service = peer.ElementAtOrDefault(3);
            if(!string.IsNullOrEmpty(service))
            {
                var u = ParseUuid(service);
                ad.Add((byte)(u.Length + 1));
                ad.Add((byte)(u.Length == 2 ? 0x03 : 0x07));
                ad.AddRange(u);
            }
            return ad.ToArray();
        }

        private static byte[] ScanResponseData(string[] peer)
        {
            var name = System.Text.Encoding.UTF8.GetBytes(peer.ElementAtOrDefault(1) ?? "");
            return name.Length == 0 ? new byte[0] : new[] { (byte)(name.Length + 1), (byte)0x09 }.Concat(name).ToArray();
        }

        private const uint AdvertisingAccessAddress = 0x8E89BED6;

        private readonly NRF52840_Radio radio;
        private readonly Queue<string> airLog = new Queue<string>();
        private readonly Queue<Tuple<byte, byte[]>> txQueue = new Queue<Tuple<byte, byte[]>>();
        private readonly List<byte> rxL2cap = new List<byte>();
        private Tuple<byte, byte[]> lastSent;
        private byte[] pendingRx;
        private byte[] sketchAddress;
        private bool sketchTxAdd;
        private bool connectRequested;
        private bool terminating;
        private int sn, nesn;
        private int injectIndex;
        private double lastInjection = -1000;
        private double lastSketchTx = -1000;
        private bool ourMoreData, sketchMoreData;
    }
}
