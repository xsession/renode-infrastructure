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
using Antmicro.Renode.Peripherals.Timers;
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
    /// parameter update requests (CID 5); SMP (CID 6) pairs with LE Secure Connections and the link layer then encrypts
    /// (LL_ENC_REQ, AES-CCM). Several connections run at once, told apart by access address.</item>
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
            deliverTimer = new LimitTimer(machine.ClockSource, 1000000, this, "deliver", limit: 40, direction: Direction.Ascending, workMode: WorkMode.OneShot, eventEnabled: true);
            deliverTimer.LimitReached += OnDeliverTimer;
        }

        public string CentralAddress { get; set; } = "C0:FF:EE:00:00:AA";

        /// <summary>The last packets on the air: "&gt;" sent by the sketch, "&lt;" handed to it (hex, access address first).</summary>
        public string AirLog => string.Join("\n", airLog);

        public override void Reset()
        {
            base.Reset();
            pendingRx = null;
            connectRequested = false;
            deliverFrame = null;
            deliverTimer?.Reset();     // null while the base constructor resets
        }

        protected override string SketchAddress =>
            sketchAddress != null ? AddressString(sketchAddress) : Address;

        public override void CentralConnect(string address = "C0:FF:EE:00:00:AA")
        {
            CentralAddress = address;
            connectRequested = true;
            centralLog.Append("connecting\n");
        }

        public override void CentralDisconnect()
        {
            connection = CentralConnection;
            if(connection != null)
            {
                L.TxQueue.Enqueue(Tuple.Create((byte)3, new byte[] { 0x02, 0x13 }));     // LL_TERMINATE_IND
                L.Terminating = true;
            }
        }

        protected override void SendL2cap(int cid, byte[] payload)
        {
            if(connection == null)
            {
                return;
            }
            var l2cap = new List<byte> { Lo(payload.Length), Hi(payload.Length), Lo(cid), Hi(cid) };
            l2cap.AddRange(payload);
            L.TxQueue.Enqueue(Tuple.Create((byte)2, l2cap.ToArray()));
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
            else if((connection = ByAccessAddress(aa)) != null)
            {
                L.LastSketchTx = machine.ElapsedVirtualTime.TimeElapsed.TotalMilliseconds;
                L.SketchMoreData = (header & 0x10) != 0;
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
        // A clock-driven one-shot rather than ScheduleAction, which waits for the next synchronisation point: a quantum
        // later the sketch's receive timeout (about 95 us after RXEN for a packet T_IFS after its own) has expired.
        // A packet whose window has closed meanwhile is dropped, as on the air; the radio would otherwise queue it and
        // hand it to whatever the next receive is.
        private void Deliver(byte[] f)
        {
            deliverFrame = f;
            deliverAccessAddress = radio.AccessAddress;
            deliverTimer.Enabled = false;
            deliverTimer.Value = 0;
            deliverTimer.Enabled = true;
        }

        private void OnDeliverTimer()
        {
            deliverTimer.Enabled = false;
            var f = deliverFrame;
            deliverFrame = null;
            if(f == null)
            {
                return;
            }
            if(!radio.Receiving || radio.AccessAddress != deliverAccessAddress)
            {
                Air('x', f);
                return;
            }
            Air('<', f);
            radio.ReceiveFrame(f, null);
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
            connection = ByAccessAddress(radio.AccessAddress);
            if(connection != null && !connection.LocalIsCentral)
            {
                // the emulated central is the master: its packet opens each connection event; within an event (the
                // receive the sketch opens right after its answer) it sends again only when either side has more data
                var now = machine.ElapsedVirtualTime.TimeElapsed.TotalMilliseconds;
                if(now - L.LastSketchTx < 1.0 && !L.OurMoreData && !L.SketchMoreData)
                {
                    return;
                }
                var pdu = NextPdu();
                L.OurMoreData = (pdu[0] & 0x10) != 0;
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
                        connection = AddConnection(new RadioConnection { PeerAddress = CentralAddress, LocalIsCentral = false, AccessAddress = CentralAccessAddress });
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
                    // LLData starts with the connection's access address
                    connection = AddConnection(new RadioConnection { PeerAddress = peer[0], LocalIsCentral = true, AccessAddress = BitConverter.ToUInt32(payload, 12) });
                    connection.Db = BuildDb();
                    this.Log(LogLevel.Info, "connected to the sketch as {0}", peer[0]);
                }
                return;
            }
            }
        }

        // ---- link layer ----

        private void OnDataPdu(byte header, byte[] payload)
        {
            var snIn = (header >> 3) & 1;
            var nesnIn = (header >> 2) & 1;
            if(nesnIn != L.Sn)
            {
                // our last packet was acknowledged
                L.Sn ^= 1;
                if(L.LastSent != null)
                {
                    L.LastSent = null;
                    if(L.Terminating && L.TxQueue.Count == 0)
                    {
                        EndConnection("disconnected");
                        return;
                    }
                }
            }
            if(snIn != L.Nesn)
            {
                return;     // a retransmission we already have
            }
            L.Nesn ^= 1;
            var llid = header & 3;
            if(payload.Length == 0)
            {
                return;
            }
            if(L.EncryptRx)
            {
                payload = Decrypt(header, payload);
                if(payload == null)
                {
                    return;
                }
            }
            switch(llid)
            {
            case 3:
                Control(payload);
                return;
            case 2:     // L2CAP start
                L.RxL2cap.Clear();
                L.RxL2cap.AddRange(payload);
                break;
            case 1:     // L2CAP continuation
                L.RxL2cap.AddRange(payload);
                break;
            }
            if(L.RxL2cap.Count >= 4 && L.RxL2cap.Count >= 4 + (L.RxL2cap[0] | L.RxL2cap[1] << 8))
            {
                var cid = L.RxL2cap[2] | L.RxL2cap[3] << 8;
                var data = L.RxL2cap.Skip(4).Take(L.RxL2cap[0] | L.RxL2cap[1] << 8).ToArray();
                L.RxL2cap.Clear();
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
                Ctrl(0x09, 0x21, 0, 0, 0, 0, 0, 0, 0);     // LE Encryption, Data Packet Length Extension
                return;
            case 0x04:  // LL_ENC_RSP: SKDs, IVs -> session key and IV
            {
                var skds = p.Skip(1).Take(8).ToArray();
                var ivs = p.Skip(9).Take(4).ToArray();
                var skd = BleCrypto.Reverse(L.Skdm.Concat(skds).ToArray());   // SKDs || SKDm, most significant first
                L.SessionKey = BleCrypto.E(L.Ltk, skd);
                L.Iv = L.Ivm.Concat(ivs).ToArray();
                return;
            }
            case 0x05:  // LL_START_ENC_REQ (sent in the clear; the sketch encrypts from now on)
                L.EncryptRx = true;
                L.EncryptTx = true;
                Ctrl(0x06);     // LL_START_ENC_RSP, encrypted
                return;
            case 0x06:  // LL_START_ENC_RSP from the sketch: the link is encrypted
                EncryptionDone(true);
                return;
            case 0x0D:  // LL_REJECT_IND
            case 0x11:  // LL_REJECT_EXT_IND
                EncryptionDone(false);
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
                    L.TxQueue.Enqueue(Tuple.Create((byte)2, new byte[] { Lo(r.Length), Hi(r.Length), 0x05, 0x00 }.Concat(r).ToArray()));
                }
                return;
            case 0x0006:    // SMP
                HandleSmp(data);
                return;
            }
        }

        private void Ctrl(params byte[] p)
        {
            L.TxQueue.Enqueue(Tuple.Create((byte)3, p));
        }

        // the next packet of the peer: the unacknowledged one again, the next queued one, or an empty PDU
        private byte[] NextPdu()
        {
            if(L.LastSent == null && L.TxQueue.Count > 0)
            {
                L.LastSent = L.TxQueue.Dequeue();
                if(L.EncryptTx && L.LastSent.Item2.Length > 0)
                {
                    L.LastSent = Tuple.Create(L.LastSent.Item1, Encrypt(L.LastSent.Item1, L.LastSent.Item2));
                }
            }
            var llid = L.LastSent?.Item1 ?? 1;
            var data = L.LastSent?.Item2 ?? new byte[0];
            var header = (byte)(llid | L.Nesn << 2 | L.Sn << 3 | (L.TxQueue.Count > 0 ? 0x10 : 0));
            return new[] { header, (byte)data.Length }.Concat(data).ToArray();
        }

        private void EndConnection(string why)
        {
            this.Log(LogLevel.Info, "connection ended: {0}", why);
            centralLog.Append(why).Append('\n');
            RemoveConnection(connection);
        }

        // ---- link-layer encryption (AES-CCM with the session key) ----

        protected override void StartEncryption(byte[] key)
        {
            L.Ltk = key;
            L.Skdm = new byte[8];
            L.Ivm = new byte[4];
            random.NextBytes(L.Skdm);
            random.NextBytes(L.Ivm);
            // LL_ENC_REQ: Rand 0 and EDIV 0 (LE Secure Connections), SKDm, IVm
            Ctrl(new byte[] { 0x03 }.Concat(new byte[10]).Concat(L.Skdm).Concat(L.Ivm).ToArray());
            centralLog.Append("LL_ENC_REQ\n");
        }

        private byte[] Nonce(ulong counter, bool masterToSlave)
        {
            var n = new byte[13];
            for(var i = 0; i < 5; i++)
            {
                n[i] = (byte)(counter >> (8 * i));
            }
            n[4] = (byte)((n[4] & 0x7F) | (masterToSlave ? 0x80 : 0));
            Array.Copy(L.Iv, 0, n, 5, 8);
            return n;
        }

        private byte[] Encrypt(byte llid, byte[] plain)
        {
            var nonce = Nonce(L.TxCounter++, true);
            var cipher = new byte[plain.Length];
            var tag = new byte[4];
            using(var ccm = new System.Security.Cryptography.AesCcm(L.SessionKey))
            {
                ccm.Encrypt(nonce, plain, cipher, tag, new[] { (byte)(llid & 0xE3) });
            }
            return cipher.Concat(tag).ToArray();
        }

        private byte[] Decrypt(byte header, byte[] payload)
        {
            if(payload.Length < 4)
            {
                return null;
            }
            var nonce = Nonce(L.RxCounter++, false);
            var cipher = payload.Take(payload.Length - 4).ToArray();
            var plain = new byte[cipher.Length];
            try
            {
                using(var ccm = new System.Security.Cryptography.AesCcm(L.SessionKey))
                {
                    ccm.Decrypt(nonce, cipher, payload.Skip(payload.Length - 4).ToArray(), plain, new[] { (byte)(header & 0xE3) });
                }
                return plain;
            }
            catch(System.Security.Cryptography.CryptographicException)
            {
                this.Log(LogLevel.Warning, "MIC failure on an encrypted packet from the sketch");
                centralLog.Append("MIC failure\n");
                return null;
            }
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
            ll.AddRange(BitConverter.GetBytes(CentralAccessAddress));   // access address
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

        // the link-layer state of the connection being handled
        private RadioConnection L => (RadioConnection)connection;

        private class RadioConnection : Connection
        {
            public uint AccessAddress;
            public readonly Queue<Tuple<byte, byte[]>> TxQueue = new Queue<Tuple<byte, byte[]>>();
            public readonly List<byte> RxL2cap = new List<byte>();
            public Tuple<byte, byte[]> LastSent;
            public bool Terminating;
            public int Sn, Nesn;
            public bool EncryptTx, EncryptRx;
            public ulong TxCounter, RxCounter;
            public byte[] Ltk, Skdm, Ivm, SessionKey, Iv;
            public double LastSketchTx = -1000;
            public bool OurMoreData, SketchMoreData;
        }

        private RadioConnection ByAccessAddress(uint aa) =>
            connections.Values.OfType<RadioConnection>().FirstOrDefault(c => c.AccessAddress == aa);

        private const uint AdvertisingAccessAddress = 0x8E89BED6;
        private const uint CentralAccessAddress = 0x50654A3B;

        private readonly NRF52840_Radio radio;
        private readonly Queue<string> airLog = new Queue<string>();
        private readonly LimitTimer deliverTimer;
        private byte[] deliverFrame;
        private uint deliverAccessAddress;
        private byte[] pendingRx;
        private byte[] sketchAddress;
        private bool sketchTxAdd;
        private bool connectRequested;
        private int injectIndex;
        private double lastInjection = -1000;
    }
}
