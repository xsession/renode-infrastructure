//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Network;
using Antmicro.Renode.Peripherals.Network;

namespace Antmicro.Renode.Peripherals.Concerto
{
    /// <summary>
    /// A scriptable network peer for Ethernet firmware (TI's enet_* examples), connected to the same Renode switch
    /// as the device. MAC 02:00:00:00:00:01, IPv4 <c>Address</c> (default 192.168.1.1).
    /// <list type="bullet">
    /// <item>ARP: answers requests for any address except the one the device announces for itself (so the device
    /// reaches the peer whatever subnet or gateway it uses), but not probes (sender 0.0.0.0), and learns the
    /// device's address.</item>
    /// <item>DHCP server: OFFER/ACK of <c>OfferAddress</c> (default 192.168.1.100) with mask 255.255.255.0, router
    /// and DNS = <c>Address</c>, lease 1 hour ("DHCP ACK a.b.c.d to MAC").</item>
    /// <item><c>Ping "a.b.c.d"</c>: ICMP echo request, "ping reply from a.b.c.d" when answered; echo requests to the
    /// peer are answered.</item>
    /// <item><c>HttpGet "a.b.c.d" "/path"</c>: a TCP client (one connection at a time; later requests wait) sends
    /// "GET /path HTTP/1.0", acknowledges the data and closes; it logs the status line ("HTTP: ..."), the
    /// title ("HTTP title: ...") and the total ("HTTP done: n bytes", or "HTTP: connection reset after n bytes"),
    /// and a short response whole ("HTTP body: ...", up to 200 bytes);
    /// <c>HttpResponse</c> holds the text. Its SYN carries an MSS option (1460).</item>
    /// <item>UDP datagrams to other ports (e.g. PTP 319/320) are logged with their first bytes.</item>
    /// </list>
    /// </summary>
    public class Concerto_NetTestPeer : IMACInterface, IPeripheral
    {
        public Concerto_NetTestPeer(IMachine machine, string address = "192.168.1.1", string offerAddress = "192.168.1.100")
        {
            this.machine = machine;
            ip = ParseIp(address);
            offer = ParseIp(offerAddress);
            MAC = new MACAddress(0x020000000001);
        }

        public MACAddress MAC { get; set; }

        public event Action<EthernetFrame> FrameReady;

        public string HttpResponse => Encoding.ASCII.GetString(http.ToArray());

        public void Reset()
        {
            arp.Clear();
            http.Clear();
            queued.Clear();
            tcpState = TcpState.Closed;
        }

        public void Ping(string address)
        {
            var dst = ParseIp(address);
            WithMac(dst, mac =>
            {
                var icmp = new byte[16];
                icmp[0] = 8;    // echo request
                icmp[4] = 0x12;
                icmp[5] = 0x34;
                icmp[7] = ++pingSeq;
                Encoding.ASCII.GetBytes("embeddyn").CopyTo(icmp, 8);
                Checksum(icmp, 0, icmp.Length, 2);
                SendIp(mac, dst, 1, icmp);
            });
        }

        public void HttpGet(string address, string path = "/")
        {
            if(tcpState != TcpState.Closed)
            {
                queued.Enqueue(Tuple.Create(address, path));    // one connection at a time
                return;
            }
            var dst = ParseIp(address);
            http.Clear();
            WithMac(dst, mac =>
            {
                tcpPeer = dst;
                tcpMac = mac;
                tcpLocalPort++;
                seq = 1000;
                request = Encoding.ASCII.GetBytes("GET " + path + " HTTP/1.0\r\nHost: " + address + "\r\n\r\n");
                tcpState = TcpState.SynSent;
                SendTcp(0x02, new byte[0]);     // SYN
                seq++;
            });
        }

        public void ReceiveFrame(EthernetFrame frame)
        {
            var b = frame.Bytes;
            if(b.Length < 14)
            {
                return;
            }
            var dst = MACAddress.FromBytes(b, 0);
            if(!dst.Equals(MAC) && !dst.IsBroadcast && (b[0] & 1) == 0)
            {
                return;
            }
            var type = (b[12] << 8) | b[13];
            if(type == 0x0806)
            {
                HandleArp(b);
            }
            else if(type == 0x0800 && b.Length >= 34)
            {
                HandleIp(b);
            }
        }

        // ---- ARP ----

        private void HandleArp(byte[] b)
        {
            if(b.Length < 42)
            {
                return;
            }
            var op = (b[20] << 8) | b[21];
            var senderMac = MACAddress.FromBytes(b, 22);
            var senderIp = Ip(b, 28);
            var targetIp = Ip(b, 38);
            if(senderIp != 0)
            {
                Learn(senderIp, senderMac);
            }
            if(op == 1 && senderIp != 0 && targetIp != senderIp && targetIp != deviceIp)
            {
                // reply for any address but the device's own (proxy ARP for the gateway and other subnets);
                // probes (sender 0.0.0.0: address conflict checks) get no answer
                var reply = new byte[42];
                Array.Copy(senderMac.Bytes, 0, reply, 0, 6);
                Array.Copy(MAC.Bytes, 0, reply, 6, 6);
                reply[12] = 0x08;
                reply[13] = 0x06;
                reply[15] = 1;
                reply[16] = 0x08;
                reply[18] = 6;
                reply[19] = 4;
                reply[21] = 2;
                Array.Copy(MAC.Bytes, 0, reply, 22, 6);
                Put32(reply, 28, targetIp);
                Array.Copy(senderMac.Bytes, 0, reply, 32, 6);
                Put32(reply, 38, senderIp);
                Send(reply);
            }
        }

        private void Learn(uint address, MACAddress mac)
        {
            if(address == ip)
            {
                return;
            }
            if(deviceIp == 0 || address == deviceIp || !arp.ContainsKey(address))
            {
                deviceIp = deviceIp == 0 ? address : deviceIp;
            }
            arp[address] = mac;
            if(pending.TryGetValue(address, out var actions))
            {
                pending.Remove(address);
                foreach(var a in actions)
                {
                    a(mac);
                }
            }
        }

        private void WithMac(uint address, Action<MACAddress> action)
        {
            if(arp.TryGetValue(address, out var mac))
            {
                action(mac);
                return;
            }
            if(!pending.TryGetValue(address, out var list))
            {
                pending[address] = list = new List<Action<MACAddress>>();
            }
            list.Add(action);
            var req = new byte[42];
            for(var i = 0; i < 6; i++)
            {
                req[i] = 0xFF;
            }
            Array.Copy(MAC.Bytes, 0, req, 6, 6);
            req[12] = 0x08;
            req[13] = 0x06;
            req[15] = 1;
            req[16] = 0x08;
            req[18] = 6;
            req[19] = 4;
            req[21] = 1;
            Array.Copy(MAC.Bytes, 0, req, 22, 6);
            Put32(req, 28, ip);
            Put32(req, 38, address);
            Send(req);
        }

        // ---- IPv4 ----

        private void HandleIp(byte[] b)
        {
            var ihl = (b[14] & 0xF) * 4;
            var proto = b[23];
            var src = Ip(b, 26);
            var dstIp = Ip(b, 30);
            var total = (b[16] << 8) | b[17];
            var payload = b.Skip(14 + ihl).Take(Math.Max(0, total - ihl)).ToArray();
            var srcMac = MACAddress.FromBytes(b, 6);
            if(src != 0 && src != ip && (dstIp == ip || deviceIp == 0 || src == deviceIp))
            {
                if(!arp.ContainsKey(src))
                {
                    arp[src] = srcMac;
                }
            }
            if(proto == 17 && payload.Length >= 8)
            {
                var sport = (payload[0] << 8) | payload[1];
                var dport = (payload[2] << 8) | payload[3];
                var data = payload.Skip(8).ToArray();
                if(dport == 67)
                {
                    HandleDhcp(data, srcMac);
                }
                else if(dport != 68)
                {
                    this.Log(LogLevel.Info, "UDP {0}:{1} -> port {2}, {3} bytes: {4}", IpString(src), sport, dport, data.Length,
                             string.Join(" ", data.Take(8).Select(x => x.ToString("X2"))));
                }
            }
            else if(proto == 1 && payload.Length >= 8 && dstIp == ip)
            {
                if(payload[0] == 0)
                {
                    this.Log(LogLevel.Info, "ping reply from {0}", IpString(src));
                }
                else if(payload[0] == 8)
                {
                    var reply = payload.ToArray();
                    reply[0] = 0;
                    reply[2] = reply[3] = 0;
                    Checksum(reply, 0, reply.Length, 2);
                    SendIp(srcMac, src, 1, reply);
                }
            }
            else if(proto == 6 && payload.Length >= 20 && src == tcpPeer)
            {
                HandleTcp(payload);
            }
        }

        private void SendIp(MACAddress dstMac, uint dst, byte proto, byte[] payload, uint src = 0)
        {
            var f = new byte[14 + 20 + payload.Length];
            Array.Copy(dstMac.Bytes, 0, f, 0, 6);
            Array.Copy(MAC.Bytes, 0, f, 6, 6);
            f[12] = 0x08;
            f[14] = 0x45;
            var total = 20 + payload.Length;
            f[16] = (byte)(total >> 8);
            f[17] = (byte)total;
            f[18] = (byte)(++ipId >> 8);
            f[19] = (byte)ipId;
            f[22] = 64;
            f[23] = proto;
            Put32(f, 26, src == 0 ? ip : src);
            Put32(f, 30, dst);
            Checksum(f, 14, 20, 24);
            Array.Copy(payload, 0, f, 34, payload.Length);
            Send(f);
        }

        // ---- DHCP server ----

        private void HandleDhcp(byte[] d, MACAddress client)
        {
            if(d.Length < 240 || d[0] != 1)
            {
                return;
            }
            byte type = 0;
            for(var i = 240; i + 1 < d.Length && d[i] != 0xFF;)
            {
                if(d[i] == 0)
                {
                    i++;
                    continue;
                }
                if(d[i] == 53)
                {
                    type = d[i + 2];
                }
                i += 2 + d[i + 1];
            }
            byte answer = type == 1 ? (byte)2 : type == 3 ? (byte)5 : (byte)0;
            if(answer == 0)
            {
                return;
            }
            var r = new byte[300];
            r[0] = 2;
            r[1] = 1;
            r[2] = 6;
            Array.Copy(d, 4, r, 4, 4);      // xid
            Array.Copy(d, 10, r, 10, 2);    // flags
            Put32(r, 16, offer);            // yiaddr
            Put32(r, 20, ip);               // siaddr
            Array.Copy(d, 28, r, 28, 16);   // chaddr
            r[236] = 99;
            r[237] = 130;
            r[238] = 83;
            r[239] = 99;
            var o = 240;
            void Opt(byte code, params byte[] v)
            {
                r[o++] = code;
                r[o++] = (byte)v.Length;
                v.CopyTo(r, o);
                o += v.Length;
            }
            byte[] Be(uint v) => new[] { (byte)(v >> 24), (byte)(v >> 16), (byte)(v >> 8), (byte)v };
            Opt(53, answer);
            Opt(54, Be(ip));
            Opt(51, Be(3600));
            Opt(1, 255, 255, 255, 0);
            Opt(3, Be(ip));
            Opt(6, Be(ip));
            r[o++] = 0xFF;
            var udp = new byte[8 + r.Length];
            udp[1] = 67;
            udp[3] = 68;
            udp[4] = (byte)(udp.Length >> 8);
            udp[5] = (byte)udp.Length;
            r.CopyTo(udp, 8);
            var bcast = new MACAddress(0xFFFFFFFFFFFF);
            SendIp(bcast, 0xFFFFFFFF, 17, udp);
            if(answer == 5)
            {
                deviceIp = offer;
                arp[offer] = client;
                this.Log(LogLevel.Info, "DHCP ACK {0} to {1}", IpString(offer), client);
            }
        }

        // ---- TCP client ----

        private void HandleTcp(byte[] t)
        {
            var flags = t[13];
            var their = (uint)((t[4] << 24) | (t[5] << 16) | (t[6] << 8) | t[7]);
            var offset = (t[12] >> 4) * 4;
            var data = t.Skip(offset).ToArray();
            this.Log(LogLevel.Debug, "TCP in: flags 0x{0:X2} seq {1} ({2} bytes), expecting {3}, state {4}", flags, their, data.Length, ack, tcpState);
            if((flags & 0x04) != 0)
            {
                this.Log(LogLevel.Info, "HTTP: connection reset after {0} bytes", http.Count);
                tcpState = TcpState.Closed;
                StartQueued();
                return;
            }
            switch(tcpState)
            {
            case TcpState.SynSent:
                if((flags & 0x12) == 0x12)
                {
                    ack = their + 1;
                    tcpState = TcpState.Established;
                    SendTcp(0x10, new byte[0]);     // ACK: established (uIP takes data only after this)
                    SendTcp(0x18, request);     // PSH, ACK with the request
                    seq += (uint)request.Length;
                }
                break;
            case TcpState.Established:
                if(data.Length > 0 && their == ack)
                {
                    if(http.Count == 0)
                    {
                        var line = Encoding.ASCII.GetString(data).Split('\n')[0].TrimEnd('\r');
                        this.Log(LogLevel.Info, "HTTP: {0}", line);
                    }
                    http.AddRange(data);
                    ack += (uint)data.Length;
                }
                if((flags & 0x01) != 0 && their + (uint)data.Length == ack)
                {
                    ack++;
                    SendTcp(0x11, new byte[0]);     // FIN, ACK
                    seq++;
                    tcpState = TcpState.Closed;
                    var text = HttpResponse;
                    var title = text.IndexOf("<title>", StringComparison.OrdinalIgnoreCase);
                    if(title >= 0)
                    {
                        var end = text.IndexOf("</title>", title, StringComparison.OrdinalIgnoreCase);
                        this.Log(LogLevel.Info, "HTTP title: {0}", text.Substring(title + 7, Math.Max(0, (end < 0 ? text.Length : end) - title - 7)).Trim());
                    }
                    this.Log(LogLevel.Info, "HTTP done: {0} bytes", http.Count);
                    if(http.Count <= 200)
                    {
                        this.Log(LogLevel.Info, "HTTP body: {0}", text.Replace("\r", " ").Replace("\n", " ").Trim());
                    }
                    StartQueued();
                }
                else if(data.Length > 0)
                {
                    SendTcp(0x10, new byte[0]);     // ACK
                }
                break;
            }
        }

        private void StartQueued()
        {
            if(queued.Count > 0)
            {
                var next = queued.Dequeue();
                machine.LocalTimeSource.ExecuteInNearestSyncedState(_ => HttpGet(next.Item1, next.Item2));
            }
        }

        private void SendTcp(byte flags, byte[] data)
        {
            if((flags & 0x02) != 0)
            {
                data = new byte[] { 2, 4, 0x05, 0xB4 };     // SYN: the MSS option (1460), as real stacks send it
            }
            var options = (flags & 0x02) != 0 ? 4 : 0;
            var t = new byte[20 + data.Length];
            t[0] = (byte)(tcpLocalPort >> 8);
            t[1] = (byte)tcpLocalPort;
            t[3] = 80;
            Put32(t, 4, seq);
            Put32(t, 8, (flags & 0x10) != 0 ? ack : 0);
            t[12] = (byte)((5 + options / 4) << 4);
            t[13] = flags;
            t[14] = 0x20;   // window 8192
            data.CopyTo(t, 20);
            // checksum over the pseudo header
            var pseudo = new byte[12 + t.Length];
            Put32(pseudo, 0, ip);
            Put32(pseudo, 4, tcpPeer);
            pseudo[9] = 6;
            pseudo[10] = (byte)(t.Length >> 8);
            pseudo[11] = (byte)t.Length;
            t.CopyTo(pseudo, 12);
            var sum = Sum(pseudo, 0, pseudo.Length);
            t[16] = (byte)(sum >> 8);
            t[17] = (byte)sum;
            SendIp(tcpMac, tcpPeer, 6, t);
        }

        // ---- helpers ----

        private void Send(byte[] frame)
        {
            var f = frame.Length < 60 ? frame.Concat(new byte[60 - frame.Length]).ToArray() : frame;
            if(EthernetFrame.TryCreateEthernetFrame(f, true, out var ef))
            {
                // deliver at the next synchronisation point (not inside the device's own transmission)
                machine.LocalTimeSource.ExecuteInNearestSyncedState(_ => FrameReady?.Invoke(ef));
            }
        }

        private static ushort Sum(byte[] b, int start, int length)
        {
            uint s = 0;
            for(var i = 0; i < length; i += 2)
            {
                s += (uint)((b[start + i] << 8) | (i + 1 < length ? b[start + i + 1] : 0));
            }
            while((s >> 16) != 0)
            {
                s = (s & 0xFFFF) + (s >> 16);
            }
            return (ushort)~s;
        }

        private static void Checksum(byte[] b, int start, int length, int at)
        {
            b[at] = b[at + 1] = 0;
            var s = Sum(b, start, length);
            b[at] = (byte)(s >> 8);
            b[at + 1] = (byte)s;
        }

        private static uint Ip(byte[] b, int o) => (uint)((b[o] << 24) | (b[o + 1] << 16) | (b[o + 2] << 8) | b[o + 3]);

        private static void Put32(byte[] b, int o, uint v)
        {
            b[o] = (byte)(v >> 24);
            b[o + 1] = (byte)(v >> 16);
            b[o + 2] = (byte)(v >> 8);
            b[o + 3] = (byte)v;
        }

        private static uint ParseIp(string s) => s.Split('.').Select(uint.Parse).Aggregate(0u, (a, x) => (a << 8) | x);

        private static string IpString(uint v) => string.Format("{0}.{1}.{2}.{3}", v >> 24, (v >> 16) & 0xFF, (v >> 8) & 0xFF, v & 0xFF);

        private readonly IMachine machine;
        private readonly uint ip, offer;
        private readonly Dictionary<uint, MACAddress> arp = new Dictionary<uint, MACAddress>();
        private readonly Dictionary<uint, List<Action<MACAddress>>> pending = new Dictionary<uint, List<Action<MACAddress>>>();
        private readonly List<byte> http = new List<byte>();
        private readonly Queue<Tuple<string, string>> queued = new Queue<Tuple<string, string>>();
        private uint deviceIp, tcpPeer, seq, ack;
        private MACAddress tcpMac;
        private byte[] request = new byte[0];
        private int tcpLocalPort = 40000;
        private ushort ipId;
        private byte pingSeq;
        private TcpState tcpState;

        private enum TcpState
        {
            Closed,
            SynSent,
            Established
        }
    }
}
