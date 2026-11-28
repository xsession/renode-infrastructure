//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// The far side of an emulated Wi-Fi access point at Ethernet level, for firmware that runs its own IP stack (LwIP
    /// behind a WLAN chip's data path): the access point/router 192.168.1.1 with MAC 02:00:5E:00:00:01 answers
    /// <list type="bullet">
    /// <item>ARP for any address (so every remote host is reached through it), ICMP echo;</item>
    /// <item>DHCP: offers and acknowledges <see cref="ClientAddress"/> with mask 255.255.255.0, router and DNS 192.168.1.1;</item>
    /// <item>DNS (UDP 53): A records from <see cref="Hosts"/> ("name=a.b.c.d;..."), else 93.184.216.34;</item>
    /// <item>TCP to any address and port: an HTTP server answering with <see cref="HttpBody"/> and closing, or an echo
    /// server when <see cref="HttpBody"/> is null; <see cref="TcpLog"/> keeps what the device sent.</item>
    /// </list>
    /// Frames from the device go to <see cref="Receive"/>; answers come out through <see cref="Send"/>.
    /// </summary>
    public class EmulatedInternet
    {
        public EmulatedInternet(Action<byte[]> send)
        {
            Send = send;
        }

        public Action<byte[]> Send { get; set; }

        public string ClientAddress { get; set; } = "192.168.1.52";

        public string Hosts { get; set; } = "";

        public string HttpBody { get; set; }

        public string TcpLog => tcpLog.ToString();

        public string Log => log.ToString();

        public void Reset()
        {
            connections.Clear();
            deviceMac = null;
        }

        public void Receive(byte[] f)
        {
            if(f.Length < 14)
            {
                return;
            }
            deviceMac = f.Skip(6).Take(6).ToArray();
            var type = f[12] << 8 | f[13];
            if(type == 0x0806)
            {
                Arp(f);
            }
            else if(type == 0x0800 && f.Length >= 34)
            {
                Ip(f.Skip(14).ToArray());
            }
        }

        // ---- ARP ----

        private void Arp(byte[] f)
        {
            if(f.Length < 42 || f[21] != 1)
            {
                return;
            }
            var senderMac = f.Skip(22).Take(6).ToArray();
            var senderIp = f.Skip(28).Take(4).ToArray();
            var targetIp = f.Skip(38).Take(4).ToArray();
            if(senderIp.SequenceEqual(targetIp) || targetIp.SequenceEqual(Parse(ClientAddress)))
            {
                return;     // gratuitous ARP or a probe for the device's own address
            }
            var r = new List<byte>();
            r.AddRange(senderMac);
            r.AddRange(RouterMac);
            r.AddRange(new byte[] { 0x08, 0x06, 0, 1, 8, 0, 6, 4, 0, 2 });
            r.AddRange(RouterMac);
            r.AddRange(targetIp);
            r.AddRange(senderMac);
            r.AddRange(senderIp);
            Send(r.ToArray());
        }

        // ---- IP ----

        private void Ip(byte[] p)
        {
            var ihl = (p[0] & 0xF) * 4;
            var total = p[2] << 8 | p[3];
            var proto = p[9];
            var src = p.Skip(12).Take(4).ToArray();
            var dst = p.Skip(16).Take(4).ToArray();
            var payload = p.Skip(ihl).Take(Math.Max(0, Math.Min(total, p.Length) - ihl)).ToArray();
            switch(proto)
            {
            case 1:
                if(payload.Length >= 8 && payload[0] == 8)
                {
                    var r = (byte[])payload.Clone();
                    r[0] = 0;
                    r[2] = r[3] = 0;
                    var c = Checksum(r, 0, r.Length);
                    r[2] = (byte)(c >> 8);
                    r[3] = (byte)c;
                    SendIp(1, dst, src, r);
                }
                break;
            case 17:
                Udp(src, dst, payload);
                break;
            case 6:
                Tcp(src, dst, payload);
                break;
            }
        }

        private void SendIp(byte proto, byte[] src, byte[] dst, byte[] payload)
        {
            var h = new byte[20];
            h[0] = 0x45;
            var len = 20 + payload.Length;
            h[2] = (byte)(len >> 8);
            h[3] = (byte)len;
            h[4] = (byte)(ipId >> 8);
            h[5] = (byte)ipId;
            ipId++;
            h[8] = 64;
            h[9] = proto;
            Array.Copy(src, 0, h, 12, 4);
            Array.Copy(dst, 0, h, 16, 4);
            var c = Checksum(h, 0, 20);
            h[10] = (byte)(c >> 8);
            h[11] = (byte)c;
            var f = new List<byte>();
            f.AddRange(deviceMac ?? Broadcast);
            f.AddRange(RouterMac);
            f.Add(0x08);
            f.Add(0x00);
            f.AddRange(h);
            f.AddRange(payload);
            Send(f.ToArray());
        }

        // ---- UDP: DHCP, DNS ----

        private void Udp(byte[] src, byte[] dst, byte[] u)
        {
            if(u.Length < 8)
            {
                return;
            }
            var sport = u[0] << 8 | u[1];
            var dport = u[2] << 8 | u[3];
            var data = u.Skip(8).ToArray();
            if(dport == 67)
            {
                Dhcp(data);
            }
            else if(dport == 53)
            {
                var r = Dns(data);
                if(r != null)
                {
                    SendUdp(dst, src, 53, sport, r);
                }
            }
        }

        private void SendUdp(byte[] src, byte[] dst, int sport, int dport, byte[] data)
        {
            var u = new byte[8 + data.Length];
            u[0] = (byte)(sport >> 8);
            u[1] = (byte)sport;
            u[2] = (byte)(dport >> 8);
            u[3] = (byte)dport;
            u[4] = (byte)(u.Length >> 8);
            u[5] = (byte)u.Length;
            Array.Copy(data, 0, u, 8, data.Length);
            var c = TransportChecksum(17, src, dst, u);
            u[6] = (byte)(c >> 8);
            u[7] = (byte)c;
            SendIp(17, src, dst, u);
        }

        private void Dhcp(byte[] d)
        {
            if(d.Length < 240 || d[0] != 1)
            {
                return;
            }
            byte type = 0;
            for(var i = 240; i + 1 < d.Length && d[i] != 255;)
            {
                if(d[i] == 0)
                {
                    i++;
                    continue;
                }
                if(d[i] == 53 && i + 2 < d.Length)
                {
                    type = d[i + 2];
                }
                i += 2 + d[i + 1];
            }
            byte reply;
            if(type == 1)
            {
                reply = 2;      // OFFER
            }
            else if(type == 3)
            {
                reply = 5;      // ACK
            }
            else
            {
                return;
            }
            var r = new byte[240];
            r[0] = 2;
            r[1] = 1;
            r[2] = 6;
            Array.Copy(d, 4, r, 4, 4);         // xid
            Array.Copy(d, 10, r, 10, 2);       // flags
            Array.Copy(Parse(ClientAddress), 0, r, 16, 4);
            Array.Copy(RouterIp, 0, r, 20, 4);
            Array.Copy(d, 28, r, 28, 16);      // chaddr
            r[236] = 99;
            r[237] = 130;
            r[238] = 83;
            r[239] = 99;
            var o = new List<byte>(r);
            o.AddRange(new byte[] { 53, 1, reply });
            o.AddRange(new byte[] { 54, 4 }.Concat(RouterIp));
            o.AddRange(new byte[] { 51, 4, 0, 0, 0x0E, 0x10 });
            o.AddRange(new byte[] { 1, 4, 255, 255, 255, 0 });
            o.AddRange(new byte[] { 3, 4 }.Concat(RouterIp));
            o.AddRange(new byte[] { 6, 4 }.Concat(RouterIp));
            o.Add(255);
            log.Append(reply == 5 ? $"DHCP ACK {ClientAddress}\n" : $"DHCP OFFER {ClientAddress}\n");
            SendUdp(RouterIp, reply == 5 ? Parse(ClientAddress) : new byte[] { 255, 255, 255, 255 }, 67, 68, o.ToArray());
        }

        private byte[] Dns(byte[] q)
        {
            if(q.Length < 12 || (q[2] & 0x80) != 0)
            {
                return null;
            }
            var labels = new List<string>();
            var i = 12;
            while(i < q.Length && q[i] != 0)
            {
                var n = q[i];
                labels.Add(Encoding.ASCII.GetString(q, i + 1, Math.Min(n, q.Length - i - 1)));
                i += n + 1;
            }
            var end = i + 5;    // zero label, type, class
            if(end > q.Length)
            {
                return null;
            }
            var name = string.Join(".", labels);
            var qtype = q[i + 1] << 8 | q[i + 2];
            var r = new List<byte>(q.Take(end));
            r[2] = 0x81;
            r[3] = 0x80;
            r[6] = 0;
            r[7] = (byte)(qtype == 1 ? 1 : 0);
            r[8] = r[9] = r[10] = r[11] = 0;
            if(qtype == 1)
            {
                r.AddRange(new byte[] { 0xC0, 0x0C, 0, 1, 0, 1, 0, 0, 0x0E, 0x10, 0, 4 });
                r.AddRange(Parse(Resolve(name)));
            }
            log.Append($"DNS {name} -> {Resolve(name)}\n");
            return r.ToArray();
        }

        private string Resolve(string name)
        {
            foreach(var entry in Hosts.Split(';').Where(x => x.Contains('=')))
            {
                var kv = entry.Split('=');
                if(string.Equals(kv[0].Trim(), name, StringComparison.OrdinalIgnoreCase))
                {
                    return kv[1].Trim();
                }
            }
            return "93.184.216.34";
        }

        // ---- TCP server ----

        private void Tcp(byte[] src, byte[] dst, byte[] t)
        {
            if(t.Length < 20)
            {
                return;
            }
            var sport = t[0] << 8 | t[1];
            var dport = t[2] << 8 | t[3];
            var seq = ReadU32(t, 4);
            var flags = t[13];
            var off = (t[12] >> 4) * 4;
            var data = t.Skip(off).ToArray();
            var key = $"{string.Join(".", src)}:{sport}-{string.Join(".", dst)}:{dport}";
            connections.TryGetValue(key, out var c);
            if((flags & 0x04) != 0)     // RST
            {
                connections.Remove(key);
                return;
            }
            if((flags & 0x02) != 0)     // SYN
            {
                c = new Connection { Local = dst, Remote = src, LocalPort = dport, RemotePort = sport, Seq = 0x10000000, Ack = seq + 1 };
                connections[key] = c;
                tcpLog.Append($"[connect {string.Join(".", dst)}:{dport}]\n");
                // SYN-ACK with MSS 1460
                Segment(c, 0x12, new byte[0], new byte[] { 2, 4, 0x05, 0xB4 });
                c.Seq++;
                return;
            }
            if(c == null)
            {
                return;
            }
            if(data.Length > 0)
            {
                if(seq != c.Ack)
                {
                    Segment(c, 0x10, new byte[0]);     // out of order: repeat our acknowledgement
                    return;
                }
                c.Ack += (uint)data.Length;
                var text = Encoding.UTF8.GetString(data);
                tcpLog.Append(text);
                if(HttpBody != null)
                {
                    c.Request.Append(text);
                    Segment(c, 0x10, new byte[0]);
                    if(!c.Answered && c.Request.ToString().Contains("\r\n\r\n"))
                    {
                        c.Answered = true;
                        var body = HttpBody.Replace("\\n", "\n");
                        var reply = Encoding.UTF8.GetBytes($"HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nContent-Length: {Encoding.UTF8.GetByteCount(body)}\r\nConnection: close\r\n\r\n{body}");
                        for(var i = 0; i < reply.Length; i += 1024)
                        {
                            var chunk = reply.Skip(i).Take(1024).ToArray();
                            Segment(c, 0x18, chunk);
                            c.Seq += (uint)chunk.Length;
                        }
                        Segment(c, 0x11, new byte[0]);     // FIN
                        c.Seq++;
                        c.FinSent = true;
                    }
                }
                else
                {
                    Segment(c, 0x18, data);       // echo
                    c.Seq += (uint)data.Length;
                }
            }
            if((flags & 0x01) != 0)     // FIN
            {
                c.Ack++;
                if(!c.FinSent)
                {
                    Segment(c, 0x11, new byte[0]);
                    c.Seq++;
                    c.FinSent = true;
                }
                else
                {
                    Segment(c, 0x10, new byte[0]);
                }
                connections.Remove(key);
            }
        }

        private void Segment(Connection c, byte flags, byte[] data, byte[] options = null)
        {
            options = options ?? new byte[0];
            var hl = 20 + options.Length;
            var t = new byte[hl + data.Length];
            t[0] = (byte)(c.LocalPort >> 8);
            t[1] = (byte)c.LocalPort;
            t[2] = (byte)(c.RemotePort >> 8);
            t[3] = (byte)c.RemotePort;
            WriteU32(t, 4, c.Seq);
            WriteU32(t, 8, c.Ack);
            t[12] = (byte)((hl / 4) << 4);
            t[13] = flags;
            t[14] = 0x16;
            t[15] = 0xD0;       // window 5840
            Array.Copy(options, 0, t, 20, options.Length);
            Array.Copy(data, 0, t, hl, data.Length);
            var cs = TransportChecksum(6, c.Local, c.Remote, t);
            t[16] = (byte)(cs >> 8);
            t[17] = (byte)cs;
            SendIp(6, c.Local, c.Remote, t);
        }

        // ---- helpers ----

        private static ushort Checksum(byte[] b, int start, int len)
        {
            uint sum = 0;
            for(var i = start; i < start + len; i += 2)
            {
                sum += (uint)(b[i] << 8 | (i + 1 < start + len ? b[i + 1] : 0));
            }
            while((sum >> 16) != 0)
            {
                sum = (sum & 0xFFFF) + (sum >> 16);
            }
            return (ushort)~sum;
        }

        private static ushort TransportChecksum(byte proto, byte[] src, byte[] dst, byte[] segment)
        {
            var p = new List<byte>();
            p.AddRange(src);
            p.AddRange(dst);
            p.Add(0);
            p.Add(proto);
            p.Add((byte)(segment.Length >> 8));
            p.Add((byte)segment.Length);
            p.AddRange(segment);
            return Checksum(p.ToArray(), 0, p.Count);
        }

        private static uint ReadU32(byte[] b, int i) => (uint)(b[i] << 24 | b[i + 1] << 16 | b[i + 2] << 8 | b[i + 3]);

        private static void WriteU32(byte[] b, int i, uint v)
        {
            b[i] = (byte)(v >> 24);
            b[i + 1] = (byte)(v >> 16);
            b[i + 2] = (byte)(v >> 8);
            b[i + 3] = (byte)v;
        }

        private static byte[] Parse(string ip) => ip.Split('.').Select(byte.Parse).ToArray();

        private class Connection
        {
            public byte[] Local, Remote;
            public int LocalPort, RemotePort;
            public uint Seq, Ack;
            public bool Answered, FinSent;
            public readonly StringBuilder Request = new StringBuilder();
        }

        public static readonly byte[] RouterMac = { 0x02, 0x00, 0x5E, 0x00, 0x00, 0x01 };
        private static readonly byte[] RouterIp = { 192, 168, 1, 1 };
        private static readonly byte[] Broadcast = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

        private readonly Dictionary<string, Connection> connections = new Dictionary<string, Connection>();
        private readonly StringBuilder tcpLog = new StringBuilder();
        private readonly StringBuilder log = new StringBuilder();
        private byte[] deviceMac;
        private ushort ipId = 1;
    }
}
