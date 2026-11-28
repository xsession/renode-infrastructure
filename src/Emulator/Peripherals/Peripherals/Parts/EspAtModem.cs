//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// The ESP32-S3 of the Arduino Uno R4 WiFi running Arduino's uno-r4-wifi-usb-bridge firmware, as the WiFiS3 library
    /// sees it on <c>uart</c> (Serial2, SCI1): AT commands "AT+NAME=args", "AT+NAME?" or "AT+NAME" each answered with
    /// "+NAME: value" and "OK" (sized data as "+NAME: n|bytes"), with an emulated network behind it like
    /// <see cref="NinaW102"/>'s:
    /// <list type="bullet">
    /// <item>Wi-Fi: <see cref="Networks"/> ("ssid:password:rssi:security;...", security as WiFiS3 names it: open, WPA2,
    /// ...); BEGINSTA with the right password connects (DHCP gives <see cref="IpAddress"/>), WIFISCAN lists them,
    /// GETSTATUS, GETSSID, GETRSSI, GETBSSID, MACSTA, IPSTA, FWVERSION (<see cref="FirmwareVersion"/>), GETTIME
    /// (<see cref="UnixTime"/>), PING, DISCONNECT, SOFTRESETWIFI.</item>
    /// <item>DNS: HOSTBYNAME through <see cref="Hosts"/> ("name=a.b.c.d;..."), else 93.184.216.34.</item>
    /// <item>TCP clients (BEGINCLIENT, CLIENTCONNECT[NAME], CLIENTSEND with the payload passed through, AVAILABLE,
    /// CLIENTRECEIVE, CLIENTCONNECTED, CLIENTCLOSE): the far end echoes, or answers an HTTP request with
    /// <see cref="HttpBody"/> and closes. <see cref="TcpLog"/> shows what the sketch sent.</item>
    /// <item>HCI over AT (HCIBEGIN, HCIWRITE, HCIAVAILABLE, HCIREAD, HCIEND) is passed to <c>hci</c> /
    /// <see cref="Hci"/>, a <see cref="BleController"/> (ArduinoBLE).</item>
    /// </list>
    /// </summary>
    public class EspAtModem : IPeripheral
    {
        public EspAtModem(IMachine machine, IUART uart, IHciController hci = null)
        {
            Hci = hci;
            this.machine = machine;
            this.uart = uart;
            uart.CharReceived += OnByte;
            Reset();
        }

        public string FirmwareVersion { get; set; } = "0.4.1";

        public string Networks { get; set; } = "embeddyn:password:-45:WPA2;guest::-70:open";

        public string Hosts { get; set; } = "";

        public string IpAddress { get; set; } = "192.168.1.51";

        public string HttpBody { get; set; }

        public long UnixTime { get; set; } = 1798761600;     // 2027-01-01

        public string Ssid => connectedSsid ?? "";

        public int Status => status;

        public string TcpLog => tcpLog.ToString();

        /// <summary>Every AT command line received, one per line (for tests).</summary>
        public string Commands => commands.ToString();

        /// <summary>HCI controller reached through the HCI* commands.</summary>
        public IHciController Hci { get; private set; }

        public void Reset()
        {
            line.Clear();
            passthroughLeft = 0;
            status = 0;     // WL_IDLE_STATUS
            connectedSsid = null;
            sockets.Clear();
            hciRx.Clear();
        }

        private void OnByte(byte b)
        {
            if(passthroughLeft > 0)
            {
                passthrough.Add(b);
                if(--passthroughLeft == 0)
                {
                    FinishSend();
                }
                return;
            }
            if(b == '\n')
            {
                var text = Encoding.UTF8.GetString(line.ToArray()).Trim('\r');      // HCIWAIT ends in "\n\r"
                line.Clear();
                if(text.StartsWith("AT", StringComparison.Ordinal))
                {
                    commands.Append(text).Append('\n');
                    Command(text.Substring(2));
                }
                return;
            }
            line.Add(b);
            if(line.Count > 4096)
            {
                line.Clear();
            }
        }

        private void Command(string text)
        {
            // "+NAME=args", "+NAME?" or "+NAME"
            var name = text;
            string args = null;
            var eq = text.IndexOf('=');
            if(eq >= 0)
            {
                name = text.Substring(0, eq);
                args = text.Substring(eq + 1);
            }
            else if(text.EndsWith("?", StringComparison.Ordinal))
            {
                name = text.Substring(0, text.Length - 1);
            }
            var a = args == null ? new string[0] : args.Split(',');
            switch(name)
            {
            case "+SOFTRESETWIFI":
                sockets.Clear();
                Reply(name, "");
                return;
            case "+FWVERSION":
                Reply(name, FirmwareVersion);
                return;
            case "+FWVERSION_U32":
            {
                var v = FirmwareVersion.Split('.').Select(int.Parse).ToArray();
                ReplySized(name, new[] { (byte)v[0], (byte)v.ElementAtOrDefault(1), (byte)v.ElementAtOrDefault(2) });
                return;
            }
            case "+WIFIMODE":
                if(args != null)
                {
                    mode = Int(a, 0);
                }
                Reply(name, mode.ToString());
                return;
            case "+BEGINSTA":
            {
                var ssid = a.ElementAtOrDefault(0) ?? "";
                var pass = a.Length > 1 ? string.Join(",", a.Skip(1)) : "";
                var net = NetworkList.FirstOrDefault(x => x[0] == ssid);
                if(net != null && (net.ElementAtOrDefault(1) ?? "") == pass)
                {
                    connectedSsid = ssid;
                    status = 3;     // WL_CONNECTED
                    this.Log(LogLevel.Info, "connected to {0}", ssid);
                    Reply(name, "");
                }
                else
                {
                    connectedSsid = null;
                    status = net == null ? 1 : 4;
                    Error();
                }
                return;
            }
            case "+GETSTATUS":
                Reply(name, status.ToString());
                return;
            case "+DISCONNECT":
                connectedSsid = null;
                status = 6;
                Reply(name, "");
                return;
            case "+WIFISCAN":
            {
                var sb = new StringBuilder();
                var i = 0;
                foreach(var n in NetworkList)
                {
                    sb.Append($"{n[0]} | 11:22:33:44:55:{i++:X2} | {n.ElementAtOrDefault(2) ?? "-50"} | 6 | {n.ElementAtOrDefault(3) ?? "open"}\r\n");
                }
                ReplySized(name, Encoding.UTF8.GetBytes(sb.ToString()));
                return;
            }
            case "+MACSTA":
            case "+MACSOFTAP":
                Reply(name, "F4:12:FA:A0:B1:C2");
                return;
            case "+IPSTA":
            {
                var ips = new[] { IpAddress, "192.168.1.1", "255.255.255.0", "192.168.1.1", "8.8.8.8" };
                Reply(name, status == 3 ? ips[Math.Min(4, Math.Max(0, Int(a, 0)))] : "0.0.0.0");
                return;
            }
            case "+GETSSID":
                Reply(name, connectedSsid ?? "");
                return;
            case "+GETBSSID":
                Reply(name, "11:22:33:44:55:00");
                return;
            case "+GETRSSI":
                Reply(name, NetworkList.FirstOrDefault(x => x[0] == connectedSsid)?.ElementAtOrDefault(2) ?? "0");
                return;
            case "+HOSTBYNAME":
                Reply(name, Resolve(a.ElementAtOrDefault(0) ?? ""));
                return;
            case "+GETTIME":
                Reply(name, (UnixTime + (long)machine.ElapsedVirtualTime.TimeElapsed.TotalSeconds).ToString(CultureInfo.InvariantCulture));
                return;
            case "+PING":
                Reply(name, "12");
                return;
            case "+BEGINCLIENT":
            {
                var s = Enumerable.Range(0, 8).First(i => !sockets.ContainsKey(i));
                sockets[s] = new Socket();
                Reply(name, s.ToString());
                return;
            }
            case "+CLIENTCONNECT":
            case "+CLIENTCONNECTNAME":
            case "+CLIENTCONNECTIP":
            {
                var s = Sock(a);
                if(s == null || status != 3)
                {
                    Error();
                    return;
                }
                s.Host = a.ElementAtOrDefault(1) ?? "";
                s.Port = Int(a, 2);
                s.Open = true;
                tcpLog.Append($"[connect {s.Host}:{s.Port}]\n");
                Reply(name, "");
                return;
            }
            case "+CLIENTSEND":
            {
                hciWrite = false;
                sendSocket = Sock(a);
                passthroughLeft = Int(a, 1);
                passthrough.Clear();
                if(passthroughLeft == 0)
                {
                    FinishSend();
                }
                return;
            }
            case "+AVAILABLE":
                Reply(name, (Sock(a)?.Incoming.Count ?? 0).ToString());
                return;
            case "+CLIENTRECEIVE":
            {
                var s = Sock(a);
                var n = Math.Min(Int(a, 1), s?.Incoming.Count ?? 0);
                var data = s?.Incoming.Take(n).ToArray() ?? new byte[0];
                s?.Incoming.RemoveRange(0, n);
                ReplySized(name, data);
                return;
            }
            case "+CLIENTCONNECTED":
            case "+CLIENTSTATUS":
            {
                var s = Sock(a);
                Reply(name, s != null && s.Open && !(s.RemoteClosed && s.Incoming.Count == 0) ? "1" : "0");
                return;
            }
            case "+CLIENTCLOSE":
            {
                if(int.TryParse(a.ElementAtOrDefault(0), out var i))
                {
                    sockets.Remove(i);
                }
                Reply(name, "");
                return;
            }
            case "+REMOTEIP":
                Reply(name, Resolve(Sock(a)?.Host ?? ""));
                return;
            case "+REMOTEPORT":
                Reply(name, (Sock(a)?.Port ?? 0).ToString());
                return;
            case "+HCIBEGIN":
            case "+HCIEND":
                hciRx.Clear();
                Reply(name, "");
                return;
            case "+HCIWRITE":
                // "AT+HCIWRITE=<n>" then the packet passed through
                sendSocket = null;
                hciWrite = true;
                passthroughLeft = Int(a, 0);
                passthrough.Clear();
                if(passthroughLeft == 0)
                {
                    FinishSend();
                }
                return;
            case "+HCIAVAILABLE":
                PollHci();
                Reply(name, hciRx.Count.ToString());
                return;
            case "+HCIREAD":
            {
                PollHci();
                var data = hciRx.ToArray();
                hciRx.Clear();
                ReplySized(name, data);
                return;
            }
            case "+HCIWAIT":
                Reply(name, "");
                return;
            }
            this.Log(LogLevel.Debug, "unhandled AT{0}", text);
            Reply(name, "");
        }

        private void FinishSend()
        {
            var s = sendSocket;
            var data = passthrough.ToArray();
            if(hciWrite)
            {
                hciWrite = false;
                if(Hci != null)
                {
                    foreach(var p in h4.Feed(data))
                    {
                        Hci.WritePacket(p);
                    }
                }
                Send("OK\r\n");
                return;
            }
            if(s != null && s.Open)
            {
                Remote(s, data);
                Send("OK\r\n");
            }
            else
            {
                Error();
            }
        }

        private void PollHci()
        {
            var h = Hci;
            if(h == null)
            {
                return;
            }
            byte[] packet;
            while((packet = h.ReadPacket()) != null)
            {
                hciRx.AddRange(packet);
            }
        }

        private void Reply(string name, string value)
        {
            Send($"{name}: {value}\r\nOK\r\n");
        }

        private void ReplySized(string name, byte[] data)
        {
            var b = new List<byte>(Encoding.ASCII.GetBytes($"{name}: {data.Length}|"));
            b.AddRange(data);
            b.AddRange(Encoding.ASCII.GetBytes("\r\nOK\r\n"));
            foreach(var x in b)
            {
                uart.WriteChar(x);
            }
        }

        private void Error()
        {
            Send("ERROR\r\n");
        }

        private void Send(string s)
        {
            foreach(var x in Encoding.UTF8.GetBytes(s))
            {
                uart.WriteChar(x);
            }
        }

        private static int Int(string[] a, int i) => int.TryParse(a.ElementAtOrDefault(i), out var v) ? v : 0;

        private Socket Sock(string[] a) => int.TryParse(a.ElementAtOrDefault(0), out var i) && sockets.TryGetValue(i, out var s) ? s : null;

        private List<string[]> NetworkList => Networks.Split(';').Where(x => x.Length > 0).Select(x => x.Split(':')).ToList();

        private string Resolve(string host)
        {
            if(System.Net.IPAddress.TryParse(host, out _))
            {
                return host;
            }
            foreach(var entry in Hosts.Split(';').Where(x => x.Contains('=')))
            {
                var kv = entry.Split('=');
                if(kv[0].Trim() == host)
                {
                    return kv[1].Trim();
                }
            }
            return "93.184.216.34";
        }

        // the far end of a TCP connection: echo, or an HTTP server answering with HttpBody
        private void Remote(Socket s, byte[] data)
        {
            var text = Encoding.UTF8.GetString(data);
            tcpLog.Append(text);
            if(HttpBody != null)
            {
                s.Request.Append(text);
                if(s.Request.ToString().Contains("\r\n\r\n") && !s.RemoteClosed)
                {
                    var body = HttpBody.Replace("\\n", "\n");
                    var reply = $"HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nContent-Length: {Encoding.UTF8.GetByteCount(body)}\r\nConnection: close\r\n\r\n{body}";
                    s.Incoming.AddRange(Encoding.UTF8.GetBytes(reply));
                    s.RemoteClosed = true;
                }
            }
            else
            {
                s.Incoming.AddRange(data);
            }
        }

        private class Socket
        {
            public string Host = "";
            public int Port;
            public bool Open;
            public bool RemoteClosed;
            public readonly List<byte> Incoming = new List<byte>();
            public readonly StringBuilder Request = new StringBuilder();
        }

        private readonly IMachine machine;
        private readonly IUART uart;
        private readonly List<byte> line = new List<byte>();
        private readonly List<byte> passthrough = new List<byte>();
        private readonly List<byte> hciRx = new List<byte>();
        private readonly H4Assembler h4 = new H4Assembler();
        private readonly Dictionary<int, Socket> sockets = new Dictionary<int, Socket>();
        private readonly StringBuilder tcpLog = new StringBuilder();
        private readonly StringBuilder commands = new StringBuilder();
        private Socket sendSocket;
        private int passthroughLeft;
        private bool hciWrite;
        private int status;
        private int mode;
        private string connectedSsid;
    }

    /// <summary>A Bluetooth HCI controller that host stacks reach through some transport (UART H4, AT commands).</summary>
    public interface IHciController
    {
        /// <summary>Hand a host-to-controller packet (H4 type byte first) to the controller.</summary>
        void WritePacket(byte[] packet);

        /// <summary>The next controller-to-host packet (H4 type byte first), or null.</summary>
        byte[] ReadPacket();
    }
}
