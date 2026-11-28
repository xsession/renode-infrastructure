//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// u-blox NINA-W102 running Arduino's nina-fw, as the WiFiNINA library sees it over SPI (Arduino Nano 33 IoT, MKR WiFi
    /// 1010, Nano RP2040 Connect), with a small emulated network behind it.
    /// <list type="bullet">
    /// <item>Link: commands [0xE0, cmd, nParams, params (8-bit lengths; 16-bit for the TCP data commands), 0xEE] are
    /// collected while chip select (<c>csPort</c>/<c>csPin</c>, read from the MCU's pin drive) is low; the answer
    /// [0xE0, cmd | 0x80, nParams, params, 0xEE] is sent during the next selection. The ready line (<c>ackPort</c>/<c>ackPin</c>)
    /// goes high when selected and low when the module is ready again. GPIO0 (<c>irqPort</c>/<c>irqPin</c>) is held high,
    /// which WiFiNINA reads as "module available" before it polls a socket. A low reset pin (<c>resetPort</c>/<c>resetPin</c>,
    /// <c>resetInverted</c> for the MKR) resets the module.</item>
    /// <item>Wi-Fi: <see cref="Networks"/> lists the access points ("ssid:password:rssi:encryption;..."); begin() with
    /// the right password connects (DHCP gives <see cref="IpAddress"/>), scanning lists them, firmware version
    /// <see cref="FirmwareVersion"/>, MAC, RSSI, BSSID, channel, temperature, time (<see cref="UnixTime"/>).</item>
    /// <item>DNS: <see cref="Hosts"/> ("name=a.b.c.d;..."), any other name resolves to 93.184.216.34.</item>
    /// <item>TCP clients: the far end echoes what it gets, or (with <see cref="HttpBody"/> set) answers an HTTP request with
    /// "200 OK" and that body and closes. <see cref="TcpLog"/> shows what the sketch sent; <see cref="SendToSocket"/> pushes
    /// data to the sketch.</item>
    /// <item>NINA GPIOs (WiFiDrv::pinMode / digitalWrite / analogWrite, e.g. the MKR's RGB LED on 25-27):
    /// <see cref="PinValue"/>.</item>
    /// <item>BLE (ArduinoBLE's HCI over SPI: BLE_BEGIN/END/AVAILABLE/PEEK/READ/WRITE) goes to <c>hci</c>, a
    /// <see cref="BleController"/>.</item>
    /// </list>
    /// </summary>
    public class NinaW102 : ISPIPeripheral
    {
        public NinaW102(IMachine machine, IPinDriveSource csPort, int csPin, IGPIOReceiver ackPort, int ackPin,
            IPinDriveSource resetPort = null, int resetPin = -1, bool resetInverted = false, IGPIOReceiver irqPort = null, int irqPin = -1,
            IHciController hci = null)
        {
            this.hci = hci;
            this.irqPort = irqPort;
            this.irqPin = irqPin;
            this.machine = machine;
            this.csPort = csPort;
            this.csPin = csPin;
            this.ackPort = ackPort;
            this.ackPin = ackPin;
            this.resetPort = resetPort;
            this.resetPin = resetPin;
            this.resetInverted = resetInverted;
            csPort.DriveChanged += OnPins;
            if(resetPort != null && resetPort != csPort)
            {
                resetPort.DriveChanged += OnPins;
            }
            Reset();
        }

        public string FirmwareVersion { get; set; } = "1.5.0";

        public string Networks { get; set; } = "embeddyn:password:-45:4;guest::-70:7";

        public string Hosts { get; set; } = "";

        public string IpAddress { get; set; } = "192.168.1.50";

        public string HttpBody { get; set; }

        public long UnixTime { get; set; } = 1798761600;     // 2027-01-01

        public string Ssid => connectedSsid ?? "";

        public int Status => status;

        public string TcpLog => tcpLog.ToString();

        public int PinValue(int pin) => pins.TryGetValue(pin, out var v) ? v : 0;

        public void SendToSocket(int socket, string text)
        {
            if(sockets.TryGetValue(socket, out var s))
            {
                s.Incoming.AddRange(Encoding.UTF8.GetBytes(text.Replace("\\n", "\n").Replace("\\r", "\r")));
            }
        }

        public void Reset()
        {
            command.Clear();
            response = null;
            responsePos = 0;
            selected = false;
            status = 255;       // WL_NO_SHIELD until begin() talks to the module, then WL_IDLE_STATUS
            connectedSsid = null;
            sockets.Clear();
            scanned = new List<string[]>();
            SetAck(false);
            if(irqPin >= 0)
            {
                irqPort?.OnGPIO(irqPin, true);
            }
        }

        public byte Transmit(byte data)
        {
            if(!selected)
            {
                return 0xFF;
            }
            if(response != null)
            {
                return responsePos < response.Length ? response[responsePos++] : (byte)0xFF;
            }
            command.Add(data);
            return 0xFF;
        }

        public void FinishTransmission()
        {
        }

        private void OnPins()
        {
            if(resetPort != null && resetPin >= 0)
            {
                var r = resetPort.PinDrive(resetPin);
                var inReset = resetInverted ? r > 0 : r < 0;
                if(inReset && !holdInReset)
                {
                    holdInReset = true;
                    Reset();
                }
                else if(!inReset)
                {
                    holdInReset = false;
                }
            }
            var low = csPort.PinDrive(csPin) < 0;
            if(low && !selected)
            {
                selected = true;
                if(response == null)
                {
                    command.Clear();
                }
                SetAck(true);
            }
            else if(!low && selected)
            {
                selected = false;
                if(response != null)
                {
                    if(responsePos > 0)
                    {
                        response = null;    // answer read
                    }
                }
                else if(command.Count > 0)
                {
                    Process();
                }
                SetAck(false);
            }
        }

        private void SetAck(bool high)
        {
            ackPort?.OnGPIO(ackPin, high);
        }

        // ---- command parsing ----

        private static readonly HashSet<byte> Len16Commands = new HashSet<byte> { 0x44, 0x45, 0x46, 0x4F };

        private void Process()
        {
            var start = command.IndexOf(0xE0);
            if(start < 0 || start + 2 >= command.Count)
            {
                command.Clear();
                return;
            }
            var cmd = command[start + 1];
            var n = command[start + 2];
            var pos = start + 3;
            var args = new List<byte[]>();
            for(var i = 0; i < n && pos < command.Count; i++)
            {
                int len;
                if(Len16Commands.Contains(cmd))
                {
                    if(pos + 1 >= command.Count)
                    {
                        break;
                    }
                    len = command[pos] << 8 | command[pos + 1];
                    pos += 2;
                }
                else
                {
                    len = command[pos++];
                }
                len = Math.Min(len, command.Count - pos);
                args.Add(command.Skip(pos).Take(len).ToArray());
                pos += len;
            }
            command.Clear();
            if(status == 255)
            {
                status = 0;     // WL_IDLE_STATUS once the sketch talks to the module
            }
            var reply = Execute(cmd, args, out var reply16);
            response = Frame(cmd, reply, reply16);
            responsePos = 0;
        }

        private static byte[] Frame(byte cmd, List<byte[]> parameters, bool len16)
        {
            var b = new List<byte> { 0xE0, (byte)(cmd | 0x80), (byte)parameters.Count };
            foreach(var p in parameters)
            {
                if(len16)
                {
                    b.Add((byte)(p.Length >> 8));
                    b.Add((byte)p.Length);
                }
                else
                {
                    b.Add((byte)p.Length);
                }
                b.AddRange(p);
            }
            b.Add(0xEE);
            return b.ToArray();
        }

        private static List<byte[]> One(params byte[] value) => new List<byte[]> { value };

        private static byte[] U16(int v) => new[] { (byte)v, (byte)(v >> 8) };

        private static byte[] U32(long v) => BitConverter.GetBytes((uint)v);

        private static byte[] Ip(string s) => s.Split('.').Select(byte.Parse).ToArray();

        private static string Text(byte[] b) => Encoding.UTF8.GetString(b).TrimEnd('\0');

        private List<string[]> NetworkList => Networks.Split(';').Where(x => x.Length > 0).Select(x => x.Split(':')).ToList();

        private List<byte[]> Execute(byte cmd, List<byte[]> a, out bool len16)
        {
            len16 = false;
            switch(cmd)
            {
            case 0x37:      // GET_FW_VERSION
                return One(Encoding.ASCII.GetBytes(FirmwareVersion + "\0"));
            case 0x20:      // GET_CONN_STATUS
                return One((byte)status);
            case 0x10:      // SET_NET (open network)
            case 0x11:      // SET_PASSPHRASE
            case 0x12:      // SET_KEY
            {
                var ssid = a.Count > 0 ? Text(a[0]) : "";
                var pass = cmd == 0x11 && a.Count > 1 ? Text(a[1]) : "";
                var net = NetworkList.FirstOrDefault(x => x[0] == ssid);
                if(net != null && (cmd != 0x11 || net.Length < 2 || net[1] == pass))
                {
                    connectedSsid = ssid;
                    status = 3;     // WL_CONNECTED
                    this.Log(LogLevel.Info, "connected to {0}", ssid);
                }
                else
                {
                    connectedSsid = null;
                    status = net == null ? 1 : 4;   // WL_NO_SSID_AVAIL / WL_CONNECT_FAILED
                }
                return One(1);
            }
            case 0x14: case 0x15: case 0x16: case 0x17: case 0x1A:
                return One(1);
            case 0x18:      // SET_AP_NET
            case 0x19:      // SET_AP_PASSPHRASE
                connectedSsid = a.Count > 0 ? Text(a[0]) : "";
                status = 7;     // WL_AP_LISTENING
                return One(1);
            case 0x1B:      // GET_TEMPERATURE
                return One(BitConverter.GetBytes(25.0f));
            case 0x1E:      // GET_DNS_CONFIG
                return new List<byte[]> { Ip("192.168.1.1"), Ip("8.8.8.8") };
            case 0x1F:      // GET_REASON_CODE
                return One(0);
            case 0x21:      // GET_IPADDR: ip, mask, gateway
                return status == 3 ? new List<byte[]> { Ip(IpAddress), Ip("255.255.255.0"), Ip("192.168.1.1") }
                                   : new List<byte[]> { new byte[4], new byte[4], new byte[4] };
            case 0x22:      // GET_MACADDR
                return One(0x50, 0x02, 0x91, 0xA0, 0xB1, 0xC2);
            case 0x23:      // GET_CURR_SSID
                return One(Encoding.UTF8.GetBytes(connectedSsid ?? ""));
            case 0x24:      // GET_CURR_BSSID
                return One(0x11, 0x22, 0x33, 0x44, 0x55, 0x66);
            case 0x25:      // GET_CURR_RSSI
                return One(BitConverter.GetBytes(int.Parse(NetworkList.FirstOrDefault(x => x[0] == connectedSsid)?.ElementAtOrDefault(2) ?? "0")));
            case 0x26:      // GET_CURR_ENCT
                return One(byte.Parse(NetworkList.FirstOrDefault(x => x[0] == connectedSsid)?.ElementAtOrDefault(3) ?? "0"));
            case 0x36:      // START_SCAN_NETWORKS
                scanned = NetworkList;
                return One(1);
            case 0x27:      // SCAN_NETWORKS
                scanned = NetworkList;
                return scanned.Select(x => Encoding.UTF8.GetBytes(x[0])).ToList();
            case 0x32:      // GET_IDX_RSSI
                return One(BitConverter.GetBytes(int.Parse(Scanned(a)?.ElementAtOrDefault(2) ?? "0")));
            case 0x33:      // GET_IDX_ENCT
                return One(byte.Parse(Scanned(a)?.ElementAtOrDefault(3) ?? "0"));
            case 0x3C:      // GET_IDX_BSSID
                return One(0x11, 0x22, 0x33, 0x44, 0x55, (byte)(a.Count > 0 && a[0].Length > 0 ? a[0][0] : 0));
            case 0x3D:      // GET_IDX_CHANNEL
                return One(6);
            case 0x34:      // REQ_HOST_BY_NAME
                resolved = Resolve(a.Count > 0 ? Text(a[0]) : "");
                return One(1);
            case 0x35:      // GET_HOST_BY_NAME
                return One(Ip(resolved ?? "0.0.0.0"));
            case 0x3F:      // GET_SOCKET
            {
                var s = Enumerable.Range(0, 10).FirstOrDefault(i => !sockets.ContainsKey(i) || sockets[i].Closed);
                return One((byte)s);
            }
            case 0x2D:      // START_CLIENT_TCP
            {
                // (ip, port, sock, mode) or (host, ip, port, sock, mode, timeout)
                var o = a.Count >= 6 ? 1 : 0;
                var host = o == 1 ? Text(a[0]) : "";
                var ip = a.Count > o ? string.Join(".", a[o]) : "";
                var port = a.Count > o + 1 && a[o + 1].Length == 2 ? a[o + 1][0] << 8 | a[o + 1][1] : 0;
                var sock = a.Count > o + 2 && a[o + 2].Length > 0 ? a[o + 2][0] : 0;
                sockets[sock] = new Socket { Host = host.Length > 0 ? host : ip, Port = port };
                tcpLog.Append($"[connect {sockets[sock].Host}:{port}]\n");
                this.Log(LogLevel.Info, "socket {0}: connect {1}:{2}", sock, sockets[sock].Host, port);
                return One(1);
            }
            case 0x28:      // START_SERVER_TCP
                return One(1);
            case 0x29:      // GET_STATE_TCP (server)
                return One(1);  // LISTEN
            case 0x2F:      // GET_CLIENT_STATE_TCP
            {
                var s = Sock(a);
                return One((byte)(s == null || s.Closed || (s.RemoteClosed && s.Incoming.Count == 0) ? 0 : 4));
            }
            case 0x2E:      // STOP_CLIENT_TCP
            {
                var s = Sock(a);
                if(s != null)
                {
                    s.Closed = true;
                }
                return One(1);
            }
            case 0x44:      // SEND_DATA_TCP (sock, data: 16-bit lengths)
            {
                var s = Sock(a);
                var data = a.Count > 1 ? a[1] : new byte[0];
                if(s != null)
                {
                    Remote(s, data);
                }
                return One(U16(data.Length));
            }
            case 0x2A:      // DATA_SENT_TCP
                return One(1);
            case 0x2B:      // AVAIL_DATA_TCP
            {
                if(a.Count >= 2)
                {
                    return One(U16(255));   // server accept: no client
                }
                var s = Sock(a);
                return One(U16(s?.Incoming.Count ?? 0));
            }
            case 0x45:      // GET_DATABUF_TCP (sock, length)
            {
                var s = Sock(a);
                var want = a.Count > 1 && a[1].Length >= 2 ? a[1][0] | a[1][1] << 8 : 0;
                var n = Math.Min(want, s?.Incoming.Count ?? 0);
                var data = s?.Incoming.Take(n).ToArray() ?? new byte[0];
                s?.Incoming.RemoveRange(0, n);
                len16 = true;
                return One(data);
            }
            case 0x2C:      // GET_DATA_TCP (sock, peek)
            {
                var s = Sock(a);
                if(s == null || s.Incoming.Count == 0)
                {
                    return One(0);
                }
                var b = s.Incoming[0];
                var peek = a.Count > 1 && a[1].Any(x => x != 0);
                if(!peek)
                {
                    s.Incoming.RemoveAt(0);
                }
                return One(b);
            }
            case 0x30:      // DISCONNECT
                connectedSsid = null;
                status = 6;     // WL_DISCONNECTED
                return One(1);
            case 0x3B:      // GET_TIME
                return One(U32(UnixTime + (long)machine.ElapsedVirtualTime.TimeElapsed.TotalSeconds));
            case 0x3E:      // PING
                return One(U16(12));
            case 0x50:      // SET_PIN_MODE
                return One(1);
            case 0x51:      // SET_DIGITAL_WRITE
            case 0x52:      // SET_ANALOG_WRITE
                if(a.Count >= 2 && a[0].Length > 0 && a[1].Length > 0)
                {
                    pins[a[0][0]] = cmd == 0x51 ? (a[1][0] != 0 ? 255 : 0) : a[1][0];
                }
                return One(1);
            case 0x53:      // GET_DIGITAL_READ
                return One(0);
            case 0x54:      // GET_ANALOG_READ
                return One(U16(0));
            case 0x4A:      // BLE_BEGIN (0 = success)
            case 0x4B:      // BLE_END
                hciStream.Clear();
                return One(hci != null ? (byte)0 : (byte)1);
            case 0x4C:      // BLE_AVAILABLE
                PollHci();
                return One(U16(hciStream.Count));
            case 0x4D:      // BLE_PEEK (length)
            case 0x4E:      // BLE_READ (length)
            {
                PollHci();
                var want = a.Count > 0 && a[0].Length >= 2 ? a[0][0] | a[0][1] << 8 : 1;
                var n = Math.Min(want, hciStream.Count);
                var data = hciStream.Take(n).ToArray();
                if(cmd == 0x4E)
                {
                    hciStream.RemoveRange(0, n);
                }
                len16 = true;
                return One(data);
            }
            case 0x4F:      // BLE_WRITE (data)
            {
                var data = a.Count > 0 ? a[0] : new byte[0];
                if(hci != null)
                {
                    foreach(var p in h4.Feed(data))
                    {
                        hci.WritePacket(p);
                    }
                }
                return One(U16(data.Length));
            }
            case 0x5E:      // GET_FW_VERSION_U32
            {
                var v = FirmwareVersion.Split('.').Select(int.Parse).ToArray();
                return One(U32(v[0] << 16 | v.ElementAtOrDefault(1) << 8 | v.ElementAtOrDefault(2)));
            }
            }
            this.Log(LogLevel.Debug, "unhandled command 0x{0:X2}", cmd);
            return One(0);
        }

        private void PollHci()
        {
            byte[] p;
            while(hci != null && (p = hci.ReadPacket()) != null)
            {
                hciStream.AddRange(p);
            }
        }

        private string[] Scanned(List<byte[]> a)
        {
            var i = a.Count > 0 && a[0].Length > 0 ? a[0][0] : 0;
            return i < scanned.Count ? scanned[i] : null;
        }

        private Socket Sock(List<byte[]> a)
        {
            var i = a.Count > 0 && a[0].Length > 0 ? a[0][0] : -1;
            return sockets.TryGetValue(i, out var s) ? s : null;
        }

        private string Resolve(string name)
        {
            foreach(var entry in Hosts.Split(';').Where(x => x.Contains('=')))
            {
                var kv = entry.Split('=');
                if(kv[0].Trim() == name)
                {
                    return kv[1].Trim();
                }
            }
            return "93.184.216.34";
        }

        // the far end of a TCP connection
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
                s.Incoming.AddRange(data);      // echo
            }
        }

        private class Socket
        {
            public string Host;
            public int Port;
            public bool Closed;
            public bool RemoteClosed;
            public readonly List<byte> Incoming = new List<byte>();
            public readonly StringBuilder Request = new StringBuilder();
        }

        private readonly IMachine machine;
        private readonly IPinDriveSource csPort;
        private readonly int csPin;
        private readonly IGPIOReceiver ackPort;
        private readonly IGPIOReceiver irqPort;
        private readonly IHciController hci;
        private readonly H4Assembler h4 = new H4Assembler();
        private readonly List<byte> hciStream = new List<byte>();
        private readonly int irqPin;
        private readonly int ackPin;
        private readonly IPinDriveSource resetPort;
        private readonly int resetPin;
        private readonly bool resetInverted;
        private readonly List<byte> command = new List<byte>();
        private readonly Dictionary<int, Socket> sockets = new Dictionary<int, Socket>();
        private readonly Dictionary<int, int> pins = new Dictionary<int, int>();
        private readonly StringBuilder tcpLog = new StringBuilder();
        private List<string[]> scanned = new List<string[]>();
        private byte[] response;
        private int responsePos;
        private bool selected, holdInReset;
        private int status;
        private string connectedSsid;
        private string resolved;
    }
}
