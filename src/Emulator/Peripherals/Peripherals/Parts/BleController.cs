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

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Bluetooth LE controller at the HCI level (H4 packets), for host stacks such as ArduinoBLE reaching it through a
    /// module (<see cref="NinaW102"/>'s SPI BLE commands, <see cref="EspAtModem"/>'s HCI AT commands), with an
    /// emulated radio neighbourhood:
    /// <list type="bullet">
    /// <item>Controller commands: reset, versions, BD_ADDR (<see cref="Address"/>), event masks, buffer size,
    /// random address, advertising parameters/data/scan response/enable (<see cref="Advertising"/>,
    /// <see cref="AdvertisedName"/>, <see cref="AdvertisedServices"/>), scan parameters/enable, create/cancel
    /// connection, disconnect, read RSSI, LE rand; anything else completes with success.</item>
    /// <item>Scanning reports the peripherals in <see cref="Peers"/> ("address,name,rssi[,service uuid];...") every
    /// <see cref="ReportIntervalMs"/>.</item>
    /// <item>Connecting to a peer (the sketch as central): the peer's GATT server holds <see cref="PeerGatt"/>
    /// ("service/characteristic=value[:props];..." with uuids of 4 or 32 hex digits, a value in hex or "text" in
    /// quotes, props r, w, n) and answers MTU exchange, discovery (read by group type, read by type, find
    /// information), read, read blob, write request/command; <see cref="PeerWrites"/> logs the writes.</item>
    /// <item>An emulated central connects to the sketch (the sketch as peripheral): <see cref="CentralConnect"/>,
    /// <see cref="CentralRead"/>, <see cref="CentralWrite"/>, <see cref="CentralSubscribe"/>,
    /// <see cref="CentralDisconnect"/>; results in <see cref="LastRead"/>, <see cref="Notifications"/>,
    /// <see cref="CentralLog"/>.</item>
    /// </list>
    /// </summary>
    public class BleController : IPeripheral, IHciController
    {
        public BleController(IMachine machine)
        {
            this.machine = machine;
            Reset();
        }

        public string Address { get; set; } = "50:02:91:A0:B1:C3";

        public string Peers { get; set; } = "C0:FF:EE:00:00:01,EmbeddynSensor,-55,180F;C0:FF:EE:00:00:02,EmbeddynLight,-70,19B10000-E8F2-537E-4F6C-D104768A1214";

        public string PeerGatt { get; set; } = "180F/2A19=64:rn;19B10000-E8F2-537E-4F6C-D104768A1214/19B10001-E8F2-537E-4F6C-D104768A1214=00:rw";

        public int ReportIntervalMs { get; set; } = 50;

        public bool Advertising { get; protected set; }

        public bool Scanning { get; private set; }

        public string AdvertisedName => ParseName(advData) ?? ParseName(scanData) ?? "";

        public string AdvertisedServices => string.Join(",", ParseUuids(advData).Concat(ParseUuids(scanData)));

        public bool Connected => connection != null;

        public string LastRead { get; private set; } = "";

        public string Notifications => notifications.ToString();

        public string PeerWrites => peerWrites.ToString();

        public string CentralLog => centralLog.ToString();

        public string Commands => commandLog.ToString();

        public virtual void Reset()
        {
            rx.Clear();
            Advertising = Scanning = false;
            advData = new byte[0];
            scanData = new byte[0];
            connection = null;
            peerIndex = 0;
            lastReport = -1;
            pendingOp = Op.None;
            peerDb = null;
        }

        // ---- the emulated central (the sketch is the peripheral) ----

        public virtual void CentralConnect(string address = "C0:FF:EE:00:00:AA")
        {
            if(!Advertising)
            {
                this.Log(LogLevel.Warning, "CentralConnect: the sketch is not advertising");
            }
            Advertising = false;
            connection = new Connection { Handle = 0x0041, PeerAddress = address, LocalIsCentral = false };
            LeConnectionComplete(connection, role: 1);
            centralLog.Append("connected\n");
        }

        public virtual void CentralDisconnect()
        {
            if(connection == null)
            {
                return;
            }
            Event(0x05, 0x00, Lo(connection.Handle), Hi(connection.Handle), 0x13);
            connection = null;
            centralLog.Append("disconnected\n");
        }

        /// <summary>Read the characteristic (uuid) of the sketch: Read By Type; the value lands in <see cref="LastRead"/>.</summary>
        public void CentralRead(string uuid)
        {
            StartOp(Op.Read, uuid, null);
        }

        /// <summary>Write a value (hex, or "text" in quotes) to the sketch's characteristic (uuid).</summary>
        public void CentralWrite(string uuid, string value)
        {
            StartOp(Op.Write, uuid, ParseValue(value));
        }

        /// <summary>Enable notifications of the sketch's characteristic (uuid): its notifications land in
        /// <see cref="Notifications"/>.</summary>
        public void CentralSubscribe(string uuid)
        {
            StartOp(Op.Subscribe, uuid, null);
        }

        // find the characteristic's value handle by walking the characteristic declarations (0x2803), as a central does
        private void StartOp(Op op, string uuid, byte[] value)
        {
            pendingOp = op;
            pendingUuid = ParseUuid(uuid);
            pendingName = uuid;
            pendingValue = value;
            SendAtt(ReadByTypeRequest(1, 0xFFFF, Uuid16(0x2803)));
        }

        private enum Op { None, Read, Write, Subscribe }

        // ---- IHciController ----

        public void WritePacket(byte[] p)
        {
            if(p.Length == 0)
            {
                return;
            }
            switch(p[0])
            {
            case 0x01:
                if(p.Length >= 4)
                {
                    Command((ushort)(p[1] | p[2] << 8), p.Skip(4).Take(p[3]).ToArray());
                }
                break;
            case 0x02:
                if(p.Length >= 5)
                {
                    var handle = (p[1] | p[2] << 8) & 0x0FFF;
                    var len = p[3] | p[4] << 8;
                    Acl(handle, p.Skip(5).Take(len).ToArray());
                    // Number Of Completed Packets: the host waits for these to free its buffers
                    Event(0x13, 0x01, Lo(handle), Hi(handle), 0x01, 0x00);
                }
                break;
            }
        }

        public byte[] ReadPacket()
        {
            if(rx.Count == 0 && Scanning)
            {
                ReportPeer();
            }
            if(rx.Count == 0)
            {
                return null;
            }
            var p = rx[0];
            rx.RemoveAt(0);
            return p;
        }

        // ---- commands ----

        private void Command(ushort opcode, byte[] a)
        {
            commandLog.Append($"{opcode:X4}\n");
            switch(opcode)
            {
            case 0x0C03:    // Reset
                Reset();
                Complete(opcode, 0);
                return;
            case 0x1001:    // Read Local Version Information: HCI 5.0, Bluetooth SIG company 0x02E5 (Espressif)
                Complete(opcode, 0, 0x09, 0x00, 0x00, 0x09, 0xE5, 0x02, 0x00, 0x00);
                return;
            case 0x1009:    // Read BD_ADDR
                Complete(opcode, new byte[] { 0 }.Concat(AddressBytes(Address)).ToArray());
                return;
            case 0x2002:    // LE Read Buffer Size: 27-byte ACL, 8 packets
                Complete(opcode, 0, 27, 0, 8);
                return;
            case 0x2003:    // LE Read Local Supported Features
                Complete(opcode, 0, 0x01, 0, 0, 0, 0, 0, 0, 0);
                return;
            case 0x2008:    // LE Set Advertising Data
                advData = a.Skip(1).Take(a.Length > 0 ? a[0] : 0).ToArray();
                Complete(opcode, 0);
                return;
            case 0x2009:    // LE Set Scan Response Data
                scanData = a.Skip(1).Take(a.Length > 0 ? a[0] : 0).ToArray();
                Complete(opcode, 0);
                return;
            case 0x200A:    // LE Set Advertise Enable
                Advertising = a.Length > 0 && a[0] != 0;
                this.Log(LogLevel.Info, "advertising {0} as '{1}'", Advertising ? "on" : "off", AdvertisedName);
                Complete(opcode, 0);
                return;
            case 0x200C:    // LE Set Scan Enable
                Scanning = a.Length > 0 && a[0] != 0;
                lastReport = -1;
                Complete(opcode, 0);
                return;
            case 0x200D:    // LE Create Connection: peer address at offset 6
            {
                Status(opcode, 0);
                var addr = a.Length >= 12 ? AddressString(a.Skip(6).Take(6).ToArray()) : "";
                var peer = PeerList.FirstOrDefault(x => string.Equals(x[0], addr, StringComparison.OrdinalIgnoreCase));
                if(peer != null)
                {
                    Scanning = false;
                    connection = new Connection { Handle = 0x0040, PeerAddress = addr, LocalIsCentral = true };
                    peerDb = BuildDb();
                    LeConnectionComplete(connection, role: 0);
                }
                return;
            }
            case 0x200E:    // LE Create Connection Cancel
                Complete(opcode, 0);
                return;
            case 0x0406:    // Disconnect
            {
                Status(opcode, 0);
                var h = a.Length >= 2 ? a[0] | a[1] << 8 : 0;
                if(connection != null && connection.Handle == h)
                {
                    Event(0x05, 0x00, Lo(h), Hi(h), 0x16);
                    connection = null;
                }
                return;
            }
            case 0x1405:    // Read RSSI
                Complete(opcode, 0, a.ElementAtOrDefault(0), a.ElementAtOrDefault(1), unchecked((byte)-50));
                return;
            case 0x2013:    // LE Connection Update
                Status(opcode, 0);
                return;
            case 0x2018:    // LE Rand
            {
                var r = new byte[9];
                random.NextBytes(r);
                r[0] = 0;
                Complete(opcode, r);
                return;
            }
            }
            Complete(opcode, 0);
        }

        // ---- ATT over ACL ----

        private void Acl(int handle, byte[] l2cap)
        {
            if(l2cap.Length < 4 || connection == null)
            {
                return;
            }
            var cid = l2cap[2] | l2cap[3] << 8;
            if(cid != 0x0004)
            {
                return;     // L2CAP signalling (connection parameter update requests) and SMP are not answered
            }
            HandleAtt(l2cap.Skip(4).ToArray());
        }

        /// <summary>An ATT PDU from the sketch: the peer's server answers it when the sketch is the central, the
        /// emulated central's client when the sketch is the peripheral.</summary>
        protected void HandleAtt(byte[] pdu)
        {
            if(pdu.Length == 0 || connection == null)
            {
                return;
            }
            if(connection.LocalIsCentral)
            {
                PeerServer(pdu);
            }
            else
            {
                CentralClient(pdu);
            }
        }

        // the emulated central's ATT client: answers of the sketch's GATT server
        private void CentralClient(byte[] pdu)
        {
            switch(pdu[0])
            {
            case 0x02:  // Exchange MTU request from the sketch
                SendAtt(0x03, 23, 0);
                return;
            case 0x09:  // Read By Type response of the declaration walk: [len] ([handle][props][value handle][uuid])...
            {
                if(pdu.Length < 2 || pendingOp == Op.None)
                {
                    return;
                }
                var len = pdu[1];
                var last = 0;
                for(var i = 2; len >= 7 && i + len <= pdu.Length; i += len)
                {
                    last = pdu[i] | pdu[i + 1] << 8;
                    var valueHandle = pdu[i + 3] | pdu[i + 4] << 8;
                    var uuid = pdu.Skip(i + 5).Take(len - 5).ToArray();
                    if(uuid.SequenceEqual(pendingUuid))
                    {
                        Act(valueHandle);
                        return;
                    }
                }
                if(last > 0 && last < 0xFFFF)
                {
                    SendAtt(ReadByTypeRequest(last + 1, 0xFFFF, Uuid16(0x2803)));
                }
                return;
            }
            case 0x0B:  // Read response
                LastRead = Format(pdu.Skip(1).ToArray());
                centralLog.Append($"read {pendingName} = {LastRead}\n");
                return;
            case 0x13:  // Write response
                centralLog.Append("write ok\n");
                return;
            case 0x1B:  // Handle Value Notification
            case 0x1D:  // Handle Value Indication
            {
                var value = pdu.Skip(3).ToArray();
                notifications.Append(Format(value)).Append('\n');
                if(pdu[0] == 0x1D)
                {
                    SendAtt(0x1E);
                }
                return;
            }
            case 0x01:  // Error response
                centralLog.Append(pdu.ElementAtOrDefault(1) == 0x08 && pendingOp != Op.None
                    ? $"not found {pendingName}\n" : $"error {pdu.ElementAtOrDefault(4):X2} for request {pdu.ElementAtOrDefault(1):X2}\n");
                pendingOp = Op.None;
                return;
            default:
                if((pdu[0] & 1) == 0 && pdu[0] != 0x52)     // an unanswered request: not supported
                {
                    SendAtt(0x01, pdu[0], 0, 0, 0x06);
                }
                return;
            }
        }

        private void Act(int valueHandle)
        {
            var op = pendingOp;
            pendingOp = Op.None;
            switch(op)
            {
            case Op.Read:
                SendAtt(0x0A, Lo(valueHandle), Hi(valueHandle));
                break;
            case Op.Write:
                SendAtt(new byte[] { 0x12, Lo(valueHandle), Hi(valueHandle) }.Concat(pendingValue).ToArray());
                break;
            case Op.Subscribe:
            {
                // ArduinoBLE puts the client characteristic configuration right after the value
                var cccd = valueHandle + 1;
                SendAtt(0x12, Lo(cccd), Hi(cccd), 0x01, 0x00);
                centralLog.Append($"subscribed {pendingName}\n");
                break;
            }
            }
        }

        // the peer's ATT server (the sketch is the central)
        private void PeerServer(byte[] pdu)
        {
            var db = peerDb ?? (peerDb = BuildDb());
            int U16(int i) => pdu.Length > i + 1 ? pdu[i] | pdu[i + 1] << 8 : 0;
            switch(pdu[0])
            {
            case 0x02:  // Exchange MTU
                SendAtt(0x03, 23, 0);
                return;
            case 0x10:  // Read By Group Type (primary services)
            {
                int start = U16(1), end = U16(3);
                var found = db.Where(x => x.Type == 0x2800 && x.Handle >= start && x.Handle <= end).ToList();
                if(found.Count == 0)
                {
                    AttError(pdu[0], start, 0x0A);
                    return;
                }
                var size = found[0].Value.Length;
                var r = new List<byte> { 0x11, (byte)(4 + size) };
                foreach(var s in found.TakeWhile(x => x.Value.Length == size).Take(18 / (4 + size) + 1))
                {
                    if(r.Count + 4 + size > 23)
                    {
                        break;
                    }
                    var groupEnd = db.Where(x => x.Handle > s.Handle).TakeWhile(x => x.Type != 0x2800).Select(x => x.Handle).DefaultIfEmpty(s.Handle).Max();
                    r.AddRange(new[] { Lo(s.Handle), Hi(s.Handle), Lo(groupEnd), Hi(groupEnd) });
                    r.AddRange(s.Value);
                }
                SendAtt(r.ToArray());
                return;
            }
            case 0x08:  // Read By Type
            {
                int start = U16(1), end = U16(3);
                var type = pdu.Skip(5).ToArray();
                var found = db.Where(x => x.Handle >= start && x.Handle <= end && x.TypeBytes.SequenceEqual(type)).ToList();
                if(found.Count == 0)
                {
                    AttError(pdu[0], start, 0x0A);
                    return;
                }
                var size = Math.Min(found[0].Value.Length, 19);
                var r = new List<byte> { 0x09, (byte)(2 + size) };
                foreach(var x in found.TakeWhile(x => x.Value.Length == found[0].Value.Length))
                {
                    if(r.Count + 2 + size > 23)
                    {
                        break;
                    }
                    r.Add(Lo(x.Handle));
                    r.Add(Hi(x.Handle));
                    r.AddRange(x.Value.Take(size));
                }
                SendAtt(r.ToArray());
                return;
            }
            case 0x04:  // Find Information
            {
                int start = U16(1), end = U16(3);
                var found = db.Where(x => x.Handle >= start && x.Handle <= end).ToList();
                if(found.Count == 0)
                {
                    AttError(pdu[0], start, 0x0A);
                    return;
                }
                var wide = found[0].TypeBytes.Length == 16;
                var r = new List<byte> { 0x05, (byte)(wide ? 2 : 1) };
                foreach(var x in found.TakeWhile(x => (x.TypeBytes.Length == 16) == wide))
                {
                    if(r.Count + 2 + x.TypeBytes.Length > 23)
                    {
                        break;
                    }
                    r.Add(Lo(x.Handle));
                    r.Add(Hi(x.Handle));
                    r.AddRange(x.TypeBytes);
                }
                SendAtt(r.ToArray());
                return;
            }
            case 0x06:  // Find By Type Value
                AttError(pdu[0], U16(1), 0x0A);
                return;
            case 0x0A:  // Read
            case 0x0C:  // Read Blob
            {
                var a = db.FirstOrDefault(x => x.Handle == U16(1));
                if(a == null)
                {
                    AttError(pdu[0], U16(1), 0x01);
                    return;
                }
                var offset = pdu[0] == 0x0C ? U16(3) : 0;
                SendAtt(new byte[] { (byte)(pdu[0] + 1) }.Concat(a.Value.Skip(offset).Take(22)).ToArray());
                return;
            }
            case 0x12:  // Write Request
            case 0x52:  // Write Command
            {
                var a = db.FirstOrDefault(x => x.Handle == U16(1));
                if(a != null)
                {
                    a.Value = pdu.Skip(3).ToArray();
                    peerWrites.Append($"{a.Name}={Format(a.Value)}\n");
                }
                if(pdu[0] == 0x12)
                {
                    if(a == null)
                    {
                        AttError(pdu[0], U16(1), 0x01);
                    }
                    else
                    {
                        SendAtt(0x13);
                    }
                }
                return;
            }
            default:
                if((pdu[0] & 1) == 0)
                {
                    AttError(pdu[0], 0, 0x06);
                }
                return;
            }
        }

        private void AttError(byte request, int handle, byte code)
        {
            SendAtt(0x01, request, Lo(handle), Hi(handle), code);
        }

        // ---- peer GATT database ----

        protected List<Attribute> BuildDb()
        {
            var db = new List<Attribute>();
            var handle = 1;
            foreach(var group in PeerGatt.Split(';').Where(x => x.Contains('/')).GroupBy(x => x.Split('/')[0].Trim()))
            {
                db.Add(new Attribute { Handle = handle++, Type = 0x2800, TypeBytes = Uuid16(0x2800), Value = ParseUuid(group.Key), Name = group.Key });
                foreach(var entry in group)
                {
                    var rest = entry.Substring(entry.IndexOf('/') + 1);
                    var eq = rest.IndexOf('=');
                    var charUuid = (eq >= 0 ? rest.Substring(0, eq) : rest).Trim();
                    var valueAndProps = eq >= 0 ? rest.Substring(eq + 1) : "";
                    var colon = valueAndProps.LastIndexOf(':');
                    var props = colon >= 0 ? valueAndProps.Substring(colon + 1) : "r";
                    var valueText = colon >= 0 ? valueAndProps.Substring(0, colon) : valueAndProps;
                    byte p = 0;
                    if(props.Contains('r')) { p |= 0x02; }
                    if(props.Contains('w')) { p |= 0x08 | 0x04; }
                    if(props.Contains('n')) { p |= 0x10; }
                    var uuid = ParseUuid(charUuid);
                    var valueHandle = handle + 1;
                    db.Add(new Attribute { Handle = handle++, Type = 0x2803, TypeBytes = Uuid16(0x2803),
                        Value = new[] { p, Lo(valueHandle), Hi(valueHandle) }.Concat(uuid).ToArray(), Name = charUuid });
                    db.Add(new Attribute { Handle = handle++, Type = -1, TypeBytes = uuid, Value = ParseValue(valueText), Name = charUuid });
                    if((p & 0x10) != 0)
                    {
                        db.Add(new Attribute { Handle = handle++, Type = 0x2902, TypeBytes = Uuid16(0x2902), Value = new byte[2], Name = charUuid + ".cccd" });
                    }
                }
            }
            return db;
        }

        protected class Attribute
        {
            public int Handle;
            public int Type;
            public byte[] TypeBytes;
            public byte[] Value;
            public string Name;
        }

        // ---- packets ----

        private void ReportPeer()
        {
            var now = machine.ElapsedVirtualTime.TimeElapsed.TotalMilliseconds;
            var peers = PeerList;
            if(peers.Count == 0 || (lastReport >= 0 && now - lastReport < ReportIntervalMs))
            {
                return;
            }
            lastReport = now;
            var peer = peers[peerIndex++ % peers.Count];
            // ADV_IND with flags and the service, then the scan response (active scanning) with the name: ArduinoBLE
            // lists a device once it has its scan response
            var ad = new List<byte> { 0x02, 0x01, 0x06 };
            var service = peer.ElementAtOrDefault(3);
            if(!string.IsNullOrEmpty(service))
            {
                var u = ParseUuid(service);
                ad.Add((byte)(u.Length + 1));
                ad.Add((byte)(u.Length == 2 ? 0x03 : 0x07));
                ad.AddRange(u);
            }
            var scanResponse = new List<byte>();
            var name = Encoding.UTF8.GetBytes(peer.ElementAtOrDefault(1) ?? "");
            if(name.Length > 0)
            {
                scanResponse.Add((byte)(name.Length + 1));
                scanResponse.Add(0x09);
                scanResponse.AddRange(name);
            }
            var rssi = sbyte.TryParse(peer.ElementAtOrDefault(2), out var r) ? r : (sbyte)-60;
            AdvertisingReport(0x00, peer[0], ad, rssi);
            AdvertisingReport(0x04, peer[0], scanResponse, rssi);
        }

        private void AdvertisingReport(byte type, string address, List<byte> data, sbyte rssi)
        {
            var e = new List<byte> { 0x02, 0x01, type, 0x00 };     // advertising report, 1 report, type, public
            e.AddRange(AddressBytes(address));
            e.Add((byte)data.Count);
            e.AddRange(data);
            e.Add(unchecked((byte)rssi));
            Event(0x3E, e.ToArray());
        }

        private void LeConnectionComplete(Connection c, byte role)
        {
            var e = new List<byte> { 0x01, 0x00, Lo(c.Handle), Hi(c.Handle), role, 0x00 };
            e.AddRange(AddressBytes(c.PeerAddress));
            e.AddRange(new byte[] { 0x18, 0x00, 0x00, 0x00, 0xC8, 0x00, 0x00 });  // 30 ms, latency 0, 2 s, 500 ppm
            Event(0x3E, e.ToArray());
        }

        /// <summary>Send an ATT PDU to the sketch over the connection (HCI ACL data here).</summary>
        protected virtual void SendAtt(params byte[] att)
        {
            if(connection == null)
            {
                return;
            }
            var h = connection.Handle | 0x2000;
            var p = new List<byte> { 0x02, Lo(h), Hi(h), Lo(att.Length + 4), Hi(att.Length + 4), Lo(att.Length), Hi(att.Length), 0x04, 0x00 };
            p.AddRange(att);
            rx.Add(p.ToArray());
        }

        private static byte[] ReadByTypeRequest(int start, int end, byte[] uuid) =>
            new byte[] { 0x08, Lo(start), Hi(start), Lo(end), Hi(end) }.Concat(uuid).ToArray();

        private void Complete(ushort opcode, params byte[] ret)
        {
            Event(0x0E, new byte[] { 0x01, Lo(opcode), Hi(opcode) }.Concat(ret).ToArray());
        }

        private void Status(ushort opcode, byte status)
        {
            Event(0x0F, status, 0x01, Lo(opcode), Hi(opcode));
        }

        private void Event(byte code, params byte[] parameters)
        {
            rx.Add(new byte[] { 0x04, code, (byte)parameters.Length }.Concat(parameters).ToArray());
        }

        // ---- helpers ----

        protected List<string[]> PeerList => Peers.Split(';').Where(x => x.Trim().Length > 0).Select(x => x.Split(',').Select(y => y.Trim()).ToArray()).ToList();

        protected static byte Lo(int v) => (byte)v;

        protected static byte Hi(int v) => (byte)(v >> 8);

        private static byte[] Uuid16(int v) => new[] { Lo(v), Hi(v) };

        // little-endian uuid bytes from "180F" or "19B10000-E8F2-537E-4F6C-D104768A1214"
        protected static byte[] ParseUuid(string s)
        {
            var hex = s.Replace("-", "").Trim();
            var b = Enumerable.Range(0, hex.Length / 2).Select(i => byte.Parse(hex.Substring(2 * i, 2), NumberStyles.HexNumber)).ToArray();
            Array.Reverse(b);
            return b;
        }

        private static string UuidString(byte[] b)
        {
            var r = b.Reverse().Select(x => x.ToString("X2")).ToArray();
            var s = string.Concat(r);
            return s.Length == 32 ? $"{s.Substring(0, 8)}-{s.Substring(8, 4)}-{s.Substring(12, 4)}-{s.Substring(16, 4)}-{s.Substring(20)}" : s;
        }

        private static byte[] ParseValue(string v)
        {
            v = v.Trim();
            if(v.Length >= 2 && v.StartsWith("\"", StringComparison.Ordinal) && v.EndsWith("\"", StringComparison.Ordinal))
            {
                return Encoding.UTF8.GetBytes(v.Substring(1, v.Length - 2));
            }
            if(v.StartsWith("'", StringComparison.Ordinal))
            {
                return Encoding.UTF8.GetBytes(v.Trim('\''));
            }
            v = v.Replace(" ", "");
            if(v.Length % 2 == 0 && v.All(Uri.IsHexDigit))
            {
                return Enumerable.Range(0, v.Length / 2).Select(i => byte.Parse(v.Substring(2 * i, 2), NumberStyles.HexNumber)).ToArray();
            }
            return Encoding.UTF8.GetBytes(v);
        }

        // hex, plus the text when it is printable
        private static string Format(byte[] v)
        {
            var hex = string.Concat(v.Select(x => x.ToString("X2")));
            return v.Length > 0 && v.All(x => x >= 0x20 && x < 0x7F) ? $"{hex} \"{Encoding.ASCII.GetString(v)}\"" : hex;
        }

        protected static byte[] AddressBytes(string s)
        {
            var b = s.Split(':').Select(x => byte.Parse(x, NumberStyles.HexNumber)).ToArray();
            Array.Reverse(b);
            return b;
        }

        protected static string AddressString(byte[] b) => string.Join(":", b.Reverse().Select(x => x.ToString("X2")));

        private static string ParseName(byte[] ad)
        {
            foreach(var (type, data) in AdStructures(ad))
            {
                if(type == 0x09 || type == 0x08)
                {
                    return Encoding.UTF8.GetString(data);
                }
            }
            return null;
        }

        private static IEnumerable<string> ParseUuids(byte[] ad)
        {
            foreach(var (type, data) in AdStructures(ad))
            {
                var size = type == 0x02 || type == 0x03 ? 2 : type == 0x06 || type == 0x07 ? 16 : 0;
                for(var i = 0; size > 0 && i + size <= data.Length; i += size)
                {
                    yield return UuidString(data.Skip(i).Take(size).ToArray());
                }
            }
        }

        private static IEnumerable<(byte, byte[])> AdStructures(byte[] ad)
        {
            for(var i = 0; i < ad.Length && ad[i] > 0 && i + ad[i] < ad.Length + 1;)
            {
                var len = ad[i];
                if(i + 1 + len > ad.Length)
                {
                    yield break;
                }
                yield return (ad[i + 1], ad.Skip(i + 2).Take(len - 1).ToArray());
                i += len + 1;
            }
        }

        protected class Connection
        {
            public int Handle;
            public string PeerAddress;
            public bool LocalIsCentral;
        }

        protected readonly IMachine machine;
        private readonly List<byte[]> rx = new List<byte[]>();
        private readonly StringBuilder notifications = new StringBuilder();
        private readonly StringBuilder peerWrites = new StringBuilder();
        protected readonly StringBuilder centralLog = new StringBuilder();
        private readonly StringBuilder commandLog = new StringBuilder();
        private readonly Random random = new Random(1);
        protected byte[] advData, scanData;
        protected Connection connection;
        protected List<Attribute> peerDb;
        private int peerIndex;
        private double lastReport;
        private Op pendingOp;
        private byte[] pendingUuid, pendingValue;
        private string pendingName;
    }

    /// <summary>Splits a host-to-controller H4 byte stream into packets (commands and ACL data).</summary>
    public class H4Assembler
    {
        public IEnumerable<byte[]> Feed(IEnumerable<byte> data)
        {
            foreach(var b in data)
            {
                buffer.Add(b);
                var need = Needed();
                if(need > 0 && buffer.Count >= need)
                {
                    var p = buffer.ToArray();
                    buffer.Clear();
                    yield return p;
                }
                else if(need < 0)
                {
                    buffer.Clear();     // not a packet type the host sends
                }
            }
        }

        private int Needed()
        {
            switch(buffer[0])
            {
            case 0x01: return buffer.Count >= 4 ? 4 + buffer[3] : 0;
            case 0x02: return buffer.Count >= 5 ? 5 + (buffer[3] | buffer[4] << 8) : 0;
            default: return -1;
            }
        }

        private readonly List<byte> buffer = new List<byte>();
    }
}
