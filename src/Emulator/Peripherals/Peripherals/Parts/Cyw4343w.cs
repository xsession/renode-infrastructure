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
using Antmicro.Renode.Peripherals.SD;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Infineon/Cypress CYW4343W (chip 43430; Murata 1DX on the Arduino GIGA R1 and Portenta H7) as the Wi-Fi Host Driver
    /// (WHD) sees it over SDIO, with an emulated access point and network behind it.
    /// <list type="bullet">
    /// <item>SDIO: CMD0/5/3/7, CMD52/53; CCCR (IOEN, IORDY, IEN, bus width, block sizes, speed, BRCM card cap), function 1
    /// registers (backplane window 0x1000A-C, CHIP_CLOCK_CSR with ALP/HT available, pull-up, wake-up, sleep CSR,
    /// watermark), the backplane through the window: 512 KiB RAM (firmware and NVRAM download, read back), ChipCommon
    /// (chip id 43430), the ARM and SOCRAM core wrappers (IOCTRL/RESETCTRL), the SDIO core (interrupt status
    /// I_HMB_FRAME_IND, host mask, mailboxes). Releasing the ARM core "boots" the firmware: HT clock and function 2
    /// ready.</item>
    /// <item>Function 2 carries SDPCM frames (hardware tag, sequence, channel, credit): control (CDC ioctls and iovars),
    /// events (BDC + Broadcom event messages) and data (BDC + Ethernet). <see cref="HostWake"/> (WL_HOST_WAKE, active
    /// low) tells the host a frame is waiting.</item>
    /// <item>Wi-Fi: <see cref="Networks"/> ("ssid:password:rssi:security;..."; security open or WPA2) answer escan with
    /// ESCAN_RESULT events; WLC_SET_SSID / "join" with the right WSEC_PMK passphrase connects (AUTH, LINK, PSK_SUP keyed,
    /// SET_SSID), a wrong one fails the 4-way handshake, an unknown SSID gives NO_NETWORKS.</item>
    /// <item>Data: Ethernet frames go to an <see cref="EmulatedInternet"/> (DHCP, ARP, DNS through <see cref="Hosts"/>, TCP
    /// HTTP server answering <see cref="HttpBody"/> or echo).</item>
    /// </list>
    /// </summary>
    public class Cyw4343w : ISdioCard, IPeripheral
    {
        public Cyw4343w(IMachine machine)
        {
            this.machine = machine;
            HostWake = new GPIO();
            internet = new EmulatedInternet(frame => QueueData(frame));
            Reset();
        }

        public GPIO HostWake { get; }

        public string Networks { get; set; } = "embeddyn:password:-45:WPA2;guest::-70:open";

        public string Hosts { get => internet.Hosts; set => internet.Hosts = value; }

        public string HttpBody { get => internet.HttpBody; set => internet.HttpBody = value; }

        public string ClientAddress { get => internet.ClientAddress; set => internet.ClientAddress = value; }

        public string TcpLog => internet.TcpLog;

        public string NetLog => internet.Log;

        public string Ssid => connectedSsid ?? "";

        public bool Booted => booted;

        /// <summary>Ioctls and iovars the host sent, one per line.</summary>
        public string Commands => commandLog.ToString();

        public void Reset()
        {
            ram = new byte[RamSize];
            backplane.Clear();
            backplane[ArmWrapper + 0x800] = 1;
            backplane[SocramWrapper + 0x800] = 1;
            ioen = iordy = ien = busIf = speed = 0;
            f1Regs.Clear();
            window = 0;
            booted = false;
            rxQueue.Clear();
            current = null;
            hostSeq = 0xFF;
            devSeq = 0;
            intStatus = 0;
            connectedSsid = null;
            passphrase = "";
            mac = new byte[] { 0x02, 0x00, 0x4A, 0x43, 0x34, 0x33 };
            internet.Reset();
            wakeLow = false;
            HostWake.Set(true);
        }

        // ---- SDIO commands ----

        public uint? Command(int index, uint argument)
        {
            switch(index)
            {
            case 0:
                return 0;
            case 5:     // R4: ready, 2 functions, no memory, 2.7-3.6 V
                return 0x80000000u | (2u << 28) | 0x00FF8000u;
            case 3:     // R6: RCA 1
                return 0x00010000u;
            case 7:
                return 0x00000700u;
            case 52:
            {
                var write = (argument & 0x80000000u) != 0;
                var fn = (int)((argument >> 28) & 7);
                var address = (argument >> 9) & 0x1FFFF;
                var data = (byte)argument;
                byte result;
                if(write)
                {
                    WriteByte(fn, address, data);
                    result = (argument & 0x08000000u) != 0 ? ReadByte(fn, address) : data;
                }
                else
                {
                    result = ReadByte(fn, address);
                }
                return 0x1000u | result;
            }
            case 53:
                return 0x1000u;
            }
            return 0;
        }

        public byte[] ReadData(uint argument, int length)
        {
            var fn = (int)((argument >> 28) & 7);
            var address = (argument >> 9) & 0x1FFFF;
            var increment = (argument & 0x04000000u) != 0;
            var result = new byte[length];
            if(fn == 2)
            {
                ReadFrame(result);
                return result;
            }
            for(var i = 0; i < length; i++)
            {
                result[i] = ReadByte(fn, increment ? address + (uint)i : address);
            }
            return result;
        }

        public void WriteData(uint argument, byte[] data)
        {
            var fn = (int)((argument >> 28) & 7);
            var address = (argument >> 9) & 0x1FFFF;
            var increment = (argument & 0x04000000u) != 0;
            if(fn == 2)
            {
                HostFrame(data);
                return;
            }
            // 4-byte backplane registers are written as one word
            if(fn == 1 && address < 0x10000 && (address & 0x8000) != 0 && data.Length >= 4)
            {
                WriteBackplane32(Backplane(address), BitConverter.ToUInt32(data, 0));
                return;
            }
            for(var i = 0; i < data.Length; i++)
            {
                WriteByte(fn, increment ? address + (uint)i : address, data[i]);
            }
        }

        // ---- register spaces ----

        private byte ReadByte(int fn, uint address)
        {
            if(fn == 0)
            {
                switch(address)
                {
                case 0x02: return ioen;
                case 0x03: return iordy;
                case 0x04: return ien;
                case 0x07: return busIf;
                case 0x08: return 0x07;    // card capability
                case 0x13: return (byte)(speed | 1);
                }
                return cccr.TryGetValue(address, out var v) ? v : (byte)0;
            }
            if(fn == 1)
            {
                if(address >= 0x10000)
                {
                    switch(address)
                    {
                    case 0x1000E:   // CHIP_CLOCK_CSR: ALP always available, HT once the firmware runs
                        return (byte)((f1Regs.TryGetValue(address, out var csr) ? csr & 0x3F : 0) | 0x40 | (booted ? 0x80 : 0));
                    case 0x1001F:   // SLEEP_CSR: KSO keeps the device on
                        var s = f1Regs.TryGetValue(address, out var slp) ? slp : (byte)0;
                        return (byte)((s & 1) != 0 ? 0x03 : 0x00);
                    }
                    return f1Regs.TryGetValue(address, out var r) ? r : (byte)0;
                }
                var bp = Backplane(address);
                var word = ReadBackplane32(bp & ~3u);
                return (byte)(word >> (int)(8 * (bp & 3)));
            }
            return 0;
        }

        private void WriteByte(int fn, uint address, byte value)
        {
            if(fn == 0)
            {
                switch(address)
                {
                case 0x02:
                    ioen = value;
                    iordy = (byte)((value & 0x02) | (booted ? value & 0x04 : 0));
                    return;
                case 0x04: ien = value; return;
                case 0x07: busIf = value; return;
                case 0x13: speed = (byte)(value & 0x02); return;
                case 0x06:      // IO abort
                    current = null;
                    return;
                }
                cccr[address] = value;
                return;
            }
            if(fn == 1)
            {
                if(address >= 0x10000)
                {
                    f1Regs[address] = value;
                    switch(address)
                    {
                    case 0x1000A: window = (window & 0xFFFF0000u) | ((uint)(value & 0x80) << 8); break;
                    case 0x1000B: window = (window & 0xFF00FFFFu) | ((uint)value << 16); break;
                    case 0x1000C: window = (window & 0x00FFFFFFu) | ((uint)value << 24); break;
                    case 0x1000D:   // frame control: terminate the current read
                        if((value & 1) != 0)
                        {
                            current = null;
                        }
                        break;
                    }
                    return;
                }
                var bp = Backplane(address);
                var aligned = bp & ~3u;
                var shift = (int)(8 * (bp & 3));
                var word = ReadBackplane32(aligned);
                word = (word & ~(0xFFu << shift)) | ((uint)value << shift);
                if(bp < RamSize)
                {
                    ram[bp] = value;
                }
                else
                {
                    WriteBackplane32(aligned, word);
                }
            }
        }

        private uint Backplane(uint f1Address) => window + (f1Address & 0x7FFF);

        private uint ReadBackplane32(uint address)
        {
            if(address < RamSize)
            {
                return BitConverter.ToUInt32(ram, (int)address);
            }
            switch(address)
            {
            case ChipCommon:                // chip id 43430, revision 1
                return 0x0001A9A6;
            case SdioCore + 0x20:           // SDIO_INT_STATUS
                return intStatus | (PendingFrame ? 0x40u : 0u);
            case SdioCore + 0x4C:           // SDIO_TO_HOST_MAILBOX_DATA
                return 0;
            case ChipCommon + 0x508:        // SR_CONTROL1: no save/restore
                return 0;
            }
            return backplane.TryGetValue(address, out var v) ? v : 0;
        }

        private void WriteBackplane32(uint address, uint value)
        {
            if(address < RamSize)
            {
                Array.Copy(BitConverter.GetBytes(value), 0, ram, address, Math.Min(4, RamSize - (int)address));
                return;
            }
            switch(address)
            {
            case SdioCore + 0x20:           // write 1 to clear
                intStatus &= ~value;
                if((value & 0x40) != 0 && PendingFrame)
                {
                    needEdge = true;
                }
                UpdateWake();
                return;
            }
            backplane[address] = value;
            if(address == ArmWrapper + 0x800 && (value & 1) == 0 && !booted)
            {
                booted = true;
                iordy |= (byte)(ioen & 0x04);
                this.Log(LogLevel.Info, "firmware released ({0} bytes downloaded)", ram.Count(b => b != 0));
            }
        }

        // ---- function 2: frames ----

        private bool PendingFrame => current != null || rxQueue.Count > 0;

        private void ReadFrame(byte[] buffer)
        {
            if(current == null)
            {
                if(rxQueue.Count == 0)
                {
                    return;     // zeros: no frame
                }
                current = rxQueue.Dequeue();
                currentPos = 0;
            }
            var n = Math.Max(0, Math.Min(buffer.Length, current.Length - currentPos));
            Array.Copy(current, currentPos, buffer, 0, n);
            currentPos += buffer.Length;
            if(currentPos >= current.Length)
            {
                current = null;
                UpdateWake();
            }
        }

        private void HostFrame(byte[] f)
        {
            if(f.Length < 12)
            {
                return;
            }
            var len = f[0] | f[1] << 8;
            if(len < 12 || (len ^ (f[2] | f[3] << 8)) != 0xFFFF)
            {
                return;
            }
            hostSeq = f[4];
            var channel = f[5] & 0x0F;
            var headerLength = f[7];
            var payload = f.Skip(headerLength).Take(len - headerLength).ToArray();
            if(channel == 0)
            {
                Control(payload);
            }
            else if(channel == 2 && payload.Length >= 4)
            {
                var offset = 4 + payload[3] * 4;
                internet.Receive(payload.Skip(offset).ToArray());
            }
        }

        private void Queue(int channel, byte[] payload)
        {
            var len = 12 + payload.Length;
            var f = new byte[len];
            f[0] = (byte)len;
            f[1] = (byte)(len >> 8);
            f[2] = (byte)~len;
            f[3] = (byte)(~len >> 8);
            f[4] = devSeq++;
            f[5] = (byte)channel;
            f[6] = 0;
            f[7] = 12;
            f[8] = 0;
            f[9] = (byte)(hostSeq + 1 + 8);     // credit: the host may send 8 more frames
            Array.Copy(payload, 0, f, 12, payload.Length);
            rxQueue.Enqueue(f);
            UpdateWake();
        }

        private void UpdateWake()
        {
            var pending = PendingFrame;
            if(pending && (!wakeLow || needEdge))
            {
                if(wakeLow)
                {
                    HostWake.Set(true);
                }
                HostWake.Set(false);
                wakeLow = true;
                needEdge = false;
            }
            else if(!pending && wakeLow)
            {
                HostWake.Set(true);
                wakeLow = false;
            }
        }

        private void QueueData(byte[] ethernet)
        {
            var p = new byte[4 + ethernet.Length];
            p[0] = 0x20;    // BDC version 2
            Array.Copy(ethernet, 0, p, 4, ethernet.Length);
            Queue(2, p);
        }

        // ---- control: CDC ioctls ----

        private void Control(byte[] p)
        {
            if(p.Length < 16)
            {
                return;
            }
            var cmd = BitConverter.ToUInt32(p, 0);
            var len = (int)(BitConverter.ToUInt32(p, 4) & 0xFFFF);
            var flags = BitConverter.ToUInt32(p, 8);
            var data = p.Skip(16).Take(len).ToArray();
            var set = (flags & 2) != 0;
            byte[] output;
            try
            {
                output = Ioctl(cmd, set, data, len);
            }
            catch(Exception e)
            {
                this.Log(LogLevel.Warning, "ioctl {0} failed: {1}", cmd, e.Message);
                output = new byte[len];
            }
            var r = new List<byte>();
            r.AddRange(BitConverter.GetBytes(cmd));
            r.AddRange(BitConverter.GetBytes((uint)output.Length));
            r.AddRange(BitConverter.GetBytes(flags & ~1u));
            r.AddRange(BitConverter.GetBytes(0u));
            r.AddRange(output);
            Queue(0, r.ToArray());
            foreach(var e in deferred)
            {
                e();
            }
            deferred.Clear();
        }

        private byte[] Ioctl(uint cmd, bool set, byte[] data, int len)
        {
            var name = "";
            var value = data;
            if(cmd == WlcGetVar || cmd == WlcSetVar)
            {
                var z = Array.IndexOf(data, (byte)0);
                name = Encoding.ASCII.GetString(data, 0, z < 0 ? data.Length : z);
                value = z < 0 ? new byte[0] : data.Skip(z + 1).ToArray();
                if(name.StartsWith("bsscfg:", StringComparison.Ordinal) && value.Length >= 4)
                {
                    name = name.Substring(7);
                    value = value.Skip(4).ToArray();
                }
            }
            commandLog.Append(cmd == WlcGetVar ? $"get {name}" : cmd == WlcSetVar ? $"set {name}" : $"ioctl {cmd}{(set ? " set" : "")}").Append('\n');
            byte[] Out(byte[] v) => v.Concat(new byte[Math.Max(0, len - v.Length)]).Take(Math.Max(len, v.Length)).ToArray();
            switch(cmd)
            {
            case WlcGetVar:
                switch(name)
                {
                case "cur_etheraddr": return Out(mac);
                case "ver": return Out(Encoding.ASCII.GetBytes("wl0: Nov 27 2026 7.45.98.120 (embeddyn) FWID 01-00000000\0"));
                case "clmver": return Out(Encoding.ASCII.GetBytes("API: 12.2 Data: embeddyn.CLM Compiler: 1.29.4\0"));
                case "cap": return Out(Encoding.ASCII.GetBytes("ap sta wme 802.11d 802.11h rm cqa cac dualband ampdu ampdu_tx ampdu_rx amsdurx radio_pwrsave mfp\0"));
                }
                return Out(new byte[4]);
            case WlcSetVar:
                switch(name)
                {
                case "cur_etheraddr":
                    if(value.Length >= 6)
                    {
                        mac = value.Take(6).ToArray();
                    }
                    break;
                case "escan":
                    deferred.Add(() => Scan(value.Length >= 8 ? BitConverter.ToUInt16(value, 6) : (ushort)0));
                    break;
                case "join":
                {
                    var ssid = SsidFrom(value);
                    deferred.Add(() => Join(ssid));
                    break;
                }
                }
                return Out(new byte[0]);
            case 26:    // WLC_SET_SSID
            {
                var ssid = SsidFrom(data);
                deferred.Add(() => Join(ssid));
                return Out(new byte[0]);
            }
            case 268:   // WLC_SET_WSEC_PMK
                if(data.Length >= 4)
                {
                    var keyLen = Math.Min(64, (int)BitConverter.ToUInt16(data, 0));
                    passphrase = Encoding.UTF8.GetString(data, 4, Math.Min(keyLen, data.Length - 4));
                }
                return Out(new byte[0]);
            case 52:    // WLC_DISASSOC
                if(connectedSsid != null)
                {
                    connectedSsid = null;
                    deferred.Add(() => Event(16, 0, 0, 0));
                }
                return Out(new byte[0]);
            case 23:    // WLC_GET_BSSID
                return Out(connectedSsid != null ? Bssid(connectedSsid) : new byte[6]);
            case 127:   // WLC_GET_RSSI
                return Out(BitConverter.GetBytes(connectedSsid != null ? Rssi(Find(connectedSsid)) : 0));
            case 29:    // WLC_GET_CHANNEL
                return Out(BitConverter.GetBytes(6).Concat(BitConverter.GetBytes(6)).Concat(BitConverter.GetBytes(0)).ToArray());
            case 133:   // WLC_GET_WSEC
                return Out(BitConverter.GetBytes(connectedSsid != null && Secure(Find(connectedSsid)) ? 4 : 0));
            case 164:   // WLC_GET_WPA_AUTH
                return Out(BitConverter.GetBytes(connectedSsid != null && Secure(Find(connectedSsid)) ? 0x80 : 0));
            case 136:   // WLC_GET_BSS_INFO
            {
                var net = connectedSsid != null ? Find(connectedSsid) : null;
                var bss = net != null ? BssInfo(net) : new byte[128];
                return Out(BitConverter.GetBytes((uint)bss.Length).Concat(bss).ToArray());
            }
            case 217:   // WLC_GET_VALID_CHANNELS
                return Out(BitConverter.GetBytes(11).Concat(Enumerable.Range(1, 11).SelectMany(c => BitConverter.GetBytes(c))).ToArray());
            case 140:   // WLC_GET_BANDLIST
                return Out(BitConverter.GetBytes(1).Concat(BitConverter.GetBytes(2)).ToArray());
            }
            return Out(new byte[0]);
        }

        private static string SsidFrom(byte[] v)
        {
            if(v.Length < 4)
            {
                return "";
            }
            var n = Math.Min(32, (int)BitConverter.ToUInt32(v, 0));
            return Encoding.UTF8.GetString(v, 4, Math.Min(n, v.Length - 4));
        }

        // ---- Wi-Fi ----

        private List<string[]> NetworkList => Networks.Split(';').Where(x => x.Length > 0).Select(x => x.Split(':')).ToList();

        private string[] Find(string ssid) => NetworkList.FirstOrDefault(n => n[0] == ssid);

        private static bool Secure(string[] n) => n != null && !string.Equals(n.ElementAtOrDefault(3) ?? "open", "open", StringComparison.OrdinalIgnoreCase);

        private static int Rssi(string[] n) => int.TryParse(n?.ElementAtOrDefault(2), out var r) ? r : -50;

        private static byte[] Bssid(string ssid) => new byte[] { 0x02, 0x11, 0x22, 0x33, 0x44, (byte)(ssid.Length * 7) };

        private void Scan(ushort syncId)
        {
            foreach(var n in NetworkList)
            {
                var bss = BssInfo(n);
                var e = new List<byte>();
                e.AddRange(BitConverter.GetBytes((uint)(12 + bss.Length)));
                e.AddRange(BitConverter.GetBytes(109u));
                e.AddRange(BitConverter.GetBytes(syncId));
                e.AddRange(BitConverter.GetBytes((ushort)1));
                e.AddRange(bss);
                Event(69, 8, 0, 0, e.ToArray());
            }
            var done = BitConverter.GetBytes(12u).Concat(BitConverter.GetBytes(109u)).Concat(BitConverter.GetBytes(syncId)).Concat(BitConverter.GetBytes((ushort)0)).ToArray();
            Event(69, 0, 0, 0, done);
        }

        private byte[] BssInfo(string[] n)
        {
            var ssid = Encoding.UTF8.GetBytes(n[0]);
            var ies = new List<byte> { 0x00, (byte)ssid.Length };
            ies.AddRange(ssid);
            ies.AddRange(new byte[] { 0x01, 0x04, 0x82, 0x84, 0x8B, 0x96, 0x03, 0x01, 6 });
            if(Secure(n))
            {
                ies.AddRange(new byte[] { 0x30, 0x14, 0x01, 0x00, 0x00, 0x0F, 0xAC, 0x04, 0x01, 0x00, 0x00, 0x0F, 0xAC, 0x04,
                    0x01, 0x00, 0x00, 0x0F, 0xAC, 0x02, 0x00, 0x00 });
            }
            var b = new byte[128 + ies.Count];
            void U16(int o, int v) { b[o] = (byte)v; b[o + 1] = (byte)(v >> 8); }
            void U32(int o, uint v) { Array.Copy(BitConverter.GetBytes(v), 0, b, o, 4); }
            U32(0, 109);
            U32(4, (uint)b.Length);
            Array.Copy(Bssid(n[0]), 0, b, 8, 6);
            U16(14, 100);
            U16(16, 0x0001 | (Secure(n) ? 0x0010 : 0));
            b[18] = (byte)Math.Min(32, ssid.Length);
            Array.Copy(ssid, 0, b, 19, Math.Min(32, ssid.Length));
            U32(52, 4);
            b[56] = 0x82; b[57] = 0x84; b[58] = 0x8B; b[59] = 0x96;
            U16(72, 0x1000 | 6);        // 2.4 GHz, 20 MHz, channel 6
            b[76] = 1;
            U16(78, Rssi(n));
            b[80] = unchecked((byte)-90);
            b[88] = 6;
            b[96] = 0x04 | 0x01;        // RSSI on channel, from beacon
            U16(116, 128);
            U32(120, (uint)ies.Count);
            U16(124, 40);
            ies.CopyTo(b, 128);
            return b;
        }

        private void Join(string ssid)
        {
            var n = Find(ssid);
            if(n == null)
            {
                Event(0, 3, 0, 0);      // SET_SSID: no networks
                return;
            }
            var password = n.ElementAtOrDefault(1) ?? "";
            Event(3, 0, 0, 0);          // AUTH
            Event(16, 0, 0, 1);         // LINK up
            if(Secure(n))
            {
                if(passphrase != password)
                {
                    Event(46, 4, 0, 0); // PSK_SUP: 4-way handshake failed
                    this.Log(LogLevel.Info, "join {0}: wrong passphrase", ssid);
                    return;
                }
                Event(46, 6, 0, 0);     // PSK_SUP: keyed
            }
            Event(0, 0, 0, 0);          // SET_SSID: success
            connectedSsid = ssid;
            this.Log(LogLevel.Info, "joined {0}", ssid);
        }

        private void Event(uint type, uint status, uint reason, ushort flags, byte[] data = null)
        {
            data = data ?? new byte[0];
            var e = new List<byte> { 0x20, 0, 0, 0 };       // BDC
            e.AddRange(mac);
            e.AddRange(Bssid(connectedSsid ?? "ap"));
            e.Add(0x88);
            e.Add(0x6C);
            var bcmLength = 10 + 48 + data.Length;
            e.AddRange(new byte[] { 0x80, 0x01, (byte)(bcmLength >> 8), (byte)bcmLength, 0x00, 0x00, 0x10, 0x18, 0x00, 0x01 });
            void Be16(int v) { e.Add((byte)(v >> 8)); e.Add((byte)v); }
            void Be32(uint v) { e.Add((byte)(v >> 24)); e.Add((byte)(v >> 16)); e.Add((byte)(v >> 8)); e.Add((byte)v); }
            Be16(2);
            Be16(flags);
            Be32(type);
            Be32(status);
            Be32(reason);
            Be32(0);
            Be32((uint)data.Length);
            e.AddRange(Bssid(connectedSsid ?? "ap"));
            var ifname = new byte[16];
            Encoding.ASCII.GetBytes("wlan0").CopyTo(ifname, 0);
            e.AddRange(ifname);
            e.Add(0);
            e.Add(0);
            e.AddRange(data);
            Queue(1, e.ToArray());
        }

        private const int RamSize = 0x80000;
        private const uint ChipCommon = 0x18000000;
        private const uint SdioCore = 0x18002000;
        private const uint ArmWrapper = 0x18103000;
        private const uint SocramWrapper = 0x18104000;
        private const uint WlcGetVar = 262;
        private const uint WlcSetVar = 263;

        private readonly IMachine machine;
        private readonly EmulatedInternet internet;
        private readonly Dictionary<uint, byte> cccr = new Dictionary<uint, byte>();
        private readonly Dictionary<uint, byte> f1Regs = new Dictionary<uint, byte>();
        private readonly Dictionary<uint, uint> backplane = new Dictionary<uint, uint>();
        private readonly Queue<byte[]> rxQueue = new Queue<byte[]>();
        private readonly List<Action> deferred = new List<Action>();
        private readonly StringBuilder commandLog = new StringBuilder();
        private byte[] ram;
        private byte[] current;
        private int currentPos;
        private byte ioen, iordy, ien, busIf, speed;
        private uint window;
        private bool booted, wakeLow, needEdge;
        private byte hostSeq, devSeq;
        private uint intStatus;
        private string connectedSsid;
        private string passphrase;
        private byte[] mac;
    }
}
