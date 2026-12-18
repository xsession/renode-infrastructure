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
    /// u-blox NEO-7M GNSS module (u-blox 7, ROM CORE 1.00, protocol 14.00), from the u-blox 7 Receiver Description
    /// incl. Protocol Specification V14 (GPS.G7-SW-12001): UART1 9600 8N1, UBX + NMEA in and out (B.10), NMEA GGA, GLL,
    /// GSA, GSV, RMC, VTG at rate 1 (B.12), 1000 ms measurement rate (B.5), NMEA 2.3 (nmeaVersion 0x23; 0x21 = 2.1
    /// without the posMode field in GLL, RMC, VTG; protocol 14 has no NMEA 4.x). The receiver uses either GPS (with
    /// SBAS/QZSS, talker GP) or GLONASS (talker GL), never both (section 3); GPS by default (CFG-GNSS B.8, GLONASS
    /// disabled). UBX-CFG-GNSS switches: GLONASS enabled and GPS disabled selects GLONASS; both or neither enabled is
    /// refused with ACK-NAK. Formats (sections 21-24): time hhmmss.ss, latitude ddmm.mmmmm, GGA numSV 0-12,
    /// satellite numbers GPS 1-32, GLONASS 65-96.
    /// UBX (all CFG messages acknowledged with ACK-ACK, or ACK-NAK when not processed): CFG-PRT (UART1 baud rate and
    /// output protocols; poll), CFG-MSG (NMEA F0 xx and NAV message rates, 3- and 8-byte forms; poll), CFG-RATE (poll and
    /// set), CFG-NMEA (version 0x23/0x21), CFG-GNSS (poll and set), CFG-CFG, CFG-RST (not acknowledged, restart;
    /// navBbrMask FFFF = defaults), MON-VER, NAV-PVT (84-byte protocol 14 layout: no headVeh / magDec), NAV-POSLLH,
    /// NAV-STATUS, NAV-SOL, NAV-DOP, NAV-VELNED, NAV-TIMEUTC (poll and periodic through CFG-MSG).
    /// MON-VER: "1.00 (59842)", "00070000", extensions "PROTVER 14.00" and "GPS;SBAS;GLO;QZSS" (a MAX-7Q capture of the
    /// same ROM). Power-up TXT lines as captured from a u-blox 7 board (GT-U7): "u-blox ag - www.u-blox.com",
    /// "HW  UBX-G70xx   00070000 FF7FFFFFo", "ROM CORE 1.00 (59842) Jun 27 2012 17:43:52", "PROTVER 14.00",
    /// "ANTSUPERV=AC SD PDoS SR", "ANTSTATUS=DONTKNOW", "LLC FFFFFFFF-FFFFFFFF-FFFFFFFF-FFFFFFFF-FFFFFFFD".
    /// Not given by the sources and chosen here: how the receiver answers an unknown UBX message (unknown CFG ids get
    /// ACK-NAK, others nothing), the NAV-PVT accuracy values, no-fix DOPs of 99.99.
    /// </summary>
    public class UbloxNeo7M : GnssReceiver
    {
        public UbloxNeo7M(IMachine machine, IUART uart = null, uint baud = 9600) : base(machine, uart, baud)
        {
            Reset();
        }

        public override string Model => "NEO-7M";

        /// <summary>0x23 = NMEA 2.3 (default), 0x21 = NMEA 2.1.</summary>
        public int NmeaVersion { get; set; }

        /// <summary>True while the receiver uses GLONASS instead of GPS.</summary>
        public bool Glonass
        {
            get => UseGlonass;
            set
            {
                UseGlonass = value;
                UseGps = !value;
            }
        }

        /// <summary>Seconds from a CFG-PRT baud change to the new rate (the transmit buffer drains first; the receiver
        /// description gives no figure).</summary>
        public double BaudSwitchDelay { get; set; } = 0.25;

        public string EnabledSentences => string.Join(",", rates.Where(r => r.Value > 0 && r.Key.Length == 3).Select(r => r.Key));

        protected override void Defaults()
        {
            NmeaVersion = 0x23;
            UseGalileo = false;
            UseBeidou = false;
            Glonass = false;
            PeriodMs = 1000;
            rates = new Dictionary<string, int>
            {
                ["GGA"] = 1, ["GLL"] = 1, ["GSA"] = 1, ["GSV"] = 1, ["RMC"] = 1, ["VTG"] = 1, ["ZDA"] = 0, ["GNS"] = 0,
                ["NAV-PVT"] = 0, ["NAV-POSLLH"] = 0, ["NAV-STATUS"] = 0, ["NAV-SOL"] = 0, ["NAV-DOP"] = 0, ["NAV-VELNED"] = 0, ["NAV-TIMEUTC"] = 0,
            };
            nmeaOut = true;
            ubxOut = true;
            epochCount = 0;
        }

        protected override void Boot()
        {
            foreach(var l in new[]
            {
                "u-blox ag - www.u-blox.com", "HW  UBX-G70xx   00070000 FF7FFFFFo", "ROM CORE 1.00 (59842) Jun 27 2012 17:43:52",
                "PROTVER 14.00", "ANTSUPERV=AC SD PDoS SR", "ANTSTATUS=DONTKNOW", "LLC FFFFFFFF-FFFFFFFF-FFFFFFFF-FFFFFFFF-FFFFFFFD",
            })
            {
                Send("GPTXT,01,01,02," + l);
            }
        }

        private string Talker => UseGlonass ? "GL" : "GP";
        private GnssSystem System => UseGlonass ? GnssSystem.Glonass : GnssSystem.Gps;
        private bool Due(string n) => rates.TryGetValue(n, out var r) && r > 0 && epochCount % r == 0;

        protected override void Epoch()
        {
            epochCount++;
            if(nmeaOut)
            {
                NmeaEpoch();
            }
            if(ubxOut)
            {
                if(Due("NAV-PVT")) { SendUbx(0x01, 0x07, NavPvt()); }
                if(Due("NAV-POSLLH")) { SendUbx(0x01, 0x02, NavPosllh()); }
                if(Due("NAV-STATUS")) { SendUbx(0x01, 0x03, NavStatus()); }
                if(Due("NAV-SOL")) { SendUbx(0x01, 0x06, NavSol()); }
                if(Due("NAV-DOP")) { SendUbx(0x01, 0x04, NavDop()); }
                if(Due("NAV-VELNED")) { SendUbx(0x01, 0x12, NavVelned()); }
                if(Due("NAV-TIMEUTC")) { SendUbx(0x01, 0x21, NavTimeutc()); }
            }
        }

        private void NmeaEpoch()
        {
            var t = EpochTime.ToString("HHmmss.ff", CultureInfo.InvariantCulture);
            var d = EpochTime.ToString("ddMMyy", CultureInfo.InvariantCulture);
            var fix = HasFix;
            var lat = Lat(5);
            var lon = Lon(5);
            var spd = fix ? F(SpeedKnots, 3) : "";
            var crs = fix && SpeedKnots > 0 ? F(Course, 2) : "";
            var mode = NmeaVersion >= 0x23 ? "," + (fix ? "A" : "N") : "";
            var g = Talker;
            if(Due("RMC"))
            {
                Send($"{g}RMC,{t},{(fix ? "A" : "V")},{lat},{lon},{spd},{crs},{d},,{mode}");
            }
            if(Due("VTG"))
            {
                Send($"{g}VTG,{crs},T,,M,{spd},N,{(fix ? F(SpeedKnots * 1.852, 3) : "")},K{mode}");
            }
            if(Due("GGA"))
            {
                var sats = fix ? Math.Min(12, UsedTotal) : 0;
                Send($"{g}GGA,{t},{lat},{lon},{(fix ? 1 : 0)},{sats:D2},{(fix ? F(Hdop, 2) : "99.99")},{(fix ? F(Altitude, 1) : "")},{(fix ? "M" : "")},{(fix ? F(GeoidSeparation, 1) : "")},{(fix ? "M" : "")},,");
            }
            if(Due("GSA"))
            {
                var used = Sky(System).Where(s => s.Used).Take(12).Select(s => s.Number.ToString("D2")).ToList();
                while(used.Count < 12)
                {
                    used.Add("");
                }
                var dops = fix ? $"{F(Pdop, 2)},{F(Hdop, 2)},{F(Vdop, 2)}" : "99.99,99.99,99.99";
                Send($"{g}GSA,A,{(fix ? 3 : 1)},{string.Join(",", used)},{dops}");
            }
            if(Due("GSV"))
            {
                SendGsv(g, Sky(System).ToList(), null);
            }
            if(Due("GLL"))
            {
                Send($"{g}GLL,{lat},{lon},{t},{(fix ? "A" : "V")}{mode}");
            }
            if(Due("ZDA"))
            {
                Send($"{g}ZDA,{t},{EpochTime:dd},{EpochTime:MM},{EpochTime:yyyy},00,00");
            }
        }

        // ---- UBX input ----

        protected override void Received(byte value)
        {
            rx.Add(value);
            while(true)
            {
                var start = rx.FindIndex(b => b == 0xB5);
                if(start < 0)
                {
                    rx.Clear();
                    return;
                }
                if(start > 0)
                {
                    rx.RemoveRange(0, start);
                }
                if(rx.Count < 2)
                {
                    return;
                }
                if(rx[1] != 0x62)
                {
                    rx.RemoveAt(0);
                    continue;
                }
                if(rx.Count < 6)
                {
                    return;
                }
                var len = rx[4] | rx[5] << 8;
                if(len > 1024)
                {
                    rx.RemoveAt(0);
                    continue;
                }
                if(rx.Count < 8 + len)
                {
                    return;
                }
                var frame = rx.Take(8 + len).ToArray();
                rx.RemoveRange(0, 8 + len);
                var ck = Checksum(frame, 2, 4 + len);
                if(ck.Item1 != frame[6 + len] || ck.Item2 != frame[7 + len])
                {
                    UbxChecksumErrors++;
                    continue;
                }
                CommandsReceived++;
                HandleUbx(frame[2], frame[3], frame.Skip(6).Take(len).ToArray());
            }
        }

        private static readonly Dictionary<int, string> nmeaIds = new Dictionary<int, string>
        {
            [0x00] = "GGA", [0x01] = "GLL", [0x02] = "GSA", [0x03] = "GSV", [0x04] = "RMC", [0x05] = "VTG", [0x08] = "ZDA", [0x0D] = "GNS",
        };

        private static readonly Dictionary<int, string> navIds = new Dictionary<int, string>
        {
            [0x07] = "NAV-PVT", [0x02] = "NAV-POSLLH", [0x03] = "NAV-STATUS", [0x06] = "NAV-SOL", [0x04] = "NAV-DOP",
            [0x12] = "NAV-VELNED", [0x21] = "NAV-TIMEUTC",
        };

        private static string MessageName(byte cls, byte id) =>
            cls == 0xF0 && nmeaIds.TryGetValue(id, out var n) ? n : cls == 0x01 && navIds.TryGetValue(id, out var m) ? m : null;

        private void HandleUbx(byte cls, byte id, byte[] p)
        {
            if(cls == 0x06)
            {
                switch(id)
                {
                case 0x00:   // CFG-PRT
                    if(p.Length >= 20)
                    {
                        if(p[0] != 1)
                        {
                            Ack(cls, id);   // other ports: accepted, not modelled
                            return;
                        }
                        var outMask = p[14] | p[15] << 8;
                        Ack(cls, id);       // the ACK leaves at the old rate
                        nmeaOut = (outMask & 2) != 0;
                        ubxOut = (outMask & 1) != 0;
                        var baud = BitConverter.ToUInt32(p, 8);
                        // the new rate applies once the transmit buffer (with the ACK) has gone out at the old one
                        PartTime.After(machine, BaudSwitchDelay, () =>
                        {
                            SetBaud(baud);
                            // a PinUART stands for the receiver's own UART pins: it follows the receiver's rate
                            if(uart is PinUART pins && baud != 0)
                            {
                                pins.Baud = baud;
                            }
                        });
                        return;
                    }
                    if(p.Length <= 1)
                    {
                        var r = new byte[20];
                        r[0] = 1;
                        BitConverter.GetBytes(0x8D0u).CopyTo(r, 4);
                        BitConverter.GetBytes(BaudRate).CopyTo(r, 8);
                        r[12] = 0x07;
                        r[14] = (byte)((ubxOut ? 1 : 0) | (nmeaOut ? 2 : 0));
                        SendUbx(0x06, 0x00, r);
                        Ack(cls, id);
                        return;
                    }
                    Nak(cls, id);
                    return;
                case 0x01:   // CFG-MSG
                {
                    var name = p.Length >= 2 ? MessageName(p[0], p[1]) : null;
                    if(name == null)
                    {
                        Nak(cls, id);
                        return;
                    }
                    if(p.Length == 2)
                    {
                        var r = rates[name];
                        SendUbx(0x06, 0x01, new byte[] { p[0], p[1], 0, (byte)r, 0, 0, 0, 0 });
                    }
                    else
                    {
                        rates[name] = p.Length >= 8 ? p[3] : p[2];   // 8-byte form: rate per port, UART1 is index 1
                    }
                    Ack(cls, id);
                    return;
                }
                case 0x08:   // CFG-RATE
                    if(p.Length >= 6)
                    {
                        PeriodMs = p[0] | p[1] << 8;
                    }
                    else
                    {
                        SendUbx(0x06, 0x08, new byte[] { (byte)PeriodMs, (byte)(PeriodMs >> 8), 1, 0, 1, 0 });
                    }
                    Ack(cls, id);
                    return;
                case 0x17:   // CFG-NMEA
                    if(p.Length >= 4)
                    {
                        if(p[1] != 0x23 && p[1] != 0x21)
                        {
                            Nak(cls, id);
                            return;
                        }
                        NmeaVersion = p[1];
                    }
                    else
                    {
                        SendUbx(0x06, 0x17, new byte[] { 0, (byte)NmeaVersion, 0, 0x02 });
                    }
                    Ack(cls, id);
                    return;
                case 0x3E:   // CFG-GNSS
                    if(p.Length >= 4 && p.Length >= 4 + 8 * p[3])
                    {
                        bool? gps = null, glo = null;
                        for(var i = 0; i < p[3]; i++)
                        {
                            var o = 4 + 8 * i;
                            var on = (p[o + 4] & 1) != 0;
                            if(p[o] == 0) { gps = on; }
                            if(p[o] == 6) { glo = on; }
                        }
                        var useGlo = glo ?? UseGlonass;
                        var useGps = gps ?? UseGps;
                        if(useGlo == useGps)
                        {
                            Nak(cls, id);   // GPS and GLONASS cannot run together (or nothing at all)
                            return;
                        }
                        Ack(cls, id);
                        Glonass = useGlo;
                        Restart();
                        return;
                    }
                    if(p.Length == 0)
                    {
                        var r = new byte[4 + 8 * 4];
                        r[1] = 22; r[2] = 22; r[3] = 4;
                        var blocks = new[] { (0, UseGps, 4, 255), (1, UseGps, 1, 3), (5, UseGps, 0, 3), (6, UseGlonass, 8, 255) };
                        for(var i = 0; i < 4; i++)
                        {
                            var o = 4 + 8 * i;
                            r[o] = (byte)blocks[i].Item1;
                            r[o + 1] = (byte)blocks[i].Item3;
                            r[o + 2] = (byte)blocks[i].Item4;
                            r[o + 4] = (byte)(blocks[i].Item2 ? 1 : 0);
                            r[o + 6] = 1;
                        }
                        SendUbx(0x06, 0x3E, r);
                        Ack(cls, id);
                        return;
                    }
                    Nak(cls, id);
                    return;
                case 0x09:   // CFG-CFG
                    if(p.Length >= 12 && (BitConverter.ToUInt32(p, 0) & 0xFFFF) != 0)
                    {
                        Defaults();   // clear mask: back to the defaults (nothing is saved)
                    }
                    Ack(cls, id);
                    return;
                case 0x04:   // CFG-RST: no acknowledgement
                    if(p.Length >= 3 && (p[0] | p[1] << 8) == 0xFFFF)
                    {
                        Defaults();
                    }
                    Restart();
                    return;
                default:
                    this.Log(LogLevel.Debug, "UBX CFG {0:X2} not supported: NAK", id);
                    Nak(cls, id);
                    return;
                }
            }
            if(cls == 0x0A && id == 0x04 && p.Length == 0)   // MON-VER
            {
                var r = new byte[100];
                Encoding.ASCII.GetBytes("1.00 (59842)").CopyTo(r, 0);
                Encoding.ASCII.GetBytes("00070000").CopyTo(r, 30);
                Encoding.ASCII.GetBytes("PROTVER 14.00").CopyTo(r, 40);
                Encoding.ASCII.GetBytes("GPS;SBAS;GLO;QZSS").CopyTo(r, 70);
                SendUbx(0x0A, 0x04, r);
                return;
            }
            if(cls == 0x01 && p.Length == 0)
            {
                switch(id)
                {
                case 0x07: SendUbx(0x01, 0x07, NavPvt()); return;
                case 0x02: SendUbx(0x01, 0x02, NavPosllh()); return;
                case 0x03: SendUbx(0x01, 0x03, NavStatus()); return;
                case 0x06: SendUbx(0x01, 0x06, NavSol()); return;
                case 0x04: SendUbx(0x01, 0x04, NavDop()); return;
                case 0x12: SendUbx(0x01, 0x12, NavVelned()); return;
                case 0x21: SendUbx(0x01, 0x21, NavTimeutc()); return;
                }
            }
            this.Log(LogLevel.Debug, "Unhandled UBX {0:X2}-{1:X2} ({2} bytes)", cls, id, p.Length);
        }

        // ---- UBX navigation messages (protocol 14) ----

        private DateTime When => EpochTime == default(DateTime) ? Utc : EpochTime;

        private uint Itow
        {
            get
            {
                var gps = When.AddSeconds(18) - new DateTime(1980, 1, 6, 0, 0, 0, DateTimeKind.Utc);   // GPS = UTC + 18 s (since 2017)
                return (uint)((long)gps.TotalMilliseconds % (7L * 86400000));
            }
        }

        private uint HAcc => HasFix ? 2500u : 999999u;
        private uint VAcc => HasFix ? 4000u : 999999u;
        private double Ms => SpeedKnots * 0.514444;

        private byte[] NavPvt()
        {
            var p = new byte[84];
            var u = When;
            var fix = HasFix;
            BitConverter.GetBytes(Itow).CopyTo(p, 0);
            BitConverter.GetBytes((ushort)u.Year).CopyTo(p, 4);
            p[6] = (byte)u.Month;
            p[7] = (byte)u.Day;
            p[8] = (byte)u.Hour;
            p[9] = (byte)u.Minute;
            p[10] = (byte)u.Second;
            p[11] = (byte)(fix ? 0x07 : 0x00);
            BitConverter.GetBytes(fix ? 30u : 0xFFFFFFFFu).CopyTo(p, 12);
            BitConverter.GetBytes(u.Millisecond * 1000000).CopyTo(p, 16);
            p[20] = (byte)(fix ? 3 : 0);
            p[21] = (byte)(fix ? 1 : 0);
            p[23] = (byte)(fix ? UsedTotal : 0);
            BitConverter.GetBytes((int)Math.Round(Longitude * 1e7)).CopyTo(p, 24);
            BitConverter.GetBytes((int)Math.Round(Latitude * 1e7)).CopyTo(p, 28);
            BitConverter.GetBytes((int)Math.Round((Altitude + GeoidSeparation) * 1000)).CopyTo(p, 32);
            BitConverter.GetBytes((int)Math.Round(Altitude * 1000)).CopyTo(p, 36);
            BitConverter.GetBytes(HAcc).CopyTo(p, 40);
            BitConverter.GetBytes(VAcc).CopyTo(p, 44);
            BitConverter.GetBytes((int)Math.Round(Ms * Math.Cos(Course * Math.PI / 180) * 1000)).CopyTo(p, 48);
            BitConverter.GetBytes((int)Math.Round(Ms * Math.Sin(Course * Math.PI / 180) * 1000)).CopyTo(p, 52);
            BitConverter.GetBytes((int)Math.Round(Ms * 1000)).CopyTo(p, 60);
            BitConverter.GetBytes((int)Math.Round(Course * 1e5)).CopyTo(p, 64);
            BitConverter.GetBytes(fix ? 300u : 20000u).CopyTo(p, 68);
            BitConverter.GetBytes(fix ? 5000000u : 18000000u).CopyTo(p, 72);
            BitConverter.GetBytes((ushort)Math.Round((fix ? Pdop : 99.99) * 100)).CopyTo(p, 76);
            return p;
        }

        private byte[] NavPosllh()
        {
            var p = new byte[28];
            BitConverter.GetBytes(Itow).CopyTo(p, 0);
            BitConverter.GetBytes((int)Math.Round(Longitude * 1e7)).CopyTo(p, 4);
            BitConverter.GetBytes((int)Math.Round(Latitude * 1e7)).CopyTo(p, 8);
            BitConverter.GetBytes((int)Math.Round((Altitude + GeoidSeparation) * 1000)).CopyTo(p, 12);
            BitConverter.GetBytes((int)Math.Round(Altitude * 1000)).CopyTo(p, 16);
            BitConverter.GetBytes(HAcc).CopyTo(p, 20);
            BitConverter.GetBytes(VAcc).CopyTo(p, 24);
            return p;
        }

        private byte[] NavStatus()
        {
            var p = new byte[16];
            BitConverter.GetBytes(Itow).CopyTo(p, 0);
            p[4] = (byte)(HasFix ? 3 : 0);
            p[5] = (byte)(HasFix ? 0x0D : 0);
            BitConverter.GetBytes((uint)(TimeToFirstFix * 1000)).CopyTo(p, 8);
            BitConverter.GetBytes((uint)(SinceOn * 1000)).CopyTo(p, 12);
            return p;
        }

        private byte[] NavSol()
        {
            var p = new byte[52];
            BitConverter.GetBytes(Itow).CopyTo(p, 0);
            p[10] = (byte)(HasFix ? 3 : 0);
            p[11] = (byte)(HasFix ? 0x0D : 0);
            BitConverter.GetBytes((ushort)Math.Round((HasFix ? Pdop : 99.99) * 100)).CopyTo(p, 44);
            p[47] = (byte)(HasFix ? UsedTotal : 0);
            return p;
        }

        private byte[] NavDop()
        {
            var p = new byte[18];
            BitConverter.GetBytes(Itow).CopyTo(p, 0);
            BitConverter.GetBytes((ushort)Math.Round(Math.Sqrt(Pdop * Pdop + 1) * 100)).CopyTo(p, 4);
            BitConverter.GetBytes((ushort)Math.Round(Pdop * 100)).CopyTo(p, 6);
            BitConverter.GetBytes((ushort)100).CopyTo(p, 8);
            BitConverter.GetBytes((ushort)Math.Round(Vdop * 100)).CopyTo(p, 10);
            BitConverter.GetBytes((ushort)Math.Round(Hdop * 100)).CopyTo(p, 12);
            BitConverter.GetBytes((ushort)Math.Round(Hdop * 70)).CopyTo(p, 14);
            BitConverter.GetBytes((ushort)Math.Round(Hdop * 70)).CopyTo(p, 16);
            return p;
        }

        private byte[] NavVelned()
        {
            var p = new byte[36];
            BitConverter.GetBytes(Itow).CopyTo(p, 0);
            BitConverter.GetBytes((int)Math.Round(Ms * Math.Cos(Course * Math.PI / 180) * 100)).CopyTo(p, 4);
            BitConverter.GetBytes((int)Math.Round(Ms * Math.Sin(Course * Math.PI / 180) * 100)).CopyTo(p, 8);
            BitConverter.GetBytes((uint)Math.Round(Ms * 100)).CopyTo(p, 16);
            BitConverter.GetBytes((uint)Math.Round(Ms * 100)).CopyTo(p, 20);
            BitConverter.GetBytes((int)Math.Round(Course * 1e5)).CopyTo(p, 24);
            return p;
        }

        private byte[] NavTimeutc()
        {
            var u = When;
            var p = new byte[20];
            BitConverter.GetBytes(Itow).CopyTo(p, 0);
            BitConverter.GetBytes(30u).CopyTo(p, 4);
            BitConverter.GetBytes((ushort)u.Year).CopyTo(p, 12);
            p[14] = (byte)u.Month;
            p[15] = (byte)u.Day;
            p[16] = (byte)u.Hour;
            p[17] = (byte)u.Minute;
            p[18] = (byte)u.Second;
            p[19] = (byte)(HasFix ? 0x07 : 0);
            return p;
        }

        private void Ack(byte cls, byte id) => SendUbx(0x05, 0x01, new[] { cls, id });
        private void Nak(byte cls, byte id) => SendUbx(0x05, 0x00, new[] { cls, id });

        private void SendUbx(byte cls, byte id, byte[] payload)
        {
            var f = new byte[8 + payload.Length];
            f[0] = 0xB5;
            f[1] = 0x62;
            f[2] = cls;
            f[3] = id;
            f[4] = (byte)payload.Length;
            f[5] = (byte)(payload.Length >> 8);
            payload.CopyTo(f, 6);
            var ck = Checksum(f, 2, 4 + payload.Length);
            f[6 + payload.Length] = ck.Item1;
            f[7 + payload.Length] = ck.Item2;
            SendBytes(f);
        }

        private static Tuple<byte, byte> Checksum(byte[] f, int start, int count)
        {
            byte a = 0, b = 0;
            for(var i = start; i < start + count; i++)
            {
                a += f[i];
                b += a;
            }
            return Tuple.Create(a, b);
        }

        private Dictionary<string, int> rates = new Dictionary<string, int>();
        private bool nmeaOut = true, ubxOut = true;
        private long epochCount;
    }
}
