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
    /// ZhongKeWei ATGM336H-5N GNSS module (AT6558 CASIC receiver), 9600 bps, 1 Hz by default (ATGM336H-5N user
    /// manual), GPS + BeiDou by default (<see cref="SystemsMode"/> 3, $PCAS04), NMEA 4.1 (the ATGM336H-5N's
    /// default per the CASIC protocol specification V3.6/V4.2).
    /// Per epoch, in the $PCAS03 field order: GGA, GLL, GSA (one per system), GSV (GPGSV, BDGSV, GLGSV), RMC, VTG,
    /// ZDA and the antenna TXT ($GPTXT,01,01,01,ANTENNA OK|OPEN|SHORT); "$GPTXT,01,01,02,MA=CASIC" once at
    /// power-up. Talker "GN" for GGA, GLL, RMC, VTG and ZDA when more than one system is on, else GP / BD / GL.
    /// CASIC formats: time hhmmss.sss, latitude ddmm.mmmm, GGA HDOP / altitude / separation with 2 decimals, RMC
    /// speed and course with 3, VTG course with 2. NMEA 4.1 adds the GSA systemId (1 GPS, 2 GLONASS, 4 BDS) and the
    /// GSV signalId (0 = all signals) and RMC navStatus "V". Satellite numbers: GPS 1-32, GLONASS 65-88, BDS 1-37.
    /// Commands ($PCASxx with checksum): PCAS00 save (no effect), PCAS01 baud rate (0 4800, 1 9600, 2 19200,
    /// 3 38400, 4 57600, 5 115200 - codes 2-4 are illegible in the copy read and are assumed in the usual order),
    /// PCAS02 period in ms, PCAS03 rates (nGGA,nGLL,nGSA,nGSV,nRMC,nVTG,nZDA,nTXT, every n fixes, empty =
    /// unchanged), PCAS04 systems (1 GPS ... 7 GPS+BDS+GLONASS), PCAS05 NMEA mode (2 = 4.1, 5 = 4.0 compatible
    /// without systemId/signalId, GSA talker per system, 9 = GPS-only 2.2), PCAS10 restart (0-2 restart, 3 factory
    /// defaults, 8 output off, 9 output on). The module does not speak UBX: a UBX CFG frame gets a UBX ACK-NAK
    /// (as a user report describes; CASIC's own binary protocol is not modelled).
    /// Not given by the sources read and assumed: GSA talker in NMEA 4.1 multi-system mode ("GN" + systemId; 4.0
    /// mode uses GP/BD), the antenna TXT every epoch, DOPs of 25.5 without a fix, no reply to $PCAS commands.
    /// </summary>
    public class ATGM336H : GnssReceiver
    {
        public ATGM336H(IMachine machine, IUART uart = null, uint baud = 9600) : base(machine, uart, baud)
        {
            Reset();
        }

        public override string Model => "ATGM336H";

        /// <summary>$PCAS04 mode: 1 GPS, 2 BDS, 3 GPS+BDS, 4 GLONASS, 5 GPS+GLONASS, 6 BDS+GLONASS, 7 all three.</summary>
        public int SystemsMode
        {
            get => systemsMode;
            set
            {
                systemsMode = Math.Max(1, Math.Min(7, value));
                UseGps = (systemsMode & 1) != 0;
                UseBeidou = (systemsMode & 2) != 0;
                UseGlonass = (systemsMode & 4) != 0;
                UseGalileo = false;
            }
        }

        /// <summary>$PCAS05 protocol: 2 = NMEA 4.1, 5 = NMEA 4.0 compatible, 9 = GPS-only NMEA 2.2.</summary>
        public int NmeaMode { get; set; } = 2;

        /// <summary>"OK", "OPEN" or "SHORT": the antenna status reported in TXT.</summary>
        public string Antenna { get; set; } = "OK";

        public string Rates => string.Join(",", names.Select((n, i) => $"{n}={rates[i]}"));

        protected override void Defaults()
        {
            SystemsMode = 3;
            NmeaMode = 2;
            rates = new[] { 1, 1, 1, 1, 1, 1, 1, 1 };
            PeriodMs = 1000;
            outputOn = true;
            epochCount = 0;
        }

        protected override void Boot()
        {
            Send("GPTXT,01,01,02,MA=CASIC");
        }

        private bool Due(int i) => outputOn && rates[i] > 0 && epochCount % rates[i] == 0;

        protected override void Epoch()
        {
            epochCount++;
            var fix = HasFix;
            var t = EpochTime.ToString("HHmmss.fff", CultureInfo.InvariantCulture);
            var d = EpochTime.ToString("ddMMyy", CultureInfo.InvariantCulture);
            var lat = Lat(4);
            var lon = Lon(4);
            var multi = (UseGps ? 1 : 0) + (UseBeidou ? 1 : 0) + (UseGlonass ? 1 : 0) > 1;
            var gn = NmeaMode == 9 ? "GP" : multi ? "GN" : UseGps ? "GP" : UseBeidou ? "BD" : "GL";
            var v41 = NmeaMode == 2;
            var mode = fix ? "A" : "N";
            var spd = fix ? F(SpeedKnots, 3) : "";
            var cog = fix ? F(Course, 3) : "";
            if(Due(0))
            {
                var alt = fix ? F(Altitude, 2) : "";
                var sep = fix ? F(GeoidSeparation, 2) : "";
                Send($"{gn}GGA,{t},{lat},{lon},{(fix ? 1 : 0)},{(fix ? UsedTotal : 0):D2},{(fix ? F(Hdop, 2) : "25.50")},{alt},{(fix ? "M" : "")},{sep},{(fix ? "M" : "")},,");
            }
            if(Due(1))
            {
                Send($"{gn}GLL,{lat},{lon},{t},{(fix ? "A" : "V")},{mode}");
            }
            if(Due(2))
            {
                foreach(var sys in Systems())
                {
                    var used = Sky(sys).Where(s => s.Used).Take(12).Select(s => s.Number.ToString("D2")).ToList();
                    while(used.Count < 12)
                    {
                        used.Add("");
                    }
                    var talker = v41 ? gn : Talker(sys);
                    var dops = fix ? $"{F(Pdop, 2)},{F(Hdop, 2)},{F(Vdop, 2)}" : "25.50,25.50,25.50";
                    Send($"{talker}GSA,A,{(fix ? 3 : 1)},{string.Join(",", used)},{dops}" + (v41 ? "," + SystemId(sys) : ""));
                }
            }
            if(Due(3))
            {
                foreach(var sys in Systems())
                {
                    SendGsv(Talker(sys), Sky(sys).ToList(), v41 ? "0" : null);
                }
            }
            if(Due(4))
            {
                Send($"{gn}RMC,{t},{(fix ? "A" : "V")},{lat},{lon},{spd},{cog},{d},,,{mode}" + (v41 ? ",V" : ""));
            }
            if(Due(5))
            {
                var kmh = fix ? F(SpeedKnots * 1.852, 3) : "";
                Send($"{gn}VTG,{(fix ? F(Course, 2) : "")},T,,M,{spd},N,{kmh},K,{mode}");
            }
            if(Due(6))
            {
                Send($"{gn}ZDA,{t},{EpochTime:dd},{EpochTime:MM},{EpochTime:yyyy},00,00");
            }
            if(Due(7))
            {
                Send($"GPTXT,01,01,01,ANTENNA {Antenna}");
            }
        }

        private IEnumerable<GnssSystem> Systems()
        {
            if(UseGps || NmeaMode == 9)
            {
                yield return GnssSystem.Gps;
            }
            if(NmeaMode == 9)
            {
                yield break;
            }
            if(UseBeidou)
            {
                yield return GnssSystem.Beidou;
            }
            if(UseGlonass)
            {
                yield return GnssSystem.Glonass;
            }
        }

        private static string Talker(GnssSystem s) => s == GnssSystem.Gps ? "GP" : s == GnssSystem.Beidou ? "BD" : "GL";
        private static string SystemId(GnssSystem s) => s == GnssSystem.Gps ? "1" : s == GnssSystem.Glonass ? "2" : "4";

        // ---- input: $PCAS commands and (rejected) UBX ----

        protected override void Received(byte value)
        {
            if(value == 0xB5 || ubx.Count > 0)
            {
                ubx.Add(value);
                CheckUbx();
                return;
            }
            if(value == '$')
            {
                line.Clear();
            }
            if(value == '\n' || value == '\r')
            {
                if(line.Length > 0)
                {
                    Command(line.ToString());
                    line.Clear();
                }
                return;
            }
            if(line.Length < 120)
            {
                line.Append((char)value);
            }
        }

        private void CheckUbx()
        {
            if(ubx.Count >= 2 && ubx[1] != 0x62)
            {
                ubx.Clear();
                return;
            }
            if(ubx.Count < 6)
            {
                return;
            }
            var len = ubx[4] | ubx[5] << 8;
            if(len > 512)
            {
                ubx.Clear();
                return;
            }
            if(ubx.Count < 8 + len)
            {
                return;
            }
            var f = ubx.ToArray();
            ubx.Clear();
            byte a = 0, b = 0;
            for(var i = 2; i < 6 + len; i++)
            {
                a += f[i];
                b += a;
            }
            if(a != f[6 + len] || b != f[7 + len] || f[2] != 0x06)
            {
                return;
            }
            var nak = new byte[] { 0xB5, 0x62, 0x05, 0x00, 0x02, 0x00, f[2], f[3], 0, 0 };
            a = b = 0;
            for(var i = 2; i < 8; i++)
            {
                a += nak[i];
                b += a;
            }
            nak[8] = a;
            nak[9] = b;
            SendBytes(nak);
        }

        private void Command(string s)
        {
            if(!s.StartsWith("$") || s.Length < 4)
            {
                return;
            }
            var star = s.IndexOf('*');
            if(star < 0 || star + 3 > s.Length)
            {
                return;
            }
            var body = s.Substring(1, star - 1);
            var sum = body.Aggregate(0, (x, c) => x ^ c);
            if(!int.TryParse(s.Substring(star + 1, 2), NumberStyles.HexNumber, CultureInfo.InvariantCulture, out var given) || given != sum)
            {
                this.Log(LogLevel.Debug, "Bad checksum: {0}", s);
                return;
            }
            var f = body.Split(',');
            int Arg(int i, int def) => i < f.Length && int.TryParse(f[i], out var v) ? v : def;
            CommandsReceived++;
            switch(f[0])
            {
            case "PCAS00":
                break;
            case "PCAS01":
            {
                var bauds = new uint[] { 4800, 9600, 19200, 38400, 57600, 115200 };
                var i = Arg(1, -1);
                if(i >= 0 && i < bauds.Length)
                {
                    SetBaud(bauds[i]);
                }
                break;
            }
            case "PCAS02":
                PeriodMs = Arg(1, PeriodMs);
                break;
            case "PCAS03":
                for(var i = 0; i < 8; i++)
                {
                    if(i + 1 < f.Length && f[i + 1].Length > 0 && int.TryParse(f[i + 1], out var n))
                    {
                        rates[i] = Math.Max(0, Math.Min(9, n));
                    }
                }
                break;
            case "PCAS04":
                SystemsMode = Arg(1, SystemsMode);
                break;
            case "PCAS05":
                NmeaMode = Arg(1, NmeaMode);
                break;
            case "PCAS10":
                switch(Arg(1, 0))
                {
                case 3:
                    Defaults();
                    BaudRate = defaultBaud;
                    Restart();
                    break;
                case 8:
                    outputOn = false;
                    break;
                case 9:
                    outputOn = true;
                    break;
                default:
                    Restart();
                    break;
                }
                break;
            default:
                this.Log(LogLevel.Debug, "Unknown command {0}", s);
                break;
            }
        }

        private static readonly string[] names = { "GGA", "GLL", "GSA", "GSV", "RMC", "VTG", "ZDA", "TXT" };
        private int[] rates = new int[8];
        private int systemsMode = 3;
        private bool outputOn = true;
        private long epochCount;
        private readonly StringBuilder line = new StringBuilder();
        private readonly List<byte> ubx = new List<byte>();
    }
}
