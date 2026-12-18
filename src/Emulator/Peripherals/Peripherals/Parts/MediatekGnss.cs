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
    /// MediaTek MT3333 GNSS modules with the PMTK command set (CDtop <see cref="PA1616D"/>, <see cref="PA1010D"/>):
    /// 9600 bps, 1 Hz, GPS + GLONASS, default output GGA, GSA, GSV, RMC, VTG as $GNGGA, $GPGSA + $GLGSA,
    /// $GPGSV + $GLGSV, $GNRMC, $GNVTG (CD-PA1616D data sheet V.05 and CD-PA1010D V.03, table 2); formats from the data
    /// sheet examples: time hhmmss.sss, latitude ddmm.mmmm, GGA numSV (not capped) / HDOP 2 decimals / altitude and
    /// geoid 1 decimal, RMC and VTG speed and course 2 decimals, RMC mode A. After power-up and restarts
    /// "$PMTK011,MTKGPS*08" and "$PMTK010,001*2E" (GlobalTop PMTK command packet A11, packets 010/011).
    /// Commands ($PMTKnnn,...*CS; PMTK A11 and the MediaTek NMEA manual FTX-HW-13002): every handled command is
    /// acknowledged "$PMTK001,nnn,3" (unknown ones ",1", a bad checksum ",0", an out-of-range value ",2"):
    /// 101/102/103 hot/warm/cold restart, 104 full cold restart (factory settings and baud), 161 standby (output stops;
    /// the next byte received wakes the module, which sends "$PMTK010,002*2D" as the Adafruit_GPS library waits for),
    /// 220 fix interval 100-10000 ms, 251 baud (0 = default, 4800 ... 115200; no acknowledgement, the new rate at once),
    /// 300 fix control, 301/313 DGPS/SBAS, 314 output rates (19 fields: GLL, RMC, VTG, GGA, GSA, GSV, GRS, GST, 8-12
    /// reserved, MALM, MEPH, MDGP, MDBG, ZDA, MCHN; 0-5 = every n fixes; -1 = defaults; GRS/GST/M* are accepted and not
    /// sent), 353 constellations (GPS, GLONASS fields; GPS only gives talker GP), 605 release query ->
    /// "$PMTK705,&lt;Release&gt;,&lt;BuildId&gt;,&lt;module&gt;,1.0", LOCUS 183 status ("$PMTKLOG,serial,type,mode,content,interval,
    /// distance,speed,status,number,percent"), 184 erase, 185 start/stop, 186 snapshot.
    /// Not given by the sources and chosen here: the release string (<see cref="Release"/>, an emulator value: no
    /// PA1616D / PA1010D answer was found), the order of 011/010 at power-up, the fields without a fix (empty, numSV 00,
    /// GSA mode 1 with empty DOPs), the LOCUS record interval and content (records are counted every
    /// <see cref="LocusInterval"/> s while logging with a fix; the 622 dump is not modelled and answered ",1"), GSA DOPs
    /// with 2 decimals, the GSV order GP then GL.
    /// </summary>
    public abstract class MediatekGnss : GnssReceiver
    {
        protected MediatekGnss(IMachine machine, IUART uart, uint baud) : base(machine, uart, baud)
        {
        }

        public string Release { get; set; } = "AXN_EMULATED_3333";
        public string BuildId { get; set; } = "0000";
        public double LocusInterval { get; set; } = 15;

        public bool Standby { get; private set; }
        public bool Logging { get; private set; }
        public int LocusRecords { get; private set; }
        public int FixControlMs { get; private set; }
        public string Rates => string.Join(",", rates);

        protected override void Defaults()
        {
            rates = new int[19];
            rates[1] = rates[2] = rates[3] = rates[4] = rates[5] = 1;   // RMC, VTG, GGA, GSA, GSV
            UseGps = true;
            UseGlonass = true;
            UseGalileo = false;
            UseBeidou = false;
            PeriodMs = 1000;
            FixControlMs = 1000;
            Standby = false;
            epochCount = 0;
        }

        protected override void Boot()
        {
            SendLine("PMTK011,MTKGPS");
            SendLine("PMTK010,001");
        }

        /// <summary>A sentence that is not part of the epoch record (still counted in SentencesSent).</summary>
        protected void SendLine(string s) => Send(s);

        /// <summary>Extra sentences at the end of an epoch (e.g. the antenna status).</summary>
        protected virtual void EpochExtra()
        {
        }

        /// <summary>A $... command the PMTK parser does not know (e.g. $CDCMD); return true when handled.</summary>
        protected virtual bool OtherCommand(string[] f)
        {
            return false;
        }

        private bool Due(int i) => rates[i] > 0 && epochCount % rates[i] == 0;

        protected override void Epoch()
        {
            if(Standby)
            {
                return;
            }
            epochCount++;
            if(Logging && HasFix && (epochCount * PeriodMs / 1000.0) % LocusInterval < PeriodMs / 1000.0)
            {
                LocusRecords++;
            }
            var fix = HasFix;
            var t = EpochTime.ToString("HHmmss.fff", CultureInfo.InvariantCulture);
            var d = EpochTime.ToString("ddMMyy", CultureInfo.InvariantCulture);
            var lat = Lat(4);
            var lon = Lon(4);
            var gn = UseGlonass && UseGps ? "GN" : UseGps ? "GP" : "GL";
            var spd = fix ? F(SpeedKnots, 2) : "";
            var cog = fix ? F(Course, 2) : "";
            var mode = fix ? "A" : "N";
            if(Due(3))
            {
                Send($"{gn}GGA,{t},{lat},{lon},{(fix ? 1 : 0)},{(fix ? UsedTotal : 0):D2},{(fix ? F(Hdop, 2) : "")},{(fix ? F(Altitude, 1) : "")},M,{(fix ? F(GeoidSeparation, 1) : "")},M,,");
            }
            if(Due(4))
            {
                foreach(var sys in Systems())
                {
                    var used = Sky(sys).Where(s => s.Used).Take(12).Select(s => s.Number.ToString("D2")).ToList();
                    while(used.Count < 12)
                    {
                        used.Add("");
                    }
                    var dops = fix ? $"{F(Pdop, 2)},{F(Hdop, 2)},{F(Vdop, 2)}" : ",,";
                    Send($"{Talker(sys)}GSA,A,{(fix ? 3 : 1)},{string.Join(",", used)},{dops}");
                }
            }
            if(Due(5))
            {
                foreach(var sys in Systems())
                {
                    SendGsv(Talker(sys), Sky(sys).ToList(), null);
                }
            }
            if(Due(1))
            {
                Send($"{gn}RMC,{t},{(fix ? "A" : "V")},{lat},{lon},{spd},{cog},{d},,,{mode}");
            }
            if(Due(2))
            {
                Send($"{gn}VTG,{cog},T,,M,{spd},N,{(fix ? F(SpeedKnots * 1.852, 2) : "")},K,{mode}");
            }
            if(Due(0))
            {
                Send($"{gn}GLL,{lat},{lon},{t},{(fix ? "A" : "V")},{mode}");
            }
            if(Due(17))
            {
                Send($"{gn}ZDA,{t},{EpochTime:dd},{EpochTime:MM},{EpochTime:yyyy},,");
            }
            EpochExtra();
        }

        private IEnumerable<GnssSystem> Systems()
        {
            if(UseGps)
            {
                yield return GnssSystem.Gps;
            }
            if(UseGlonass)
            {
                yield return GnssSystem.Glonass;
            }
        }

        private static string Talker(GnssSystem s) => s == GnssSystem.Glonass ? "GL" : "GP";

        // ---- commands ----

        protected override void Received(byte value)
        {
            if(swallowLf)
            {
                // the LF that ends the standby command itself
                swallowLf = false;
                if(value == '\n')
                {
                    return;
                }
            }
            if(Standby)
            {
                // any byte wakes the module up (Adafruit_GPS wakeup() sends one byte and waits for PMTK010,002)
                Standby = false;
                SendLine("PMTK010,002");
            }
            if(value == '$')
            {
                line.Clear();
                inLine = true;
            }
            if(!inLine)
            {
                return;
            }
            if(value == '\r' || value == '\n')
            {
                inLine = false;
                Command(line.ToString());
                return;
            }
            if(line.Length < 120)
            {
                line.Append((char)value);
            }
        }

        private void Ack(string cmd, int flag) => SendLine($"PMTK001,{cmd},{flag}");

        private void Command(string s)
        {
            var star = s.IndexOf('*');
            if(star < 2 || star + 3 > s.Length)
            {
                return;
            }
            var body = s.Substring(1, star - 1);
            var f = body.Split(',');
            var cmd = f[0].StartsWith("PMTK") ? f[0].Substring(4) : null;
            if(!int.TryParse(s.Substring(star + 1, 2), NumberStyles.HexNumber, CultureInfo.InvariantCulture, out var given) || given != body.Aggregate(0, (x, c) => x ^ c))
            {
                if(cmd != null)
                {
                    Ack(cmd, 0);
                }
                return;
            }
            CommandsReceived++;
            if(cmd == null)
            {
                if(!OtherCommand(f))
                {
                    this.Log(LogLevel.Debug, "Unknown sentence {0}", s);
                }
                return;
            }
            int Arg(int i, int def) => i < f.Length && int.TryParse(f[i], out var v) ? v : def;
            switch(cmd)
            {
            case "101":
            case "102":
            case "103":
                Restart();
                Boot();
                return;
            case "104":
                Defaults();
                SetBaud(defaultBaud);
                FollowBaud(defaultBaud);
                Restart();
                Boot();
                return;
            case "161":
                Ack(cmd, 3);
                Standby = true;
                swallowLf = true;
                return;
            case "220":
            {
                var ms = Arg(1, -1);
                if(ms < 100 || ms > 10000)
                {
                    Ack(cmd, 2);
                    return;
                }
                PeriodMs = ms;
                Ack(cmd, 3);
                return;
            }
            case "251":
            {
                var baud = Arg(1, -1);
                var ok = new[] { 0, 4800, 9600, 14400, 19200, 38400, 57600, 115200 };
                if(ok.Contains(baud))
                {
                    var b = baud == 0 ? defaultBaud : (uint)baud;
                    SetBaud(b);
                    FollowBaud(b);
                }
                return;
            }
            case "300":
            {
                var ms = Arg(1, -1);
                if(ms < 100 || ms > 10000)
                {
                    Ack(cmd, 2);
                    return;
                }
                FixControlMs = ms;
                Ack(cmd, 3);
                return;
            }
            case "301":
            case "313":
                Ack(cmd, 3);
                return;
            case "314":
                if(Arg(1, 0) == -1)
                {
                    var d = new int[19];
                    d[1] = d[2] = d[3] = d[4] = d[5] = 1;
                    rates = d;
                    Ack(cmd, 3);
                    return;
                }
                for(var i = 0; i < 19; i++)
                {
                    var v = Arg(i + 1, 0);
                    rates[i] = Math.Max(0, Math.Min(5, v));
                }
                Ack(cmd, 3);
                return;
            case "353":
            {
                var gps = Arg(1, 1) != 0;
                var glo = Arg(2, 0) != 0;
                if(!gps && !glo)
                {
                    Ack(cmd, 2);
                    return;
                }
                UseGps = gps;
                UseGlonass = glo;
                Ack(cmd, 3);
                return;
            }
            case "605":
                SendLine($"PMTK705,{Release},{BuildId},{Model},1.0");
                return;
            case "183":
                SendLine($"PMTKLOG,0,0,b,31,{(int)LocusInterval},0,0,{(Logging ? 0 : 1)},{LocusRecords},0");
                Ack(cmd, 3);
                return;
            case "184":
                LocusRecords = 0;
                Ack(cmd, 3);
                return;
            case "185":
                Logging = Arg(1, 1) == 0;
                Ack(cmd, 3);
                return;
            case "186":
                if(HasFix)
                {
                    LocusRecords++;
                }
                Ack(cmd, 3);
                return;
            default:
                Ack(cmd, 1);
                return;
            }
        }

        /// <summary>A PinUART stands for the module's own UART pins: it follows the module's rate.</summary>
        private void FollowBaud(uint b)
        {
            if(uart is PinUART pins)
            {
                pins.Baud = b;
            }
        }

        protected int[] rates = new int[19];
        private long epochCount;
        private bool inLine, swallowLf;
        private readonly StringBuilder line = new StringBuilder();
    }
}
