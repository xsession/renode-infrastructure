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
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Quectel L76K GNSS module: a CASIC AT6558R receiver like the <see cref="ATGM336H"/>, so the $PCAS command set,
    /// constellation modes and talkers are the ATGM336H's. From the Quectel L76K&amp;L26K GNSS protocol specification
    /// V1.2: 9600 bps, 1 Hz, GPS + BeiDou by default ($PCAS04 3; QZSS is always on and not modelled), default output
    /// RMC, GGA, GSV, GSA, VTG, GLL, ZDA and the antenna TXT; $PCAS01 baud (0 4800 ... 5 115200), $PCAS02 period,
    /// $PCAS03 rates (the 14-field form; the first eight are nGGA, nGLL, nGSA, nGSV, nRMC, nVTG, nZDA, nANT), $PCAS04
    /// systems, $PCAS10 restart (0 hot, 1 warm, 2 cold, 3 cold + factory defaults; 8/9 output off/on from the CASIC
    /// specification). The sentence formats follow the specification's examples: time hhmmss.sss, latitude
    /// ddmm.mmmmm, RMC/VTG speed and course with 2 decimals, GGA numSV not capped at 12, HDOP / altitude / separation
    /// with 1 decimal, GSA DOPs with 1 decimal and the system ID, GSV signal ID 0, RMC navStatus V, TXT always talker GP
    /// ("$GPTXT,01,01,01,ANTENNA OK|OPEN|SHORT").
    /// Power-up lines as captured from a real L76K (Quectel forum): MA=CASIC, IC=AT6558R-5N-52-1C580901,
    /// SW=URANUS5,V5.3.0.0, TB=2020-03-26,13:25:12, MO=GR. $PCAS06 (CASIC specification: 0 firmware, 1 hardware model,
    /// 2 working mode, 3 customer number) answers with the matching line ("$GPTXT,01,01,02,SW=..." as Meshtastic
    /// expects for 0; CI=00000000 for 3).
    /// Not given by the sources and chosen here: the order of the sentences in an epoch (the $PCAS03 field order), the
    /// fields without a fix (empty, DOPs 25.5 as on the ATGM336H), no answer to the other $PCAS commands ($PCAS11 and
    /// unknown ones are ignored).
    /// </summary>
    public class QuectelL76K : ATGM336H
    {
        public QuectelL76K(IMachine machine, IUART uart = null, uint baud = 9600) : base(machine, uart, baud)
        {
        }

        public override string Model => "L76K";

        public bool OutputOn => outputOn;

        protected override void Defaults()
        {
            base.Defaults();
            outputOn = true;
            epochCount = 0;
        }

        protected override void Boot()
        {
            foreach(var l in BootLines)
            {
                Send("GPTXT,01,01,02," + l);
            }
        }

        private static readonly string[] BootLines = { "MA=CASIC", "IC=AT6558R-5N-52-1C580901", "SW=URANUS5,V5.3.0.0", "TB=2020-03-26,13:25:12", "MO=GR" };

        private int[] CurrentRates()
        {
            var r = new int[8];
            var parts = Rates.Split(',');
            for(var i = 0; i < 8 && i < parts.Length; i++)
            {
                var kv = parts[i].Split('=');
                r[i] = kv.Length == 2 && int.TryParse(kv[1], out var n) ? n : 0;
            }
            return r;
        }

        protected override void Epoch()
        {
            epochCount++;
            if(!outputOn)
            {
                return;
            }
            var rates = CurrentRates();
            bool Due(int i) => rates[i] > 0 && epochCount % rates[i] == 0;
            var fix = HasFix;
            var t = EpochTime.ToString("HHmmss.fff", CultureInfo.InvariantCulture);
            var d = EpochTime.ToString("ddMMyy", CultureInfo.InvariantCulture);
            var lat = Lat(5);
            var lon = Lon(5);
            var multi = (UseGps ? 1 : 0) + (UseBeidou ? 1 : 0) + (UseGlonass ? 1 : 0) > 1;
            var gn = NmeaMode == 9 ? "GP" : multi ? "GN" : UseGps ? "GP" : UseBeidou ? "BD" : "GL";
            var v41 = NmeaMode == 2;
            var mode = fix ? "A" : "N";
            var spd = fix ? F(SpeedKnots, 2) : "";
            var cog = fix ? F(Course, 2) : "";
            if(Due(0))
            {
                Send($"{gn}GGA,{t},{lat},{lon},{(fix ? 1 : 0)},{(fix ? UsedTotal : 0):D2},{(fix ? F(Hdop, 1) : "25.5")},{(fix ? F(Altitude, 1) : "")},{(fix ? "M" : "")},{(fix ? F(GeoidSeparation, 1) : "")},{(fix ? "M" : "")},,");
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
                    var dops = fix ? $"{F(Pdop, 1)},{F(Hdop, 1)},{F(Vdop, 1)}" : "25.5,25.5,25.5";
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
                Send($"{gn}VTG,{cog},T,,M,{spd},N,{(fix ? F(SpeedKnots * 1.852, 2) : "")},K,{mode}");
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

        protected override void Received(byte value)
        {
            if(value == '$')
            {
                line.Clear();
                inLine = true;
            }
            if(inLine)
            {
                if(value == '\r' || value == '\n')
                {
                    inLine = false;
                    Command(line.ToString());
                }
                else if(line.Length < 120)
                {
                    line.Append((char)value);
                }
            }
            base.Received(value);
        }

        private void Command(string s)
        {
            var star = s.IndexOf('*');
            if(!s.StartsWith("$PCAS") || star < 0 || star + 3 > s.Length)
            {
                return;
            }
            var body = s.Substring(1, star - 1);
            if(!int.TryParse(s.Substring(star + 1, 2), NumberStyles.HexNumber, CultureInfo.InvariantCulture, out var given) || given != body.Aggregate(0, (x, c) => x ^ c))
            {
                return;
            }
            var f = body.Split(',');
            var arg = f.Length > 1 && int.TryParse(f[1], out var a) ? a : -1;
            switch(f[0])
            {
            case "PCAS01":
                // a PinUART stands for the module's own UART pins: it follows the new rate
                var bauds = new uint[] { 4800, 9600, 19200, 38400, 57600, 115200 };
                if(arg >= 0 && arg < bauds.Length && uart is PinUART pins)
                {
                    pins.Baud = bauds[arg];
                }
                break;
            case "PCAS06":
                switch(arg)
                {
                case 0: Send("GPTXT,01,01,02," + BootLines[2]); break;
                case 1: Send("GPTXT,01,01,02," + BootLines[1]); break;
                case 2: Send("GPTXT,01,01,02," + BootLines[4]); break;
                case 3: Send("GPTXT,01,01,02,CI=00000000"); break;
                }
                break;
            case "PCAS10":
                if(arg == 8)
                {
                    outputOn = false;
                }
                else if(arg == 9 || arg == 3)
                {
                    outputOn = true;
                }
                break;
            }
        }

        private bool outputOn = true;
        private bool inLine;
        private long epochCount;
        private readonly StringBuilder line = new StringBuilder();
    }
}
