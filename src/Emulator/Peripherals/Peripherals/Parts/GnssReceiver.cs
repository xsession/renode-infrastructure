//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Peripherals.UART;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Common part of the multi-GNSS receiver models (<see cref="ATGM336H"/>, <see cref="UbloxNeoM9N"/>,
    /// <see cref="UbloxZedF9P"/>): a UART receiver (8N1, characters paced at the line rate) that sends one epoch
    /// of NMEA sentences every navigation period for the position, speed and course in its properties. The
    /// position moves along <see cref="Course"/> at <see cref="SpeedKnots"/>; UTC starts at <see cref="StartTime"/>
    /// and follows virtual time; the fix comes <see cref="TimeToFirstFix"/> s after power-up.
    /// The sky is a fixed, made-up constellation per GNSS (satellite numbers, elevations, azimuths and C/N0 do
    /// not move): <see cref="GpsInView"/>/<see cref="GpsUsed"/> and the like set how many are visible and used.
    /// The subclasses give the talker IDs, number formats, sentence order and command protocols (UBX for u-blox,
    /// $PCAS for CASIC). Pass the MCU UART (or a <see cref="PinUART"/>) as <c>uart</c>, or attach the receiver
    /// through a UART hub. GPIO input 0 is the supply when connected (low: off). While the MCU UART runs at another
    /// baud rate (more than 5 % off) the output is not delivered, as a real UART would see garbage.
    /// </summary>
    public abstract class GnssReceiver : IUART, IGPIOReceiver
    {
        protected GnssReceiver(IMachine machine, IUART uart, uint baud)
        {
            this.machine = machine;
            this.uart = uart;
            defaultBaud = baud;
            timer = new LimitTimer(machine.ClockSource, 1000, this, "gnss", limit: 1000, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true, enabled: false);
            timer.LimitReached += Tick;
            if(uart != null)
            {
                uart.CharReceived += WriteChar;
            }
        }

        public uint BaudRate { get; protected set; }
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.None;

        [field: Transient]
        public event Action<byte> CharReceived;

        public double Latitude { get; set; } = 47.4979;
        public double Longitude { get; set; } = 19.0402;
        /// <summary>Height above mean sea level, metres.</summary>
        public double Altitude { get; set; } = 110.0;
        /// <summary>Geoid separation (ellipsoid minus mean sea level), metres.</summary>
        public double GeoidSeparation { get; set; } = 40.5;
        public double SpeedKnots { get; set; }
        public double Course { get; set; }
        public double Hdop { get; set; } = 0.9;
        public double Vdop { get; set; } = 1.3;
        public double Pdop => Math.Round(Math.Sqrt(Hdop * Hdop + Vdop * Vdop), 2);
        public double TimeToFirstFix { get; set; } = 2.0;
        public string StartTime { get; set; } = "2026-11-27T10:30:00";

        public int GpsInView { get; set; } = 10;
        public int GpsUsed { get; set; } = 7;
        public int GlonassInView { get; set; } = 7;
        public int GlonassUsed { get; set; } = 5;
        public int GalileoInView { get; set; } = 8;
        public int GalileoUsed { get; set; } = 6;
        public int BeidouInView { get; set; } = 9;
        public int BeidouUsed { get; set; } = 6;

        public bool Powered { get; private set; } = true;
        public bool HasFix => Powered && sinceOn >= TimeToFirstFix && UsedTotal >= 4;
        public int SentencesSent { get; private set; }
        public int CommandsReceived { get; protected set; }
        /// <summary>UBX frames from the host dropped for a wrong checksum.</summary>
        public int UbxChecksumErrors { get; protected set; }
        /// <summary>The last NMEA sentence sent (without $ and checksum), for checks.</summary>
        public string LastSentence { get; private set; } = "";
        /// <summary>Sentences of the last epoch, newline separated.</summary>
        public string LastEpoch { get; private set; } = "";

        public abstract string Model { get; }

        public virtual void Reset()
        {
            BaudRate = defaultBaud;
            PeriodMs = 1000;
            rx.Clear();
            txQueue.Clear();
            sending = false;
            sinceOn = 0;
            SentencesSent = 0;
            CommandsReceived = 0;
            UbxChecksumErrors = 0;
            Defaults();
            timer.Limit = (ulong)PeriodMs;
            timer.Value = 0;
            timer.Enabled = Powered;
            if(Powered)
            {
                Boot();
            }
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0 || value == Powered)
            {
                return;
            }
            Powered = value;
            this.Log(LogLevel.Info, "Power {0}", value ? "on" : "off");
            sinceOn = 0;
            timer.Value = 0;
            timer.Enabled = value;
            txQueue.Clear();
            if(value)
            {
                BaudRate = defaultBaud;
                Defaults();
                Boot();
            }
        }

        public void WriteChar(byte value)
        {
            if(!Powered)
            {
                return;
            }
            Received(value);
        }

        /// <summary>A byte from the host (UBX or NMEA command input).</summary>
        protected abstract void Received(byte value);

        /// <summary>Configuration defaults (after power-up and factory reset).</summary>
        protected abstract void Defaults();

        /// <summary>Text sent at power-up.</summary>
        protected virtual void Boot()
        {
        }

        /// <summary>One navigation epoch: send the enabled sentences.</summary>
        protected abstract void Epoch();

        protected int PeriodMs
        {
            get => periodMs;
            set
            {
                periodMs = Math.Max(25, value);
                timer.Limit = (ulong)periodMs;
            }
        }

        protected int UsedTotal => (UseGps ? GpsUsed : 0) + (UseGlonass ? GlonassUsed : 0) + (UseGalileo ? GalileoUsed : 0) + (UseBeidou ? BeidouUsed : 0);
        protected bool UseGps = true, UseGlonass = true, UseGalileo = true, UseBeidou = true;

        protected double SinceOn => sinceOn;

        protected DateTime Utc => DateTime.Parse(StartTime, CultureInfo.InvariantCulture, DateTimeStyles.AdjustToUniversal)
            .AddSeconds(machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds);

        /// <summary>UTC of the current epoch (whole multiple of the period).</summary>
        protected DateTime EpochTime { get; private set; }

        private void Tick()
        {
            sinceOn += periodMs / 1000.0;
            var dt = periodMs / 1000.0;
            if(SpeedKnots > 0 && HasFix)
            {
                var meters = SpeedKnots * 0.514444 * dt;
                Latitude += meters * Math.Cos(Course * Math.PI / 180) / 111320.0;
                Longitude += meters * Math.Sin(Course * Math.PI / 180) / (111320.0 * Math.Cos(Latitude * Math.PI / 180));
            }
            var u = Utc;
            EpochTime = new DateTime(u.Ticks - u.Ticks % (TimeSpan.TicksPerMillisecond * 10), DateTimeKind.Utc);
            epoch.Clear();
            Epoch();
            LastEpoch = string.Join("\n", epoch);
        }

        // ---- satellites ----

        public enum GnssSystem { Gps, Glonass, Galileo, Beidou }

        public class Satellite
        {
            public GnssSystem System;
            public int Number;      // NMEA satellite number
            public int Elevation;
            public int Azimuth;
            public int Cno;
            public bool Used;
        }

        protected IEnumerable<Satellite> Sky(GnssSystem s)
        {
            int[] numbers;
            int view, used;
            switch(s)
            {
            case GnssSystem.Gps:
                numbers = new[] { 2, 5, 6, 12, 13, 15, 17, 19, 24, 25, 29, 30 };
                view = GpsInView; used = GpsUsed; break;
            case GnssSystem.Glonass:
                numbers = new[] { 65, 66, 72, 73, 74, 80, 81, 82, 87, 88 };
                view = GlonassInView; used = GlonassUsed; break;
            case GnssSystem.Galileo:
                numbers = new[] { 1, 4, 9, 11, 19, 21, 26, 31, 33, 36 };
                view = GalileoInView; used = GalileoUsed; break;
            default:
                numbers = new[] { 6, 9, 11, 14, 16, 19, 20, 25, 28, 34, 37, 40 };
                view = BeidouInView; used = BeidouUsed; break;
            }
            view = Math.Min(view, numbers.Length);
            var fix = HasFix;
            for(var i = 0; i < view; i++)
            {
                var k = (int)s * 5 + i;
                yield return new Satellite
                {
                    System = s,
                    Number = numbers[i],
                    Elevation = 12 + (k * 23) % 75,
                    Azimuth = (k * 67 + 15) % 360,
                    Cno = 26 + (k * 7) % 22,
                    Used = fix && i < used,
                };
            }
        }

        // ---- NMEA output ----

        protected void Send(string sentence)
        {
            var sum = sentence.Aggregate(0, (a, c) => a ^ c);
            SendBytes(Encoding.ASCII.GetBytes($"${sentence}*{sum:X2}\r\n"));
            SentencesSent++;
            LastSentence = sentence;
            epoch.Add(sentence);
        }

        protected static string Coordinate(double value, int degreeDigits, int decimals)
        {
            value = Math.Abs(value);
            var deg = (int)value;
            var min = Math.Round((value - deg) * 60, decimals);
            if(min >= 60)
            {
                deg++;
                min -= 60;
            }
            return deg.ToString("D" + degreeDigits) + min.ToString("00." + new string('0', decimals), CultureInfo.InvariantCulture);
        }

        protected string Lat(int decimals) => HasFix ? Coordinate(Latitude, 2, decimals) + "," + (Latitude >= 0 ? "N" : "S") : ",";
        protected string Lon(int decimals) => HasFix ? Coordinate(Longitude, 3, decimals) + "," + (Longitude >= 0 ? "E" : "W") : ",";

        protected static string F(double v, int decimals) => v.ToString("F" + decimals, CultureInfo.InvariantCulture);

        /// <summary>GSV sentences for one talker / signal set: numMsg, msgNum, numSV, 4 satellites each.</summary>
        protected void SendGsv(string talker, IList<Satellite> sats, string signalId)
        {
            if(sats.Count == 0)
            {
                Send($"{talker}GSV,1,1,00" + (signalId != null ? "," + signalId : ""));
                return;
            }
            var messages = (sats.Count + 3) / 4;
            for(var m = 0; m < messages; m++)
            {
                var sb = new StringBuilder($"{talker}GSV,{messages},{m + 1},{sats.Count:D2}");
                foreach(var s in sats.Skip(m * 4).Take(4))
                {
                    sb.Append($",{s.Number:D2},{s.Elevation:D2},{s.Azimuth:D3},{(HasFix || s.Cno > 0 ? s.Cno.ToString("D2") : "")}");
                }
                if(signalId != null)
                {
                    sb.Append(",").Append(signalId);
                }
                Send(sb.ToString());
            }
        }

        // ---- transmit ----

        protected void SendBytes(byte[] bytes)
        {
            if(!Powered)
            {
                return;
            }
            foreach(var b in bytes)
            {
                txQueue.Enqueue(b);
            }
            if(!sending)
            {
                sending = true;
                PartTime.After(machine, 10.0 / Math.Max(1u, BaudRate), SendNextChar);
            }
        }

        private void SendNextChar()
        {
            if(txQueue.Count == 0 || !Powered)
            {
                txQueue.Clear();
                sending = false;
                return;
            }
            var b = txQueue.Dequeue();
            // a receiver at another baud rate sees garbage: nothing is delivered
            if(!(uart != null && uart.BaudRate != 0 && Math.Abs((double)uart.BaudRate - BaudRate) > BaudRate * 0.05))
            {
                uart?.WriteChar(b);
                CharReceived?.Invoke(b);
            }
            if(txQueue.Count == 0)
            {
                sending = false;
                return;
            }
            PartTime.After(machine, 10.0 / Math.Max(1u, BaudRate), SendNextChar);
        }

        /// <summary>Change the line rate (takes effect for the next character).</summary>
        protected void SetBaud(uint baud)
        {
            if(baud != 0)
            {
                BaudRate = baud;
                this.Log(LogLevel.Info, "Baud rate {0}", baud);
            }
        }

        /// <summary>Restart: the fix is lost and found again after TimeToFirstFix.</summary>
        protected void Restart()
        {
            sinceOn = 0;
        }

        protected readonly IMachine machine;
        protected readonly IUART uart;
        protected readonly uint defaultBaud;
        protected readonly List<byte> rx = new List<byte>();
        private int periodMs = 1000;
        private double sinceOn;
        private bool sending;
        private readonly List<string> epoch = new List<string>();
        private readonly LimitTimer timer;
        private readonly Queue<byte> txQueue = new Queue<byte>();
    }

    /// <summary>
    /// u-blox generation 9 receivers (<see cref="UbloxNeoM9N"/>, <see cref="UbloxZedF9P"/>): NMEA per the u-blox
    /// M9 SPG 4.04 and F9 HPG 1.32 interface descriptions - main talker "GN" in multi-GNSS, GSV per GNSS (GP, GL,
    /// GA, GB) and signal, one GSA per GNSS with its system ID (1 GPS, 2 GLONASS, 3 Galileo, 4 BeiDou), RMC navStatus
    /// "V", the 4.10 fix flags (GGA quality 0/1/2/4/5; RMC posMode N/A/D/F/R, GLL and VTG N/A/D). Default UART1 output GGA, GLL, GSA, GSV,
    /// RMC, VTG at 1 Hz, 38400 bps. UBX: CFG-PRT / CFG-MSG / CFG-RATE / CFG-CFG (legacy, acknowledged),
    /// CFG-VALSET / CFG-VALGET / CFG-VALDEL for UART1 baud rate, measurement rate, NMEA version, UART1 output
    /// protocols and message rates (other keys are stored and acknowledged; a real receiver rejects unknown ones),
    /// CFG-RST (restart, not acknowledged), MON-VER, NAV-PVT, NAV-POSLLH, NAV-STATUS, NAV-DOP, NAV-VELNED,
    /// NAV-TIMEUTC polls and periodic output (CFG-MSGOUT-UBX_NAV_PVT_UART1 and the like).
    /// </summary>
    public abstract class UbloxGen9 : GnssReceiver
    {
        protected UbloxGen9(IMachine machine, IUART uart, uint baud) : base(machine, uart, baud)
        {
        }

        /// <summary>NMEA version: 41 = 4.10, 42 = 4.11, 40 = 4.0, 23 = 2.3, 21 = 2.1 (CFG-NMEA-PROTVER).</summary>
        public int NmeaVersion { get; set; }

        public string EnabledSentences => string.Join(",", rates.Where(r => r.Value > 0 && nmeaNames.ContainsValue(r.Key)).Select(r => r.Key));

        protected abstract string[] MonVerStrings { get; }   // swVersion, hwVersion, extensions...
        protected abstract int DefaultNmeaVersion { get; }
        /// <summary>Signal sets in the GSV output: (system, NMEA 4.10 signal ID, NMEA 4.11 signal ID).</summary>
        protected abstract (GnssSystem, string, string)[] Signals { get; }
        protected virtual bool HighPrecision => false;

        /// <summary>GGA quality 4 (RTK fixed) / 5 (float) and the matching flags (ZED-F9P), 2 = DGNSS; 0 = autonomous.</summary>
        protected int CarrierSolution;   // 0 none, 1 float, 2 fixed
        protected bool Differential;

        protected override void Defaults()
        {
            NmeaVersion = DefaultNmeaVersion;
            rates = new Dictionary<string, int>
            {
                ["GGA"] = 1, ["GLL"] = 1, ["GSA"] = 1, ["GSV"] = 1, ["RMC"] = 1, ["VTG"] = 1, ["ZDA"] = 0, ["GNS"] = 0,
                ["NAV-PVT"] = 0, ["NAV-POSLLH"] = 0, ["NAV-STATUS"] = 0, ["NAV-HPPOSLLH"] = 0,
            };
            nmeaOut = true;
            ubxOut = true;
            stored.Clear();
            epochCount = 0;
        }

        protected override void Boot()
        {
            // the boot screen (u-blox interface description 1.2), as NMEA TXT notices
            var lines = new List<string> { "u-blox AG - www.u-blox.com", "HW UBX 9 " + MonVerStrings[1], MonVerStrings[0] };
            lines.AddRange(MonVerStrings.Skip(2));
            foreach(var l in lines)
            {
                if(nmeaOut)
                {
                    Send($"{MainTalker}TXT,01,01,02,{l}");
                }
            }
        }

        protected string MainTalker => (UseGps ? 1 : 0) + (UseGlonass ? 1 : 0) + (UseGalileo ? 1 : 0) + (UseBeidou ? 1 : 0) > 1 ? "GN" : "GP";

        private int Quality => !HasFix ? 0 : CarrierSolution == 2 ? 4 : CarrierSolution == 1 ? 5 : Differential ? 2 : 1;
        // NMEA 4.10+ fix flags: RMC / GNS show RTK as R (fixed) / F (float), GLL and VTG as D
        private string PosMode => !HasFix ? "N" : CarrierSolution == 2 ? "R" : CarrierSolution == 1 ? "F" : Differential ? "D" : "A";
        private string PosModeGllVtg => !HasFix ? "N" : Differential || CarrierSolution > 0 ? "D" : "A";

        protected override void Epoch()
        {
            epochCount++;
            if(nmeaOut)
            {
                SendNmeaEpoch();
            }
            if(ubxOut)
            {
                if(Due("NAV-PVT")) { SendUbx(0x01, 0x07, NavPvt()); }
                if(Due("NAV-POSLLH")) { SendUbx(0x01, 0x02, NavPosllh()); }
                if(Due("NAV-STATUS")) { SendUbx(0x01, 0x03, NavStatus()); }
                if(HighPrecision && Due("NAV-HPPOSLLH")) { SendUbx(0x01, 0x14, NavHpposllh()); }
            }
        }

        private bool Due(string name) => rates.TryGetValue(name, out var r) && r > 0 && epochCount % r == 0;

        private void SendNmeaEpoch()
        {
            var t = EpochTime.ToString("HHmmss.ff", CultureInfo.InvariantCulture);
            var d = EpochTime.ToString("ddMMyy", CultureInfo.InvariantCulture);
            var fix = HasFix;
            var lat = Lat(5);
            var lon = Lon(5);
            var spd = fix ? F(SpeedKnots, 3) : "";
            var crs = fix && SpeedKnots > 0 ? F(Course, 2) : "";
            var gn = MainTalker;
            var v41 = NmeaVersion >= 41;
            if(Due("RMC"))
            {
                Send($"{gn}RMC,{t},{(fix ? "A" : "V")},{lat},{lon},{spd},{crs},{d},,,{PosMode}" + (v41 ? ",V" : ""));
            }
            if(Due("VTG"))
            {
                var kmh = fix ? F(SpeedKnots * 1.852, 3) : "";
                Send($"{gn}VTG,{crs},T,,M,{spd},N,{kmh},K,{PosModeGllVtg}");
            }
            if(Due("GGA"))
            {
                // u-blox: numSV 0-12 in GGA (assumed cap, as on the NEO-6/M8 receivers)
                var sats = fix ? Math.Min(12, UsedTotal) : 0;
                var alt = fix ? F(Altitude, 1) : "";
                var sep = fix ? F(GeoidSeparation, 1) : "";
                var hdop = fix ? F(Hdop, 2) : "99.99";
                var diff = Quality >= 2 ? "1.0,0000" : ",";
                Send($"{gn}GGA,{t},{lat},{lon},{Quality},{sats:D2},{hdop},{alt},{(fix ? "M" : "")},{sep},{(fix ? "M" : "")},{diff}");
            }
            if(Due("GSA"))
            {
                foreach(var sys in Systems())
                {
                    var used = Sky(sys).Where(s => s.Used).Take(12).Select(s => s.Number.ToString("D2")).ToList();
                    while(used.Count < 12)
                    {
                        used.Add("");
                    }
                    var nav = fix ? 3 : 1;
                    var dops = fix ? $"{F(Pdop, 2)},{F(Hdop, 2)},{F(Vdop, 2)}" : "99.99,99.99,99.99";
                    Send($"{gn}GSA,A,{nav},{string.Join(",", used)},{dops}" + (v41 ? "," + SystemId(sys) : ""));
                }
            }
            if(Due("GSV"))
            {
                foreach(var (sys, sig410, sig411) in Signals)
                {
                    if(!Enabled(sys))
                    {
                        continue;
                    }
                    var sats = Sky(sys).ToList();
                    SendGsv(GsvTalker(sys), sats, v41 ? (NmeaVersion >= 42 ? sig411 : sig410) : null);
                }
            }
            if(Due("GLL"))
            {
                Send($"{gn}GLL,{lat},{lon},{t},{(fix ? "A" : "V")},{PosModeGllVtg}");
            }
            if(Due("ZDA"))
            {
                Send($"{gn}ZDA,{t},{EpochTime:dd},{EpochTime:MM},{EpochTime:yyyy},00,00");
            }
        }

        private IEnumerable<GnssSystem> Systems()
        {
            foreach(GnssSystem s in Enum.GetValues(typeof(GnssSystem)))
            {
                if(Enabled(s))
                {
                    yield return s;
                }
            }
        }

        private bool Enabled(GnssSystem s) => s == GnssSystem.Gps ? UseGps : s == GnssSystem.Glonass ? UseGlonass : s == GnssSystem.Galileo ? UseGalileo : UseBeidou;

        private static string SystemId(GnssSystem s) => s == GnssSystem.Gps ? "1" : s == GnssSystem.Glonass ? "2" : s == GnssSystem.Galileo ? "3" : "4";

        private static string GsvTalker(GnssSystem s) => s == GnssSystem.Gps ? "GP" : s == GnssSystem.Glonass ? "GL" : s == GnssSystem.Galileo ? "GA" : "GB";

        // ---- UBX ----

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
                    this.Log(LogLevel.Debug, "UBX checksum error");
                    UbxChecksumErrors++;
                    continue;
                }
                CommandsReceived++;
                HandleUbx(frame[2], frame[3], frame.Skip(6).Take(len).ToArray());
            }
        }

        private static readonly Dictionary<uint, string> nmeaKeys = new Dictionary<uint, string>
        {
            // CFG-MSGOUT-NMEA_ID_*_UART1 (interface description, configuration items)
            [0x209100bb] = "GGA", [0x209100ca] = "GLL", [0x209100c0] = "GSA", [0x209100c5] = "GSV",
            [0x209100ac] = "RMC", [0x209100b1] = "VTG", [0x209100d9] = "ZDA", [0x209100b6] = "GNS",
            // CFG-MSGOUT-UBX_NAV_*_UART1
            [0x20910007] = "NAV-PVT", [0x2091002a] = "NAV-POSLLH", [0x2091001b] = "NAV-STATUS", [0x20910034] = "NAV-HPPOSLLH",
        };

        private static readonly Dictionary<int, string> nmeaNames = new Dictionary<int, string>
        {
            [0x00] = "GGA", [0x01] = "GLL", [0x02] = "GSA", [0x03] = "GSV", [0x04] = "RMC", [0x05] = "VTG", [0x08] = "ZDA", [0x0D] = "GNS",
        };

        private void HandleUbx(byte cls, byte id, byte[] p)
        {
            if(cls == 0x06)
            {
                switch(id)
                {
                case 0x00:   // CFG-PRT
                    if(p.Length >= 20 && p[0] == 1)
                    {
                        Ack(cls, id);
                        var outMask = p[14] | p[15] << 8;
                        nmeaOut = (outMask & 2) != 0;
                        ubxOut = (outMask & 1) != 0;
                        SetBaud(BitConverter.ToUInt32(p, 8));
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
                    }
                    Ack(cls, id);
                    return;
                case 0x01:   // CFG-MSG
                    if(p.Length >= 3)
                    {
                        var name = MessageName(p[0], p[1]);
                        var rate = p.Length >= 8 ? p[3] : p[2];   // all ports: UART1 is index 1
                        if(name == null)
                        {
                            Nak(cls, id);
                            return;
                        }
                        rates[name] = rate;
                    }
                    Ack(cls, id);
                    return;
                case 0x08:   // CFG-RATE
                    if(p.Length >= 2)
                    {
                        PeriodMs = p[0] | p[1] << 8;
                    }
                    else
                    {
                        SendUbx(0x06, 0x08, new byte[] { (byte)PeriodMs, (byte)(PeriodMs >> 8), 1, 0, 1, 0 });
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
                case 0x8A:   // CFG-VALSET
                    ValSet(p);
                    return;
                case 0x8B:   // CFG-VALGET
                    ValGet(p);
                    return;
                case 0x8C:   // CFG-VALDEL
                    Ack(cls, id);
                    return;
                default:     // CFG-CFG and the rest
                    Ack(cls, id);
                    return;
                }
            }
            if(cls == 0x0A && id == 0x04 && p.Length == 0)   // MON-VER
            {
                var s = MonVerStrings;
                var r = new byte[40 + 30 * (s.Length - 2)];
                Encoding.ASCII.GetBytes(s[0]).CopyTo(r, 0);
                Encoding.ASCII.GetBytes(s[1]).CopyTo(r, 30);
                for(var i = 2; i < s.Length; i++)
                {
                    Encoding.ASCII.GetBytes(s[i]).CopyTo(r, 40 + 30 * (i - 2));
                }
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
                case 0x04: SendUbx(0x01, 0x04, NavDop()); return;
                case 0x12: SendUbx(0x01, 0x12, NavVelned()); return;
                case 0x21: SendUbx(0x01, 0x21, NavTimeutc()); return;
                case 0x14:
                    if(HighPrecision)
                    {
                        SendUbx(0x01, 0x14, NavHpposllh());
                    }
                    return;
                }
            }
            this.Log(LogLevel.Debug, "Unhandled UBX {0:X2}-{1:X2} ({2} bytes)", cls, id, p.Length);
        }

        private static string MessageName(byte cls, byte id)
        {
            if(cls == 0xF0 && nmeaNames.TryGetValue(id, out var n))
            {
                return n;
            }
            if(cls == 0x01)
            {
                switch(id)
                {
                case 0x07: return "NAV-PVT";
                case 0x02: return "NAV-POSLLH";
                case 0x03: return "NAV-STATUS";
                case 0x14: return "NAV-HPPOSLLH";
                }
            }
            return null;
        }

        private static int KeySize(uint key)
        {
            switch((key >> 28) & 7)
            {
            case 1: case 2: return 1;
            case 3: return 2;
            case 4: return 4;
            case 5: return 8;
            default: return -1;
            }
        }

        private void ValSet(byte[] p)
        {
            if(p.Length < 4)
            {
                Nak(0x06, 0x8A);
                return;
            }
            var changes = new List<(uint, ulong)>();
            for(var i = 4; i + 4 <= p.Length;)
            {
                var key = BitConverter.ToUInt32(p, i);
                var size = KeySize(key);
                if(size < 0 || i + 4 + size > p.Length)
                {
                    Nak(0x06, 0x8A);
                    return;
                }
                ulong v = 0;
                for(var b = size - 1; b >= 0; b--)
                {
                    v = v << 8 | p[i + 4 + b];
                }
                changes.Add((key, v));
                i += 4 + size;
            }
            // the ACK goes out at the old rate, then the new settings apply
            Ack(0x06, 0x8A);
            foreach(var (key, v) in changes)
            {
                Apply(key, v);
            }
        }

        private void Apply(uint key, ulong v)
        {
            stored[key] = v;
            if(nmeaKeys.TryGetValue(key, out var name))
            {
                rates[name] = (int)v;
                return;
            }
            switch(key)
            {
            case 0x40520001: SetBaud((uint)v); break;            // CFG-UART1-BAUDRATE
            case 0x30210001: PeriodMs = (int)v; break;           // CFG-RATE-MEAS
            case 0x20930001: NmeaVersion = (int)v; break;        // CFG-NMEA-PROTVER
            case 0x10740001: ubxOut = v != 0; break;              // CFG-UART1OUTPROT-UBX
            case 0x10740002: nmeaOut = v != 0; break;             // CFG-UART1OUTPROT-NMEA
            case 0x1031001f: UseGps = v != 0; break;              // CFG-SIGNAL-GPS_ENA
            case 0x10310025: UseGlonass = v != 0; break;          // CFG-SIGNAL-GLO_ENA
            case 0x10310021: UseGalileo = v != 0; break;          // CFG-SIGNAL-GAL_ENA
            case 0x10310022: UseBeidou = v != 0; break;           // CFG-SIGNAL-BDS_ENA
            }
        }

        private ulong? Current(uint key)
        {
            if(nmeaKeys.TryGetValue(key, out var name))
            {
                return (ulong)(rates.TryGetValue(name, out var r) ? r : 0);
            }
            switch(key)
            {
            case 0x40520001: return BaudRate;
            case 0x30210001: return (ulong)PeriodMs;
            case 0x30210002: return 1;
            case 0x20930001: return (ulong)NmeaVersion;
            case 0x10740001: return ubxOut ? 1UL : 0;
            case 0x10740002: return nmeaOut ? 1UL : 0;
            case 0x1031001f: return UseGps ? 1UL : 0;
            case 0x10310025: return UseGlonass ? 1UL : 0;
            case 0x10310021: return UseGalileo ? 1UL : 0;
            case 0x10310022: return UseBeidou ? 1UL : 0;
            }
            return stored.TryGetValue(key, out var s) ? s : (ulong?)null;
        }

        private void ValGet(byte[] p)
        {
            if(p.Length < 8)
            {
                Nak(0x06, 0x8B);
                return;
            }
            var r = new List<byte> { 0x01, p[1], (byte)p[2], (byte)p[3] };
            for(var i = 4; i + 4 <= p.Length; i += 4)
            {
                var key = BitConverter.ToUInt32(p, i);
                var v = Current(key);
                var size = KeySize(key);
                if(v == null || size < 0)
                {
                    Nak(0x06, 0x8B);
                    return;
                }
                r.AddRange(BitConverter.GetBytes(key));
                for(var b = 0; b < size; b++)
                {
                    r.Add((byte)(v.Value >> (8 * b)));
                }
            }
            SendUbx(0x06, 0x8B, r.ToArray());
            Ack(0x06, 0x8B);
        }

        // ---- UBX navigation messages ----

        private uint Itow
        {
            get
            {
                // GPS time = UTC + 18 leap seconds (since 2017)
                var gps = EpochTimeOrNow.AddSeconds(18) - new DateTime(1980, 1, 6, 0, 0, 0, DateTimeKind.Utc);
                return (uint)((long)gps.TotalMilliseconds % (7L * 86400000));
            }
        }

        private DateTime EpochTimeOrNow => EpochTime == default(DateTime) ? Utc : EpochTime;

        private uint HAcc => !HasFix ? 999999u : CarrierSolution == 2 ? 14u : CarrierSolution == 1 ? 300u : 1500u;
        private uint VAcc => !HasFix ? 999999u : CarrierSolution == 2 ? 10u : CarrierSolution == 1 ? 400u : 2500u;

        private byte[] NavPvt()
        {
            var p = new byte[92];
            var u = EpochTimeOrNow;
            var fix = HasFix;
            BitConverter.GetBytes(Itow).CopyTo(p, 0);
            BitConverter.GetBytes((ushort)u.Year).CopyTo(p, 4);
            p[6] = (byte)u.Month;
            p[7] = (byte)u.Day;
            p[8] = (byte)u.Hour;
            p[9] = (byte)u.Minute;
            p[10] = (byte)u.Second;
            p[11] = (byte)(fix ? 0x07 : 0x00);
            BitConverter.GetBytes(fix ? 20u : 0xFFFFFFFFu).CopyTo(p, 12);
            BitConverter.GetBytes(u.Millisecond * 1000000).CopyTo(p, 16);
            p[20] = (byte)(fix ? 3 : 0);
            p[21] = (byte)((fix ? 1 : 0) | (fix && (Differential || CarrierSolution > 0) ? 2 : 0) | (fix ? CarrierSolution << 6 : 0));
            p[22] = 0xE0;
            p[23] = (byte)(fix ? UsedTotal : 0);
            BitConverter.GetBytes((int)Math.Round(Longitude * 1e7)).CopyTo(p, 24);
            BitConverter.GetBytes((int)Math.Round(Latitude * 1e7)).CopyTo(p, 28);
            BitConverter.GetBytes((int)Math.Round((Altitude + GeoidSeparation) * 1000)).CopyTo(p, 32);
            BitConverter.GetBytes((int)Math.Round(Altitude * 1000)).CopyTo(p, 36);
            BitConverter.GetBytes(HAcc).CopyTo(p, 40);
            BitConverter.GetBytes(VAcc).CopyTo(p, 44);
            var ms = SpeedKnots * 0.514444;
            BitConverter.GetBytes((int)Math.Round(ms * Math.Cos(Course * Math.PI / 180) * 1000)).CopyTo(p, 48);
            BitConverter.GetBytes((int)Math.Round(ms * Math.Sin(Course * Math.PI / 180) * 1000)).CopyTo(p, 52);
            BitConverter.GetBytes(0).CopyTo(p, 56);
            BitConverter.GetBytes((int)Math.Round(ms * 1000)).CopyTo(p, 60);
            BitConverter.GetBytes((int)Math.Round(Course * 1e5)).CopyTo(p, 64);
            BitConverter.GetBytes(fix ? 200u : 20000u).CopyTo(p, 68);
            BitConverter.GetBytes(fix ? 5000000u : 18000000u).CopyTo(p, 72);
            BitConverter.GetBytes((ushort)Math.Round((fix ? Pdop : 99.99) * 100)).CopyTo(p, 76);
            BitConverter.GetBytes((ushort)(fix ? 0 : 1)).CopyTo(p, 78);
            BitConverter.GetBytes((int)Math.Round(Course * 1e5)).CopyTo(p, 84);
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

        private byte[] NavHpposllh()
        {
            var p = new byte[36];
            var lon = Longitude * 1e7;
            var lat = Latitude * 1e7;
            var h = (Altitude + GeoidSeparation) * 1000;
            var hm = Altitude * 1000;
            p[3] = (byte)(HasFix ? 0 : 1);
            BitConverter.GetBytes(Itow).CopyTo(p, 4);
            BitConverter.GetBytes((int)Math.Truncate(lon)).CopyTo(p, 8);
            BitConverter.GetBytes((int)Math.Truncate(lat)).CopyTo(p, 12);
            BitConverter.GetBytes((int)Math.Truncate(h)).CopyTo(p, 16);
            BitConverter.GetBytes((int)Math.Truncate(hm)).CopyTo(p, 20);
            p[24] = (byte)(sbyte)Math.Round((lon - Math.Truncate(lon)) * 100);
            p[25] = (byte)(sbyte)Math.Round((lat - Math.Truncate(lat)) * 100);
            p[26] = (byte)(sbyte)Math.Round((h - Math.Truncate(h)) * 10);
            p[27] = (byte)(sbyte)Math.Round((hm - Math.Truncate(hm)) * 10);
            BitConverter.GetBytes(HAcc * 10).CopyTo(p, 28);
            BitConverter.GetBytes(VAcc * 10).CopyTo(p, 32);
            return p;
        }

        private byte[] NavStatus()
        {
            var p = new byte[16];
            BitConverter.GetBytes(Itow).CopyTo(p, 0);
            p[4] = (byte)(HasFix ? 3 : 0);
            p[5] = (byte)(HasFix ? 0x0D | (Differential || CarrierSolution > 0 ? 2 : 0) : 0);
            p[7] = (byte)(CarrierSolution << 6);
            BitConverter.GetBytes((uint)(TimeToFirstFix * 1000)).CopyTo(p, 8);
            BitConverter.GetBytes((uint)(SinceOn * 1000)).CopyTo(p, 12);
            return p;
        }

        private byte[] NavDop()
        {
            var p = new byte[18];
            BitConverter.GetBytes(Itow).CopyTo(p, 0);
            var pd = (ushort)Math.Round(Pdop * 100);
            BitConverter.GetBytes((ushort)Math.Round(Math.Sqrt(Pdop * Pdop + 1) * 100)).CopyTo(p, 4);
            BitConverter.GetBytes(pd).CopyTo(p, 6);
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
            var ms = SpeedKnots * 0.514444;
            BitConverter.GetBytes(Itow).CopyTo(p, 0);
            BitConverter.GetBytes((int)Math.Round(ms * Math.Cos(Course * Math.PI / 180) * 100)).CopyTo(p, 4);
            BitConverter.GetBytes((int)Math.Round(ms * Math.Sin(Course * Math.PI / 180) * 100)).CopyTo(p, 8);
            BitConverter.GetBytes((uint)Math.Round(ms * 100)).CopyTo(p, 16);
            BitConverter.GetBytes((uint)Math.Round(ms * 100)).CopyTo(p, 20);
            BitConverter.GetBytes((int)Math.Round(Course * 1e5)).CopyTo(p, 24);
            return p;
        }

        private byte[] NavTimeutc()
        {
            var u = EpochTimeOrNow;
            var p = new byte[20];
            BitConverter.GetBytes(Itow).CopyTo(p, 0);
            BitConverter.GetBytes(20u).CopyTo(p, 4);
            BitConverter.GetBytes((ushort)u.Year).CopyTo(p, 12);
            p[14] = (byte)u.Month;
            p[15] = (byte)u.Day;
            p[16] = (byte)u.Hour;
            p[17] = (byte)u.Minute;
            p[18] = (byte)u.Second;
            p[19] = (byte)(HasFix ? 0x37 : 0);
            return p;
        }

        private void Ack(byte cls, byte id) => SendUbx(0x05, 0x01, new[] { cls, id });
        private void Nak(byte cls, byte id) => SendUbx(0x05, 0x00, new[] { cls, id });

        protected void SendUbx(byte cls, byte id, byte[] payload)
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

        protected static Tuple<byte, byte> Checksum(byte[] f, int start, int count)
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
        private readonly Dictionary<uint, ulong> stored = new Dictionary<uint, ulong>();
        private bool nmeaOut = true, ubxOut = true;
        private long epochCount;
    }
}
