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
    /// u-blox NEO-6M GPS receiver on a UART (9600 8N1 by default). Once a second (CFG-RATE) it sends the NMEA
    /// sentences GPRMC, GPVTG, GPGGA, GPGSA, GPGSV and GPGLL for the position, speed and course set in its
    /// properties, the fix appearing <see cref="TimeToFirstFix"/> seconds after power-up. The position moves along
    /// <see cref="Course"/> at <see cref="SpeedKnots"/>; UTC starts at <see cref="StartTime"/> and follows the
    /// virtual time. UBX: CFG messages are acknowledged (ACK-ACK; CFG-PRT changes the baud rate, CFG-MSG turns
    /// NMEA sentences on or off, CFG-RATE sets the period), MON-VER, NAV-POSLLH, NAV-STATUS, NAV-SOL, NAV-VELNED
    /// and NAV-TIMEUTC polls are answered. Attach it with a UART hub or pass the MCU UART as <c>uart</c>; GPIO input
    /// 0 is its supply (low: off, no output) when connected. While the MCU UART runs at another baud rate the
    /// GPS output is not delivered.
    /// </summary>
    public class UbloxNeo6 : IUART, IGPIOReceiver
    {
        public UbloxNeo6(IMachine machine, IUART uart = null, uint baud = 9600)
        {
            this.machine = machine;
            this.uart = uart;
            defaultBaud = baud;
            timer = new LimitTimer(machine.ClockSource, 1000, this, "gps", limit: 1000, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true, enabled: false);
            timer.LimitReached += Tick;
            txTimer = new LimitTimer(machine.ClockSource, 960, this, "gps-tx", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true, enabled: false);
            txTimer.LimitReached += SendNextChar;
            if(uart != null)
            {
                uart.CharReceived += WriteChar;
            }
            Reset();
        }

        public uint BaudRate { get; private set; }
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.None;

        [field: Transient]
        public event Action<byte> CharReceived;

        public double Latitude { get; set; } = 47.4979;
        public double Longitude { get; set; } = 19.0402;
        public double Altitude { get; set; } = 110.0;
        public double SpeedKnots { get; set; }
        public double Course { get; set; }
        public int Satellites { get; set; } = 8;
        public double Hdop { get; set; } = 0.9;
        public double TimeToFirstFix { get; set; } = 2.0;
        public string StartTime { get; set; } = "2026-11-27T10:30:00";
        public bool Powered { get; private set; } = true;
        public bool HasFix => Powered && sinceOn >= TimeToFirstFix && Satellites >= 3;
        public int SentencesSent { get; private set; }
        public int UbxCommands { get; private set; }

        /// <summary>NMEA sentences currently sent (CFG-MSG turns them on and off).</summary>
        public string EnabledSentences => string.Join(",", enabled.OrderBy(x => x));

        public void Reset()
        {
            BaudRate = defaultBaud;
            periodMs = 1000;
            enabled = new HashSet<string> { "RMC", "VTG", "GGA", "GSA", "GSV", "GLL" };
            rx.Clear();
            txQueue.Clear();
            txTimer.Enabled = false;
            sinceOn = 0;
            SentencesSent = 0;
            UbxCommands = 0;
            timer.Limit = (ulong)periodMs;
            timer.Enabled = Powered;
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
            if(value)
            {
                BaudRate = defaultBaud;
            }
        }

        public void WriteChar(byte value)
        {
            if(!Powered)
            {
                return;
            }
            rx.Add(value);
            ParseUbx();
            if(rx.Count > 512)
            {
                rx.RemoveRange(0, rx.Count - 256);
            }
        }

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
            var now = Utc;
            var t = now.ToString("HHmmss.ff", CultureInfo.InvariantCulture);
            var d = now.ToString("ddMMyy", CultureInfo.InvariantCulture);
            var fix = HasFix;
            var lat = fix ? NmeaCoordinate(Latitude, 2) + "," + (Latitude >= 0 ? "N" : "S") : ",";
            var lon = fix ? NmeaCoordinate(Longitude, 3) + "," + (Longitude >= 0 ? "E" : "W") : ",";
            var spd = fix ? SpeedKnots.ToString("F3", CultureInfo.InvariantCulture) : "";
            var crs = fix && SpeedKnots > 0 ? Course.ToString("F2", CultureInfo.InvariantCulture) : "";
            var sats = fix ? Satellites : Math.Min(Satellites, 2);
            if(enabled.Contains("RMC"))
            {
                Send($"GPRMC,{t},{(fix ? "A" : "V")},{lat},{lon},{spd},{crs},{d},,,{(fix ? "A" : "N")}");
            }
            if(enabled.Contains("VTG"))
            {
                var kmh = fix ? (SpeedKnots * 1.852).ToString("F3", CultureInfo.InvariantCulture) : "";
                Send($"GPVTG,{crs},T,,M,{spd},N,{kmh},K,{(fix ? "A" : "N")}");
            }
            if(enabled.Contains("GGA"))
            {
                var alt = fix ? Altitude.ToString("F1", CultureInfo.InvariantCulture) : "";
                var hdop = fix ? Hdop.ToString("F2", CultureInfo.InvariantCulture) : "99.99";
                Send($"GPGGA,{t},{lat},{lon},{(fix ? 1 : 0)},{sats:D2},{hdop},{alt},M,{(fix ? "40.5" : "")},M,,");
            }
            if(enabled.Contains("GSA"))
            {
                var ids = string.Join(",", Enumerable.Range(0, 12).Select(i => fix && i < sats ? (i * 3 + 2).ToString("D2") : ""));
                Send($"GPGSA,A,{(fix ? 3 : 1)},{ids},{(fix ? "1.80" : "99.99")},{(fix ? Hdop.ToString("F2", CultureInfo.InvariantCulture) : "99.99")},{(fix ? "1.50" : "99.99")}");
            }
            if(enabled.Contains("GSV"))
            {
                var visible = Math.Max(sats, 4);
                var messages = (visible + 3) / 4;
                for(var m = 0; m < messages; m++)
                {
                    var sb = new StringBuilder($"GPGSV,{messages},{m + 1},{visible:D2}");
                    for(var i = m * 4; i < Math.Min(visible, m * 4 + 4); i++)
                    {
                        sb.Append($",{i * 3 + 2:D2},{20 + (i * 7) % 60:D2},{(i * 47) % 360:D3},{(fix && i < sats ? 30 + i % 15 : 0):D2}");
                    }
                    Send(sb.ToString());
                }
            }
            if(enabled.Contains("GLL"))
            {
                Send($"GPGLL,{lat},{lon},{t},{(fix ? "A" : "V")},{(fix ? "A" : "N")}");
            }
        }

        private DateTime Utc => DateTime.Parse(StartTime, CultureInfo.InvariantCulture, DateTimeStyles.AdjustToUniversal)
            .AddSeconds(machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds);

        private static string NmeaCoordinate(double value, int degreeDigits)
        {
            value = Math.Abs(value);
            var deg = (int)value;
            var min = (value - deg) * 60;
            return deg.ToString("D" + degreeDigits) + min.ToString("00.00000", CultureInfo.InvariantCulture);
        }

        private void Send(string sentence)
        {
            var sum = sentence.Aggregate(0, (a, c) => a ^ c);
            SendBytes(Encoding.ASCII.GetBytes($"${sentence}*{sum:X2}\r\n"));
            SentencesSent++;
        }

        private void SendBytes(byte[] bytes)
        {
            if(!Powered)
            {
                return;
            }
            // characters leave at the line rate (10 bits each), so the receiver's FIFO is not flooded
            foreach(var b in bytes)
            {
                txQueue.Enqueue(b);
            }
            if(!txTimer.Enabled)
            {
                txTimer.Frequency = Math.Max(1UL, BaudRate / 10);
                txTimer.Value = 0;
                txTimer.Enabled = true;
            }
        }

        private void SendNextChar()
        {
            if(txQueue.Count == 0)
            {
                txTimer.Enabled = false;
                return;
            }
            var b = txQueue.Dequeue();
            if(!Powered)
            {
                txQueue.Clear();
                txTimer.Enabled = false;
                return;
            }
            // a receiver at another baud rate sees garbage: nothing is delivered
            if(uart != null && uart.BaudRate != 0 && Math.Abs((double)uart.BaudRate - BaudRate) > BaudRate * 0.05)
            {
                return;
            }
            uart?.WriteChar(b);
            CharReceived?.Invoke(b);
        }

        private void ParseUbx()
        {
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
                    continue;
                }
                HandleUbx(frame[2], frame[3], frame.Skip(6).Take(len).ToArray());
            }
        }

        private void HandleUbx(byte cls, byte id, byte[] payload)
        {
            UbxCommands++;
            if(cls == 0x06)
            {
                switch(id)
                {
                case 0x00:   // CFG-PRT
                    if(payload.Length >= 20 && payload[0] == 1)
                    {
                        var baud = BitConverter.ToUInt32(payload, 8);
                        Ack(cls, id);
                        if(baud != 0)
                        {
                            BaudRate = baud;
                            this.Log(LogLevel.Info, "Baud rate {0}", baud);
                        }
                        return;
                    }
                    if(payload.Length <= 1)
                    {
                        // poll: port 1 configuration
                        var p = new byte[20];
                        p[0] = 1;
                        BitConverter.GetBytes(0x8D0u).CopyTo(p, 4);
                        BitConverter.GetBytes(BaudRate).CopyTo(p, 8);
                        p[12] = 7;
                        p[14] = 3;
                        SendUbx(0x06, 0x00, p);
                    }
                    break;
                case 0x01:   // CFG-MSG
                    if(payload.Length >= 3 && payload[0] == 0xF0)
                    {
                        var names = new[] { "GGA", "GLL", "GSA", "GSV", "RMC", "VTG" };
                        if(payload[1] < names.Length)
                        {
                            var rate = payload.Length >= 8 ? payload[3] : payload[2];
                            if(rate == 0)
                            {
                                enabled.Remove(names[payload[1]]);
                            }
                            else
                            {
                                enabled.Add(names[payload[1]]);
                            }
                        }
                    }
                    break;
                case 0x08:   // CFG-RATE
                    if(payload.Length >= 2)
                    {
                        periodMs = Math.Max(100, payload[0] | payload[1] << 8);
                        timer.Limit = (ulong)periodMs;
                    }
                    else
                    {
                        SendUbx(0x06, 0x08, new byte[] { (byte)periodMs, (byte)(periodMs >> 8), 1, 0, 1, 0 });
                    }
                    break;
                case 0x04:   // CFG-RST
                    Ack(cls, id);
                    sinceOn = 0;
                    return;
                }
                Ack(cls, id);
                return;
            }
            if(cls == 0x0A && id == 0x04)   // MON-VER
            {
                var p = new byte[40 + 30];
                Encoding.ASCII.GetBytes("7.03 (45969)").CopyTo(p, 0);
                Encoding.ASCII.GetBytes("00040007").CopyTo(p, 30);
                Encoding.ASCII.GetBytes("PROTVER 14.00").CopyTo(p, 40);
                SendUbx(0x0A, 0x04, p);
                return;
            }
            if(cls == 0x01 && payload.Length == 0)
            {
                var itow = (uint)((Utc - Utc.Date).TotalMilliseconds);
                switch(id)
                {
                case 0x02:   // NAV-POSLLH
                {
                    var p = new byte[28];
                    BitConverter.GetBytes(itow).CopyTo(p, 0);
                    BitConverter.GetBytes((int)(Longitude * 1e7)).CopyTo(p, 4);
                    BitConverter.GetBytes((int)(Latitude * 1e7)).CopyTo(p, 8);
                    BitConverter.GetBytes((int)((Altitude + 40.5) * 1000)).CopyTo(p, 12);
                    BitConverter.GetBytes((int)(Altitude * 1000)).CopyTo(p, 16);
                    BitConverter.GetBytes(HasFix ? 2500u : 999999u).CopyTo(p, 20);
                    BitConverter.GetBytes(HasFix ? 4000u : 999999u).CopyTo(p, 24);
                    SendUbx(0x01, 0x02, p);
                    return;
                }
                case 0x03:   // NAV-STATUS
                {
                    var p = new byte[16];
                    BitConverter.GetBytes(itow).CopyTo(p, 0);
                    p[4] = (byte)(HasFix ? 3 : 0);
                    p[5] = (byte)(HasFix ? 0x0D : 0);
                    BitConverter.GetBytes((uint)(TimeToFirstFix * 1000)).CopyTo(p, 8);
                    BitConverter.GetBytes((uint)(sinceOn * 1000)).CopyTo(p, 12);
                    SendUbx(0x01, 0x03, p);
                    return;
                }
                case 0x06:   // NAV-SOL
                {
                    var p = new byte[52];
                    BitConverter.GetBytes(itow).CopyTo(p, 0);
                    p[10] = (byte)(HasFix ? 3 : 0);
                    p[11] = (byte)(HasFix ? 0x0D : 0);
                    p[47] = (byte)(HasFix ? Satellites : 0);
                    SendUbx(0x01, 0x06, p);
                    return;
                }
                case 0x12:   // NAV-VELNED
                {
                    var p = new byte[36];
                    var ms = SpeedKnots * 0.514444;
                    BitConverter.GetBytes(itow).CopyTo(p, 0);
                    BitConverter.GetBytes((int)(ms * Math.Cos(Course * Math.PI / 180) * 100)).CopyTo(p, 4);
                    BitConverter.GetBytes((int)(ms * Math.Sin(Course * Math.PI / 180) * 100)).CopyTo(p, 8);
                    BitConverter.GetBytes((uint)(ms * 100)).CopyTo(p, 16);
                    BitConverter.GetBytes((uint)(ms * 100)).CopyTo(p, 20);
                    BitConverter.GetBytes((int)(Course * 1e5)).CopyTo(p, 24);
                    SendUbx(0x01, 0x12, p);
                    return;
                }
                case 0x21:   // NAV-TIMEUTC
                {
                    var u = Utc;
                    var p = new byte[20];
                    BitConverter.GetBytes(itow).CopyTo(p, 0);
                    BitConverter.GetBytes(30u).CopyTo(p, 4);
                    BitConverter.GetBytes((ushort)u.Year).CopyTo(p, 12);
                    p[14] = (byte)u.Month;
                    p[15] = (byte)u.Day;
                    p[16] = (byte)u.Hour;
                    p[17] = (byte)u.Minute;
                    p[18] = (byte)u.Second;
                    p[19] = (byte)(HasFix ? 7 : 0);
                    SendUbx(0x01, 0x21, p);
                    return;
                }
                }
            }
            this.Log(LogLevel.Debug, "Unhandled UBX {0:X2}-{1:X2} ({2} bytes)", cls, id, payload.Length);
        }

        private void Ack(byte cls, byte id) => SendUbx(0x05, 0x01, new[] { cls, id });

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

        private int periodMs;
        private double sinceOn;
        private HashSet<string> enabled;
        private readonly uint defaultBaud;
        private readonly List<byte> rx = new List<byte>();
        private readonly IUART uart;
        private readonly LimitTimer timer;
        private readonly LimitTimer txTimer;
        private readonly Queue<byte> txQueue = new Queue<byte>();
        private readonly IMachine machine;
    }
}
