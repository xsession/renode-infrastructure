//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// u-blox M10 standard-precision receivers (ROM firmware SPG 5.10, protocol 34.10), the common part of
    /// <see cref="UbloxMaxM10S"/> and <see cref="UbloxSamM10Q"/>. The configuration interface (CFG-VALSET /
    /// CFG-VALGET / CFG-VALDEL), NMEA output and UBX NAV messages are those of <see cref="UbloxGen9"/>; what differs:
    /// UART1 at 9600 8N1 (the module data sheets' "default interface settings"; the firmware's own default is 38400,
    /// changed in production), NMEA 4.11 by default (CFG-NMEA-PROTVER 42, SPG 5.10 interface description; SPG 5.00
    /// had 4.10), UART1 output GGA, GLL, GSA, GSV, RMC, VTG at 1 Hz (CFG-RATE-MEAS 1000 ms), main talker GN with GSV per
    /// GNSS. NMEA 4.11 signal IDs: GPS L1C/A 1, GLONASS L1OF 1, Galileo E1 7, BeiDou B1I 1 / B1C 3 (interface
    /// description, NMEA signal table). The constellations on after power-up are the module's (see the subclasses).
    /// MON-VER: swVersion "ROM SPG 5.10 (7b202e)" (the version table's base for SPG 5.10), hwVersion "000A0000",
    /// extensions FWVER=SPG 5.10, PROTVER=34.10, MOD=&lt;module&gt;, GPS;GLO;GAL;BDS, SBAS;QZSS (the pattern of the
    /// interface description's example; no capture of a real MAX-M10S / SAM-M10Q was found, so the exact extension list
    /// is assumed). Boot screen: "u-blox AG - www.u-blox.com", "HW UBX 10 000A0000", then the MON-VER strings (the
    /// interface description also lists CHIPID, ANTSUPERV, PF and BD lines, not sent here: their values are not given).
    /// Not found in the sources and kept as in <see cref="UbloxGen9"/>: the legacy UBX-CFG-PRT / CFG-MSG / CFG-RATE
    /// messages are still acknowledged (the M10 interface description lists only CFG-CFG, RST, VALDEL, VALGET and
    /// VALSET and warns that legacy CFG messages may be missing on some products).
    /// </summary>
    public abstract class UbloxM10 : UbloxGen9
    {
        protected UbloxM10(IMachine machine, IUART uart, uint baud) : base(machine, uart, baud)
        {
        }

        protected override string[] MonVerStrings => new[]
        {
            "ROM SPG 5.10 (7b202e)", "000A0000", "FWVER=SPG 5.10", "PROTVER=34.10", "MOD=" + Model, "GPS;GLO;GAL;BDS", "SBAS;QZSS",
        };

        protected override int DefaultNmeaVersion => 42;

        /// <summary>BeiDou signal tracked: "B1I" (NMEA signal ID 1) or "B1C" (3).</summary>
        protected abstract string BeidouSignal { get; }

        protected abstract bool GlonassDefault { get; }

        protected override (GnssSystem, string, string)[] Signals
        {
            get
            {
                var b = BeidouSignal == "B1C" ? "3" : "1";
                return new[]
                {
                    (GnssSystem.Gps, "1", "1"), (GnssSystem.Glonass, "1", "1"), (GnssSystem.Galileo, "7", "7"), (GnssSystem.Beidou, b, b),
                };
            }
        }

        protected override void Defaults()
        {
            base.Defaults();
            UseGps = true;
            UseGalileo = true;
            UseBeidou = true;
            UseGlonass = GlonassDefault;
        }

        protected override void Boot()
        {
            var s = MonVerStrings;
            var lines = new List<string> { "u-blox AG - www.u-blox.com", "HW UBX 10 " + s[1], s[0] };
            lines.AddRange(s.Skip(2));
            foreach(var l in lines)
            {
                Send($"{MainTalker}TXT,01,01,02,{l}");
            }
        }
    }
}
