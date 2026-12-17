//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// u-blox ZED-F9P high-precision dual-band GNSS module (firmware HPG 1.32: "EXT CORE 1.00 (0fa0ae)",
    /// protocol 27.31, from the HPG 1.32 release note) on UART1 at 38400 bps (CFG-UART1-BAUDRATE default).
    /// NMEA 4.11 by default (CFG-NMEA-PROTVER 42, F9 HPG 1.32 interface description); dual-band GSV sets with the
    /// NMEA 4.11 signal IDs: GPS L1C/A 1 and L2 CL 6, GLONASS L1OF 1 and L2OF 3, Galileo E1 7 and E5b 2, BeiDou
    /// B1I 1 and B2I B. <see cref="RtkMode"/> sets the carrier solution: "fixed" gives GGA quality 4 and RMC posMode R,
    /// "float" quality 5 and RMC posMode F (GLL and VTG show D, per the NMEA 4.10 fix-flag table), NAV-PVT
    /// carrSoln 2 / 1 with diffSoln, centimetre accuracy estimates; "dgnss" quality 2. NAV-HPPOSLLH (0x01 0x14)
    /// gives the high-precision position (lat/lon to 1e-9 degree, heights to 0.1 mm).
    /// MON-VER: "EXT CORE 1.00 (0fa0ae)", "00190000", ROM BASE 0x118B2060, FWVER=HPG 1.32, PROTVER=27.31,
    /// MOD=ZED-F9P, GPS;GLO;GAL;BDS, SBAS;QZSS (the boot-screen example of the interface description).
    /// See <see cref="UbloxGen9"/> for the NMEA and UBX behaviour common to the generation 9 receivers.
    /// </summary>
    public class UbloxZedF9P : UbloxGen9
    {
        public UbloxZedF9P(IMachine machine, IUART uart = null, uint baud = 38400) : base(machine, uart, baud)
        {
            Reset();
        }

        public override string Model => "ZED-F9P";

        /// <summary>"none", "dgnss", "float" or "fixed" (RTK corrections are not parsed: the mode is set here).</summary>
        public string RtkMode
        {
            get => CarrierSolution == 2 ? "fixed" : CarrierSolution == 1 ? "float" : Differential ? "dgnss" : "none";
            set
            {
                var v = (value ?? "none").ToLowerInvariant();
                CarrierSolution = v == "fixed" ? 2 : v == "float" ? 1 : 0;
                Differential = v != "none";
            }
        }

        protected override bool HighPrecision => true;

        protected override string[] MonVerStrings => new[]
        {
            "EXT CORE 1.00 (0fa0ae)", "00190000", "ROM BASE 0x118B2060", "FWVER=HPG 1.32", "PROTVER=27.31", "MOD=ZED-F9P",
            "GPS;GLO;GAL;BDS", "SBAS;QZSS",
        };

        protected override int DefaultNmeaVersion => 42;

        protected override (GnssSystem, string, string)[] Signals => new[]
        {
            (GnssSystem.Gps, "1", "1"), (GnssSystem.Gps, "6", "6"),
            (GnssSystem.Glonass, "1", "1"), (GnssSystem.Glonass, "3", "3"),
            (GnssSystem.Galileo, "7", "7"), (GnssSystem.Galileo, "2", "2"),
            (GnssSystem.Beidou, "1", "1"), (GnssSystem.Beidou, "B", "B"),
        };
    }
}
