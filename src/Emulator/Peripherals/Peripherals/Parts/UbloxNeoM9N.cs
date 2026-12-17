//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// u-blox NEO-M9N standard-precision GNSS module (firmware SPG 4.04, protocol 32.01, loaded from its flash:
    /// "EXT CORE 4.04"), on UART1 at 38400 bps (the EXT image's default, SPG 4.04 release note). Concurrent GPS,
    /// GLONASS, Galileo and BeiDou on one band: GSV sets GPGSV (signal 1, L1C/A), GLGSV (1, L1OF), GAGSV (7, E1),
    /// GBGSV (1, B1I; u-blox's own BeiDou signal ID under NMEA 4.10). NMEA 4.10 by default (CFG-NMEA-PROTVER 41).
    /// MON-VER answers swVersion "EXT CORE 4.04" (the build hash is left out: no source gives it), hwVersion
    /// "00190000", extensions FWVER=SPG 4.04, PROTVER=32.01, MOD=NEO-M9N, GPS;GLO;GAL;BDS, SBAS;QZSS.
    /// See <see cref="UbloxGen9"/> for the NMEA and UBX behaviour common to the generation 9 receivers.
    /// </summary>
    public class UbloxNeoM9N : UbloxGen9
    {
        public UbloxNeoM9N(IMachine machine, IUART uart = null, uint baud = 38400) : base(machine, uart, baud)
        {
            Reset();
        }

        public override string Model => "NEO-M9N";

        protected override string[] MonVerStrings => new[]
        {
            "EXT CORE 4.04", "00190000", "FWVER=SPG 4.04", "PROTVER=32.01", "MOD=NEO-M9N", "GPS;GLO;GAL;BDS", "SBAS;QZSS",
        };

        protected override int DefaultNmeaVersion => 41;

        protected override (GnssSystem, string, string)[] Signals => new[]
        {
            (GnssSystem.Gps, "1", "1"), (GnssSystem.Glonass, "1", "1"), (GnssSystem.Galileo, "7", "7"), (GnssSystem.Beidou, "1", "1"),
        };
    }
}
