//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// CDtop CD-PA1616D GNSS patch-antenna module (MT3333; Adafruit Ultimate GPS v3), UART 9600 8N1: see
    /// <see cref="MediatekGnss"/> for the NMEA output and the PMTK commands. Antenna status (data sheet V.05 3.2):
    /// "$CDCMD,33,1*7C" turns on "$PCD,11,x" (1 internal patch, 2 active external antenna, 3 external antenna shorted;
    /// <see cref="AntennaStatus"/>), "$CDCMD,33,0*7D" off; sent once per epoch after the NMEA sentences (where in the
    /// epoch is not given). $PGCMD (the older PA6H command) is not answered.
    /// </summary>
    public class PA1616D : MediatekGnss
    {
        public PA1616D(IMachine machine, IUART uart = null, uint baud = 9600) : base(machine, uart, baud)
        {
            Reset();
        }

        public override string Model => "PA1616D";

        public int AntennaStatus { get; set; } = 1;

        public bool AntennaReports { get; private set; }

        protected override void Defaults()
        {
            base.Defaults();
            AntennaReports = false;
        }

        protected override void EpochExtra()
        {
            if(AntennaReports)
            {
                SendLine($"PCD,11,{AntennaStatus}");
            }
        }

        protected override bool OtherCommand(string[] f)
        {
            if(f[0] == "CDCMD" && f.Length > 2 && f[1] == "33")
            {
                AntennaReports = f[2] == "1";
                return true;
            }
            return false;
        }
    }
}
