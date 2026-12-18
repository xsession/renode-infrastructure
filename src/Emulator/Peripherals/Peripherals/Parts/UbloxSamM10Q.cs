//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// u-blox SAM-M10Q GNSS antenna module (SAM-M10Q-00B, ROM SPG 5.10, integrated patch antenna), UART1 9600 8N1
    /// (data sheet UBX-22013293 table 16). After power-up it tracks GPS, GLONASS, Galileo and BeiDou B1C with QZSS and
    /// SBAS (data sheet 1.3, integration manual UBX-22020019 2.1.2): GSV sets GPGSV, GLGSV, GAGSV, GBGSV (BeiDou
    /// signal ID 3). Everything else as <see cref="UbloxM10"/>.
    /// </summary>
    public class UbloxSamM10Q : UbloxM10
    {
        public UbloxSamM10Q(IMachine machine, IUART uart = null, uint baud = 9600) : base(machine, uart, baud)
        {
            Reset();
        }

        public override string Model => "SAM-M10Q";

        protected override string BeidouSignal => "B1C";

        protected override bool GlonassDefault => true;
    }
}
