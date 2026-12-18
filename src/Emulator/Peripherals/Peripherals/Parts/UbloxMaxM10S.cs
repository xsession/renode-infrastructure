//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// u-blox MAX-M10S GNSS module (MAX-M10S-00B, ROM SPG 5.10), UART1 9600 8N1 (data sheet UBX-20035208, "Default
    /// interface settings"). After power-up it tracks GPS, Galileo and BeiDou B1I with QZSS and SBAS (data sheet 1.3;
    /// GLONASS off): GSV sets GPGSV, GAGSV, GBGSV (BeiDou signal ID 1). Everything else as <see cref="UbloxM10"/>.
    /// The data sheet's GNSS default (B1I) may be text kept from SPG 5.00: the SPG 5.10 firmware default is B1C.
    /// </summary>
    public class UbloxMaxM10S : UbloxM10
    {
        public UbloxMaxM10S(IMachine machine, IUART uart = null, uint baud = 9600) : base(machine, uart, baud)
        {
            Reset();
        }

        public override string Model => "MAX-M10S";

        protected override string BeidouSignal => "B1I";

        protected override bool GlonassDefault => false;
    }
}
