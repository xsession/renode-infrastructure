//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>
    /// dsPIC33C I/O port (port A at 0x0E00, B 0x0E1C, C 0x0E38, D 0x0E54, E 0x0E70): ANSELx (+0x00), TRISx (+0x02), PORTx (+0x04),
    /// LATx (+0x06), ODCx (+0x08), CNPUx (+0x0A), CNPDx (+0x0C), CNCONx (+0x0E), CNEN0x (+0x10), CNSTATx (+0x12), CNEN1x (+0x14),
    /// CNFx (+0x16). The pin logic is the dsPIC33E port's (<see cref="dsPIC30_GPIOPort"/> with <c>layout33e</c>; GPIO outputs
    /// 0-15 drive the pins, 16-79 mirror the pin levels for pin select and peripherals, inputs 0-15 are the external levels).
    ///
    /// Change notification (CNCONx.ON, bit 15): CNSTYLE (bit 11) = 1, edge style: a rising edge on a CNEN0 pin or a falling
    /// edge on a CNEN1 pin sets its CNFx bit and pulses <see cref="ChangeIRQ"/>; CNSTYLE = 0, mismatch style: any change of a
    /// CNEN0 pin sets CNSTATx (cleared by reading PORTx) and pulses the interrupt. CNFx bits are cleared by software. Only externally driven input
    /// pins are watched.
    /// </summary>
    public class dsPIC33C_GPIOPort : dsPIC30_GPIOPort, IKnownSize, IGPIOReceiver
    {
        public dsPIC33C_GPIOPort(IMachine machine, ushort implementedPins = 0xFFFF, ushort analogPinsMask = 0)
            : base(machine, implementedPins, null, "", false, null, false, "", true, analogPinsMask)
        {
            ChangeIRQ = new GPIO();
            implemented = implementedPins;
        }

        long IKnownSize.Size => 0x1C;

        public GPIO ChangeIRQ { get; }

        public override void Reset()
        {
            base.Reset();
            cncon = cnen0 = cnen1 = cnstat = cnf = 0;
        }

        void IGPIOReceiver.OnGPIO(int number, bool value)
        {
            if(number < 0 || number > 15)
            {
                base.OnGPIO(number, value);
                return;
            }
            var before = (Pins >> number) & 1;
            base.OnGPIO(number, value);
            var after = (Pins >> number) & 1;
            if(before == after || (cncon & 0x8000) == 0)
            {
                return;
            }
            var bit = (ushort)(1 << number);
            var hit = false;
            if((cncon & 0x0800) != 0)
            {
                hit = (after == 1 && (cnen0 & bit) != 0) || (after == 0 && (cnen1 & bit) != 0);
                if(hit)
                {
                    cnf |= bit;
                }
            }
            else if((cnen0 & bit) != 0)
            {
                cnstat |= bit;
                hit = true;
            }
            if(hit)
            {
                ChangeIRQ.Blink();
            }
        }

        protected override ushort Read(long offset)
        {
            switch(offset)
            {
            case 0x00: return base.Read(0x0E);
            case 0x02: return base.Read(0x00);
            case 0x04:
                cnstat = 0;                       // mismatch status: a change since the last read of PORTx
                return base.Read(0x02);
            case 0x06: return base.Read(0x04);
            case 0x08: return base.Read(0x06);
            case 0x0A: return base.Read(0x0A);
            case 0x0C: return base.Read(0x0C);
            case 0x0E: return cncon;
            case 0x10: return cnen0;
            case 0x12: return cnstat;
            case 0x14: return cnen1;
            case 0x16: return cnf;
            default: return 0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0x00: base.Write(0x0E, value, mask); break;
            case 0x02: base.Write(0x00, value, mask); break;
            case 0x04: base.Write(0x02, value, mask); break;
            case 0x06: base.Write(0x04, value, mask); break;
            case 0x08: base.Write(0x06, value, mask); break;
            case 0x0A: base.Write(0x0A, value, mask); break;
            case 0x0C: base.Write(0x0C, value, mask); break;
            case 0x0E: cncon = (ushort)(Merge(cncon, value, mask) & 0x8800); break;
            case 0x10: cnen0 = (ushort)(Merge(cnen0, value, mask) & implemented); break;
            case 0x14: cnen1 = (ushort)(Merge(cnen1, value, mask) & implemented); break;
            case 0x16: cnf = (ushort)(cnf & Merge(cnf, value, mask)); break;      // software clears flags
            }
        }

        private ushort cncon, cnen0, cnen1, cnstat, cnf;
        private readonly ushort implemented;
    }
}
