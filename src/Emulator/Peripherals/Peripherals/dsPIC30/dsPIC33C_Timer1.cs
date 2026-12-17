//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>
    /// dsPIC33C Timer1 at 0x0100: T1CON (+0x00), TMR1 (+0x04), PR1 (+0x08) (addresses from the device pack; the counting
    /// logic is the dsPIC30/33 type A timer's, <see cref="dsPIC30_Timer1"/>: TON bit 15, TSIDL 13, TGATE 6, TCKPS 5:4
    /// = 1/8/64/256, TSYNC 2, TCS 1). TCS = 1 counts <c>externalFrequency</c> whatever TECS selects (SOSC/T1CK/LPRC);
    /// TMWDIS/TMWIP/PRWIP read 0 (writes complete at once).
    /// </summary>
    public class dsPIC33C_Timer1 : dsPIC30_Timer1, IKnownSize
    {
        public dsPIC33C_Timer1(IMachine machine, IdsPIC_System system = null, dsPIC30_InterruptController intc = null,
            ulong frequency = 4000000, ulong externalFrequency = 32768, int source = 1)
            : base(machine, system, intc, frequency, externalFrequency, source)
        {
        }

        long IKnownSize.Size => 0x0A;

        protected override ushort Read(long offset)
        {
            switch(offset)
            {
            case 0x00: return (ushort)(base.Read(4) | (tecs << 8));
            case 0x04: return base.Read(0);
            case 0x08: return base.Read(2);
            default: return 0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0x00:
                tecs = (ushort)(((tecs << 8 & ~mask) | (value & mask)) >> 8 & 3);
                base.Write(4, value, mask);
                break;
            case 0x04: base.Write(0, value, mask); break;
            case 0x08: base.Write(2, value, mask); break;
            }
        }

        public override void Reset()
        {
            tecs = 0;
            base.Reset();
        }

        private ushort tecs;
    }
}
