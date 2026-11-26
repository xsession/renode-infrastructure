//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>
    /// dsPIC33F quadrature encoder interface (QEI1 at 0x01E0, QEI2 at 0x01F0): QEIxCON, DFLTxCON, POSxCNT,
    /// MAXxCNT. GPIO inputs 0/1/2 = QEA, QEB, INDX (through peripheral pin select); output 0 = UPDN.
    ///
    /// QEIM 100/101: x2 (QEA edges), 110/111: x4 (QEA and QEB edges); the direction follows the phase
    /// (QEA leading = up; SWPAB swaps), UPDN reads it. 1x1 modes reset at MAXCNT (up past MAXCNT -> 0,
    /// down past 0 -> MAXCNT) and, with POSRES, on the index; 1x0 modes reset on the index (0 up, MAXCNT
    /// down). Each reset raises IRQ. QEIM 001: 16-bit timer at Fcy / TQCKPS (1/8/64/256), or on QEA
    /// rising edges with TQCS, gated by QEA with TQGATE, period MAXCNT. <see cref="Move"/> and
    /// <see cref="Index"/> turn the encoder without pin edges (counts in the selected resolution).
    /// </summary>
    public class dsPIC33F_QEI : dsPIC30_Sfr, IGPIOReceiver, INumberedGPIOOutput
    {
        public dsPIC33F_QEI(IMachine machine, IdsPIC_System system = null, ulong frequency = 40000000) : base(machine, 8)
        {
            this.system = system;
            this.frequency = frequency;
            IRQ = new GPIO();
            Connections = new ReadOnlyDictionary<int, IGPIO>(new Dictionary<int, IGPIO> { { 0, new GPIO() } });
            timer = new LimitTimer(machine.ClockSource, 1000000, this, "qei-timer", limit: 0x10000, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            timer.LimitReached += () => IRQ.Blink();
            if(system != null)
            {
                system.ClockChanged += _ => ApplyTimer();
                system.PowerChanged += _ => ApplyTimer();
            }
            Reset();
        }

        public GPIO IRQ { get; }
        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        /// <summary>Position counter.</summary>
        public int Position => pos;

        /// <summary>Turn the encoder by <paramref name="counts"/> (positive = up), as the selected mode counts them.</summary>
        public void Move(int counts)
        {
            if(QuadratureMode)
            {
                Step(counts > 0, Math.Abs(counts));
            }
        }

        /// <summary>An index pulse.</summary>
        public void Index()
        {
            if(!QuadratureMode)
            {
                return;
            }
            var mode = (con >> 8) & 7;
            if((mode & 1) == 0 || Bit(con, 2))
            {
                pos = up ? 0 : max;
                IRQ.Blink();
            }
            con |= 0x1000;              // INDX status
        }

        public override void Reset()
        {
            con = dflt = 0;
            pos = 0;
            max = 0xFFFF;
            a = b = false;
            up = true;
            timer.Enabled = false;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 2)
            {
                if(value)
                {
                    Index();
                }
                else
                {
                    con &= 0xEFFF;
                }
                return;
            }
            var oldA = a;
            var oldB = b;
            if(number == 0) { a = value; } else if(number == 1) { b = value; } else { return; }
            var mode = (con >> 8) & 7;
            if(mode == 1)
            {
                if(Bit(con, 1) && number == 0 && value && !oldA)
                {
                    Count(true);                     // external clock on QEA
                }
                ApplyTimer();
                return;
            }
            if(!QuadratureMode)
            {
                return;
            }
            var ea = Bit(con, 7) ? b : a;               // SWPAB
            var eb = Bit(con, 7) ? a : b;
            var pa = Bit(con, 7) ? oldB : oldA;
            var pb = Bit(con, 7) ? oldA : oldB;
            var x4 = (mode & 2) != 0;
            if(ea != pa)
            {
                Step(ea != eb, 1);                    // A changed: up when A now differs from B
            }
            else if(eb != pb && x4)
            {
                Step(ea == eb, 1);
            }
        }

        protected override ushort Read(long offset)
        {
            switch(offset)
            {
            case 0: return (ushort)((con & ~0x0800) | (up ? 0x0800 : 0));
            case 2: return dflt;
            case 4:
                if((con >> 8 & 7) == 1)
                {
                    SyncTime(machine);
                    return (ushort)timer.Value;
                }
                return (ushort)pos;
            case 6: return (ushort)max;
            default: return 0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0: con = (ushort)(Merge(con, value, mask) & 0xBFFF); ApplyTimer(); break;
            case 2: dflt = (ushort)(Merge(dflt, value, mask) & 0x07F0); break;
            case 4:
                pos = Merge((ushort)pos, value, mask);
                if((con >> 8 & 7) == 1)
                {
                    timer.Value = (ulong)pos % timer.Limit;
                }
                break;
            case 6: max = Merge((ushort)max, value, mask); ApplyTimer(); break;
            }
        }

        private bool QuadratureMode => ((con >> 8) & 4) != 0;
        private ulong Fcy => system?.CpuFrequency ?? frequency;

        private void Step(bool countUp, int n)
        {
            up = countUp;
            if(Connections[0].IsSet != up)
            {
                Connections[0].Set(up);
            }
            for(var i = 0; i < n; i++)
            {
                Count(countUp);
            }
        }

        private void Count(bool countUp)
        {
            var mode = (con >> 8) & 7;
            var resetOnMax = (mode & 1) != 0 || mode == 1;
            if(countUp)
            {
                if(resetOnMax && pos >= max)
                {
                    pos = 0;
                    IRQ.Blink();
                }
                else
                {
                    pos = (pos + 1) & 0xFFFF;
                }
            }
            else
            {
                if(resetOnMax && pos == 0)
                {
                    pos = max;
                    IRQ.Blink();
                }
                else
                {
                    pos = (pos - 1) & 0xFFFF;
                }
            }
        }

        private void ApplyTimer()
        {
            var timerMode = ((con >> 8) & 7) == 1 && !Bit(con, 1);
            var gated = Bit(con, 5) && !a;
            var frozen = system?.PowerState == dsPIC30_PowerState.Sleep || (system?.PowerState == dsPIC30_PowerState.Idle && Bit(con, 13));
            timer.Enabled = false;
            timer.Frequency = Math.Max(1, Fcy);
            timer.Divider = (ulong)new[] { 1, 8, 64, 256 }[(con >> 3) & 3];
            timer.Limit = (ulong)Math.Max(1, max + 1);
            timer.Enabled = timerMode && !gated && !frozen;
        }

        private ushort con, dflt;
        private int pos, max;
        private bool a, b, up;
        private readonly ulong frequency;
        private readonly IdsPIC_System system;
        private readonly LimitTimer timer;
    }

    /// <summary>
    /// dsPIC33F peripheral pin select at 0x0680: RPINR0-RPINR26 (input function -> RPn, 31 = none) and
    /// RPOR0-RPOR12 (RPn -> output function code). GPIO inputs 0-15 are the levels of RP0-RP15
    /// (connect the port's mirror outputs); inputs 32+code are the peripheral output functions
    /// (1 C1OUT, 2 C2OUT, 3 U1TX, 4 U1RTS, 5 U2TX, 6 U2RTS, 7 SDO1, 8 SCK1, 9 SS1, 10 SDO2, 11 SCK2,
    /// 12 SS2, 16 C1TX, 18-21 OC1-OC4, 26 UPDN1, 27 UPDN2). Outputs 0-29 are the input functions:
    /// 0 INT1, 1 INT2, 2 T2CK, 3 T3CK, 4 T4CK, 5 T5CK, 6 IC1, 7 IC2, 8 IC7, 9 IC8, 10 OCFA, 11 FLTA1,
    /// 12 FLTA2, 13 QEA1, 14 QEB1, 15 INDX1, 16 QEA2, 17 QEB2, 18 INDX2, 19 U1RX, 20 U1CTS, 21 U2RX,
    /// 22 U2CTS, 23 SDI1, 24 SCK1, 25 SS1, 26 SDI2, 27 SCK2, 28 SS2, 29 C1RX: each follows the level of
    /// its selected RP pin. An RP pin with an output function is driven on <c>port</c> (pin n = RPn), or for
    /// RPn at or above <c>highFirst</c> on <c>portHigh</c> pin n - highFirst (44-pin parts: RP16-RP25 = RC0-RC9).
    /// Writes are ignored while OSCCON.IOLOCK is set (<c>system</c>).
    /// </summary>
    public class dsPIC33F_PPS : dsPIC30_Sfr, IGPIOReceiver, INumberedGPIOOutput
    {
        public dsPIC33F_PPS(IMachine machine, dsPIC30_GPIOPort port = null, dsPIC33F_SystemControl system = null, int pins = 16,
            dsPIC30_GPIOPort portHigh = null, int highFirst = 16)
            : base(machine, 0x5A)
        {
            this.port = port;
            this.portHigh = portHigh;
            this.highFirst = highFirst;
            this.system = system;
            this.pins = pins;
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < Inputs.Length; i++)
            {
                c[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public override void Reset()
        {
            for(var i = 0; i < rpinr.Length; i++)
            {
                rpinr[i] = 0x1F1F;
            }
            Array.Clear(rpor, 0, rpor.Length);
            Array.Clear(functionLevel, 0, functionLevel.Length);
            for(var n = 0; n < pins; n++)
            {
                Release(n);
            }
            Route();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number >= 0 && number < 32)
            {
                pinLevel[number] = value;
                Route();
            }
            else if(number >= 32 && number < 64)
            {
                functionLevel[number - 32] = value;
                DriveOutputs();
            }
        }

        protected override ushort Read(long offset)
        {
            if(offset < 0x36)
            {
                return rpinr[offset / 2];
            }
            if(offset >= 0x40 && offset < 0x5A)
            {
                return rpor[(offset - 0x40) / 2];
            }
            return 0;
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            if(system != null && system.IoLocked)
            {
                this.Log(LogLevel.Debug, "Pin select write ignored: IOLOCK is set");
                return;
            }
            if(offset < 0x36)
            {
                rpinr[offset / 2] = (ushort)(Merge(rpinr[offset / 2], value, mask) & 0x1F1F);
                Route();
            }
            else if(offset >= 0x40 && offset < 0x5A)
            {
                rpor[(offset - 0x40) / 2] = (ushort)(Merge(rpor[(offset - 0x40) / 2], value, mask) & 0x1F1F);
                DriveOutputs();
            }
        }

        private void Route()
        {
            for(var f = 0; f < Inputs.Length; f++)
            {
                var reg = Inputs[f] >> 1;
                var hi = (Inputs[f] & 1) != 0;
                var rp = hi ? (rpinr[reg] >> 8) & 0x1F : rpinr[reg] & 0x1F;
                var level = rp < pins && pinLevel[rp];
                if(Connections[f].IsSet != level)
                {
                    Connections[f].Set(level);
                }
            }
        }

        private void DriveOutputs()
        {
            for(var n = 0; n < pins; n++)
            {
                var code = (n % 2 == 0 ? rpor[n / 2] : rpor[n / 2] >> 8) & 0x1F;
                if(code == 0)
                {
                    Release(n);
                }
                else if(portHigh != null && n >= highFirst)
                {
                    portHigh.DrivePeripheral(n - highFirst, functionLevel[code]);
                }
                else
                {
                    port?.DrivePeripheral(n, functionLevel[code]);
                }
            }
        }

        private void Release(int n)
        {
            if(portHigh != null && n >= highFirst)
            {
                portHigh.ReleasePeripheral(n - highFirst);
            }
            else
            {
                port?.ReleasePeripheral(n);
            }
        }

        // input function -> RPINR register index * 2 + (1 = high byte)
        private static readonly int[] Inputs =
        {
            0 * 2 + 1, 1 * 2, 3 * 2, 3 * 2 + 1, 4 * 2, 4 * 2 + 1, 7 * 2, 7 * 2 + 1, 10 * 2, 10 * 2 + 1,
            11 * 2, 12 * 2, 13 * 2, 14 * 2, 14 * 2 + 1, 15 * 2, 16 * 2, 16 * 2 + 1, 17 * 2,
            18 * 2, 18 * 2 + 1, 19 * 2, 19 * 2 + 1, 20 * 2, 20 * 2 + 1, 21 * 2, 22 * 2, 22 * 2 + 1, 23 * 2, 26 * 2,
        };

        private readonly ushort[] rpinr = new ushort[27];
        private readonly ushort[] rpor = new ushort[13];
        private readonly bool[] pinLevel = new bool[32];
        private readonly bool[] functionLevel = new bool[32];
        private readonly dsPIC30_GPIOPort port, portHigh;
        private readonly dsPIC33F_SystemControl system;
        private readonly int pins, highFirst;
    }
}
